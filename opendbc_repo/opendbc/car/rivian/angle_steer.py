"""FM Pilot: Rivian angle steering for the dual-intercept angle harness (steering modes 1 and 2).

The rack takes an angle command (0x110, with 0x100 FeatureStatus 2) or a torque overlay (0x120, TOI). This module
decides which one steers each frame and makes the switches overlap instead of cutting one before the other starts:

  ANGLE      the angle channel steers; the torque request is off
  TO_TORQUE  the driver has started to push (torsion presence): the torque request goes on and the torque command
             builds toward the controller's torque while the angle still holds the wheel, so the torque is already
             there when the angle lets go (the panda only lets torque rise 3-5 units per 10 ms)
  TORQUE     the torque overlay steers (driver override, or the rack's angle channel isn't available)
  TO_ANGLE   hand-back: the torque request goes off on the same frame the angle request starts at the wheel's angle, and
             the rack takes it a few frames later. The rack never goes to EacStatus Active while the torque request is
             on (route 00000008, Dec 21: every overlapped hand-back was refused and left the wheel unpowered), so
             unlike the push direction these two can't overlap

Drive 000001b5 (AdventurePilot's hand-over, Dec 20) showed the two cuts this replaces: on a driver grab the rack was
still in angle mode but the angle was released at once and torque built from zero for 0.3-1.1 s; on hand-back the
torque reached zero 10-50 ms before the angle took over. Every threshold below is a starting value to tune by drive.

Where the angle comes from: openpilot's lateral output (actuators.steeringAngleDeg: its angle controller in mode 2,
controlsd's curvature -> angle in mode 1). Where the torque comes from: openpilot's torque controller in mode 1
(actuators.torque), TorqueFallback below in mode 2.

The rack facts (the EPAS's own angle envelope and windowed rate limit, the hands-on and hand-back gates, the EAC
timing, clipping lateral accel before the rate limit) are AdventurePilot's, measured on route data
(opendbc/car/rivian/ext_controller.py, AdventurePilotDev/AdventurePilot dev-a-src 5c571d789, MIT). The state machine,
the overlaps and the fallback loop are FM Pilot's.
"""
import math
from collections import deque
from enum import IntEnum

import numpy as np

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, DT_CTRL, rate_limit
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.rivian.values import CarControllerParams as CCP

# --- rack envelopes (AdventurePilot, route data) ---
# EPAS angle envelope (EPAS_High_Angle_Cmd_Err)
EPAS_FW_MAX_ANGLE_BP = [0.0, 2.78, 5.56, 8.33, 12.50, 16.67, 22.22, 27.78]  # m/s
EPAS_FW_MAX_ANGLE_V = [500, 500, 250, 150, 85, 56, 40, 25]  # deg
# EPAS windowed rate limit (EPAS_High_Actual_Angle_Rate_Err)
EPAS_FW_RATE_BP = [5.56, 8.33, 12.50, 16.67]  # m/s
EPAS_FW_RATE_V = [4.50, 1.50, 0.60, 0.18]  # deg/frame
EPAS_FW_ANGLE_MARGIN = 0.98
EPAS_FW_RATE_MARGIN = 0.94
PANDA_STEP_MARGIN = 0.9  # final per-frame cap inside the panda's jerk check

# --- hands (AdventurePilot thresholds) ---
HANDS_ON_TORQUE = 4.0  # Nm, torsion that counts as hands on without the capacitive sensor
PRESENCE_LPF_RC = 0.032  # s
PRESENCE_TORQUE = 1.5  # Nm, light-touch presence (latched)
PRESENCE_MIN_FRAMES = 30
PRESENCE_HOLD_FRAMES = 100
# --- angle -> torque ---
PREARM_TORQUE = 1.0  # Nm (low-passed): the driver has started to push; build torque under the angle
PREARM_MIN_FRAMES = 3
PREARM_MAX_FRAMES = 150  # no override this long: give the torque back and stay on angle
PREARM_QUIET_FRAMES = 30  # push gone this long: give the torque back
PREARM_LOCKOUT_FRAMES = 50
EAC_DEAD_FRAMES = 15  # angle wanted but the rack's EAC not active this long: steer by torque
# --- torque -> angle (hand-back) ---
MIN_TORQUE_FRAMES = 50
HANDS_OFF_FRAMES = 100
HANDBACK_MAX_ANGLE = 25.0  # deg
HANDBACK_MAX_RATE = 40.0  # deg/s
HANDBACK_MAX_ERROR = 15.0  # deg between the wheel and openpilot's angle
HANDBACK_TIMEOUT_FRAMES = 20  # EAC not active this long after the torque request went off: back to torque
HANDBACK_LOCKOUT_FRAMES = 100
# --- angle saturation (the wheel can't reach openpilot's angle) ---
ANGLE_SAT_MIN_LAT_ACCEL = 1.0  # m/s^2, really turning (the gate selfdrived uses)
ANGLE_SAT_FRAMES = 30  # sustained this long (100 Hz) before it counts
ANGLE_SAT_MIN_CLIP = 0.5  # deg, the angle sent is at least this much short

EAC_STATUS_AVAILABLE = 1
EAC_STATUS_ACTIVE = 2
EAC_STATUS_FAULT = 4


class Channel(IntEnum):
  ANGLE = 0
  TO_TORQUE = 1
  TORQUE = 2
  TO_ANGLE = 3


class RateBudget:
  """Sliding-window budget for the EPAS rate limit; history CAN-quantized to 0.1 deg (AdventurePilot)."""
  WINDOW_FRAMES = 16
  WINDOW_S = 0.16

  def __init__(self):
    self.history = deque([0.0] * self.WINDOW_FRAMES, maxlen=self.WINDOW_FRAMES)

  def reset(self, angle: float) -> None:
    self.history = deque([round(angle * 10) / 10] * self.WINDOW_FRAMES, maxlen=self.WINDOW_FRAMES)

  def push(self, angle: float) -> None:
    self.history.append(round(angle * 10) / 10)

  def bounds(self, threshold_dps: float, margin: float) -> tuple[float, float]:
    budget = threshold_dps * self.WINDOW_S * margin
    return self.history[0] - budget, self.history[0] + budget


def limit_angle(desired: float, last: float, v_ego_raw: float, a_ego: float, steering_angle: float, active: bool,
                VM, budget: RateBudget) -> float:
  """The angle to send: inside the panda's lateral accel / jerk checks and the rack's own envelopes.

  Lateral accel is clipped before the rate limit, at a look-ahead speed, so a shrinking envelope is met by the rate
  limiter instead of a step the panda would refuse (a refused 0x110 is a counter gap, and the EPAS latches
  EacErrorCode 7). Inactive: the wheel's own angle (what the panda requires)."""
  if not active:
    return float(np.clip(steering_angle, -CCP.ANGLE_LIMITS.STEER_ANGLE_MAX, CCP.ANGLE_LIMITS.STEER_ANGLE_MAX))
  v_look = max(v_ego_raw + max(a_ego, 0.0), 1.0)
  max_angle = get_max_angle_vm(v_look, VM, CCP)
  angle = float(np.clip(desired, -max_angle, max_angle))
  max_delta = min(get_max_angle_delta_vm(v_look, VM, CCP), CCP.ANGLE_LIMITS.MAX_ANGLE_RATE)
  angle = rate_limit(angle, last, -max_delta, max_delta)

  fw_max = float(np.interp(v_ego_raw, EPAS_FW_MAX_ANGLE_BP, EPAS_FW_MAX_ANGLE_V)) * EPAS_FW_ANGLE_MARGIN
  angle = float(np.clip(angle, -fw_max, fw_max))
  lo, hi = budget.bounds(float(np.interp(v_ego_raw, EPAS_FW_RATE_BP, EPAS_FW_RATE_V)) * 100.0, EPAS_FW_RATE_MARGIN)
  angle = float(np.clip(angle, lo, hi))
  step = get_max_angle_delta_vm(max(v_ego_raw, 1.0), VM, CCP) * PANDA_STEP_MARGIN
  angle = float(np.clip(angle, last - step, last + step))
  return float(np.clip(angle, -CCP.ANGLE_LIMITS.STEER_ANGLE_MAX, CCP.ANGLE_LIMITS.STEER_ANGLE_MAX))


def deliverable_angle(v_ego_raw: float, VM) -> float:
  """The largest steady angle the angle channel can hold: the rack envelope or the panda's lateral accel limit."""
  fw_max = float(np.interp(v_ego_raw, EPAS_FW_MAX_ANGLE_BP, EPAS_FW_MAX_ANGLE_V)) * EPAS_FW_ANGLE_MARGIN
  return min(fw_max, get_max_angle_vm(max(v_ego_raw, 1.0), VM, CCP))


class AngleSaturation:
  """Mode 1: openpilot's torque controller doesn't steer while the angle does, so it can't see the wheel falling short.
  True once a real turn has asked for more than the angle channel gives for ANGLE_SAT_FRAMES (AdventurePilot's
  angle_saturated): more angle than the rack or the lateral accel limit allows, or, as openpilot's own controllers count
  it, more curvature than openpilot allows above 10 m/s. The angle that was sent equals the desired one while the torque
  overlay steers (carcontroller.py), so the first never counts then."""
  CURVATURE_MIN_SPEED = 10.  # m/s, LatControl.sat_check_min_speed

  def __init__(self, VM):
    self.VM = VM
    self.frames = 0

  def update(self, lat_active: bool, desired_angle: float, sent_angle: float, desired_lat_accel: float, v_ego_raw: float,
             curvature_limited: bool) -> bool:
    clipped = (abs(desired_angle) > deliverable_angle(v_ego_raw, self.VM) and
               abs(sent_angle) < abs(desired_angle) - ANGLE_SAT_MIN_CLIP)
    limited = lat_active and abs(desired_lat_accel) > ANGLE_SAT_MIN_LAT_ACCEL and (
      clipped or curvature_limited and v_ego_raw > self.CURVATURE_MIN_SPEED)
    self.frames = self.frames + 1 if limited else 0
    return self.frames >= ANGLE_SAT_FRAMES


class Hands:
  """Hands on the wheel (AdventurePilot's signals): capacitive touch, torsion and the rack's hands-on level, plus a
  latched light-touch presence that bridges sensor dropouts."""

  def __init__(self):
    self.torsion = FirstOrderFilter(0.0, PRESENCE_LPF_RC, DT_CTRL)
    self.presence_frames = 0
    self.presence_hold = 0
    self.presence_sign = 0
    self.on = False
    self.presence = False
    self.off_frames = 0
    self.push_frames = 0
    self.pushing = False

  def update(self, torsion_nm: float, touch: bool, hands_on_level: int) -> None:
    t = self.torsion.update(torsion_nm)
    self.on = touch or abs(torsion_nm) > HANDS_ON_TORQUE or hands_on_level > 1
    sign = int(np.sign(t)) if abs(t) > PRESENCE_TORQUE else 0
    if sign != 0 and sign == self.presence_sign:
      self.presence_frames += 1
    else:
      self.presence_frames = 1 if sign != 0 else 0
    self.presence_sign = sign
    if self.presence_frames >= PRESENCE_MIN_FRAMES:
      self.presence_hold = PRESENCE_HOLD_FRAMES
    elif self.presence_hold > 0:
      self.presence_hold -= 1
    self.presence = self.presence_hold > 0
    self.off_frames = 0 if (self.on or self.presence) else self.off_frames + 1
    self.push_frames = self.push_frames + 1 if abs(t) > PREARM_TORQUE else 0
    self.pushing = self.push_frames >= PREARM_MIN_FRAMES


class Handover:
  """Which channel steers, with the overlaps (see the module docstring). update() each frame; then read:
  angle_active (EacEnabled), torque_wanted (keep the TOI request), prearming (torque building under a held angle:
  ToiController's prearm)."""

  def __init__(self):
    self.channel = Channel.TORQUE
    self.frames = 0  # in the current channel
    self.torque_frames = 0
    self.eac_dead = 0
    self.lockout = 0
    self.handback_lockout = 0
    self.prearm_quiet = 0
    self.lat_active_last = False

  def _go(self, channel: Channel) -> None:
    self.channel = channel
    self.frames = 0
    self.prearm_quiet = 0

  def update(self, lat_active: bool, hands: Hands, steering_pressed: bool, eac_status: int, eac_error: int,
             steering_angle: float, steering_rate: float, desired_angle: float, toi_recovering: bool, in_reach: bool = True) -> None:
    """in_reach: the wheel is where the angle channel can hold it (deliverable_angle)."""
    self.lockout = max(self.lockout - 1, 0)
    self.handback_lockout = max(self.handback_lockout - 1, 0)
    if not lat_active:
      self.channel = Channel.TORQUE
      self.frames = 0
      self.torque_frames = 0
      self.eac_dead = 0
      self.lat_active_last = False
      return

    rack_ready = eac_status in (EAC_STATUS_AVAILABLE, EAC_STATUS_ACTIVE) and eac_error == 0
    if not self.lat_active_last:
      # engage: angle if the rack can take it, torque otherwise. The first angle has to be the wheel's own, so not with the
      # wheel past the lateral accel or rack limit: the panda would refuse every frame until it is back inside
      self._go(Channel.ANGLE if rack_ready and in_reach else Channel.TORQUE)
    self.lat_active_last = True
    self.frames += 1
    override = hands.on and steering_pressed
    # any angle-channel error (12: hands on; 3 / 9: the wheel moves too fast): the torque overlay still works, use it
    rack_gone = eac_status == EAC_STATUS_FAULT or eac_error != 0

    if self.channel in (Channel.ANGLE, Channel.TO_TORQUE):
      self.eac_dead = self.eac_dead + 1 if eac_status != EAC_STATUS_ACTIVE else 0
      if override or rack_gone or self.eac_dead >= EAC_DEAD_FRAMES:
        self._go(Channel.TORQUE)
      elif self.channel == Channel.ANGLE:
        if hands.pushing and self.lockout == 0:
          self._go(Channel.TO_TORQUE)
      else:  # TO_TORQUE: torque builds under the angle until the driver overrides, or give it back
        self.prearm_quiet = 0 if hands.pushing else self.prearm_quiet + 1
        if self.frames >= PREARM_MAX_FRAMES or self.prearm_quiet >= PREARM_QUIET_FRAMES:
          self._go(Channel.ANGLE)
          self.lockout = PREARM_LOCKOUT_FRAMES

    elif self.channel == Channel.TORQUE:
      self.eac_dead = 0
      handback = (self.torque_frames >= MIN_TORQUE_FRAMES and hands.off_frames >= HANDS_OFF_FRAMES and
                  eac_status == EAC_STATUS_AVAILABLE and eac_error == 0 and self.handback_lockout == 0 and
                  abs(steering_angle) < HANDBACK_MAX_ANGLE and abs(steering_rate) < HANDBACK_MAX_RATE and
                  abs(steering_angle - desired_angle) < HANDBACK_MAX_ERROR and not toi_recovering)
      if handback:
        self._go(Channel.TO_ANGLE)

    elif self.channel == Channel.TO_ANGLE:
      if override or rack_gone:
        self._go(Channel.TORQUE)
        self.handback_lockout = HANDBACK_LOCKOUT_FRAMES
      elif eac_status == EAC_STATUS_ACTIVE:
        self._go(Channel.ANGLE)
      elif self.frames >= HANDBACK_TIMEOUT_FRAMES:
        self._go(Channel.TORQUE)
        self.handback_lockout = HANDBACK_LOCKOUT_FRAMES

    self.torque_frames = self.torque_frames + 1 if self.channel == Channel.TORQUE else 0

  @property
  def angle_active(self) -> bool:
    return self.lat_active_last and self.channel in (Channel.ANGLE, Channel.TO_TORQUE, Channel.TO_ANGLE)

  @property
  def prearming(self) -> bool:
    return self.channel == Channel.TO_TORQUE

  @property
  def torque_wanted(self) -> bool:
    return self.lat_active_last and self.channel in (Channel.TO_TORQUE, Channel.TORQUE)


class TorqueFallback:
  """Mode 2's torque (openpilot runs its angle controller there, so there is no openpilot torque to hand over to).

  The same law as openpilot's torque controller (latcontrol_torque.py), reduced to what a hand-over needs: in lateral
  accel space, feedforward = desired lateral accel - roll * g, PI on (desired - measured) lateral accel with
  openpilot's speed-scheduled kp, friction, then torque = lateral accel / latAccelFactor (the Rivian's linear torque
  model), normalized like actuators.torque (1.0 = the tune's scale torque), positive left.
  The integrator runs only while the torque channel steers, so the first torque of a hand-over is the feedforward:
  what holds the current curve."""
  INTERP_SPEEDS = [1, 1.5, 2.0, 3.0, 5, 7.5, 10, 15, 30]
  KP_INTERP = [250, 120, 65, 30, 11.5, 5.5, 3.5, 2.0, 0.8]
  KI = 0.15
  FRICTION_THRESHOLD = 0.3
  I_LIMIT = 1.0  # lateral accel the integrator may hold

  def __init__(self, CP, VM):
    self.VM = VM
    self.lat_accel_factor = max(float(CP.lateralTuning.torque.latAccelFactor), 0.1)
    self.friction = float(CP.lateralTuning.torque.friction)
    self.i = 0.0

  def reset(self) -> None:
    self.i = 0.0

  def update(self, integrate: bool, v_ego: float, roll: float, desired_curvature: float, steering_angle: float,
             steering_pressed: bool, headroom: float) -> float:
    measured_curvature = -self.VM.calc_curvature(math.radians(steering_angle), v_ego, roll)
    setpoint = desired_curvature * v_ego ** 2
    error = setpoint - measured_curvature * v_ego ** 2
    ff = setpoint - roll * ACCELERATION_DUE_TO_GRAVITY
    kp = float(np.interp(v_ego, self.INTERP_SPEEDS, self.KP_INTERP))
    if integrate and not steering_pressed and v_ego > 5.0:
      self.i = float(np.clip(self.i + self.KI * error * DT_CTRL, -self.I_LIMIT, self.I_LIMIT))
    elif not integrate:
      self.i = 0.0
    lat_accel = ff + kp * error + self.i
    torque = lat_accel / self.lat_accel_factor
    torque += float(np.interp(error, [-self.FRICTION_THRESHOLD, self.FRICTION_THRESHOLD], [-self.friction, self.friction]))
    # openpilot's convention: curvature / lateral accel positive right, torque positive left
    return float(np.clip(-torque, -headroom, headroom))
