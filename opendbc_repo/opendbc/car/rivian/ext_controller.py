from types import SimpleNamespace
import math
from collections import deque
import numpy as np

from opendbc.car import DT_CTRL, rate_limit
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.lateral import (
  apply_driver_steer_torque_limits, common_fault_avoidance,
  get_max_angle_delta_vm, get_max_angle_vm,
)
from opendbc.car.rivian.fm_driver_torque import DriverTorqueObserver
from opendbc.car.rivian.fm_give_way import GiveWay
from opendbc.car.rivian.fm_smooth_exit import SmoothExit
from opendbc.car.rivian.fm_softness import AngleSoftness
from opendbc.car.rivian.torque_rt import HIST_FRAMES, REF_AGE_FRAMES, TORQUE_RT_MAX_DELTA, TorqueRtLimiter
from opendbc.car.rivian.steer_tune import (
  AGGRESSIVE, CEILING_V, FAST_RAMP_MAX_SPEED, STOCK as STEER_TUNE_STOCK, TORQUE_FILTER_RC, SteerTune,
)
from opendbc.car.rivian.values import CarControllerParams as CCP, RivianFlags, RivianHandoverMode, RivianReleaseReason
from opendbc.car.vehicle_model import VehicleModel

# EPAS angle envelope (EPAS_High_Angle_Cmd_Err)
EPAS_FW_MAX_ANGLE_BP = [0.0, 2.78, 5.56, 8.33, 12.50, 16.67, 22.22, 27.78]  # m/s
EPAS_FW_MAX_ANGLE_V  = [500, 500,  250,  150,  85,    56,    40,    25   ]  # deg

# EPAS windowed rate limit (EPAS_High_Actual_Angle_Rate_Err)
EPAS_FW_RATE_BP = [5.56, 8.33, 12.50, 16.67]  # m/s
EPAS_FW_RATE_V  = [4.50, 1.50, 0.60,  0.18 ]  # deg/frame

EPAS_FW_ANGLE_MARGIN = 0.98
EPAS_FW_RATE_MARGIN  = 0.94

# final per-frame cap inside panda's jerk limit
PANDA_STEP_MARGIN = 0.9

MIN_TORQUE_FRAMES = 50
HANDOFF_EXIT_DEG = 15.0      # hand back to angle when the wheel is within this of the commanded angle
UNWIND_HANDOFF_RATE = 40.0  # max wheel speed in deg/s to hand back to angle

# torque -> angle handback hysteresis. Handing back the instant the capacitive sensor drops is too
# eager: the sensor blinks out while hands slide on the wheel, and the angle servo then snaps the
# wheel onto the model's line under the driver's hands. Two gates:
#  - a light-touch torsion presence latch, well below the 4.0 Nm hands-on threshold, that bridges
#    sensor dropouts, plus a full second clear of both it and hands-on before handing back
#  - an absolute wheel-angle cap, because the EPAS envelope alone is 500 deg at crawl speed and so
#    places no real constraint on a mid-corner handback
PRESENCE_LPF_RC = 0.032          # s, ~5 Hz low-pass on torsion-bar torque
PRESENCE_TORQUE_THRESHOLD = 1.5  # Nm
PRESENCE_MIN_FRAMES = 30         # 0.3 s sign-consistent to latch presence
PRESENCE_HOLD_FRAMES = 100       # 1.0 s latch hold once the torque goes away
HANDS_OFF_EXIT_FRAMES = 100      # 1.0 s clear of hands-on and presence before handing back
HANDOFF_MAX_ANGLE_DEG = 25.0     # never hand back to angle beyond this wheel angle
EAC_RECOVER_FRAMES = 15     # angle frames with the EPAS EAC not active before falling back to torque (~0.15s, normal activation is under 0.05s)

# blip the TOI request bit at high angle so the EPAS does not latch ToiFlt
TOI_MAX_ANGLE_DEG = 90
TOI_MAX_ANGLE_FRAMES = 89        # frames held high before a blip (~0.9s)
TOI_BLIP_FRAMES = 2              # frames to release ACM_lkaActToi

# A latched EPAS ToiFlt does not time out: the EPAS ignored torque for 59 s and 75 s on route
# 2bba20cd6136cc27/0000007a--9d80d483b8 while openpilot showed engaged. It clears ~20 ms after any frame with the
# TOI request low (5 of 5 times on that route), so release the request for a blip once it has latched. Not while the
# panda is still refusing torque frames: the EPAS loses 0x120 again and the fault comes straight back.
TOI_CLEAR_LATCH_FRAMES = 3       # ToiFlt seen this many frames in a row before releasing
TOI_CLEAR_QUIET_FRAMES = 5       # and no panda refusal for this many frames
TOI_CLEAR_RETRY_FRAMES = 50      # at most one release every 0.5 s while it stays latched
# A release is itself a blip. Two blips inside one 250 ms panda interval leave its real-time reference older than
# TorqueRtLimiter allows for, and the resume is refused, so keep every release at least this far from any other blip.
TOI_CLEAR_BLIP_GAP_FRAMES = 30

# The EPAS can also stop taking torque with no ToiFlt at all. When the driver overpowers it hard enough that
# EPAS_HandsOnLevel reaches 2 it drops ToiActive and ignores torque until the request is released and sent again
# (12 of 12 times across 3 trucks). On route 2bba20cd6136cc27/000000ea--8e6d69adcc that lasted 231 s with no alert,
# until a high-angle blip happened to re-arm it. Release the request the same way when the rack stops taking torque.
TOI_DROPOUT_FRAMES = 30          # rack not taking torque this long, after it had taken it on this torque stint
TOI_START_FRAMES = 150           # the EPAS takes up to 1.1 s to start after a fresh request (route data): wait longer
TOI_DROPOUT_WARN_FRAMES = 70     # still not taking torque this long after the release point: warn the driver
TOI_DROPOUT_WARN_HOLD_FRAMES = 300  # keep the warning up at least this long: it turns lateral off, which ends the torque
                                    # stint and would clear it the next frame (route 4440a486580ed7c6/00000038, 20 ms)

# Above this wheel angle the rack is saturated >75% of the time (route data); cap output to the tune's
# high_angle_cap so the controller can recover from saturation faster when geometry eases
HIGH_ANGLE_THRESHOLD_DEG = 90

# angle-channel saturation warning: sustained frames where the model's commanded angle exceeds the
# deliverable envelope (tighter of the EPAS absolute limit and the VM lateral-accel limit) while
# genuinely turning -> the stock "Take Control / Turn Exceeds Steering Limit" alert. The torque
# controller's own saturation is discarded in angle mode, so the angle channel must judge this itself.
ANGLE_SAT_MIN_LAT_ACCEL = 1.0   # m/s^2, the "turning" gate (matches selfdrived)
ANGLE_SAT_FRAMES = 30           # ~0.3 s sustained before warning (100 Hz loop)

# make-before-break for a *predictable* forced angle->torque transition (low-speed threshold or the
# driver's force-torque toggle). The torque channel is rate-limited up from 0 at STEER_DELTA_UP and
# takes ~0.5s to reach the torque that holds the current curve; panda enforces the same limit, so we
# cannot warm-start it. Instead keep the EPAS angle servo holding the wheel (angle stays active) while
# torque ramps underneath it, then release angle once torque can carry the load. Without this the wheel
# is unsupported for the whole ramp and unwinds, then the ramping torque overshoots (the lateral jerk).
# The numbers here are the stock tune's; prearm_max_frames sizes the frame cap for a tune with a higher torque cap.
#
# Exit is by TORQUE ACHIEVED, not wall-clock: release angle once |apply_torque| reaches
# TORQUE_PREARM_EXIT_FRAC of the torque that holds the current curve. That fraction is relative, so it
# scales with curve sharpness and speed automatically - a sharp low-speed bend needs more torque and is
# allowed to ramp longer, a shallow one exits sooner. The frame cap is ONLY an absolute safety backstop
# so a stalled ramp (driver countering, TOI angle-limit blip) cannot pin the angle servo forever; it is
# sized to exceed the physical ramp time of the sharpest possible low-speed curve
# (0.85 * max STEER_MAX(385) / STEER_DELTA_UP(3) ~= 109 frames) with margin, so under a healthy ramp the
# fractional exit always fires first, on every curve. Do not tune the cap down to a curve-specific value
# - that reintroduces the exact speed/curve dependence this design removes.
TORQUE_PREARM_EXIT_FRAC = 0.85    # release angle once |apply_torque| >= this * |feedforward hold torque|
TORQUE_PREARM_MIN_HOLD = 20       # below this |hold torque| there is nothing to hold; switch immediately
TORQUE_PREARM_MAX_FRAMES = 150    # ~1.5s absolute backstop only; healthy ramps exit on EXIT_FRAC first
TORQUE_PREARM_STALL_FRAMES = 12   # consecutive no-new-peak frames that mark the torque ramp as stalled
TORQUE_PREARM_ABORT_LOCKOUT = 50  # frames to stay on angle after a stalled handoff before re-attempting
# FM Pilot: what a tune past the extended ceiling (both FM Max ones) needs on top of its bare ramp. A TOI blip (wheel past 90 deg)
# sends 2 frames without torque and then holds the ramp: for REF_AGE_FRAMES the real-time limiter stays within its delta
# of the oldest torque the panda may still hold as its reference.
TORQUE_PREARM_BLIP_COST_FRAMES = TOI_BLIP_FRAMES + REF_AGE_FRAMES
TORQUE_PREARM_MARGIN_FRAMES = 24


# FM Pilot: Assist Yield (FM_AssistYield), from EVPilot (evpilotgo/openpilot 85ed55f62e, MIT, comma.ai 2020)
ASSIST_YIELD_MAX_SPEED = 9.0       # m/s, about 20 mph: turns only
ASSIST_YIELD_MIN_ANGLE_DEG = 30.0


def driver_assisting_turn(CS, desired_angle: float) -> bool:
  """The driver pushes the wheel further into a low-speed turn and is already past the angle openpilot wants."""
  angle = CS.out.steeringAngleDeg
  turn_dir = math.copysign(1.0, angle)
  return (CS.out.steeringPressed and CS.out.vEgoRaw < ASSIST_YIELD_MAX_SPEED and
          abs(angle) > ASSIST_YIELD_MIN_ANGLE_DEG and
          CS.out.steeringTorque * turn_dir > 0 and
          angle * turn_dir > desired_angle * turn_dir)


def apply_steer_angle_limits_vm(apply_angle: float, apply_angle_last: float, v_ego_raw: float, steering_angle: float,
                                lat_active: bool, limits, VM: VehicleModel) -> float:
  """opendbc's apply_steer_angle_limits_vm with the lateral-accel clip BEFORE the rate limit (upstream clips after).

  Rivian-local on purpose. The caller passes a look-ahead speed so the shrinking lateral-accel envelope is met by
  the rate limiter ramping the angle down; clipping last (upstream's order, shared with Tesla and BYD) can instead
  step the command by more than the panda's rate check allows when the envelope shrinks, and a refused 0x110
  leaves a counter gap that faults the EPAS (EacErrorCode 7). This is the order the angle harness has been driven
  on since the xnor port (c2c832419); kept here so lateral.py stays upstream's for every other car.
  """
  v_ego_raw = max(v_ego_raw, 1)

  # *** max lateral accel limit ***
  max_angle = get_max_angle_vm(v_ego_raw, VM, limits)
  new_apply_angle = np.clip(apply_angle, -max_angle, max_angle)

  # *** max lateral jerk limit ***
  max_angle_delta = get_max_angle_delta_vm(v_ego_raw, VM, limits)

  # prevent fault/low speed comfort
  max_angle_delta = min(max_angle_delta, limits.ANGLE_LIMITS.MAX_ANGLE_RATE)
  new_apply_angle = rate_limit(new_apply_angle, apply_angle_last, -max_angle_delta, max_angle_delta)

  # angle is current angle when inactive
  if not lat_active:
    new_apply_angle = steering_angle

  # prevent fault
  return float(np.clip(new_apply_angle, -limits.ANGLE_LIMITS.STEER_ANGLE_MAX, limits.ANGLE_LIMITS.STEER_ANGLE_MAX))


def prearm_max_frames(tune: SteerTune) -> int:
  """The overlap's frame cap: AdventurePilot's for every tune at or under the extended ceiling. The FM Max tunes ramp to a
  higher torque and could run into that before it can carry the wheel, so their cap is their slowest full ramp (torque
  builds at the tune's step or the real-time limiter's average, whichever is slower), one blip and a margin: 200 frames
  for FM Max (146 + 30 + 24), 178 for FM Max v2 (124 + 30 + 24)."""
  if tune.steer_cap(0.0) <= max(CEILING_V):
    return TORQUE_PREARM_MAX_FRAMES
  # the cap only falls with speed, so each of the two steps is slowest at the lowest speed it is used at
  ramp = max(TORQUE_PREARM_EXIT_FRAC * tune.steer_cap(v) / min(tune.steer_delta_up(v), TORQUE_RT_MAX_DELTA / HIST_FRAMES)
             for v in (0.0, FAST_RAMP_MAX_SPEED))
  return math.ceil(ramp) + TORQUE_PREARM_BLIP_COST_FRAMES + TORQUE_PREARM_MARGIN_FRAMES


def panda_driver_release(apply_torque: int, apply_torque_last: int, driver_torque: float, v_ego_raw: float) -> int:
  """An extended tune's torque, released at the panda's step where the driver's torque forces it.

  The panda (lateral.h driver_limit_check) lowers its limit by twice the driver's torque past the allowance. While the last
  torque is over that limit, the next may be at most the larger of the limit and the last less max_rate_down, which is 7 in
  the extended limits for every tune. apply_driver_steer_torque_limits comes down at the tune's own step: 5 on Highway, 5 to
  7 on Custom. That is one refused frame, and all torque gone at once. This applies the panda's rule after it, on the driver
  torque of this frame. The panda's limit is never tighter: it takes the most permissive of its last 6 driver torque samples,
  and its cap is at or above the ceiling. So in the first frames of a pull, while the panda might still take the slower step,
  this is already up to 2 counts a frame faster. It never acts with the driver at 1 Nm or less."""
  ceiling = AGGRESSIVE.steer_cap(v_ego_raw)
  driver = driver_torque * CCP.STEER_DRIVER_FACTOR
  highest = max(ceiling + (CCP.STEER_DRIVER_ALLOWANCE + driver) * CCP.STEER_DRIVER_MULTIPLIER, 0)
  lowest = min(-ceiling + (-CCP.STEER_DRIVER_ALLOWANCE + driver) * CCP.STEER_DRIVER_MULTIPLIER, 0)
  return int(round(float(np.clip(apply_torque, min(apply_torque_last + AGGRESSIVE.delta_down, lowest),
                                 max(apply_torque_last - AGGRESSIVE.delta_down, highest)))))


class _RateBudget:
  # sliding-window budget for the EPAS rate limit; history is CAN-quantized to 0.1 deg
  WINDOW_USER_FRAMES = 16
  WINDOW_TIME_S = 0.16

  def __init__(self):
    self.history = deque([0.0] * self.WINDOW_USER_FRAMES, maxlen=self.WINDOW_USER_FRAMES)

  def push(self, sent_angle: float) -> None:
    self.history.append(round(sent_angle * 10) / 10)

  def bounds(self, threshold_dps: float, margin: float):
    cmd_oldest = self.history[0]
    budget = threshold_dps * self.WINDOW_TIME_S * margin
    return cmd_oldest - budget, cmd_oldest + budget


def get_safety_CP():
  from opendbc.car.rivian.interface import CarInterface
  return CarInterface.get_non_essential_params("RIVIAN_R1")


class ExternalController:
  # FM Pilot: this class is AdventurePilot's hand-over; the other modes are subclasses (fm_handover.py)
  handover_mode = RivianHandoverMode.STOCK
  feature_status: int | None = None  # a mode that sequences ACM_FeatureStatus itself; None: carcontroller derives it
  observer: DriverTorqueObserver | None = None  # a mode that goes by the driver's own torque
  driver_preload = False  # torque builds up under the angle for a driver's push (fm_overlap.py): openpilot is told 0

  def __init__(self, CP, tune: SteerTune = STEER_TUNE_STOCK, assist_yield: bool = False):
    self.CP = CP
    # scale, cap and rates for the torque channel, primary steering and every fallback from angle alike: the steering
    # tune (steer_tune.py), stock unless the driver picked one and the panda has its limits for this drive. The scale,
    # the cap and the step up go by speed, so _update_torque takes them from the tune every frame. Driver-override
    # limits always stay stock. The angle limiters below keep CCP.
    self.tune = tune
    self.prearm_max_frames = prearm_max_frames(tune)
    self.torque_limits = SimpleNamespace(
      STEER_DELTA_UP=tune.delta_up, STEER_DELTA_DOWN=tune.delta_down,
      STEER_DRIVER_ALLOWANCE=CCP.STEER_DRIVER_ALLOWANCE, STEER_DRIVER_MULTIPLIER=CCP.STEER_DRIVER_MULTIPLIER,
      STEER_DRIVER_FACTOR=CCP.STEER_DRIVER_FACTOR)
    # extended tunes and FM Max v2 filter the requested torque at low speed (steer_tune.TORQUE_FILTER_RC); stock and FM Max
    # stay unfiltered
    self.torque_filter = FirstOrderFilter(0.0, TORQUE_FILTER_RC[1][0], DT_CTRL) if tune.filtered else None
    self.steer_ratio = CP.steerRatio
    self.wheelbase = CP.wheelbase
    # Two vehicle models, deliberately.
    # VM tracks the learned plant (steer ratio, tire stiffness) from the live parameters and is used
    # ONLY to turn the model's desired curvature into a wheel angle - the same values, and the same
    # clamp, controlsd feeds its own VehicleModel, so the angle we command agrees with the curvature
    # the rest of the stack thinks it is asking for.
    # VM_safety is pinned to the nominal specs the panda safety model is built from, and EVERY limiter
    # below must stay on it. If our clamps drift off panda's fixed model, panda rejects the 0x110
    # frame, the EPAS sees a counter gap and faults AngleControlCntr (route c17ea97dc5472650/00000006
    # seg 3).
    # VM is built from the car's own CarParams, so an R1T gets its 3.45 m from the VIN. VM_safety never sees a VIN
    # and stays on the 3.08 m the panda uses.
    self.VM = VehicleModel(CP)
    self.VM_safety = VehicleModel(get_safety_CP())
    # without angle hardware this collapses to a plain torque controller: torque_active
    # is pinned while lateral is active and the angle channel never engages
    self.angle_supported = bool(CP.flags & RivianFlags.ANGLE_HARNESS)
    self.gen2 = bool(CP.flags & RivianFlags.GEN2)

    # hands-on
    self.wheel_touch_cnt = 0
    self.torsion_cnt = 0
    self.torsion_sign = 0
    self.hands_on = False
    # light-touch torsion presence, and how long we have been clear of both it and hands_on
    self.torsion_lpf = FirstOrderFilter(0.0, PRESENCE_LPF_RC, DT_CTRL)
    self.presence_cnt = 0
    self.presence_sign = 0
    self.presence_hold = 0
    self.hands_off_frames = 0

    # cooperative torque mode
    self.torque_active = False
    self.torque_active_frames = 0
    self.lat_active_last = False
    self.eac_dead_frames = 0
    # make-before-break: torque ramps up under a still-active angle command on a forced transition
    self.torque_prearm = False
    self.prearm_frames = 0
    self.prearm_torque_peak = 0     # highest |apply_torque| reached this handoff; stall = no new peak
    self.prearm_stall_frames = 0
    self.prearm_abort_lockout = 0
    # last-handoff telemetry for road-test triage (surface via logs / watch the rlog overlap)
    self.prearm_last_outcome = ""   # "reached" | "backstop" | "abort"
    self.prearm_last_hold = 0
    self.prearm_last_frames = 0
    self.prearm_last_peak = 0
    # driver-forced full-time torque: pin torque-only and never hand off to angle (set from a param
    # via CarController, resets each drive). Reuses the torque-only-hardware path, no new safety surface.
    self.force_torque = False
    # below the configured min angle speed: pin torque-only this frame (set from a param via
    # CarController). Same torque-only path as force_torque, no new safety surface.
    self.low_speed_force = False

    # angle command
    self.apply_angle_last = 0.0
    self.angle_active = False
    self.angle_saturated = False
    self.angle_sat_frames = 0
    self.rate_budget = _RateBudget()
    # vehicleParameters, pushed in from card each frame
    self.roll = 0.0
    self.angle_offset_deg = 0.0

    # FM Pilot, for the log (handover_log)
    self.release_reason = RivianReleaseReason.NONE
    self.driver_torque = 0.0
    # FM Pilot: Assist Yield, and what it leaves of this frame's torque request (1 or 0)
    self.assist_yield = assist_yield
    self.yield_scale = 1.0
    self.desired_angle = 0.0
    # FM Pilot: DD-Angle's softness on the angle command (FM_SmoothingMode 2), set by carcontroller. None: the command as it is
    self.softness: AngleSoftness | None = None
    # FM Pilot: Smooth Exit After a Correction (FM_SmoothExit), switched on by carcontroller
    self.smooth_exit = SmoothExit()
    self.give_way = GiveWay()  # FM Pilot: Give Way to Your Hand (FM_GiveWay), the same

    # cooperative torque
    self.apply_torque_last = 0   # rate-limiter memory; frozen through a blip
    self.torque_cmd = 0          # what actually goes on the wire (0 during a blip)
    self.torque_limited = 0      # this frame's limited torque, kept through a blip (dev's carOutput reports it)
    # FM Pilot: with FM_TorqueSmoothingNotLimit on, openpilot's request in counts on the frames where the tune's low-pass alone keeps the
    # torque away from it. carcontroller reports it instead of the applied torque. None: report as always
    self.smoothing_not_limit = False
    self.unsmoothed_request: int | None = None
    # decoupled from torque_active so a blip does not flip angle or feature mode
    self.toi_angle_limit_counter = 0
    self.toi_act_cmd = False     # sent into ACM_lkaActToi, low for 2 frames during a blip
    self.rt_limiter = TorqueRtLimiter()  # keeps requests inside the panda's real-time check
    self.rt_limited = False      # the real-time limiter held this frame's torque back
    self.torque_refused = False  # the panda refused a torque frame: it has zeroed its torque memory
    # releasing the TOI request to clear a latched EPAS ToiFlt
    self.toi_fault_frames = 0
    self.frames_since_refusal = TOI_CLEAR_QUIET_FRAMES
    self.toi_clear_frames = 0    # release frames still to send
    self.toi_clear_cooldown = 0
    # the EPAS not taking the torque we request, with or without ToiFlt
    self.toi_seen_active = False  # the EPAS has taken torque since the torque channel came on
    self.toi_inactive_frames = 0
    self.toi_dropout_warn = False  # releases have not brought it back: carstate reports a steering fault
    self.toi_dropout_warn_hold = 0

  def update(self, CS, lat_active: bool, actuators):
    self._update_hands_on(CS)
    desired_angle = math.degrees(self.VM.get_steer_from_curvature(-float(actuators.curvature), CS.out.vEgo, self.roll)) + self.angle_offset_deg
    self.desired_angle = desired_angle
    eac_dead_frames = self.eac_dead_frames
    self._update_torque_active(CS, lat_active, desired_angle, actuators)
    self._update_release_reason(CS, eac_dead_frames)
    desired_lat_accel = float(actuators.curvature) * CS.out.vEgo ** 2
    self._update_angle(CS, lat_active, desired_angle, desired_lat_accel)
    self.give_way.update(CS)
    self.smooth_exit.update(CS, self._torque_requested() and not self.angle_active, desired_angle)
    self._update_torque(CS, actuators)

  def _update_release_reason(self, CS, eac_dead_frames: int):
    """FM Pilot, log only: why torque got the wheel, read from what _update_torque_active just decided, in its order."""
    if not self.torque_active or not self.angle_supported:
      self.release_reason = RivianReleaseReason.NONE
    elif self.release_reason == RivianReleaseReason.NONE:
      if self.force_torque or self.low_speed_force:
        self.release_reason = RivianReleaseReason.FORCED_TORQUE
      elif self.hands_on and CS.out.steeringPressed:
        self.release_reason = RivianReleaseReason.DRIVER
      elif eac_dead_frames >= EAC_RECOVER_FRAMES:
        self.release_reason = RivianReleaseReason.RACK_DROPOUT
      else:
        self.release_reason = RivianReleaseReason.START_ON_TORQUE

  def handover_log(self) -> dict[str, float]:
    """FM Pilot: this frame's fields for carStateSP (structs.CarStateSP)."""
    return {'fmHandoverMode': int(self.handover_mode), 'fmReleaseReason': int(self.release_reason), 'fmAssistYield': self.yield_scale,
            'fmDriverTorque': float(self.driver_torque), 'fmRequestReported': self.unsmoothed_request is not None,
            'fmSoftnessLevel': self.softness.level if self.softness is not None else 0,
            'fmSoftness': self.softness.held_back if self.softness is not None else 0.0, 'fmExitDamping': float(self.smooth_exit.damped),
            'fmGiveWay': float(self.give_way.scale)}

  def _begin_torque(self, reason: RivianReleaseReason):
    """FM Pilot: torque took the wheel by a rule that isn't in _update_torque_active."""
    self.release_reason = reason

  def _inside_panda_limit(self, CS, look_ahead: bool = True) -> bool:
    """FM Pilot: the panda would take the wheel's own angle as the first one of a hand-back. It refuses one past its lateral
    acceleration limit (lateral.h steer_angle_cmd_checks_vm). look_ahead: at the speed the angle limiter goes by (_update_angle),
    which is a second ahead. The one check of every hand-over mode."""
    v_ego = max(CS.out.vEgoRaw + (max(CS.out.aEgo, 0.0) if look_ahead else 0.0), 1.0)
    return abs(CS.out.steeringAngleDeg) < get_max_angle_vm(v_ego, self.VM_safety, CCP)

  def _angle_target(self, CS, desired_angle: float) -> float:
    """FM Pilot: where the angle goes while it steers, before every limit. A hand-over mode can hold or ease it."""
    return desired_angle

  def _torque_requested(self) -> bool:
    """Torque goes on the wire this frame: it steers, or builds up under the held angle."""
    return self.torque_active or self.torque_prearm

  def _update_wheel_touched(self, wheel_touched, wheel_touched_min_count):
    self.wheel_touch_cnt += 1 if wheel_touched else -1
    self.wheel_touch_cnt = int(np.clip(self.wheel_touch_cnt, 0, wheel_touched_min_count * 2 + 1))
    return self.wheel_touch_cnt > wheel_touched_min_count

  def _update_torsion(self, torque, torque_threshold, torsion_min_count):
    abs_torque = abs(torque)
    pressed = abs_torque > torque_threshold
    sign = int(np.sign(torque))
    # reset on sign flip, opposing torque applications shouldn't accumulate
    if pressed and self.torsion_sign and sign != self.torsion_sign:
      self.torsion_cnt = 0
    else:
      self.torsion_cnt += max(1, math.ceil(abs_torque / torque_threshold)) if pressed else -1
      self.torsion_cnt = int(np.clip(self.torsion_cnt, 0, torsion_min_count * 2 + 1))
    if pressed:
      self.torsion_sign = sign
    return self.torsion_cnt > torsion_min_count

  def _update_torsion_presence(self, torque):
    # "hands probably still there": a sustained, sign-consistent light torsion, latched for a second
    # after it goes away. Deliberately much more sensitive than _update_torsion - this only gates the
    # handback, it never enters torque mode or counts as a driver override.
    filtered = self.torsion_lpf.update(torque)
    sign = 1 if filtered > PRESENCE_TORQUE_THRESHOLD else -1 if filtered < -PRESENCE_TORQUE_THRESHOLD else 0
    self.presence_cnt = self.presence_cnt + 1 if sign != 0 and sign == self.presence_sign else int(sign != 0)
    self.presence_sign = sign
    if self.presence_cnt >= PRESENCE_MIN_FRAMES:
      self.presence_hold = PRESENCE_HOLD_FRAMES
    elif self.presence_hold > 0:
      self.presence_hold -= 1
    return self.presence_hold > 0

  def _update_hands_on(self, CS):
    # hands-on if any of: capacitive sensor, EPAS-side level, or torsion bar
    # GEN2 (2025+) has no SCCM_WheelTouch on the bus (carstate leaves it None)
    if not self.gen2 and CS.sccm_wheel_touch is not None:
      calibration = CS.sccm_wheel_touch["SCCM_WheelTouch_Calibration"]
      wheel_touch = self._update_wheel_touched(CS.sccm_wheel_touch["SCCM_WheelTouch_CapacitiveValue"] > calibration * 0.9, 25)
    else:
      wheel_touch = False
    torsion = self._update_torsion(CS.out.steeringTorque, 4.0, 9)
    self.hands_on = wheel_touch or torsion or CS.hands_on_level > 1
    presence = self._update_torsion_presence(CS.out.steeringTorque)
    # Deliberately never reset on engage, disengage or a switch between angle and torque: this is one
    # continuous stretch clear of hands, disengaged time included. A driver who was hands-off through a
    # disengage really has been hands-off. Taking the wheel zeroes it in the same frame, so the full
    # second always applies after real hand contact.
    self.hands_off_frames = 0 if (self.hands_on or presence) else self.hands_off_frames + 1

  def _reset_prearm(self):
    self.torque_prearm = False
    self.prearm_frames = 0
    self.prearm_torque_peak = 0
    self.prearm_stall_frames = 0

  def _cancel_prearm(self):
    """FM Pilot: torque isn't forced any more, so an overlap that was still building up ends here. Left on, the torque request
    would stay under the angle, and the rack takes no angle while there is one: every hand-back after that would fail. The
    lockout after a stalled overlap only counts down while torque is forced, so it ends here too."""
    self._reset_prearm()
    self.prearm_abort_lockout = 0

  def _end_prearm(self, outcome: str, hold_target: int):
    # record why the overlap ended so a road test can be triaged from the log
    self.prearm_last_outcome = outcome
    self.prearm_last_hold = hold_target
    self.prearm_last_frames = self.prearm_frames
    self.prearm_last_peak = self.prearm_torque_peak
    self._reset_prearm()

  def _update_torque_active(self, CS, lat_active: bool, desired_angle: float, actuators):
    self.torque_active_frames = self.torque_active_frames + 1 if self.torque_active else 0

    # torque-only hardware: no angle channel to fall back on, torque is the only lateral channel
    if not self.angle_supported:
      self.torque_active = lat_active
      self._reset_prearm()
      self.prearm_abort_lockout = 0
      self.eac_dead_frames = 0
      self.lat_active_last = lat_active
      return

    # driver forced full-time torque, or below the configured min angle speed: pin torque, but make
    # this a *make-before-break* handoff when the EPAS is actively holding an angle. Ramp torque up
    # under the still-active angle command (see _update_torque / _update_angle) and only release angle
    # once torque can carry the load, so the wheel is never left unsupported during the STEER_DELTA_UP
    # ramp. eac_dead_frames reset so a stale count doesn't bite when toggling back mid-drive.
    if self.force_torque or self.low_speed_force:
      self.eac_dead_frames = 0
      self.lat_active_last = lat_active
      if not lat_active:
        self.torque_active = False
        self._reset_prearm()
        self.prearm_abort_lockout = 0
        return
      if self.torque_active:
        self._reset_prearm()
        return
      # currently on angle. after a stalled handoff, stay on angle for the lockout before re-attempting
      if self.prearm_abort_lockout > 0:
        self.prearm_abort_lockout -= 1
        self._reset_prearm()
        return
      # decide whether to overlap (prearm) or switch immediately
      epas_holding = CS.eac_status == 2
      driver_took_over = self.hands_on and CS.out.steeringPressed
      # openpilot sizes a request past 1.0 (the FM Max tunes) from a slightly older speed, so it can land just over the cap
      hold_target = min(abs(int(round(float(actuators.torque) * self.tune.steer_scale(CS.out.vEgoRaw)))),
                        self.tune.steer_cap(CS.out.vEgoRaw))
      if not epas_holding or driver_took_over or hold_target < TORQUE_PREARM_MIN_HOLD:
        # EPAS not holding (nothing to lose), driver already steering, or a near-straight wheel: switch now
        self.torque_active = True
        self._reset_prearm()
        return
      # overlap: torque ramps underneath the held angle
      self.torque_prearm = True
      self.prearm_frames += 1
      # track ramp progress: a new torque peak clears the stall count; no new peak = the ramp is stuck
      if abs(self.apply_torque_last) > self.prearm_torque_peak:
        self.prearm_torque_peak = abs(self.apply_torque_last)
        self.prearm_stall_frames = 0
      else:
        self.prearm_stall_frames += 1
      reached = abs(self.apply_torque_last) >= TORQUE_PREARM_EXIT_FRAC * hold_target
      stalled = self.prearm_stall_frames >= TORQUE_PREARM_STALL_FRAMES
      if reached:
        # bumpless: torque now carries the curve, release the angle servo. This is the exit on every
        # healthy ramp regardless of curve sharpness (relative threshold), not the frame cap.
        self.torque_active = True
        self._end_prearm("reached", hold_target)
      elif (self.prearm_frames >= self.prearm_max_frames or
            (self.prearm_frames >= TORQUE_PREARM_MAX_FRAMES and stalled and not self.rt_limited)):
        # absolute backstop (~1.5s): cannot hold both channels forever. A tune with a longer frame cap (FM Max, v2)
        # still aborts a stalled ramp from the same ~1.5s on; only a ramp that is still building, or that the
        # real-time limiter holds after a TOI blip, gets the extra frames. If the ramp stalled below the
        # hold torque, releasing angle now would reproduce the jerk, so ABORT back to angle (the servo
        # keeps holding the wheel) and lock out re-entry briefly; otherwise complete the switch. A stall
        # on a real curve should be rare (driver override is handled above).
        if stalled:
          self._end_prearm("abort", hold_target)
          self.prearm_abort_lockout = TORQUE_PREARM_ABORT_LOCKOUT
        else:
          self.torque_active = True
          self._end_prearm("backstop", hold_target)
      return
    self._cancel_prearm()

    # EPAS available and no published EacErrorCode
    epas_ready = CS.eac_status == 1 and CS.eac_error_code == 0
    # is the EPAS actually steering on angle
    eac_active = CS.eac_status == 2
    # how far the wheel is from the angle openpilot wants
    gap = abs(desired_angle - CS.out.steeringAngleDeg)

    if not lat_active:
      self.torque_active = False
    # enter torque the moment the driver touches the wheel, which is when the EPAS drops angle control
    elif self.hands_on and CS.out.steeringPressed:
      self.torque_active = True
    # EPAS lost angle and won't recover, torque re-arms it
    elif self.eac_dead_frames >= EAC_RECOVER_FRAMES:
      self.torque_active = True
    # fresh engage while EPAS is not ready yet
    elif not self.lat_active_last and not epas_ready:
      self.torque_active = True
    # hand back to angle once hands off and the wheel is settled near the commanded angle
    elif (self.torque_active and self.torque_active_frames >= MIN_TORQUE_FRAMES and
          self.hands_off_frames >= HANDS_OFF_EXIT_FRAMES and epas_ready):
      fw_max = float(np.interp(CS.out.vEgoRaw, EPAS_FW_MAX_ANGLE_BP, EPAS_FW_MAX_ANGLE_V)) * EPAS_FW_ANGLE_MARGIN
      # fw_max alone is 500 deg below 2.78 m/s, i.e. no constraint at all; cap it so a handback can
      # never happen mid-corner
      # FM Pilot: and not past the angle the panda takes at this speed, less than the 25 deg above about 23 m/s. It would refuse
      # the first angle frames, and nothing would steer until the command is back inside
      in_envelope = abs(CS.out.steeringAngleDeg) < min(fw_max, HANDOFF_MAX_ANGLE_DEG) and self._inside_panda_limit(CS)
      # only once the wheel motion fits the EPAS rate budget
      thr_dps = float(np.interp(CS.out.vEgoRaw, EPAS_FW_RATE_BP, EPAS_FW_RATE_V)) * 100.0
      lo, hi = self.rate_budget.bounds(thr_dps, EPAS_FW_RATE_MARGIN)
      rate_settled = lo <= CS.out.steeringAngleDeg <= hi and abs(CS.out.steeringRateDeg) < UNWIND_HANDOFF_RATE
      if in_envelope and rate_settled and gap < HANDOFF_EXIT_DEG:
        self.torque_active = False

    # count consecutive frames we are trying to steer on angle but the EPAS EAC is not active
    if lat_active and not self.torque_active and not eac_active:
      self.eac_dead_frames += 1
    else:
      self.eac_dead_frames = 0

    self.lat_active_last = lat_active

  def _update_angle(self, CS, lat_active: bool, desired_angle: float, desired_lat_accel: float):
    self.angle_active = lat_active and not self.torque_active
    apply_angle = desired_angle
    if self.angle_active:
      if self.softness is not None:
        desired_angle = self.softness.update(CS.out.vEgoRaw, desired_angle)
      # desired_angle stays without what a hand-over mode does to it: the saturation warning below is judged on it
      apply_angle = self._angle_target(CS, desired_angle)
    elif self.softness is not None:
      self.softness.reset(CS.out.steeringAngleDeg)

    saturated = False

    # use future v_ego so the jerk limit ramps the angle down before the lat-accel envelope shrinks
    v_lookahead = max(CS.out.vEgoRaw + max(CS.out.aEgo, 0.0), 1.0)
    apply_angle = apply_steer_angle_limits_vm(apply_angle, self.apply_angle_last, v_lookahead,
                                              CS.out.steeringAngleDeg, self.angle_active, CCP, self.VM_safety)

    if self.angle_active:
      # EPAS absolute envelope
      fw_max = float(np.interp(CS.out.vEgoRaw, EPAS_FW_MAX_ANGLE_BP, EPAS_FW_MAX_ANGLE_V)) * EPAS_FW_ANGLE_MARGIN
      # deliverable steady-state angle is the tighter of the EPAS absolute limit and the VM lateral-
      # accel limit (the latter binds above ~8 m/s and is what the panda enforces). Commanding past it
      # while genuinely turning means the wheel can't reach the model's line -> saturation.
      angle_max = min(fw_max, get_max_angle_vm(max(CS.out.vEgoRaw, 1.0), self.VM_safety, CCP))
      turning = abs(desired_lat_accel) > ANGLE_SAT_MIN_LAT_ACCEL
      saturated = turning and abs(desired_angle) > angle_max
      apply_angle = float(np.clip(apply_angle, -fw_max, fw_max))

      # EPAS windowed rate budget
      thr_dps = float(np.interp(CS.out.vEgoRaw, EPAS_FW_RATE_BP, EPAS_FW_RATE_V)) * 100.0
      lo, hi = self.rate_budget.bounds(thr_dps, EPAS_FW_RATE_MARGIN)
      apply_angle = float(np.clip(apply_angle, lo, hi))

      # panda's per-frame jerk limit
      step = get_max_angle_delta_vm(max(CS.out.vEgoRaw, 1.0), self.VM_safety, CCP) * PANDA_STEP_MARGIN
      apply_angle = float(np.clip(apply_angle, self.apply_angle_last - step, self.apply_angle_last + step))

    # debounce so a transient clamp/slew doesn't warn; counter resets whenever not saturated
    # (includes angle inactive and a handoff to the torque channel)
    self.angle_sat_frames = self.angle_sat_frames + 1 if saturated else 0
    self.angle_saturated = self.angle_sat_frames >= ANGLE_SAT_FRAMES

    self.apply_angle_last = apply_angle
    self.rate_budget.push(apply_angle)

  def notify_torque_refused(self):
    """The panda refused a 0x120 frame (echoed back on bus 192). On a refusal it zeroes its rate-limit and
    real-time memory, and refuses every request that is not within one rate step of zero, so the request must
    restart from zero or the refusals never end."""
    self.torque_refused = True

  def _update_toi_dropout(self, CS) -> bool:
    """True once the EPAS has not been taking the torque we request for long enough to release the request."""
    rack_active = getattr(CS, "toi_active", True)
    self.toi_seen_active = self.toi_seen_active or rack_active
    # the eac_status clause is angle-only: on a base truck the stock EPAS's EPAS_EacStatus is
    # unvalidated (the 0x390 rx-check risk in PLAN.md), and dropout counting must match dev exactly
    if rack_active or not self.torque_active or (self.angle_supported and getattr(CS, "eac_status", 0) == 2):
      self.toi_inactive_frames = 0
    elif self.toi_act_cmd:
      # counts only frames that followed a sent request; our own release frames hold the count
      self.toi_inactive_frames += 1
    limit = TOI_DROPOUT_FRAMES if self.toi_seen_active else TOI_START_FRAMES
    if self.toi_inactive_frames >= limit + TOI_DROPOUT_WARN_FRAMES:
      self.toi_dropout_warn_hold = TOI_DROPOUT_WARN_HOLD_FRAMES
    elif rack_active:
      self.toi_dropout_warn_hold = 0
    self._count_down_toi_dropout_warn()
    return self.toi_inactive_frames >= limit

  def _count_down_toi_dropout_warn(self):
    # the warning outlives the torque stint it was raised in, and clears early only once the EPAS takes torque again
    self.toi_dropout_warn = self.toi_dropout_warn_hold > 0
    self.toi_dropout_warn_hold = max(self.toi_dropout_warn_hold - 1, 0)

  def _toi_clear_release(self, CS, toi_act: bool) -> bool:
    """True on the frames where the TOI request must be released to clear a latched EPAS ToiFlt, or to re-arm an EPAS
    that stopped taking torque without one. The release goes out as a blip (torque 0, request low), which the panda
    accepts at any time: it is not a steer_req mismatch."""
    self.toi_fault_frames = self.toi_fault_frames + 1 if getattr(CS, "toi_fault", False) else 0
    self.toi_clear_cooldown = max(self.toi_clear_cooldown - 1, 0)
    dropout = self._update_toi_dropout(CS)
    if (self.toi_clear_frames == 0 and self.toi_clear_cooldown == 0 and (self.toi_fault_frames >= TOI_CLEAR_LATCH_FRAMES or dropout) and
        self.frames_since_refusal >= TOI_CLEAR_QUIET_FRAMES and toi_act and
        self.rt_limiter.frames_since_blip >= TOI_CLEAR_BLIP_GAP_FRAMES):
      self.toi_clear_frames = TOI_BLIP_FRAMES
      self.toi_clear_cooldown = TOI_CLEAR_RETRY_FRAMES
      # the release also serves the high-angle blip, so restart that count: the next one is a full interval away
      self.toi_angle_limit_counter = 0
    if self.toi_clear_frames > 0:
      self.toi_clear_frames -= 1
      return True
    return False

  def _yield_to_driver(self, CS, new_torque: int) -> int:
    """FM Pilot, Assist Yield: while torque steers, don't pull the wheel back against a driver tightening the turn. The request
    goes to 0 and the torque follows at the tune's step down."""
    pulls_back = new_torque * CS.out.steeringAngleDeg < 0
    yields = self.assist_yield and not self.angle_active and pulls_back and driver_assisting_turn(CS, self.desired_angle)
    self.yield_scale = 0.0 if yields else 1.0
    return 0 if yields else new_torque

  def _request_behind_smoothing(self, CS, request: float, smoothed: int, applied: int, steer_cap: int) -> int | None:
    """FM Pilot, FM_TorqueSmoothingNotLimit: openpilot's request in counts if nothing but the tune's low-pass stands between it and the
    torque sent this frame, else None. No limit may have touched the smoothed request (rate, driver, cap, real-time, a refusal, Assist
    Yield, a blip), and none of those that go by size may be in the way of the request itself."""
    if (not self.smoothing_not_limit or self.torque_filter is None or self.angle_active or not self.toi_act_cmd or applied != smoothed or
        self.yield_scale < 1.0 or self.smooth_exit.damped != 0.0 or self.give_way.scale < 1.0 or self.frames_since_refusal == 0):
      return None
    unsmoothed = int(round(request * self.tune.steer_scale(CS.out.vEgoRaw)))
    # from itself, so the rates don't count: they act on what is sent
    allowed = apply_driver_steer_torque_limits(unsmoothed, unsmoothed, CS.out.steeringTorque, self.torque_limits, steer_cap)
    return unsmoothed if allowed == unsmoothed != applied else None

  def _update_torque(self, CS, actuators):
    self.unsmoothed_request = None
    # dev's refusal bookkeeping runs every frame, lateral state or not (it sat at the top of dev's
    # CarController.update): a refused frame restarts the refusal counter and zeroes the rate-limiter
    # memory, every other frame ages the counter toward the ToiFlt/dropout release condition. Gating
    # it on the torque channel being active diverged from dev on base trucks: a refusal followed by a
    # lateral gap - exactly what a latched ToiFlt causes - left the counter young here and aged in
    # dev, so the release fired later than dev's after re-engagement.
    if self.torque_refused:
      self.apply_torque_last = 0
      self.rt_limiter.refused()
      self.torque_refused = False
      self.frames_since_refusal = 0
    else:
      self.frames_since_refusal = min(self.frames_since_refusal + 1, TOI_CLEAR_QUIET_FRAMES)

    if not self._torque_requested():
      self.yield_scale = 1.0
      if self.torque_filter is not None:
        self.torque_filter.x = 0.0  # re-engage from neutral, no transient
      self.apply_torque_last = 0
      self.torque_cmd = 0
      self.torque_limited = 0
      self.toi_act_cmd = False
      self.toi_angle_limit_counter = 0
      self.rt_limiter.reset()
      self.rt_limited = False
      self.toi_fault_frames = 0
      self.toi_clear_frames = 0
      self.toi_clear_cooldown = 0
      self.toi_seen_active = False
      self.toi_inactive_frames = 0
      self._count_down_toi_dropout_warn()
      return

    v_ego = CS.out.vEgoRaw
    steer_cap = self.tune.steer_cap(v_ego)
    self.torque_limits.STEER_DELTA_UP = self.tune.steer_delta_up(v_ego)
    desired = float(actuators.torque)
    if self.torque_filter is not None:
      self.torque_filter.update_alpha(float(np.interp(v_ego, *TORQUE_FILTER_RC)))
      desired = self.torque_filter.update(desired)
    new_torque = self._yield_to_driver(CS, int(round(desired * self.tune.steer_scale(v_ego))))
    new_torque = self.smooth_exit.shape(self.give_way.shape(new_torque, v_ego))
    apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last,
                                                    CS.out.steeringTorque, self.torque_limits, steer_cap)
    if self.tune.extended:
      apply_torque = panda_driver_release(apply_torque, self.apply_torque_last, CS.out.steeringTorque, v_ego)

    if abs(CS.out.steeringAngleDeg) > HIGH_ANGLE_THRESHOLD_DEG:
      steer_cap = int(round(steer_cap * self.tune.high_angle_cap))
      apply_torque = max(-steer_cap, min(steer_cap, apply_torque))
    rate_limited_torque = apply_torque
    apply_torque = self.rt_limiter.limit(apply_torque)
    self.rt_limited = apply_torque != rate_limited_torque
    # dev reports this limited value in carOutput even on blip frames (the wire carries 0);
    # base trucks must match dev, so it survives the blip here
    self.torque_limited = apply_torque

    # blip the TOI request when held at high angle so the EPAS does not latch ToiFlt.
    # apply_torque_last is FROZEN through the blip so torque resumes at the pre-blip value
    # (no assist sawtooth); the panda holds last torque for its rate limit through a
    # tolerated steer_req cut, so the resume passes safety (dev-shipped behavior).
    self.toi_angle_limit_counter, toi_act = common_fault_avoidance(
      abs(CS.out.steeringAngleDeg) >= TOI_MAX_ANGLE_DEG, self._torque_requested(),
      self.toi_angle_limit_counter, TOI_MAX_ANGLE_FRAMES, TOI_BLIP_FRAMES)
    if self._toi_clear_release(CS, toi_act):
      toi_act = False
    self.toi_act_cmd = toi_act
    if toi_act:
      self.apply_torque_last = apply_torque
      self.torque_cmd = apply_torque
      self.rt_limiter.sent(apply_torque)
    else:
      self.torque_cmd = 0
      self.rt_limiter.blip()
    self.unsmoothed_request = self._request_behind_smoothing(CS, float(actuators.torque), new_torque, apply_torque, steer_cap)
