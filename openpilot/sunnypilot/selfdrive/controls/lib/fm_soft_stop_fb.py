"""
FM Pilot Soft Final Stop feedback candidate (Rivian, Dec 2026). Shadow by default: it runs on every stop and only logs
what it would send (carControlSP.fmSoftStopFb); it is what longcontrol sends only with the hidden FM_SoftFinalStopFeedback
param (no Sunnylink entry), to be turned on once longitudinal-active logs show how the truck answers it.

What the truck does at the end of a stop (0x152 / 0x208 in fmCarState, Dec 7-9 logs, 8 long-active stops): rolling in, the
VDM asks the ESP for -200..-450 Nm of friction (request type 1) while regen does the braking (applied friction 0), or asks
for none (type 0, regen only). The stock stopping ramp (toward stopAccel, -0.2 m/s^2) makes the VDM raise its friction
request under ~0.25 m/s (0000014a --6 +49.9 s: -264 -> -856 Nm in 0.7 s, applied friction from 0 to -728 Nm before the
wheels stopped): in all 6 stock stops friction landed 0.17-0.60 s before standstill, final jerk 3.0-5.0 m/s^3 (IMU). Today's
Soft Final Stop holds the request at min(last, 0), 0 when the PID ended above 0: in both soft-on stops (0000015a --6
+24.3 s, 0000015b --6 +59.3 s) the VDM had no friction request on the approach, the truck slowed on regen alone at
0.2-0.3 m/s^2 and friction came only after standstill (jerk 0.9-1.5 m/s^3), with no brake request at 0.1-0.3 m/s for ~1 s.
Either way the VDM's standstill hold (type 2) comes ~0.5-0.6 s after the wheels stop.

The candidate eases the final ramp only while the truck is already slowing adequately, and never above EASE_MAX (the VDM
dropped its friction request at +0.05 in 0000015a --6 +23.1 s, kept it at 0..+0.02 in 0000014a --6 +49.3 s). The VDM's type 0 is
regen-only braking, not a release: the candidate eases through it while the truck slows. Every stop starts easing (under
MAX_SPEED, the request above stopAccel); any of these sends it to the normal path (the stock ramp) for the rest of the stop:
  stale feedback (0x152/0x208 not fresh), a stronger braking request (the plan under MIN_PLAN; a request already at
  stopAccel is untouched, as stock), a closing gap (the lead closer than MIN_GAP beyond where the truck stops at its measured
  decel), the VDM asking for strong friction (VDM_STRONG_TORQUE: the truck braking harder than the eased request implies, so
  the known stock path), a stalled stop (not slowing by MIN_DECEL, or time to stop over MAX_TTS, for SLOW_TIME), or easing
  longer than MAX_TIME.
Once the wheels stop it ramps as stock and watches for the VDM's hold (type 2, applied friction >= HOLD_RATIO of the request)
to log the time to a confirmed hold.

FM Pilot's own. The stock and today's soft values are logged alongside from the same start for comparison (today's soft
from longcontrol's soft_stop_hold(), so it is what longcontrol sends with FM_SoftFinalStop on).
"""
from collections import deque
from dataclasses import dataclass

from openpilot.common.realtime import DT_CTRL

PARAM = "FM_SoftFinalStopFeedback"  # hidden: no Sunnylink entry until longitudinal-active logs check the truck's answer

# state
OFF, EASING, NORMAL, STOPPED, HELD = range(5)
# why the normal path
NONE, STALE, STRONGER, GAP, STALLED, VDM_STRONG, TIMEOUT, SPEED = range(8)

STOP_RATE = 1.0        # m/s^2 per s: the stock stopping ramp (longcontrol.py)
MAX_SPEED = 0.5        # m/s: as today's Soft Final Stop
EASE_MAX = -0.05       # m/s^2: never eased above this, so the VDM keeps its brake request
MIN_PLAN = -0.5        # m/s^2: the plan braking harder is a stronger request
MIN_DECEL = 0.15       # m/s^2: slowing at least this ...
MAX_TTS = 1.5          # s: ... and stopping within this at that decel
SLOW_TIME = 0.2        # s the truck must be not slowing adequately before it counts (aEgo is noisy at a crawl)
DECEL_WINDOW = 0.5     # s: the speed drop over this window is the steadier decel (wheel speed is coarse at a crawl)
MIN_GAP = 2.5          # m: the lead's distance less the distance to stop at the measured decel
NO_LEAD_GAP = 100.0    # m logged with no lead
VDM_STRONG_TORQUE = -700.0  # Nm: the VDM's friction request beyond this while rolling (the squeeze is the truck's own call)
MAX_TIME = 1.5         # s of easing
HOLD_TYPE = 2          # VDM_LfcRequestType standstill hold
HOLD_RATIO = 0.8       # applied friction at least this share of the hold request: the hold is confirmed
HOLD_MIN_TORQUE = -100.0  # Nm


@dataclass
class BrakeFeedback:
  """The fmCarState fields the candidate reads (0x152 / 0x208)."""
  request_type: int
  active: bool
  request_torque: float  # Nm, negative = braking
  applied_torque: float  # Nm, negative = braking

  @classmethod
  def from_fm_car_state(cls, fm):
    return cls(int(fm.vdmLfcRequestType), bool(fm.vdmLfcActive), float(fm.vdmBrakeTorqueRequest), float(fm.espBrakeTorque))


def stock_step(accel: float, stop_accel: float, dt: float = DT_CTRL) -> float:
  """longcontrol's stopping state: never above 0, ramping toward stopAccel (one step past it, as stock)."""
  if accel > stop_accel:
    accel = min(accel, 0.0) - STOP_RATE * dt
  return accel


class FmSoftStopFb:
  def __init__(self):
    self.v_hist: deque[float] = deque(maxlen=int(round(DECEL_WINDOW / DT_CTRL)) + 1)
    self.reset()

  def reset(self) -> None:
    """A new stop (the speed history is kept: it spans the frames before the stop too)."""
    self.state = OFF
    self.reason = NONE
    self.accel = self.stock = self.soft = 0.0
    self.time = 0.0         # s in the stopping state
    self.ease_time = 0.0    # s easing
    self.slow_time = 0.0    # s not slowing adequately
    self.latched = False    # the normal path for the rest of this stop
    self.still_time: float | None = None  # s since the wheels stopped
    self.hold_time = 0.0
    self.time_to_stop = 0.0
    self.stop_gap = NO_LEAD_GAP

  def update(self, stopping: bool, last_output: float, stop_accel: float, v_ego: float, a_ego: float, standstill: bool,
             a_target: float, soft_hold: bool, fb: BrakeFeedback | None, lead_present: bool = False,
             lead_dist: float = NO_LEAD_GAP, dt: float = DT_CTRL) -> float:
    """The candidate's request this frame; call it every frame. last_output: what longcontrol sent last frame (the start,
    on the first stopping frame); soft_hold: longcontrol's soft_stop_hold() this frame (today's Soft Final Stop, for the
    logged reference); fb: the brakes' feedback, None when not fresh."""
    self.v_hist.append(v_ego)
    if not stopping:
      if self.state != OFF:
        self.reset()
      self.accel = self.stock = self.soft = last_output
      return last_output
    if self.state == OFF:
      self.accel = self.stock = self.soft = last_output
    self.time += dt

    # the stock ramp and today's Soft Final Stop (longcontrol's own hold test) from the same start, for the log
    self.stock = stock_step(self.stock, stop_accel, dt)
    self.soft = min(self.soft, 0.0) if (soft_hold and self.soft > stop_accel) else stock_step(self.soft, stop_accel, dt)

    # measured decel: the larger of aEgo and the speed drop over the window (wheel speed is coarse at a crawl)
    window_decel = (self.v_hist[0] - v_ego) / ((len(self.v_hist) - 1) * dt) if len(self.v_hist) > 1 else 0.0
    decel = max(-a_ego, window_decel)
    self.time_to_stop = v_ego / decel if decel > 1e-3 else 0.0
    self.stop_gap = (lead_dist - v_ego ** 2 / (2 * max(decel, 0.05))) if lead_present else NO_LEAD_GAP

    if standstill or self.still_time is not None:
      # stopped: the stock ramp; log when the VDM's standstill hold is confirmed
      self.still_time = 0.0 if self.still_time is None else self.still_time + dt
      if self.state != HELD:
        self.state = STOPPED
        if (fb is not None and fb.request_type == HOLD_TYPE and fb.request_torque <= HOLD_MIN_TORQUE and
            fb.applied_torque <= HOLD_RATIO * fb.request_torque):
          self.state, self.hold_time = HELD, max(self.still_time, dt)
      self.accel = stock_step(self.accel, stop_accel, dt)
      return self.accel

    if not self.latched and self.accel <= stop_accel:  # already braking at least stopAccel: untouched, as stock
      self.state, self.reason, self.latched = NORMAL, STRONGER, True
    if not self.latched and v_ego < MAX_SPEED:
      self.slow_time = self.slow_time + dt if (decel < MIN_DECEL or self.time_to_stop > MAX_TTS) else 0.0
      reason = self._fallback(a_target, fb, lead_present)
      if reason != NONE:
        self.state, self.reason, self.latched = NORMAL, reason, True

    if self.latched:
      self.accel = stock_step(self.accel, stop_accel, dt)
    elif v_ego >= MAX_SPEED:  # not yet in the last half metre per second: the stock ramp, not latched
      self.state, self.reason, self.slow_time = NORMAL, SPEED, 0.0
      self.accel = stock_step(self.accel, stop_accel, dt)
    else:
      self.state, self.reason = EASING, NONE
      self.ease_time += dt
      # down to EASE_MAX at the stock rate, then held there (or held where it already was, below it)
      if self.accel > EASE_MAX:
        self.accel = max(min(self.accel, 0.0) - STOP_RATE * dt, EASE_MAX)
    return self.accel

  def _fallback(self, a_target: float, fb: BrakeFeedback | None, lead_present: bool) -> int:
    if fb is None:
      return STALE
    if a_target < MIN_PLAN:
      return STRONGER
    if lead_present and self.stop_gap < MIN_GAP:
      return GAP
    if fb.request_torque < VDM_STRONG_TORQUE:
      return VDM_STRONG
    if self.slow_time >= SLOW_TIME - 1e-9:
      return STALLED
    if self.ease_time >= MAX_TIME - 1e-9:
      return TIMEOUT
    return NONE

  def fill(self, out, active: bool) -> None:
    """carControlSP.fmSoftStopFb"""
    out.state = self.state
    out.reason = self.reason
    out.accel = float(self.accel)
    out.stockAccel = float(self.stock)
    out.softAccel = float(self.soft)
    out.active = bool(active and self.state != OFF)
    out.timeToStop = float(self.time_to_stop)
    out.stopGap = float(self.stop_gap)
    out.holdTime = float(self.hold_time)
