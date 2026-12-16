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
dropped its friction request at +0.05 in 0000015a --6 +23.1 s, kept it at 0..+0.02 in 0000014a --6 +49.3 s). The VDM's
type 0 is regen-only braking, not a release: the candidate eases through it while the truck slows. Its strong friction
request (VDM_STRONG_TORQUE) is logged only (vdmStrong): the VDM's normal pre-hold ramp reaches -528..-1010 Nm in stock stops,
and ramping our request then would add to the squeeze. Every stop starts easing (under MAX_SPEED, the request above
stopAccel); any of these sends it to the normal path (the stock ramp) for the rest of the stop:
  stale 0x152/0x208 feedback or a radarState that isn't alive/valid; a stronger braking request (the plan under MIN_PLAN;
  a request already at stopAccel when the stop begins is untouched, as stock); a closing gap (the lead, less how far it
  rolls back meanwhile, closer than MIN_GAP beyond where the truck stops at its measured decel); a stalled stop (aEgo above
  -MIN_DECEL, at once, as today's soft; or a time to stop over MAX_TTS for SLOW_TIME); or easing longer than MAX_TIME.
Once the wheels stop it ramps as stock and logs the time until the applied friction reaches HOLD_RATIO of the VDM's
request (any type), the time to its confirmed hold (type 2 with that friction) and any roll after the stop. In both soft-on
stops there was no friction for 0.45-0.6 s after standstill and vEgo briefly read -0.03; in 0000015b --6 +59.3 s about
-730..-800 Nm was applied from +0.8 s but type 2 only came at +2.55 s.

FM Pilot's own, ported to AdventurePilot from FM Pilot c6f282951. The brakes' feedback comes from fmCarState (row 42,
already on the tip, CarState.brake_feedback in opendbc). The stock and today's soft values are logged alongside from the same start for comparison (today's soft
from longcontrol's soft_stop_hold(), so it is what longcontrol sends with FM_SoftFinalStop on).
"""
import math
from dataclasses import dataclass

from openpilot.common.realtime import DT_CTRL

PARAM = "FM_SoftFinalStopFeedback"  # hidden: no Sunnylink entry until longitudinal-active logs check the truck's answer

# state
OFF, EASING, NORMAL, STOPPED, HELD = range(5)
# why the normal path. 5 is retired (was the VDM's strong friction request; now only logged, vdmStrong)
NONE, STALE, STRONGER, GAP, STALLED = range(5)
TIMEOUT, SPEED, RAMPED, RADAR_STALE = range(6, 10)

STOP_RATE = 1.0        # m/s^2 per s: the stock stopping ramp (longcontrol.py)
MAX_SPEED = 0.5        # m/s: as today's Soft Final Stop (longcontrol SOFT_STOP_MAX_SPEED)
EASE_MAX = -0.05       # m/s^2: never eased above this, so the VDM keeps its brake request
MIN_PLAN = -0.5        # m/s^2: the plan braking harder is a stronger request (longcontrol SOFT_STOP_MIN_PLAN_ACCEL)
MIN_DECEL = 0.1        # m/s^2: aEgo above -MIN_DECEL is a stall at once, as today's soft (longcontrol SOFT_STOP_MAX_AEGO)
MAX_TTS = 1.5          # s: slowing, but stopping later than this at the current aEgo ...
SLOW_TIME = 0.2        # s: ... for this long is a stall too (aEgo is noisy at a crawl)
GAP_DECEL = 0.05       # m/s^2: the least decel the gap at the stop assumes
MIN_GAP = 2.5          # m: the gap at the stop
NO_LEAD_GAP = 100.0    # m logged with no lead
VDM_STRONG_TORQUE = -700.0  # Nm: the VDM's friction request beyond this while rolling, logged (vdmStrong)
MAX_TIME = 1.5         # s of easing
NOT_SLOWING = -1.0     # logged timeToStop when not slowing (0 = stopped)
HOLD_TYPE = 2          # VDM_LfcRequestType standstill hold
HOLD_RATIO = 0.8       # applied friction at least this share of the hold request: the hold is confirmed
HOLD_MIN_TORQUE = -100.0  # Nm
ROLL_SETTLED = 0.02    # m/s: after standstill, vEgo (filtered, it lags the stop) counts for the roll once it gets this low
ROLL_SETTLE_TIME = 0.3  # s: ... or this long after standstill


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


@dataclass(frozen=True)
class Lead:
  """radarState's lead one. None in its place: radarState not alive/valid (stale)."""
  present: bool
  dist: float = NO_LEAD_GAP  # m
  v: float = 0.0             # m/s, the lead's own speed (negative = rolling back)

  @classmethod
  def from_radar(cls, lead):
    return cls(True, float(lead.dRel), float(lead.vLead)) if lead.present else NO_LEAD


NO_LEAD = Lead(False)


def stock_step(accel: float, stop_accel: float, dt: float = DT_CTRL) -> float:
  """longcontrol's stopping state: never above 0, ramping toward stopAccel (one step past it, as stock)."""
  if accel > stop_accel:
    accel = min(accel, 0.0) - STOP_RATE * dt
  return accel


class FmSoftStopFb:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    """A new stop."""
    self.state = OFF
    self.reason = NONE
    self.accel = self.stock = self.soft = 0.0
    self.time = 0.0         # s in the stopping state
    self.ease_time = 0.0    # s easing
    self.slow_time = 0.0    # s too slow to stop within MAX_TTS
    self.latched = False    # the normal path for the rest of this stop
    self.still_time: float | None = None  # s since the wheels stopped
    self.hold_time = 0.0
    self.friction_time = 0.0  # s from standstill until the applied friction reaches HOLD_RATIO of the request
    self.roll_settled = False
    self.roll_speed = 0.0     # m/s, vEgo of largest size after standstill (negative = rolling back)
    self.vdm_strong = False
    self.time_to_stop = math.inf
    self.stop_gap = NO_LEAD_GAP

  def update(self, stopping: bool, last_output: float, stop_accel: float, v_ego: float, a_ego: float, standstill: bool,
             a_target: float, soft_hold: bool, fb: BrakeFeedback | None, lead: Lead | None, dt: float = DT_CTRL) -> float:
    """The candidate's request this frame; call it every frame. last_output: what longcontrol sent last frame (the start,
    on the first stopping frame); soft_hold: longcontrol's soft_stop_hold() this frame (today's Soft Final Stop, for the
    logged reference); fb: the brakes' feedback, None when not fresh; lead: None when radarState is stale."""
    if not stopping:
      if self.state != OFF:
        self.reset()
      self.accel = self.stock = self.soft = last_output
      return last_output
    if self.state == OFF:
      self.accel = self.stock = self.soft = last_output
      if last_output <= stop_accel:  # already braking at least stopAccel when the stop begins: untouched, as stock
        self.state, self.reason, self.latched = NORMAL, STRONGER, True
    self.time += dt

    # the stock ramp and today's Soft Final Stop (longcontrol's own hold test) from the same start, for the log
    self.stock = stock_step(self.stock, stop_accel, dt)
    self.soft = min(self.soft, 0.0) if (soft_hold and self.soft > stop_accel) else stock_step(self.soft, stop_accel, dt)

    # measured decel from aEgo alone, so a stall shows as soon as in today's soft (a speed window would lag it)
    decel = -a_ego
    self.time_to_stop = v_ego / decel if decel > 1e-3 else math.inf
    if lead is not None and lead.present:
      # the lead's distance, less how far it rolls back meanwhile (moving away isn't counted), less the truck's stop
      t_gap = v_ego / max(decel, GAP_DECEL)
      self.stop_gap = lead.dist + min(lead.v, 0.0) * t_gap - v_ego * t_gap / 2
    else:
      self.stop_gap = NO_LEAD_GAP

    if standstill or self.still_time is not None:
      # stopped: the stock ramp; log when the VDM's standstill hold is confirmed
      self.still_time = 0.0 if self.still_time is None else self.still_time + dt
      self.time_to_stop = 0.0
      self.roll_settled = self.roll_settled or v_ego <= ROLL_SETTLED or self.still_time >= ROLL_SETTLE_TIME - 1e-9
      if self.roll_settled and abs(v_ego) > abs(self.roll_speed):
        self.roll_speed = v_ego
      if (not self.friction_time and fb is not None and fb.request_torque <= HOLD_MIN_TORQUE and
          fb.applied_torque <= HOLD_RATIO * fb.request_torque):
        self.friction_time = max(self.still_time, dt)
      if self.state != HELD:
        self.state = STOPPED
        if (fb is not None and fb.request_type == HOLD_TYPE and fb.request_torque <= HOLD_MIN_TORQUE and
            fb.applied_torque <= HOLD_RATIO * fb.request_torque):
          self.state, self.hold_time = HELD, max(self.still_time, dt)
      self.accel = stock_step(self.accel, stop_accel, dt)
      return self.accel

    if fb is not None and fb.request_torque < VDM_STRONG_TORQUE:
      self.vdm_strong = True  # logged only: the VDM's normal pre-hold ramp, our ramp would add to it
    if not self.latched and v_ego >= MAX_SPEED and self.accel <= stop_accel:
      self.state, self.reason, self.latched = NORMAL, RAMPED, True  # the stock ramp got there above the soft speed
    if not self.latched and v_ego < MAX_SPEED:
      self.slow_time = self.slow_time + dt if self.time_to_stop > MAX_TTS else 0.0
      reason = self._fallback(a_target, fb, lead, decel)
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

  def _fallback(self, a_target: float, fb: BrakeFeedback | None, lead: Lead | None, decel: float) -> int:
    if fb is None:
      return STALE
    if lead is None:
      return RADAR_STALE
    if a_target < MIN_PLAN:
      return STRONGER
    if lead.present and self.stop_gap < MIN_GAP:
      return GAP
    if decel < MIN_DECEL or self.slow_time >= SLOW_TIME - 1e-9:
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
    out.timeToStop = NOT_SLOWING if math.isinf(self.time_to_stop) else float(self.time_to_stop)
    out.stopGap = float(self.stop_gap)
    out.holdTime = float(self.hold_time)
    out.vdmStrong = self.vdm_strong
    out.frictionTime = float(self.friction_time)
    out.rollSpeed = float(self.roll_speed)
