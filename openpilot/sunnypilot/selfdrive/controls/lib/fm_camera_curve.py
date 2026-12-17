"""
FM Pilot: Camera Curve Speed (Rivian, off by default: FM_CameraCurveSpeed). FM original (FM Pilot 3b1b4f693e, Dec 9 2026),
ported to AdventurePilot from FM Pilot c6f282951. Here the cap is one of the planner's extra acceleration caps
(LongitudinalPlanner._fm_accel_caps): it joins the min() of the candidates, so the lowest cap wins whatever the Curve
Speed dropdown (fm_curve_boost.py) is on, and it never adds acceleration.

Rivian's windshield camera reports each lane line's curvature where the truck is (front-object 0x2a3, carried in
fmCarState by card). On the highway (40 mph and up) this caps openpilot's acceleration while the lane's
curvature at the current speed means 1.5 m/s^2 or more of lateral acceleration, and past 2.0 m/s^2 it eases off (never
harder than -0.5 m/s^2) toward the speed that gives 2.0. It releases after 1 s below 1.2 m/s^2 and then lets the truck
speed back up at no more than +0.5 m/s^2 for 2 s. The camera sees the curve the truck is in (about 0.1 s of preview),
so this stops openpilot speeding up through a curve; slowing before one stays with the model's plan.

Signal (from the Dec 9 2026 offline study on 68 min of highway logs, FM_PILOT_HANDOFF.md): the lane centre only, both
lines seen and agreeing within 4e-4 1/m (one line alone gave false binds); a 0.45 s causal median (7 of 9 frames valid)
then a 0.3 s low-pass; through a blinker, a lane change or a line-offset jump over 1.5 m it holds the value from about
2 s before, until 2 s after. The CAN parser already drops frames that fail the E2E CRC or counter.

AdventurePilot has no Experimental Mode switch either (its "Use Legacy (Chill) Speed Control" only leaves the model out),
so the study's Experimental Mode gate has nothing to read here; the cap applies in both.
"""
import math
from collections import deque
from statistics import median

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.fm_rivian_lanes import ShadowLanes
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD

PARAM = "FM_CameraCurveSpeed"

# signal
AGREE_MAX = 4e-4         # 1/m, |left - right| curvature for the lane centre to count
MEDIAN_N = 9             # 0.45 s at 20 Hz
MEDIAN_MIN_VALID = 7
LP_TAU = 0.3             # s
OFFSET_JUMP = 1.5        # m between frames: the camera swapped lines
HOLD_BEFORE = 2.0        # s: a hold uses the value from this long before it began
HOLD_AFTER = 2.0         # s after the last blinker / lane change / jump frame

# action
MIN_SPEED = 40. * CV.MPH_TO_MS   # enters at or above
EXIT_SPEED = 37. * CV.MPH_TO_MS  # leaves below
LAT_ON = 1.5             # m/s^2: no acceleration from here
LAT_TARGET = 2.0         # m/s^2: eases toward the speed that gives this
LAT_OFF = 1.2            # m/s^2
OFF_TIME = 1.0           # s below LAT_OFF to release
SPEED_GAIN = 1.0         # 1/s, (target speed - speed) -> accel
MAX_BRAKE = -0.5         # m/s^2
LEAVE_ACCEL = 0.5        # m/s^2 while leaving
LEAVE_TIME = 2.0         # s
CAP_TOP = 2.0            # m/s^2 (the planner's ACCEL_MAX): the cap is gone once it reaches this
JERK_DOWN = 2.0          # m/s^3 the cap may fall
JERK_UP = 1.0            # m/s^3 the cap may rise

# states (logged as longitudinalPlanSP.fmCameraCurve.state)
OFF, WATCHING, CAPPING, LEAVING = 0, 1, 2, 3


class LaneCurvature:
  """The lane-centre curvature from fmCarState, filtered and held through lane changes (1/m, positive right; nan = none)."""

  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.raw: deque[float] = deque(maxlen=MEDIAN_N)
    self.hist: deque[float] = deque(maxlen=int(round(HOLD_BEFORE / dt)) + 1)
    self.alpha = dt / (LP_TAU + dt)
    self.lp = math.nan
    self.hold_timer = 0.
    self.held = math.nan
    self.prev_offsets: tuple[float, float] | None = None
    self.k = math.nan

  @property
  def holding(self) -> bool:
    return self.hold_timer > 0.

  def update(self, fm, fresh: bool, maneuver: bool) -> float:
    k_raw = math.nan
    offsets = None
    if fresh and fm.rivianLanesFresh:
      if fm.rivianLeftSeen and fm.rivianRightSeen:
        kl, kr = fm.rivianLeftCurvature, fm.rivianRightCurvature
        if abs(kl - kr) < AGREE_MAX:
          k_raw = (kl + kr) / 2.
      offsets = (fm.rivianLeftOffset, fm.rivianRightOffset)
    # an undetected line keeps its old offset, so a jump means the camera picked up a different line
    jump = offsets is not None and self.prev_offsets is not None and \
      any(abs(a - b) > OFFSET_JUMP for a, b in zip(offsets, self.prev_offsets, strict=True))
    self.prev_offsets = offsets

    self.raw.append(k_raw)
    valid = [x for x in self.raw if not math.isnan(x)]
    km = median(valid) if len(valid) >= MEDIAN_MIN_VALID else math.nan
    if math.isnan(km):
      self.lp = math.nan
    elif math.isnan(self.lp):
      self.lp = km
    else:
      self.lp += self.alpha * (km - self.lp)

    if maneuver or jump:
      if not self.holding:
        self.held = next((x for x in self.hist if not math.isnan(x)), math.nan)
      self.hold_timer = HOLD_AFTER
    elif self.holding:
      self.hold_timer = max(0., self.hold_timer - self.dt)
    if not self.holding:
      self.hist.append(self.lp)
    self.k = self.held if self.holding else self.lp
    return self.k


class FmCameraCurveSpeed:
  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.params = Params()
    self.enabled = self.params.get_bool(PARAM)
    self.frame = -1
    self.lane = LaneCurvature(dt)
    self.state = OFF
    self.cap = math.inf        # m/s^2, the acceleration cap; inf = none
    self.lat_accel = 0.        # v^2 |k|
    self.v_target = math.inf   # speed that gives LAT_TARGET
    self.below_time = 0.
    self.leave_time = 0.

  @property
  def active(self) -> bool:
    return math.isfinite(self.cap)

  def update_from_sm(self, sm, a_prev: float) -> float:
    self.frame += 1
    if self.frame % int(PARAMS_UPDATE_PERIOD / self.dt) == 0:
      self.enabled = self.params.get_bool(PARAM)
    if not self.enabled:  # reads nothing from sm while off
      self._reset(OFF)
      return self.cap
    CS = sm['carState']
    maneuver = CS.leftBlinker or CS.rightBlinker or sm['modelV2'].meta.laneChangeState != 0
    fresh = bool(sm.seen['fmCarState'] and sm.alive['fmCarState'])
    long_active = sm['carControl'].longActive
    override = sm['carControl'].cruiseControl.override or CS.gasPressed
    return self.update(sm['fmCarState'], fresh, CS.vEgo, long_active, override, maneuver, a_prev)

  def update(self, fm, fresh: bool, v_ego: float, long_active: bool, override: bool, maneuver: bool,
             a_prev: float) -> float:
    """Returns the acceleration cap (m/s^2) for this planner step; math.inf = none."""
    k = self.lane.update(fm, fresh, maneuver)  # always runs, so it's warm when the gate opens
    finite = not math.isnan(k) and abs(k) > 1e-6
    self.lat_accel = v_ego ** 2 * abs(k) if finite else 0.
    self.v_target = math.sqrt(LAT_TARGET / abs(k)) if finite else math.inf

    if not (self.enabled and long_active):
      self._reset(OFF)
      return self.cap
    if override:  # the driver has the gas; start over once they let go
      self._reset(WATCHING)
      return self.cap

    if self.state in (OFF, WATCHING):
      self.state = WATCHING
      if v_ego >= MIN_SPEED and self.lat_accel >= LAT_ON:
        self.state = CAPPING
        self.below_time = 0.
        self.cap = max(a_prev, self._capping_target(v_ego))  # from the accel already asked for: no step

    elif self.state == LEAVING:
      self.leave_time += self.dt
      if v_ego >= MIN_SPEED and self.lat_accel >= LAT_ON:
        self.state = CAPPING
        self.below_time = 0.

    elif self.state == CAPPING:
      self.below_time = self.below_time + self.dt if self.lat_accel < LAT_OFF else 0.
      if self.below_time >= OFF_TIME or v_ego < EXIT_SPEED:
        self.state = LEAVING
        self.leave_time = 0.

    if self.state == CAPPING:
      self._slew(self._capping_target(v_ego))
    elif self.state == LEAVING:
      self._slew(LEAVE_ACCEL if self.leave_time < LEAVE_TIME else CAP_TOP)
      if self.cap >= CAP_TOP:
        self._reset(WATCHING)
    return self.cap

  def _capping_target(self, v_ego: float) -> float:
    # 0 (no acceleration) until the curve calls for less than the current speed, then ease toward it
    return min(max(SPEED_GAIN * (self.v_target - v_ego), MAX_BRAKE), 0.)

  def _slew(self, target: float) -> None:
    self.cap += min(max(target - self.cap, -JERK_DOWN * self.dt), JERK_UP * self.dt)

  def _reset(self, state: int) -> None:
    self.state = state
    self.cap = math.inf
    self.below_time = 0.
    self.leave_time = 0.


def fill_camera_curve(out, curve: FmCameraCurveSpeed) -> None:
  out.state = curve.state
  out.enabled = curve.enabled
  out.active = curve.active
  out.aCap = float(curve.cap) if curve.active else 0.
  out.curvature = float(curve.lane.k) if math.isfinite(curve.lane.k) else 0.
  out.lateralAccel = float(curve.lat_accel)
  out.vTarget = float(min(curve.v_target, 100.))
  out.holding = curve.lane.holding
  out.curvatureValid = curve.enabled and math.isfinite(curve.lane.k)


class CameraCurveComparison:
  """Log the two hypothetical caps, using separate filters and the actual previous request.
  Neither cap participates in the planner's minimum. The driving limiter still obeys its own setting.
  """

  def __init__(self, dt: float = DT_MDL):
    self.current = FmCameraCurveSpeed(dt)
    self.trial = FmCameraCurveSpeed(dt)
    self.current.enabled = self.trial.enabled = True
    self.valid = False

  def update(self, sm, a_prev: float) -> None:
    self.valid = False
    try:
      fm = sm['fmCarState']
      fresh = bool(sm.seen['fmCarState'] and sm.alive['fmCarState'] and fm.rivianLanesFresh)
      available = fresh and fm.rivianGeometryValid
      cs, cc = sm['carState'], sm['carControl']
      maneuver = cs.leftBlinker or cs.rightBlinker or sm['modelV2'].meta.laneChangeState != 0
      inputs = (cs.vEgo, cc.longActive, cc.cruiseControl.override or cs.gasPressed, maneuver, a_prev)
      self.current.update(fm, fresh, *inputs)
      self.trial.update(ShadowLanes(fm) if available else None, available, *inputs)
      self.valid = True
    except Exception:
      from openpilot.common.swaglog import cloudlog
      self.__init__(self.current.dt)
      cloudlog.exception("FM Pilot curve comparison failed")

  def fill(self, plan) -> None:
    if self.valid:
      fill_camera_curve(plan.fmCameraCurveShadow, self.current)
      fill_camera_curve(plan.fmCameraCurveTrial, self.trial)
      plan.fmCameraShadowValid = True
