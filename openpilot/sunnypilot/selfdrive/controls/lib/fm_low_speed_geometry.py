"""FM Pilot Low-Speed Geometry (FM_LowSpeedGeometry, off by default): below ~5 m/s, steer along the model's own planned
path (pure pursuit) instead of its curvature output.

Why (Dec 18, 2026 lateral plan, A3): at a crawl the action head's curvature is ill-posed. modeld turns the model's lateral
acceleration into curvature as action / max(1, v)^2 (AdventurePilot's 1.0 m/s floor; upstream uses 2.5), so between 1
and 2.5 m/s the same output asks up to 6x the curvature the model was deployed with: the left jerk on pulling away and
the over-turn at a crawl. The planned path (positions) is far steadier there, and a straight path gives ~0 by itself.

Math. The plan is the path of the comma (the camera), in its own frame: x ahead, y to the right, the truck's heading
along x. The camera sits CAMERA_AHEAD metres ahead of the rear axle, so while the truck turns at curvature k the camera
does not move along the truck's heading: it leaves at the angle atan(CAMERA_AHEAD x k) toward the turn. With the rear
axle on a circle of radius R = 1/k (centre R to the side of the axle), the camera stays on the circle of radius
sqrt(R^2 + a^2) about the same centre, a = CAMERA_AHEAD. A path point (x, y) in the camera's frame is (x + a, y) from the
rear axle, so it is on that circle when (x + a)^2 + (y - R)^2 = R^2 + a^2, which gives, exactly,

    k = 2 y / (x^2 + y^2 + 2 a x)                                                      (positive right, as y)

(a = 0 is textbook pure pursuit, k = 2 y / d^2: StarPilot's creep-turn plan-circle fit.) The point is taken where the
path is L = max(LOOKAHEAD_MIN, LOOKAHEAD_TIME x v) from the camera (straight-line distance, so a circle is exact at
any radius), interpolated between plan points.
Checked on drive 000001a8 --3..--8 (Crumbly Cheddar, engaged and turning, 724 model frames): with a = 0 the result is
1.3-1.9x the curvature the truck was driving at 2-8 m/s and 3x under 2 m/s (the sideways offset the camera's motion adds
is counted as curvature); with the camera term it is 0.89-1.00x at 2-8 m/s (1.3x under 2 m/s, 37 frames). The plan's
own lateral velocity / yaw rate gives a = 1.98-2.22 m (medians by speed band).
Not shown yet: that it is calmer than the action. On the same drive (engaged, under 5 m/s) the pursuit curvature steps
3-5x more from one model frame to the next than the action does (0.006-0.015 vs 0.002-0.004 1/m rms), before the
low-speed smoothing. So it ships off, logging what it would ask, to be judged on launches and crawls from the logs
before it drives.

Blend: w = clip((BLEND_OUT - v) / (BLEND_OUT - BLEND_FULL), 0, 1); request = w k_pursuit + (1 - w) k_action. Below
HOLD_SPEED, or when the plan doesn't reach L (a plan that stops short has no direction to follow), the last pursuit
value is held; while openpilot isn't steering the held value follows the wheel, so nothing stale is waiting on engage.
The setting is read once a second and its share eases in / out over SHARE_RAMP_SECONDS. With the share at 0 (off) the
request is returned untouched; the pursuit curvature is still computed and logged (modelDataV2SP.fmGeo*), so a drive
with it off shows what it would have asked.

Where: modeld_v2, on the curvature the model produced (after FM_LatDelayExtra's plan shift), before Blendful and before
the low-speed smoothing, which then smooths the blended request as it did the model's. The smoothing's delay
compensation is left as it is (lat_delay still carries the smoothing time, in modeld and controlsd); the pursuit share
has no action time to move, so that share lags by the smoothing (up to 0.4 s under 2 m/s, 0.8 m of travel).
While it is on, the crawl hold is not started (fm_low_speed_steering: a hold in progress fades out as when
FM_AngleCrawlHold is turned off), and the model's turn boost reported for Turn Boost is scaled by the share left to the
model's curvature.

Credit: the idea of a circle through the planned path at creep speed is StarPilot's creep-turn (firestar5683/StarPilot
eac2a780b, kappa = 2 y / d^2). FM Pilot's version (Dec 18, 2026): the camera-offset form above, the speed blend, the hold.
"""
import math

import numpy as np

from openpilot.common.realtime import DT_MDL

PARAM = "FM_LowSpeedGeometry"
LOOKAHEAD_MIN = 3.0      # m
LOOKAHEAD_TIME = 1.2     # s: L = max(LOOKAHEAD_MIN, LOOKAHEAD_TIME x v)
BLEND_FULL = 3.0         # m/s: all pursuit at and below
BLEND_OUT = 5.0          # m/s: all the model's curvature at and above
HOLD_SPEED = 0.3         # m/s: below this the last pursuit value is held (modeld's MIN_LAT_CONTROL_SPEED)
CAMERA_AHEAD = 2.0       # m, the comma ahead of the rear axle on the R1S (measured from the plan, see above)
MAX_CURVATURE = 0.2      # 1/m, as drive_helpers.MAX_CURVATURE
READ_PERIOD_FRAMES = 20  # model frames: once a second at 20 Hz
SHARE_RAMP_SECONDS = 1.0


def lookahead(v_ego: float) -> float:
  return max(LOOKAHEAD_MIN, LOOKAHEAD_TIME * max(v_ego, 0.0))


def speed_weight(v_ego: float) -> float:
  """share of the pursuit curvature at this speed: 1 up to BLEND_FULL, 0 from BLEND_OUT"""
  return min(max((BLEND_OUT - v_ego) / (BLEND_OUT - BLEND_FULL), 0.0), 1.0)


def pursuit_curvature(plan_x, plan_y, v_ego: float, camera_ahead: float = CAMERA_AHEAD) -> float | None:
  """Curvature (1/m, positive right) of the circle the truck must drive for the camera to reach the plan's point L away.
  None when the plan can't be used: too short to reach L, not finite, or the point isn't ahead."""
  x, y = np.asarray(plan_x, dtype=np.float64), np.asarray(plan_y, dtype=np.float64)
  if x.ndim != 1 or len(x) < 2 or len(x) != len(y) or not (np.all(np.isfinite(x)) and np.all(np.isfinite(y))):
    return None
  target = lookahead(v_ego)
  d = np.hypot(x, y)
  reached = np.nonzero(d >= target)[0]
  if len(reached) == 0 or reached[0] == 0:
    return None
  i = int(reached[0])  # d[i - 1] < target <= d[i]
  f = (target - d[i - 1]) / (d[i] - d[i - 1])
  xl = x[i - 1] + f * (x[i] - x[i - 1])
  yl = y[i - 1] + f * (y[i] - y[i - 1])
  den = xl * xl + yl * yl + 2.0 * camera_ahead * xl
  if xl <= 0.0 or den <= 0.0:
    return None
  k = 2.0 * yl / den
  if not math.isfinite(k):
    return None
  return float(min(max(k, -MAX_CURVATURE), MAX_CURVATURE))


def blend(action_curvature: float, pursuit: float, weight: float) -> float:
  return weight * pursuit + (1.0 - weight) * action_curvature


class FmLowSpeedGeometry:
  """modeld side. Per model frame: update() -> plan() -> correction() (through fm_lat_delay.wrap_curvature_hook, inside
  get_action_from_model) -> fill()."""

  def __init__(self, params, dt: float = DT_MDL):
    self.params = params
    self.ramp_step = dt / SHARE_RAMP_SECONDS
    self.frame = 0
    self.on = False
    self.read_params()
    self.share = 1.0 if self.on else 0.0  # the drive starts with the stored setting, no ramp
    self.pursuit: float | None = None     # the pursuit curvature in use (fresh or held), 1/m positive right
    self.held = False                     # the pursuit value was not computed this frame (crawl / short plan): held
    self.v_ego = 0.0
    self.weight = 0.0                     # share of the pursuit curvature in this frame's request
    self.action = 0.0                     # the model's curvature before the blend (logged)
    self.seen_action = False

  def read_params(self) -> None:
    try:
      self.on = bool(self.params.get_bool(PARAM))
    except Exception:  # no such key / a params stub without get_bool: off
      self.on = False

  def update(self) -> None:
    """Once per model frame, first: the setting once a second, then one ramp step of its share."""
    if self.frame % READ_PERIOD_FRAMES == 0:
      self.read_params()
    self.frame += 1
    target = 1.0 if self.on else 0.0
    self.share = min(max(target, self.share - self.ramp_step), self.share + self.ramp_step)
    self.weight = 0.0
    self.seen_action = False

  def plan(self, plan_x, plan_y, v_ego: float, lat_active: bool, measured_curvature: float) -> None:
    """This frame's plan (None, None without one). measured_curvature: the curvature the truck is driving
    (controlsState.curvature), which the held value follows while openpilot isn't steering."""
    self.v_ego = max(float(v_ego), 0.0)
    k = None
    if plan_x is not None and plan_y is not None and self.v_ego >= HOLD_SPEED:
      try:
        k = pursuit_curvature(plan_x, plan_y, self.v_ego)
      except Exception:  # never let the (possibly shadow) computation take modeld down
        k = None
    self.held = k is None
    if k is not None:
      self.pursuit = k
    elif not lat_active and math.isfinite(measured_curvature):
      self.pursuit = float(min(max(measured_curvature, -MAX_CURVATURE), MAX_CURVATURE))

  def correction(self, action_curvature: float) -> float:
    """What to add to the model's curvature this frame: w (k_pursuit - k_action); exactly 0.0 when off."""
    self.action = float(action_curvature)
    self.seen_action = True
    self.weight = 0.0
    if self.share <= 0.0 or self.pursuit is None or not math.isfinite(self.action):
      return 0.0
    self.weight = self.share * speed_weight(self.v_ego)
    if self.weight <= 0.0:
      self.weight = 0.0
      return 0.0
    return self.weight * (self.pursuit - self.action)

  def fill(self, md_sp) -> None:
    md_sp.fmGeoOn = bool(self.on)
    md_sp.fmGeoWeight = float(self.weight)
    md_sp.fmGeoCurvature = float(self.pursuit) if self.pursuit is not None else 0.0
    md_sp.fmGeoHeld = bool(self.held)
    md_sp.fmGeoAction = float(self.action) if self.seen_action and math.isfinite(self.action) else 0.0
