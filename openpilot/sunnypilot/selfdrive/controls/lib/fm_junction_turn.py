"""FM Pilot Junction Turn (FM_JunctionTurn, off by default): steer a junction turn at least as tight as its geometry.

Dec 18 (00000196 --13 / --15, Alpha large Kronos, Turn Follow off): the model's request peaked at ~0.045 1/m (R ~22 m)
in right turns that needed ~0.11 (R ~9 m; Frankie finished them by hand). The Junction Geometry log had predicted R 9.0 m
for the --13 corner (driven: 8.4 m), and the turn desire dropped halfway through it (blinker cancel), switching the
model's turn head off. So the curve the turn needs is known from the map; the model's request isn't reliable for it.

How it works (math, Junction Geometry's fmTurnPlan.junction for the radius R, the turn angle D and the turn speed):
  - Armed when the junction's path is valid, the junction is within ARM_DIST and the truck is under MAX_SPEED. It
    latches R, D, the side and the clothoid angle psi_c = Lc / (2 R) (Lc: the steering-rate clothoid fm_junction uses).
  - Starts when the turn starts: the heading has turned START_DEG toward the turn since arming, or the request toward
    the turn reaches START_SHARE / R. GPS isn't used from here on: the profile runs on heading turned (integrated yaw
    rate, deviceMotion), which is exact to a degree or two, where GPS position is off by 3-5 m (Dec 18 eval: a GPS
    heading-to-go law had no correlation with the driven curve).
  - Profile by heading turned psi (deg), over psi_total = SHRINK x |D| (a little short of the map's angle, so an
    overestimated angle can't overturn; the model finishes the last part). Two calibration settings, read with the
    others and latched when a junction arms: R = the map's radius x FM_JunctionTurnRadiusScale (100 %), and
    FM_JunctionTurnEnd (90 %) in place of SHRINK:
        kappa_ff(psi) = (1/R) x min(1, psi / psi_c, (psi_total - psi) / psi_c), floored at 0
  - The request toward the turn is raised to kappa_ff when it is below it; it is never lowered, never pushed away from
    the turn, and never raised above 1/R. It survives the turn desire and the blinker going off (it runs on the map and
    the heading), and ends when psi reaches psi_total, after MAX_DIST of travel, over MAX_SPEED, or if the heading turns
    the other way (not this turn). In and out over FADE_TIME.
    The profile is capped at a lateral acceleration, kappa_ff <= A / v^2: A = 2.5 m/s^2, or FM_JunctionTurnAlat.
Logged in carControlSP.fmJunctionTurn (state, what it added, the target, heading turned, psi_total, the R in use, the
cap A, the radius scale and the end share).

FM Pilot original (Dec 18, 2026).
"""
import math
from collections import deque

from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib import fm_junction as FJ

PARAM = "FM_JunctionTurn"
ARM_DIST = 45.0       # m to the junction node
MAX_SPEED = 12.0      # m/s (~27 mph)
START_DEG = 4.0       # deg of heading turned toward the turn since arming
START_SHARE = 0.3     # or the request toward the turn reaching this share of 1/R
START_MIN_SPEED = 1.0  # m/s: no start below this (at a crawl the model's request is not a turn: Dec 18 --15, 0.2 1/m
                       # while waiting at the stop)
SHRINK = 0.9          # psi_total = SHRINK x |turn angle|
MIN_PSI_C = 8.0       # deg, the clothoid angle at least (a gentle ramp in and out)
MAX_DIST = 80.0       # m travelled after the start, at most
DIST_MARGIN = 15.0    # m: active for the turn's own length (arc + both clothoids) plus this, so a map angle a little too
                      # large can't keep nudging after the road has straightened
ARM_TIMEOUT = 12.0    # s armed without starting: let go
WRONG_WAY_DEG = 30.0  # heading turned this far the other way: not this turn (a swing-out before the turn is less:
                      # Dec 18 0000019a --1, two turns lost at the old 8 deg)
A_LAT_CAP = 2.5       # m/s^2: the profile never asks more than this at the current speed (Dec 18 --6: R 9.3 m at
                      # 14-21 mph, 4-8 m/s^2, "cut in sharp and quickly"; his own turns run ~2.4 at the corner)
# The cap as a setting (FM_JunctionTurnAlat, tenths of a m/s^2, 20-36, default 25 = A_LAT_CAP = unchanged). Dec 18 hand
# lap 0000019e, 11 junction corners: he turns at a near-constant peak of 3.25 m/s^2 (2.9-3.8), so at his speeds the 2.5
# cap holds Junction Turn below his radius (the 0.109-0.116 plateau in tight rights). clip_curvature (3.0 m/s^2 + roll,
# controlsd, after this) and the panda's limit are untouched: above 30 the request is still clipped there.
PARAM_A_LAT = "FM_JunctionTurnAlat"
A_LAT_MIN_STEPS, A_LAT_MAX_STEPS, A_LAT_DEFAULT_STEPS = 20, 36, 25
# Two calibration settings, defaults = the behaviour so far. Open loop on 37 openpilot passes of 11 loop corners against
# the hand lap's curvature (Dec 18, ~/fm-scratch/dec18-lateral/jt_rscale2.py): his driven radius is 1.35x the map's
# (median); radius 130 % with the end at 80 % cuts the rmse 22.7 -> 19.1e-3 1/m and removes the +6..+15e-3 over-ask
# mid-turn.
PARAM_RADIUS_SCALE = "FM_JunctionTurnRadiusScale"  # %, 100-160 (default 100): the profile's R = the map's pathRadius x this
# (only the profile: 1/R and the clothoid angle. When the turn starts, START_SHARE / R, and how far it may run stay on
# the map's own radius, as the fit evaluated it.)
RADIUS_SCALE_MIN, RADIUS_SCALE_MAX, RADIUS_SCALE_DEFAULT = 100, 160, 100
# Lefts on their own (Dec 19 drives 000001b0 / 000001b1: he widened 5 of 6 lefts Junction Turn raised and tightened most
# rights; his hand lap 0000019e: lefts ~1.5-1.9x the map's radius, rights ~1.2-1.35x). 0 = the same as Corner Radius (the
# default, so nothing changes until it is set); else 100-200 %, for left turns only.
PARAM_RADIUS_SCALE_LEFT = "FM_JunctionTurnRadiusScaleLeft"
RADIUS_SCALE_LEFT_MAX = 200
# Hand back to the model (Dec 20, drives 000001b2-000001b4): late in a turn the model has the new road in view and
# straightens, while the profile kept adding toward the map's corner to its end (Cottage Hill -> Adelaide: model
# releasing at 70-80 deg while Junction Turn still added 0.025-0.035; West Park -> Maple: the map said ~117 deg, the
# corner was ~85, and it kept turning past it), and he pulled wider. With FM_JunctionTurnHandBack set, what Junction Turn
# adds fades from full at that many degrees turned to nothing FM_JunctionTurnHandBackWidth degrees later (the exit enters
# the model's +-29 deg view at ~46 deg of heading, Dec 13 field-of-view study). 0 = off (the default: unchanged).
PARAM_HANDBACK = "FM_JunctionTurnHandBack"            # deg turned where the fade starts: 0 off, else 20-90
PARAM_HANDBACK_WIDTH = "FM_JunctionTurnHandBackWidth"  # deg over which it fades: 10-60 (default 25)
HANDBACK_MIN, HANDBACK_MAX = 20, 90
HANDBACK_WIDTH_MIN, HANDBACK_WIDTH_MAX, HANDBACK_WIDTH_DEFAULT = 10, 60, 25


def handback_weight(psi: float, start: float, width: float) -> float:
  """share of Junction Turn's addition kept at psi deg turned: 1 before start, 0 from start + width (start 0: always 1)"""
  if start <= 0.0:
    return 1.0
  return min(max((start + width - psi) / max(width, 1e-3), 0.0), 1.0)


PARAM_END = "FM_JunctionTurnEnd"                   # %, 70-100 (default 90 = SHRINK): psi_total = this x |turn angle|
END_MIN, END_MAX, END_DEFAULT = 70, 100, 90
FADE_TIME = 0.3       # s
JUNCTION_MAX_AGE = 1.0  # s
# Smoothing: what Junction Turn adds (or, at the exit, takes off) is rate-limited to a normal steering-wheel rate and
# lightly low-passed, so it never steps the wheel when it starts, ends or hands back to the model. (Dec 18 loop: the turn
# request was smooth while it added; the jitter Frankie felt isn't attributed to it yet.)
ADJ_TAU = 0.05        # s (the profile is feed-forward now; this only rounds the corners)
ADJ_RATE = math.radians(250.0) / (FJ.DEFAULT_STEER_RATIO * FJ.DEFAULT_WHEELBASE)  # 1/m per s (250 deg/s of wheel)
# The build-up is slower the slower the truck goes (Dec 18 evening 000001a8 --4 +42: pulling away from a near-stop the model
# eased off and Junction Turn raised the request 0.03 -> 0.085 in 0.5 s, ~280 deg/s of wheel; Frankie pulled it wider).
# Wheel rate allowed for what Junction Turn adds: 20 + 25 v deg/s, between 60 and 250 (3.6 m/s: ~110 deg/s; 7 m/s: ~195).
ADJ_RATE_BASE, ADJ_RATE_PER_MS, ADJ_RATE_MIN, ADJ_RATE_MAX = 20.0, 25.0, 60.0, 250.0
PARAM_STRENGTH = "FM_JunctionTurnStrength"   # % of the gap to the corner's curve Junction Turn closes (100 = all of it)
# Exit settle (FM_JunctionTurnExit, off by default): Dec 18 Gatewood -> Winston left turn, every Crumbly / Kronos pass
# with hands off: once lined up with Winston the model kept steering right (+0.021..+0.028 1/m) for ~20 m where Frankie
# drove straight (<= +0.012). After a turn that ended on heading, steering away from the turn is held to EXIT_MARGIN
# for EXIT_DIST (lane keeping keeps that much).
PARAM_EXIT = "FM_JunctionTurnExit"
EXIT_MARGIN = 0.008   # 1/m away from the turn still allowed (R 125 m)
EXIT_DIST = 25.0      # m
PARAMS_PERIOD_FRAMES = 50
# Dec 20 000001b5 --24 +53..+60.8 (Fairfax -> Gatewood right, off the route): the junction came when the truck was
# already ~35 deg into the turn; counted from there, Junction Turn took the turn for half done and kept adding right
# (+0.015..+0.024 1/m) for 3.6 s after he had lined up and was steering left to straighten.
# - A junction that arms while the truck is already turning that way (>= LATE_DEG over the last LATE_WINDOW s and
#   still at >= LATE_K) was learned mid-turn: it is skipped (where the turn started is not known to the profile).
# - The driver steering against the turn (steeringPressed, torque away from it) for OVERRIDE_TIME ends it for this
#   junction, the exit settle too; what it added then eases out at ADJ_RATE_MAX (250 deg/s of wheel, the car port's own
#   angle rate limit) whatever the speed (the 20 + 25 v build-up rate would take ~1.6 s at walking pace).
# - The hand-back fades by the most heading turned so far: steering back out of the turn doesn't bring the help back.
# Start the Turn at the Corner (FM_JunctionTurnBlinkerStart, off by default). Dec 20 000001b5 --24 +53 (right onto
# Gatewood) and --25 +17 (left onto Winston): with the blinker on, the model never started either turn (it asked ~0, then
# swung the other way); Junction Turn armed but its profile is indexed by heading turned, so it asks nothing until the
# truck turns. With this on and the blinker showing the junction's side, the entry is also laid out by distance: from
# the turn-in point the request is at least the clothoid kappa(s) = min(s / Lc, 1) / R (s: m past the turn-in point,
# Lc = 2 R psi_c, the same clothoid the heading profile uses), until the heading profile takes over (psi >= psi_c).
# The turn-in point is the map path's own (Junction Geometry's turnInX: the arc of the map's radius tangent to both
# lanes, less half its clothoid), not moved by Corner Radius: at 170 % for lefts a scaled arc would start 13-38 m before
# the node on 000001b5's lefts and cut the corner. On 000001b5's 8 junction turns the map's turn-in sat 9-23 m before
# the node, after where the truck began turning (> 0.02 1/m) in 5; before it on the two turns the model missed and on
# one left the model began 3 m later (--14, 9.3 vs 6.3 m; distances at 5 Hz, a few m of GPS lag). Measured from the junction's distance while
# it is more than TRUST_DIST out (past the node it reads 0), dead-reckoned from speed after that. Not on a service road
# (driveways, alleys, parking aisles) and not without the blinker.
PARAM_BLINKER_START = "FM_JunctionTurnBlinkerStart"
TRUST_DIST = 5.0      # m
LATE_WINDOW = 4.0     # s
LATE_DEG = 15.0       # deg toward the turn over LATE_WINDOW
LATE_K = 0.02         # 1/m toward the turn now (R 50 m)
OVERRIDE_TIME = 0.2   # s

OFF, ARMED, ACTIVE, DONE, EXIT = 0, 1, 2, 3, 4


def adj_rate(v_ego: float, steer_ratio: float = FJ.DEFAULT_STEER_RATIO, wheelbase: float = FJ.DEFAULT_WHEELBASE) -> float:
  """1/m per s Junction Turn's adjustment may change at this speed (a wheel-rate limit that grows with speed)"""
  deg = min(max(ADJ_RATE_BASE + ADJ_RATE_PER_MS * max(v_ego, 0.0), ADJ_RATE_MIN), ADJ_RATE_MAX)
  return math.radians(deg) / (steer_ratio * wheelbase)


def a_lat_cap_from_param(value) -> float:
  """FM_JunctionTurnAlat (steps of 0.1 m/s^2) -> m/s^2 within 2.0-3.6; unset or unreadable -> A_LAT_CAP (2.5)."""
  try:
    steps = int(value)
  except (TypeError, ValueError):
    return A_LAT_CAP
  return min(max(steps, A_LAT_MIN_STEPS), A_LAT_MAX_STEPS) / 10.0


def share_from_percent(value, lo: int, hi: int, default: int) -> float:
  """an INT percent setting -> a factor, clamped to lo..hi %; unset or unreadable -> default %"""
  try:
    percent = int(value)
  except (TypeError, ValueError):
    percent = default
  return min(max(percent, lo), hi) / 100.0


def clothoid_angle_deg(radius: float, v_turn: float, wheelbase: float, steer_ratio: float) -> float:
  """psi_c (deg): the heading turned over half the steering-rate clothoid into an arc of this radius"""
  dk_ds = FJ.STEER_RATE / (steer_ratio * wheelbase * max(v_turn, 1.0))
  lc = (1.0 / radius) / dk_ds
  return max(math.degrees(lc / (2.0 * radius)), MIN_PSI_C)


def profile(psi: float, psi_total: float, psi_c: float, radius: float) -> float:
  """kappa_ff (1/m, toward the turn) at psi deg turned"""
  if radius <= 0 or psi_total <= 0:
    return 0.0
  psi_c = min(psi_c, psi_total / 2.0)
  share = min(1.0, max(psi, 0.0) / psi_c, max(psi_total - psi, 0.0) / psi_c)
  return max(share, 0.0) / radius


def turn_in_x(junction) -> float | None:
  """junction frame x (m, negative = before the node) where the map path's entry clothoid starts (turnInX), or None"""
  x = getattr(junction, "turnInX", None)
  if x is None or not math.isfinite(float(x)) or float(getattr(junction, "pathRadius", 0.0) or 0.0) <= 0.0:
    return None
  return float(x)


def entry_curvature(s: float, radius: float, psi_c: float) -> float:
  """kappa (1/m) s m past the turn-in point on the entry clothoid of length Lc = 2 R psi_c into radius R"""
  if s <= 0.0 or radius <= 0.0:
    return 0.0
  lc = max(2.0 * radius * math.radians(psi_c), 0.1)
  return min(s / lc, 1.0) / radius


class FmJunctionTurn:
  def __init__(self, params=None, wheelbase: float = FJ.DEFAULT_WHEELBASE, steer_ratio: float = FJ.DEFAULT_STEER_RATIO):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.wheelbase, self.steer_ratio = wheelbase, steer_ratio
    self.enabled = False
    self.exit_on = False
    self.strength = 1.0
    self.a_lat_cap = A_LAT_CAP
    self.radius_scale = 1.0   # the profile's R over the map's (latched with R when a junction arms)
    self.radius_scale_left: float | None = None  # FM_JunctionTurnRadiusScaleLeft for left turns (None = radius_scale)
    self.radius_scale_in_use = 1.0  # logged: the scale of the turn armed / running (or the right / both one when idle)
    self.handback_start = 0.0  # FM_JunctionTurnHandBack, deg (0 = off)
    self.handback_width = float(HANDBACK_WIDTH_DEFAULT)
    self.handback = 1.0        # logged: the share of the addition kept this frame
    self.end_share = SHRINK   # psi_total over the map's turn angle (likewise)
    self.frame = 0
    self.adj = 0.0         # the smoothed adjustment applied (1/m, positive right); eases out on its own, never reset mid-way
    self.yaw_hist: deque[float] = deque(maxlen=max(round(LATE_WINDOW / DT_CTRL), 1))  # deg turned per frame, + right
    self.yaw_sum = 0.0     # deg turned over the window, + right
    self.fast_out = False  # the driver took over: the adjustment eases out at ADJ_RATE_MAX
    self.blinker_start = False  # FM_JunctionTurnBlinkerStart
    self.entry_by_distance = False  # logged: the distance clothoid is setting the request this frame
    self._reset()
    self.read_params()

  def read_params(self) -> None:
    self.enabled = self.params.get_bool(PARAM)
    self.exit_on = self.params.get_bool(PARAM_EXIT)
    self.blinker_start = self.params.get_bool(PARAM_BLINKER_START)
    try:
      self.strength = min(max(float(self.params.get(PARAM_STRENGTH, return_default=True) or 0) / 100.0, 0.0), 1.0)
    except Exception:  # no such key / a params stub without get: full strength
      self.strength = 1.0
    try:
      self.a_lat_cap = a_lat_cap_from_param(self.params.get(PARAM_A_LAT, return_default=True))
    except Exception:  # likewise: the cap as it was
      self.a_lat_cap = A_LAT_CAP
    try:
      self.radius_scale = share_from_percent(self.params.get(PARAM_RADIUS_SCALE, return_default=True),
                                             RADIUS_SCALE_MIN, RADIUS_SCALE_MAX, RADIUS_SCALE_DEFAULT)
    except Exception:  # the map's radius
      self.radius_scale = 1.0
    try:
      start = int(self.params.get(PARAM_HANDBACK, return_default=True) or 0)
      self.handback_start = 0.0 if start <= 0 else float(min(max(start, HANDBACK_MIN), HANDBACK_MAX))
      width = self.params.get(PARAM_HANDBACK_WIDTH, return_default=True)
      width = HANDBACK_WIDTH_DEFAULT if width is None else int(width)
      self.handback_width = float(min(max(width, HANDBACK_WIDTH_MIN), HANDBACK_WIDTH_MAX))
    except Exception:  # no such keys: no hand-back
      self.handback_start, self.handback_width = 0.0, float(HANDBACK_WIDTH_DEFAULT)
    try:
      left = int(self.params.get(PARAM_RADIUS_SCALE_LEFT, return_default=True) or 0)
      self.radius_scale_left = None if left <= 0 else share_from_percent(left, RADIUS_SCALE_MIN, RADIUS_SCALE_LEFT_MAX,
                                                                         RADIUS_SCALE_DEFAULT)
    except Exception:  # no such key: lefts follow Corner Radius
      self.radius_scale_left = None
    try:
      self.end_share = share_from_percent(self.params.get(PARAM_END, return_default=True), END_MIN, END_MAX, END_DEFAULT)
    except Exception:  # SHRINK
      self.end_share = SHRINK

  def _reset(self) -> None:
    self.state = OFF
    self.side = 0
    self.radius = 0.0      # the profile's radius: the map's x FM_JunctionTurnRadiusScale
    self.radius_map = 0.0  # the map's own radius: when the turn starts and how far it may run stay on this
    self.psi_total = 0.0
    self.psi_c = 0.0
    self.psi = 0.0         # deg turned toward the turn since arming (then since the start)
    self.psi_min = 0.0     # deg, the most the heading went the other way while armed (a swing-out)
    self.psi_peak = 0.0    # deg, the most turned since the start (the hand-back fades by this)
    self.against_t = 0.0   # s the driver has steered against the turn
    self.x_in = None       # m, junction frame x of Junction Turn's own turn-in point (None: the map gave no path)
    self.d_in = math.inf   # m to that turn-in point (negative past it)
    self.service = False   # the road turned onto is a service road
    self.dist = 0.0
    self.max_dist = MAX_DIST
    self.timer = 0.0
    self.weight = 0.0
    self.target = 0.0      # logged: kappa_ff this frame (1/m, positive right)
    self.added = 0.0       # logged: what was added to the request (1/m, positive right)
    self.key = None        # the junction latched (lat, lon rounded): one turn per junction
    self.exit_dist = 0.0

  def scale_for(self, side: int) -> float:
    """the radius scale for a turn to this side (-1 left): Corner Radius, or the lefts' own when it is set"""
    return self.radius_scale_left if side < 0 and self.radius_scale_left is not None else self.radius_scale

  def update(self, desired_curvature: float, junction, junction_age: float, yaw_rate: float | None, v_ego: float,
             lat_active: bool, dt: float = DT_CTRL, queue_hold: bool = False, blinker: int = 0,
             steering_pressed: bool = False, steering_torque: float = 0.0) -> float:
    """desired_curvature: the request (1/m, positive right); junction: fmTurnPlan.junction or None; junction_age: s since
    it was received; yaw_rate: rad/s, positive right (deviceMotion), or None; queue_hold: Queue Guard is holding a turn
    (modelDataV2SP.fmQueueHold / fmQueueStraight): nothing is added and nothing starts while it holds; blinker: +1 right,
    -1 left, 0 off (the exit settle lets go when it shows the other way); steering_pressed / steering_torque (+ left):
    the driver steering against the turn ends it."""
    self.frame += 1
    if self.frame % PARAMS_PERIOD_FRAMES == 0:
      self.read_params()
    self.added, self.target, self.handback = 0.0, 0.0, 1.0
    self.entry_by_distance = False
    if not self.enabled:
      self._reset()
      self.adj = 0.0
      return desired_curvature
    yaw_ok = yaw_rate is not None and math.isfinite(yaw_rate)
    turned = math.degrees(yaw_rate) * dt if yaw_ok else 0.0
    if len(self.yaw_hist) == self.yaw_hist.maxlen:
      self.yaw_sum -= self.yaw_hist[0]
    self.yaw_hist.append(turned)
    self.yaw_sum += turned
    if not lat_active:
      self._reset()
      self.adj = 0.0
      return desired_curvature
    k_now = yaw_rate / max(v_ego, 1.0) if yaw_ok else 0.0
    raw = self._update(desired_curvature, junction, junction_age, yaw_rate, v_ego, dt, queue_hold, blinker,
                       steering_pressed, steering_torque, k_now)
    self.radius_scale_in_use = self.scale_for(self.side) if self.state in (ARMED, ACTIVE) else self.radius_scale
    goal = raw - desired_curvature
    if self.state != EXIT:          # the strength slider scales what is added toward the turn (not the exit settle)
      goal *= self.strength
    step = (goal - self.adj) * min(dt / ADJ_TAU, 1.0)
    rate = adj_rate(v_ego, self.steer_ratio, self.wheelbase)
    if self.fast_out:
      rate = math.radians(ADJ_RATE_MAX) / (self.steer_ratio * self.wheelbase) if goal == 0.0 else rate
      self.fast_out = goal == 0.0
    self.adj += min(max(step, -rate * dt), rate * dt)
    if abs(self.adj) < 1e-6 and goal == 0.0:
      self.adj = 0.0
      self.fast_out = False
    self.added = self.adj
    return desired_curvature + self.adj

  def _update(self, desired_curvature, junction, junction_age, yaw_rate, v_ego, dt, queue_hold, blinker=0,
              steering_pressed=False, steering_torque=0.0, k_now=0.0) -> float:
    """the unsmoothed request: what the profile / the exit settle would make of it this frame"""
    turned = math.degrees(yaw_rate) * dt if yaw_rate is not None and math.isfinite(yaw_rate) else 0.0

    # the driver steering against the turn (torque + left, side + right): his, for the rest of this junction
    against = steering_pressed and self.side != 0 and self.side * steering_torque > 0.0
    self.against_t = self.against_t + dt if against else 0.0
    if self.state in (ARMED, ACTIVE, EXIT) and self.against_t >= OVERRIDE_TIME:
      self._finish()
      self.fast_out = True
      return desired_curvature

    if self.state == EXIT:
      self.exit_dist += max(v_ego, 0.0) * dt
      away = -self.side * desired_curvature
      # the next turn the other way is not "keeping on turning": let go for it (Dec 19, 000001b1 --0 +41..+44.5 s: after
      # the left onto Buckingham the settle held the right onto Regency at 0.009 while the model asked 0.05, blinker on)
      next_turn = blinker == -self.side or self._junction_ahead(junction, junction_age, -self.side, v_ego)
      if self.exit_dist > EXIT_DIST or v_ego > MAX_SPEED or queue_hold or next_turn:
        self._finish()
        if not next_turn:
          return desired_curvature
        # fall through: the next junction may arm in this same frame
      elif away > EXIT_MARGIN:
        return -self.side * EXIT_MARGIN
      else:
        return desired_curvature

    if self.state in (OFF, DONE):
      j_ok = junction is not None and junction_age < JUNCTION_MAX_AGE and junction.valid and junction.pathValid
      key = (round(junction.latitude, 4), round(junction.longitude, 4)) if j_ok else None
      if self.state == DONE and key == self.key:
        return desired_curvature  # this junction's turn is done
      side = FJ.side_of(junction.turnAngle) if j_ok else 0
      if j_ok and side != 0 and 0.0 < junction.distance < ARM_DIST and v_ego < MAX_SPEED and junction.pathRadius > 0:
        if side * self.yaw_sum >= LATE_DEG and side * k_now >= LATE_K:   # learned mid-turn: not this feature's turn
          self._reset()
          self.state, self.key = DONE, key
          return desired_curvature
        self._reset()
        self.state, self.side, self.key = ARMED, side, key
        self.radius_map = float(junction.pathRadius)
        self.radius = self.radius_map * self.scale_for(side)   # x 1.0 by default: the map's radius
        self.psi_total = self.end_share * abs(float(junction.turnAngle))  # 0.9 (SHRINK) by default
        self.psi_c = clothoid_angle_deg(self.radius, float(junction.vTurn), self.wheelbase, self.steer_ratio)
        # how far it may run: from the map's own radius, whatever the scale (the timing as it was)
        psi_c_map = clothoid_angle_deg(self.radius_map, float(junction.vTurn), self.wheelbase, self.steer_ratio)
        arc = self.radius_map * math.radians(max(self.psi_total - 2.0 * psi_c_map, 0.0))
        clothoids = 2.0 * 2.0 * self.radius_map * math.radians(psi_c_map)   # Lc = 2 R psi_c, one in and one out
        self.max_dist = min(MAX_DIST, arc + clothoids + DIST_MARGIN)
        self.x_in = turn_in_x(junction)
        self.d_in = float(junction.distance) - max(v_ego, 0.0) * junction_age + self.x_in if self.x_in is not None \
          else math.inf
        self.service = str(getattr(junction, "osmClassOut", "") or "") == "service"
      else:
        if self.state == DONE and key is not None and key != self.key:
          self._reset()
        return desired_curvature

    self.psi += self.side * turned
    self._track_turn_in(junction, junction_age, v_ego, dt)
    by_distance = self.blinker_start and blinker == self.side and self.x_in is not None and not self.service
    toward = self.side * desired_curvature
    if queue_hold:  # waiting behind a car: the turn is Queue Guard's to hold (heading still counts)
      self.weight = 0.0
      return desired_curvature
    if self.state == ARMED:
      self.timer += dt
      if v_ego < START_MIN_SPEED:
        self.psi = 0.0  # stopped at the corner: heading turned counts from moving off
        self.timer = 0.0
      if self.psi <= -WRONG_WAY_DEG or self.timer > ARM_TIMEOUT or v_ego > MAX_SPEED:
        self._finish()
        return desired_curvature
      self.psi_min = min(self.psi_min, self.psi)
      # (the start share is of the map's own curve: the radius scale only shapes the profile, not when it starts)
      if v_ego > START_MIN_SPEED and (self.psi - self.psi_min >= START_DEG or toward >= START_SHARE / self.radius_map or
                                      (by_distance and self.d_in <= 0.0)):
        self.state = ACTIVE
        self.dist = 0.0
        # the ramp in sized to the speed the truck turns at, not only the predicted one: faster = a longer clothoid
        self.psi_c = max(self.psi_c, clothoid_angle_deg(self.radius, v_ego, self.wheelbase, self.steer_ratio))
        # a swing-out the other way before the turn: the turn needs that much more, counted from here
        self.psi_total += max(-self.psi, 0.0)
        self.psi = 0.0
        self.psi_peak = 0.0
      else:
        return desired_curvature

    # ACTIVE
    self.dist += max(v_ego, 0.0) * dt
    ending = self.psi >= self.psi_total or self.dist > self.max_dist or v_ego > MAX_SPEED or self.psi <= -WRONG_WAY_DEG
    self.weight = max(self.weight - dt / FADE_TIME, 0.0) if ending else min(self.weight + dt / FADE_TIME, 1.0)
    if ending and self.weight <= 0.0:
      turned_out = self.psi >= self.psi_total  # ended on heading: lined up with the new road
      side, key = self.side, self.key
      self._finish()
      if turned_out and self.exit_on:
        self.state, self.side, self.key, self.exit_dist = EXIT, side, key, 0.0
      return desired_curvature
    k_ff = profile(self.psi, self.psi_total, self.psi_c, self.radius)
    if by_distance and self.psi < self.psi_c and not ending:   # the entry, laid out by distance past the turn-in point
      k_dist = entry_curvature(-self.d_in, self.radius, self.psi_c)
      if k_dist > k_ff:
        k_ff, self.entry_by_distance = k_dist, True
    k_ff = min(k_ff, self.a_lat_cap / max(v_ego, 1.0) ** 2)
    self.target = self.side * k_ff
    goal = self.weight * k_ff
    self.psi_peak = max(self.psi_peak, self.psi)
    self.handback = handback_weight(self.psi_peak, self.handback_start, self.handback_width)
    if toward >= goal:
      return desired_curvature
    new = toward + (min(goal, 1.0 / self.radius) - toward) * self.handback
    return self.side * new

  def _track_turn_in(self, junction, junction_age: float, v_ego: float, dt: float) -> None:
    """m to the turn-in point: from this junction's distance while it is more than TRUST_DIST out, else dead-reckoned"""
    if self.x_in is None:
      return
    fresh = junction is not None and junction_age < JUNCTION_MAX_AGE and junction.valid and junction.pathValid and \
      (round(junction.latitude, 4), round(junction.longitude, 4)) == self.key and junction.distance > TRUST_DIST
    if fresh:
      self.d_in = float(junction.distance) - max(v_ego, 0.0) * junction_age + self.x_in
    else:
      self.d_in -= max(v_ego, 0.0) * dt

  def _junction_ahead(self, junction, junction_age: float, side: int, v_ego: float) -> bool:
    """a junction that would arm now, turning to this side, and not the one just finished"""
    j_ok = junction is not None and junction_age < JUNCTION_MAX_AGE and junction.valid and junction.pathValid
    if not j_ok or FJ.side_of(junction.turnAngle) != side or not (0.0 < junction.distance < ARM_DIST) or v_ego >= MAX_SPEED:
      return False
    return (round(junction.latitude, 4), round(junction.longitude, 4)) != self.key

  def _finish(self) -> None:
    key = self.key
    self._reset()
    self.state, self.key = DONE, key   # the adjustment (self.adj) eases out from where it is
