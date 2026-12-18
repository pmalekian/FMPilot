"""FM Pilot Keep Right (FM_KeepRight) and Parked Car Room (FM_ParkedCarRoom), both off by default.

On unmarked two-way residential streets, where to sit across the road. Dec 18 loop near Frankie's house (routes
0000019c Crumbly Cheddar, 0000019d OPM16D, 0000019e driven by hand): every street is two-way, unmarked, no lane tags.
By hand he keeps the truck's centre d = -0.60 + 0.409 W metres from the right road edge (W = road width from the comma
model's two road edges; corr 0.77 over the loop's streets), about a third of the way across (d/W 0.34): ~1 m of side
clearance in the right half. openpilot ran at d/W 0.26-0.49, up to the middle of the road: Blendful centres between the
model's two lane lines, which on an unmarked street sit near the curbs, so its "lane centre" is the road's centre; AP Lane
Centering needs real lines and was active only on short stretches.

Keep Right (math):
  - Active when the map says two-way with no lane tags or one lane our way (fmTurnPlan, matched), the comma model sees no
    real ego lane lines (both line probabilities under LINE_PROB, or a "lane" as wide as the road), both road edges are
    seen with a width in [W_MIN, W_MAX], under MAX_SPEED, no blinker, no turn desire, Junction Turn not turning, and the
    driver isn't steering. In and out over FADE_TIME; it needs ARM_TIME of all that first.
  - Target, in the model frame (y positive right, metres): target_y(x) = edge_R(x) - d*, d* = clip(D0 + DW W, D_MIN,
    W / 2) (never left of the road's centre line; never closer than D_MIN, the truck's half width + 0.5 m, to the edge).
  - Correction curvature, the way Blendful fits one: e(x) = clip(target_y(x) - plan_y(x), +-E_MAX) over the window
    x in [0.5 L, 1.5 L], L = max(1.5 v, 10 m); dk = 2 sum(e x^2) / sum(x^4), clipped to +-DK_MAX and low-passed (TAU).
  - Blendful's own push (modelDataV2SP.blendfulCurvature, the road-centre target on these streets) is taken out while
    Keep Right is active, so the two don't fight.

Parked Car Room (needs Keep Right on): a stopped object (Rivian camera, |speed| < OBJ_STILL) ahead on the right, within
OBJ_AHEAD, inside the road (lateral < W - d*... and > 0.5 m): over x in [obj - BEFORE, obj + AFTER] the target is moved
left so the truck's right side passes CLEARANCE from the object's near side (object lateral - OBJ_HALF): target_y(x) <=
lat - OBJ_HALF - CLEARANCE - HALF_WIDTH. Never left of the road's centre line; nothing moves left while Rivian's camera
sees oncoming traffic (speed < -ONCOMING) within ONCOMING_DIST (the driver decides then). Dec 18 --1 bookmark: Rivian saw
the parked pickup 28 -> 5 m ahead, 3-5 m right, while the comma's road edge ran through it and its path moved toward it.

Logged in carControlSP.fmKeepRight. FM Pilot original (Dec 18, 2026).
"""
import numpy as np

from openpilot.common.realtime import DT_CTRL

PARAM_KEEP_RIGHT = "FM_KeepRight"
PARAM_PARKED = "FM_ParkedCarRoom"
D0, DW = -0.60, 0.409      # m: his fit, d = D0 + DW W
HALF_WIDTH = 1.04          # m, R1S body half width (mirrors folded in)
D_MIN = HALF_WIDTH + 0.5   # m from the right edge at least
W_MIN, W_MAX = 5.0, 10.0   # m road width it acts on
LINE_PROB = 0.45           # comma lane line probability: below = no real line
LANE_AS_ROAD = 0.8         # a "lane" (between the two lines) this share of the road width is the road, not a lane
MAX_SPEED = 15.0           # m/s (~34 mph)
LOOKAHEAD_T, LOOKAHEAD_MIN = 2.0, 10.0   # s, m (2 s: smoother than Blendful's 1.5 s, no overshoot in the closed-loop sim)
E_MAX = 1.0                # m
DK_MAX = 0.004             # 1/m
TAU = 0.3                  # s, low-pass on the correction
ARM_TIME = 1.0             # s of all conditions before it starts
FADE_TIME = 0.8            # s
OBJ_STILL = 1.0            # m/s
OBJ_AHEAD = 45.0           # m
OBJ_HALF = 1.0             # m, from the camera's object point to its near side (assumed: point at the centre)
CLEARANCE = 0.6            # m between the truck's side and the parked car
BEFORE, AFTER = 15.0, 6.0  # m of the path around the object that keeps the room
TAPER = 20.0               # m before that over which the room eases in (a lane-offset change, not a swerve)
ONCOMING = 2.0             # m/s toward the truck
ONCOMING_DIST = 60.0       # m
RIGHT_HOLD_DIST = 35.0     # m: a stopped object on the right this close: no correction to the right (Keep Right alone
                           # would have steered toward the Dec 18 parked pickup)
PARAMS_PERIOD_FRAMES = 50


def edge_target(edge_r: np.ndarray, width: np.ndarray) -> np.ndarray:
  """target_y(x) for Keep Right from the right edge and the road width at each x"""
  d_star = np.clip(D0 + DW * width, D_MIN, np.maximum(width / 2.0, D_MIN))
  return edge_r - d_star


def parked_limit(x: np.ndarray, edge_r: np.ndarray, width: np.ndarray, objects, v_ego: float) -> tuple[np.ndarray, float, float]:
  """(the most-right target_y allowed at each x by stopped objects on the right (inf where none), the nearest such object's
  distance, its lateral) from Rivian's objects [(distance, lateral +right, speed)]"""
  limit = np.full_like(x, np.inf)
  near_d, near_lat = -1.0, 0.0
  for dist, lat, speed in objects or []:
    if not (0.0 < dist < OBJ_AHEAD and 0.5 < lat and abs(speed) < OBJ_STILL):
      continue
    e_here = float(np.interp(dist, x, edge_r))
    if lat > e_here + 1.0:      # beyond the right edge: off the road (a driveway, a lawn)
      continue
    # the car sits (e_here - lat) inside the edge; it follows the curb around a bend, so carry that offset along the edge
    # (Dec 18 bookmark: the road bent right past the parked pickup; a fixed lateral let the path swing toward it)
    inside = e_here - lat
    full = edge_r - inside - OBJ_HALF - CLEARANCE - HALF_WIDTH
    m = (x >= dist - BEFORE - TAPER) & (x <= dist + AFTER)
    ease = np.clip((x[m] - (dist - BEFORE - TAPER)) / TAPER, 0.0, 1.0)     # 0 -> 1 over the taper
    free = edge_target(edge_r[m], width[m])                                 # where Keep Right would be without the car
    limit[m] = np.minimum(limit[m], free + ease * np.minimum(full[m] - free, 0.0))
    if near_d < 0 or dist < near_d:
      near_d, near_lat = dist, lat
  centre = edge_r - width / 2.0  # never left of the road's centre line
  return np.maximum(limit, centre), near_d, near_lat


def stopped_on_right(objects, x, edge_r) -> bool:
  """a stopped object ahead on the right, on the road, within RIGHT_HOLD_DIST: Keep Right may then only move left"""
  for dist, lat, speed in objects or []:
    if 0.0 < dist < RIGHT_HOLD_DIST and 0.5 < lat < float(np.interp(dist, x, edge_r)) + 1.0 and abs(speed) < OBJ_STILL:
      return True
  return False


def correction(x: np.ndarray, plan_y: np.ndarray, target: np.ndarray, v_ego: float) -> float:
  look = max(v_ego * LOOKAHEAD_T, LOOKAHEAD_MIN)
  w = (x >= 0.5 * look) & (x <= 1.5 * look)
  if w.sum() < 3:
    return 0.0
  e = np.clip(target[w] - plan_y[w], -E_MAX, E_MAX)
  xx = x[w]
  return float(np.clip(2.0 * np.sum(e * xx ** 2) / np.sum(xx ** 4), -DK_MAX, DK_MAX))


class FmKeepRight:
  def __init__(self, params=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.enabled = self.parked = False
    self.frame = 0
    self.arm = 0.0
    self.weight = 0.0
    self.dk = 0.0
    self.reset_log()
    self.read_params()

  def read_params(self) -> None:
    self.enabled = self.params.get_bool(PARAM_KEEP_RIGHT)
    self.parked = self.enabled and self.params.get_bool(PARAM_PARKED)

  def reset_log(self) -> None:
    self.active = False
    self.reason = 0            # why not: 0 active, 1 off, 2 map, 3 lines, 4 edges/width, 5 speed, 6 blinker/turn, 7 driver
    self.width = 0.0
    self.d_now = 0.0
    self.d_star = 0.0
    self.added = 0.0
    self.blendful_removed = 0.0
    self.obj_dist, self.obj_lat = -1.0, 0.0
    self.room = False

  def update(self, desired_curvature: float, model_v2, map_two_way_unlaned: bool, blendful_curvature: float, objects,
             v_ego: float, blinker: bool, turning: bool, driver_steering: bool, lat_active: bool, dt: float = DT_CTRL) -> float:
    """desired_curvature: the request (1/m, positive right); model_v2: modelV2 (roadEdges, laneLines, laneLineProbs,
    position); map_two_way_unlaned: fmTurnPlan matched, two-way, lanes untagged or one our way; blendful_curvature:
    modelDataV2SP.blendfulCurvature; objects: Rivian camera objects [(distance, lateral +right, speed)] or None."""
    self.frame += 1
    if self.frame % PARAMS_PERIOD_FRAMES == 0:
      self.read_params()
    self.reset_log()
    reason = 0
    x = plan_y = edge_r = edge_l = None
    if not self.enabled or not lat_active:
      reason = 1
    elif not map_two_way_unlaned:
      reason = 2
    else:
      try:
        x = np.asarray(model_v2.position.x, dtype=float)
        plan_y = np.asarray(model_v2.position.y, dtype=float)
        ex = np.asarray(model_v2.roadEdges[1].x, dtype=float)
        edge_r = np.interp(x, ex, np.asarray(model_v2.roadEdges[1].y, dtype=float))
        edge_l = np.interp(x, np.asarray(model_v2.roadEdges[0].x, dtype=float), np.asarray(model_v2.roadEdges[0].y, dtype=float))
        probs = list(model_v2.laneLineProbs)
        lines = model_v2.laneLines
        lane_w = float(lines[2].y[0] - lines[1].y[0]) if len(lines) > 2 else 0.0
      except (AttributeError, IndexError, TypeError, ValueError):
        x = None
      if x is None or len(x) < 5:
        reason = 4
      else:
        width = edge_r - edge_l
        w0 = float(width[0])
        self.width, self.d_now = w0, float(edge_r[0])
        real_lines = len(probs) > 2 and probs[1] > LINE_PROB and probs[2] > LINE_PROB and lane_w < LANE_AS_ROAD * w0
        if real_lines:
          reason = 3
        elif not (W_MIN <= w0 <= W_MAX):
          reason = 4
        elif v_ego > MAX_SPEED:
          reason = 5
        elif blinker or turning:
          reason = 6
        elif driver_steering:
          reason = 7
    self.reason = reason
    ok = reason == 0
    self.arm = self.arm + dt if ok else 0.0
    target_w = 1.0 if ok and self.arm >= ARM_TIME else 0.0
    self.weight = min(max(target_w, self.weight - dt / FADE_TIME), self.weight + dt / FADE_TIME)
    if x is not None and edge_r is not None and target_w > 0.0:
      width = edge_r - edge_l
      target = edge_target(edge_r, width)
      self.d_star = float(np.clip(D0 + DW * width[0], D_MIN, max(width[0] / 2.0, D_MIN)))
      if self.parked:
        oncoming = any(o[2] < -ONCOMING and 0.0 < o[0] < ONCOMING_DIST for o in (objects or []))
        limit, self.obj_dist, self.obj_lat = parked_limit(x, edge_r, width, objects, v_ego)
        if not oncoming and np.isfinite(limit).any():
          target = np.minimum(target, limit)
          self.room = bool(np.any(limit < edge_target(edge_r, width)))
      raw = correction(x, plan_y, target, v_ego)
      if stopped_on_right(objects, x, edge_r):
        raw = min(raw, 0.0)
        self.room = self.room or raw < 0.0
      if raw < 0.0 and edge_r[0] >= width[0] / 2.0:   # already on the centre line: no further left
        raw = 0.0
    else:
      raw = 0.0
    self.dk += (raw - self.dk) * min(dt / TAU, 1.0)
    if self.weight <= 0.0:
      self.dk = 0.0
      return desired_curvature
    self.active = True
    self.blendful_removed = self.weight * blendful_curvature
    self.added = self.weight * self.dk
    return desired_curvature - self.blendful_removed + self.added
