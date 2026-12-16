import math
from dataclasses import dataclass, field

import numpy as np

from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.ldw import CAMERA_OFFSET
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.fm_lane_guard_ultrasonic import BLIND_ROOM, OBJECT_MARGIN

LaneChangeState = log.LaneChangeState

# Adds a small curvature on top of the model's so the body stays inside the lane lines and never crosses a road edge.
# It stays at zero while the model's planned path keeps a margin from them.
#
# EVPilot's Lane Guard (Gerrylum / Gerry, evpilotgo/openpilot 8176b9ba44, a050091671, 0e336d71e9; MIT) with FM Pilot's
# Watch the Side Sensors (319a9594d3), ported to AdventurePilot from FM Pilot c6f282951 (LaneGuardEnabled, off by default).
# FM Pilot, AdventurePilot port: centering-aware. Lane Guard checks the model's planned path (modelV2.position), which
# neither centering moves: AdventurePilot's Lane Centering adds its correction in controlsd, and Blendful adds its own to
# the model's curvature request only. Adding Lane Guard's push on top of a centering push the same way sums the two (and
# in a closed-loop simulation the sum ping-pongs across the lane). So Lane Guard is told the centering's correction
# (LaneGuard.update's `centering`) and checks its LANE-LINE gaps on the path that correction steers to: the plan moved by
# centering * x^2 / 2 at each checked point x, the same pure-pursuit geometry it turns its own push into curvature with.
# - centering pushing away from the line: the line push shrinks by exactly that much, so line push + centering = the
#   larger of the two, never the sum;
# - centering pushing toward the line (e.g. a lane offset into Lane Guard's margin): Lane Guard holds the corrected path
#   at its margin instead of fighting it on top (net = Lane Guard's own push), continuous at the margin;
# - road-edge and side-sensor gaps are never moved: those pushes are kept in full.
# With no centering correction (0) the output is EVPilot's exactly.

MARGIN = 0.15  # m, gap to keep between the body and a road edge
LOOKAHEAD_T = (1.0, 1.5, 2.0)  # s, points of the plan that are checked, closer ones oscillate with the steering lag
MIN_LOOKAHEAD_DIST = 10.0  # m
MIN_SPEED = 8.0  # m/s
MIN_LINE_PROB, MIN_LINE_PROB_KEEP = 0.7, 0.6  # a line is trusted above the first, and stays trusted down to the second
MAX_LINE_STD = 0.3  # m
MAX_EDGE_STD = 1.0  # m
MAX_EDGE_T = 1.5  # s, the edge 2 s ahead often runs straight on past a junction the model turns into
MIN_LANE_WIDTH = 2.0  # m, narrower is a misdetection
MAX_LANE_WIDTH = 4.5  # m, wider is a missing center line, a merge, an exit or a shoulder: only the curb line is guarded
LANE_CHANGE_COOLDOWN = 1.0  # s, lines are unguarded this long after a lane change or the blinker
MIN_CURVE = 1 / 2000.  # 1/m, lines are guarded in curves, where the model cuts them
LANE_CURVE_T = 2.5  # s, how far ahead the lane curvature is measured


@dataclass(frozen=True)
class Tune:
  half_width: float = 1.921 / 2  # m, Model Y body without mirrors
  max_lat_accel: float = 1.0  # m/s^2
  max_lat_jerk: float = 4.0  # m/s^3
  target_tau: float = 0.0  # s, low-pass on the target, 0 is off
  line_margin: float = MARGIN  # m, gap to keep from a lane line
  # On straights the model leaves the lane on purpose, to pass parked cars or make room in a bike lane, so lines are only
  # guarded in curves. Above this speed those are rare and lines are guarded on straights too.
  straight_min_speed: float = math.inf


STOCK = Tune()
TUNES = {
  # R1T/R1S body is 2.014 m. Gentle and low-passed: on route 00000014 74 noticeable nudges became 21, p95 lateral jerk
  # 4 -> 0.5 m/s^3. The model holds the truck 10-35 cm right of center, so lines are guarded on straights above 35 mph.
  "rivian": Tune(half_width=2.014 / 2, max_lat_accel=0.4, max_lat_jerk=0.8, target_tau=0.5, line_margin=0.25, straight_min_speed=15.6),
}


def get_lane_curvature(v_ego, lines):
  # curvature of the mean of the lines, positive to the right like desiredCurvature
  xs = np.linspace(5.0, max(30.0, LANE_CURVE_T * v_ego), 10)
  center = np.mean([np.interp(xs, x, y) for x, y in lines], axis=0)
  return 2 * np.polyfit(xs, center, 2)[0]


LINE, EDGE = "line", "edge"
OBJECT = "object"  # FM Pilot: something the side ultrasonics see beside the body (fm_lane_guard_ultrasonic.py)


def _push_of(gap, margin, shift=0.0):
  # closer than the margin pushes away, and the part over the line counts twice
  if not shift:
    return max(margin - gap, 0.0) + max(-gap, 0.0)
  # FM Pilot (AP port): shift (m) is how far the centering moves the path toward this line (negative: away). The push is
  # continued linearly past the margin and moved by it, so push - shift (in curvature: Lane Guard's push less the
  # centering's) stays EVPilot's push wherever this push is on; the "counts twice" part stays the plan's own crossing.
  return max(margin - gap + max(-gap, 0.0) + shift, 0.0)


def _push(gaps):
  return max((_push_of(gap, margin, *rest[1:]) for gap, margin, *rest in gaps), default=0.0)


def _strongest(gaps):
  # what the strongest push on one side is away from, a lane line or a road edge
  return max(gaps, key=lambda g: _push_of(g[0], g[1], *g[3:]))[2] if _push(gaps) > 0.0 else None


def _room(line_gap, edge_gap, tune):
  # FM Pilot: how far the body can move toward this side before Lane Guard's own margins (m); BLIND_ROOM when unseen
  rooms = ([line_gap - tune.line_margin] if line_gap is not None else []) + ([edge_gap - MARGIN] if edge_gap is not None else [])
  return max(min(rooms), 0.0) if rooms else BLIND_ROOM


def _object_gaps(objects, refs, now, x, car_y):
  # FM Pilot: the ultrasonic gaps (measured now, beside the body) at plan point x. Each object is taken to run along its
  # side's reference (trusted line, else edge, else the plan itself), so the gap grows as the plan moves away from it.
  car_y0, ref0 = now
  out = []
  for i, (gap, ref) in enumerate(zip(objects, refs, strict=True)):
    if gap is None:
      out.append(None)
      continue
    right = (car_y - car_y0) - ((np.interp(x, *ref) - ref0[i]) if ref is not None else (car_y - car_y0))
    out.append(gap + right if i == 0 else gap - right)
  return out


def _toward_object(gaps, obj_gap):
  # FM Pilot: the other side's pushes never move the body toward a guarded object: a line's not at all inside
  # OBJECT_MARGIN, an edge's only to within MARGIN of it
  rooms = {LINE: max(obj_gap - OBJECT_MARGIN, 0.0), EDGE: max(obj_gap - MARGIN, 0.0)}
  return [(max(g, m - rooms[k]), m, k, *rest) for g, m, k, *rest in gaps]


@dataclass
class GuardInfo:
  # what lane guard is looking at, for the opview app. Gaps are body to the nearest guarded line or edge on that side over
  # the checked points (m, negative is over it), 0 when nothing is guarded on that side.
  left_line: bool = False
  right_line: bool = False
  left_edge: bool = False
  right_edge: bool = False
  left_gap: float = 0.0
  right_gap: float = 0.0
  source: str | None = None  # LINE or EDGE (or FM's OBJECT): what the push is away from
  left_object: float = 0.0  # FM Pilot: m, body to what the side ultrasonics see, 0 when nothing is guarded
  right_object: float = 0.0


def get_lane_guard_curvature(v_ego, path_x, path_y, left, right, left_edge, right_edge, left_hand_traffic=False, tune=STOCK,
                             info: GuardInfo | None = None, objects=(None, None), centering=0.0):
  # left, right, left_edge, right_edge are (x, y), or None when not trusted. Without the curb line (right, left in
  # left-hand traffic) the other one is often only the imagined middle of the road, so lines need the curb line.
  # info, when given, is filled in with what was guarded and what the push is away from.
  # centering: FM Pilot (AP port), 1/m the centering adds this frame: the lane-line gaps are taken on the plan moved by it.
  curb = left if left_hand_traffic else right
  lines = [line for line in (left, right) if line is not None]
  guard_lines = curb is not None and (v_ego > tune.straight_min_speed or abs(get_lane_curvature(v_ego, lines)) > MIN_CURVE)

  curvature = 0.0
  left_gaps: list[float] = []
  right_gaps: list[float] = []
  has_objects = objects[0] is not None or objects[1] is not None
  if has_objects:  # FM Pilot: what each side's object runs along, and where the body and those are now
    refs = (left if left is not None else left_edge, right if right is not None else right_edge)
    now = (path_y[0] - CAMERA_OFFSET, [float(np.interp(0.0, *r)) if r is not None else 0.0 for r in refs])
  for t in LOOKAHEAD_T:
    x = np.interp(t, ModelConstants.T_IDXS, path_x)
    car_y = np.interp(t, ModelConstants.T_IDXS, path_y) - CAMERA_OFFSET
    body_left, body_right = car_y - tune.half_width, car_y + tune.half_width
    y = {k: np.interp(x, *v) for k, v in (("left", left), ("right", right), ("left_edge", left_edge), ("right_edge", right_edge)) if v is not None}

    # (gap, margin) to everything guarded on each side
    near = t <= MAX_EDGE_T
    lefts = [(body_left - y["left_edge"], MARGIN, EDGE)] if "left_edge" in y and near else []
    rights = [(y["right_edge"] - body_right, MARGIN, EDGE)] if "right_edge" in y and near else []
    if guard_lines:
      lane_width = y["right"] - y["left"] if "left" in y and "right" in y else None
      if lane_width is None or lane_width >= MIN_LANE_WIDTH:
        wide = lane_width is not None and lane_width >= MAX_LANE_WIDTH  # the far line is often the other road edge
        if "left" in y and (left_hand_traffic or not wide):
          lefts.append((body_left - y["left"], tune.line_margin, LINE))
        if "right" in y and (not left_hand_traffic or not wide):
          rights.append((y["right"] - body_right, tune.line_margin, LINE))

    if info is not None:
      left_gaps += [g[0] for g in lefts]
      right_gaps += [g[0] for g in rights]
      info.left_line |= any(g[2] == LINE for g in lefts)
      info.right_line |= any(g[2] == LINE for g in rights)
      info.left_edge |= any(g[2] == EDGE for g in lefts)
      info.right_edge |= any(g[2] == EDGE for g in rights)

    # FM Pilot (AP port): the lane-line pushes on the path the centering steers to (it moves the path by
    # centering * x^2 / 2 here, + right); edges and objects unmoved
    if centering:
      shift = centering * max(x, MIN_LOOKAHEAD_DIST) ** 2 / 2
      lefts = [(g, m, k, -shift) if k == LINE else (g, m, k) for g, m, k in lefts]
      rights = [(g, m, k, shift) if k == LINE else (g, m, k) for g, m, k in rights]

    # FM Pilot Lane Guard: Watch the Side Sensors: objects (left, right) are body-to-object gaps (m) from the side
    # ultrasonics, or None. Guarded like an edge with OBJECT_MARGIN; the push is capped by the room on the other side,
    # and the other side's pushes don't move the body toward the object (_toward_object).
    if has_objects:
      obj_left, obj_right = _object_gaps(objects, refs, now, x, car_y)
      room_left = _room(body_left - y["left"] if "left" in y else None, body_left - y["left_edge"] if "left_edge" in y else None, tune)
      room_right = _room(y["right"] - body_right if "right" in y else None,
                         y["right_edge"] - body_right if "right_edge" in y else None, tune)
      if obj_left is not None:
        rights = _toward_object(rights, obj_left)
      if obj_right is not None:
        lefts = _toward_object(lefts, obj_right)
      if near and obj_left is not None:
        lefts.append((max(obj_left, OBJECT_MARGIN - room_right), OBJECT_MARGIN, OBJECT))
      if near and obj_right is not None:
        rights.append((max(obj_right, OBJECT_MARGIN - room_left), OBJECT_MARGIN, OBJECT))

    # pure pursuit: the curvature that moves the path by the push at distance x
    point = 2 / max(x, MIN_LOOKAHEAD_DIST) ** 2 * (_push(lefts) - _push(rights))
    if abs(point) > abs(curvature):
      curvature = point
      if info is not None:
        info.source = _strongest(lefts if point > 0.0 else rights)

  if info is not None:
    info.left_gap = float(min(left_gaps, default=0.0))
    info.right_gap = float(min(right_gaps, default=0.0))
    info.left_object = float(objects[0]) if objects[0] is not None else 0.0
    info.right_object = float(objects[1]) if objects[1] is not None else 0.0
  max_curvature = tune.max_lat_accel / max(v_ego, MIN_SPEED) ** 2
  return float(np.clip(curvature, -max_curvature, max_curvature))


CURVATURE_EPS = 1e-9  # 1/m, a 1000 km radius: below this lane guard is doing nothing


# why lane guard is not guarding right now, for the opview app (LaneGuardState.PausedReason in custom.capnp)
PAUSED_NONE, PAUSED_DRIVER, PAUSED_LANE_CHANGE, PAUSED_SLOW = "none", "driverSteering", "laneChange", "slow"


@dataclass
class LaneGuardStatus:
  # one controlsd frame of lane guard, published in carControlSP.laneGuard
  active: bool = False  # guarding: openpilot steering, the driver not, fast enough
  paused: str = PAUSED_NONE  # set while openpilot steers but lane guard does not, or guards only the road edges
  curvature: float = 0.0  # 1/m added to the model's, positive pushes right (away from the left)
  info: GuardInfo = field(default_factory=GuardInfo)
  centering_cut: float = 0.0  # FM Pilot (AP port): 1/m, target without the centering minus with it (0 without centering)


class LaneGuard:
  def __init__(self, tune=STOCK, dt=DT_CTRL):
    self.tune, self.dt = tune, dt
    self.target = self.curvature = self.lane_change_timer = 0.0
    self.line_valid = [False, False]  # left, right
    self.status = LaneGuardStatus()

  def update(self, v_ego, model_v2, active, blinker=False, left_hand_traffic=False, driver_steering=False, objects=(None, None),
             centering=0.0):
    # active: openpilot is steering with lane guard on. driver_steering pauses it like active=False, but is reported as a pause.
    # a blinker means the driver is about to leave the lane, also below the lane change speed. Road edges stay guarded.
    # objects: FM Pilot's side-ultrasonic gaps (left, right) or None, paused with the lines.
    # centering: FM Pilot (AP port), 1/m the centering (AP Lane Centering, Blendful) adds on top of the model this frame;
    # the lane-line gaps are checked on the path it steers to (header). 0 = EVPilot's Lane Guard exactly.
    steering = active
    active = active and not driver_steering
    lane_change = blinker or model_v2.meta.laneChangeState != LaneChangeState.off
    self.lane_change_timer = LANE_CHANGE_COOLDOWN if lane_change else max(self.lane_change_timer - self.dt, 0.0)

    lane_lines, road_edges = model_v2.laneLines, model_v2.roadEdges
    full = len(lane_lines) == 4 and len(model_v2.laneLineStds) == 4
    for i, idx in enumerate((1, 2)):
      min_prob = MIN_LINE_PROB_KEEP if self.line_valid[i] else MIN_LINE_PROB
      self.line_valid[i] = self.lane_change_timer == 0.0 and full and \
                           model_v2.laneLineProbs[idx] > min_prob and model_v2.laneLineStds[idx] < MAX_LINE_STD

    target = cut = 0.0
    info = GuardInfo()
    guarding = active and v_ego > MIN_SPEED
    if guarding and full and len(model_v2.position.x) == ModelConstants.IDX_N and \
       len(road_edges) == 2 and len(model_v2.roadEdgeStds) == 2:
      left, right = ((lane_lines[idx].x, lane_lines[idx].y) if self.line_valid[i] else None for i, idx in enumerate((1, 2)))
      left_edge, right_edge = ((e.x, e.y) if std < MAX_EDGE_STD else None for e, std in zip(road_edges, model_v2.roadEdgeStds, strict=True))
      if self.lane_change_timer > 0.0:
        objects = (None, None)
      target = get_lane_guard_curvature(v_ego, model_v2.position.x, model_v2.position.y, left, right, left_edge, right_edge,
                                        left_hand_traffic, self.tune, info, objects, centering)
      if centering:  # logged: what the centering changed
        cut = get_lane_guard_curvature(v_ego, model_v2.position.x, model_v2.position.y, left, right, left_edge, right_edge,
                                       left_hand_traffic, self.tune, None, objects) - target

    if self.tune.target_tau > 0.0:
      self.target += (target - self.target) * min(self.dt / self.tune.target_tau, 1.0)
      # the low-pass only ever approaches zero; snap the tail so it can't decay into ~1e-300 values
      if abs(self.target) < CURVATURE_EPS:
        self.target = 0.0
      target = self.target
    max_change = self.tune.max_lat_jerk / max(v_ego, MIN_SPEED) ** 2 * self.dt
    self.curvature = float(np.clip(target, self.curvature - max_change, self.curvature + max_change))
    if abs(self.curvature) < CURVATURE_EPS:
      self.curvature = 0.0

    if not steering:
      paused = PAUSED_NONE  # openpilot is not steering: nothing to show
    elif driver_steering:
      paused = PAUSED_DRIVER
    elif v_ego <= MIN_SPEED:
      paused = PAUSED_SLOW
    elif self.lane_change_timer > 0.0:
      paused = PAUSED_LANE_CHANGE  # the lines are not guarded, the road edges still are
    else:
      paused = PAUSED_NONE
    # the push ramps out after the target drops: keep saying what it was away from until it is gone
    if info.source is None and self.curvature != 0.0:
      info.source = self.status.info.source
    if self.curvature == 0.0:
      info.source = None
    self.status = LaneGuardStatus(active=guarding, paused=paused, curvature=self.curvature, info=info, centering_cut=cut)
    return self.curvature


_SOURCES = {None: "none", LINE: "laneLine", EDGE: "roadEdge", OBJECT: "ultrasonic"}


def fill_lane_guard_state(out, enabled: bool, status: LaneGuardStatus) -> None:
  # out is a CarControlSP.LaneGuardState builder
  out.enabled = enabled
  out.active = status.active
  out.pausedReason = status.paused
  out.curvature = status.curvature
  out.source = _SOURCES[status.info.source]
  out.leftLineGuarded, out.rightLineGuarded = status.info.left_line, status.info.right_line
  out.leftEdgeGuarded, out.rightEdgeGuarded = status.info.left_edge, status.info.right_edge
  out.leftGap, out.rightGap = status.info.left_gap, status.info.right_gap
  out.leftObjectGap, out.rightObjectGap = status.info.left_object, status.info.right_object
  out.centeringCut = status.centering_cut
