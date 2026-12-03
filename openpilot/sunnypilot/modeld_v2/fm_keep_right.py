"""FM Pilot: Keep Right (FM_KeepRight).

On unmarked two-way streets the model drives a little right of the middle (Dec 1-3, 3.1 km with no lane line and both
road edges sure, nearly all residential: at 0.65 of the edge-to-edge width, p10-p90 0.54-0.71, ~0.9 m right of the
middle of a 6.1 m street). Frankie's rule (Dec 3): use the map's two-way flag and the visible road edges to aim within the
right half of the usable road, with clearance from parked cars and curbs, all the time on those streets, not only after
a turn.

When: fmMap (fm_mapd, OpenStreetMap) says the road is two-way, a residential / unclassified / living street / tertiary
road / unknown road with at most 2 lanes in all (or not mapped); no lane line on either side (the model's near lines
under 30%, and Rivian's camera sees none when it reports); both road edges sure (std 0.6 m or less), 4.5-11 m apart;
7-36 mph; openpilot steering, no turn desire or carry, no lane change, Turn Landing and Settle After Turn not
working; no car in the right blind spot (carState.rightBlindspot); all of that for 1 s.

Where: the middle of the right half of the road between the edges, 6 m ahead (0.75 of the width), but never closer to
the right edge than half the truck plus 0.5 m (1.6 m) and never left of the middle. A side ultrasonic on the right
reading under 1.0 m (a parked car or a curb alongside): no further right than the model's own path. It only ever adds a
pull to the right of the model's path, never to the left (the model may have its own reason to be further right).

Strength: Settle After Turn's (the curvature that moves the truck there within 1.5 s of travel, at least 10 m, x 0.6,
capped at 0.004 1/m; 0.2 m deadband), building and releasing at Blendful's rates; at once to zero when you steer. When
the model's path is more than 0.9 m left of where it aims (the model going around a parked car or something in the
road), it lets go until that is back under 0.6 m.
Logged in fmModel.keepRight*.

FM Pilot's own (Dec 3, 2026); the strength and rates are Settle After Turn's (FM Pilot) and Blendful's (sunnypilot #2073,
Discountchubbs, MIT).
"""
import numpy as np

PARAM = "FM_KeepRight"
DT = 0.05
CLASSES = {"residential", "unclassified", "living_street", "tertiary", "road", ""}
MAX_LANES_TOTAL = 2
MIN_SPEED, MAX_SPEED = 7 * 0.44704, 36 * 0.44704
LINE_MAX_PROB = 0.3
EDGE_MAX_STD = 0.6
WIDTH = (4.5, 11.0)
SEE_X = 6.0
SHARE = 0.75  # middle of the right half
HALF_WIDTH = 1.1  # m: half the R1S with mirrors folded in a little (2.08 m body)
CLEARANCE = 0.5  # m
PARK_MIN = 1.0  # m
ARM_TIME = 1.0  # s
DEADBAND = 0.2
GAIN = 0.6
LOOKAHEAD_TIME = 1.5
MIN_LOOKAHEAD = 10.0
MAX_ERROR = 1.0
MAX_CURVATURE = 0.004
YIELD = (0.6, 0.9)  # m: the model's path this far left of where it aims is the model going around something (a parked
                    # car): let go until it is back under 0.6 m


def _at(xs, ys, x):
  return float(np.interp(x, xs, ys))


class KeepRight:
  def __init__(self):
    self.on_time = 0.0
    self.active = False
    self.curvature = 0.0
    self.offset = 0.0
    self.position = 0.0
    self.yielding = False

  def road_ok(self, map_fresh: bool, two_way: bool, road_class: str, lanes_total: int, service: bool) -> bool:
    return map_fresh and two_way and not service and road_class in CLASSES and lanes_total <= MAX_LANES_TOTAL

  def update(self, enabled: bool, v_ego: float, turning: bool, lane_changing: bool, lat_active: bool, steering_pressed: bool,
             others_busy: bool, road_ok: bool, line_probs, rivian_line: bool, x_idxs, edges_y, edge_stds, plan_x, plan_y,
             park_right: float | None) -> float:
    """Once per model frame: the curvature to add (positive right). line_probs: the 4 lane lines' probabilities;
    rivian_line: Rivian's camera sees a near line; park_right: the closer right side ultrasonic (m), None when not fresh."""
    self.offset = 0.0
    if not enabled:
      self.__init__()
      return 0.0
    v = max(v_ego, 0.0)
    yl, yr = _at(x_idxs, edges_y[0], SEE_X), _at(x_idxs, edges_y[1], SEE_X)
    width = yr - yl
    self.position = float(-yl / width) if width > 0.5 else 0.0
    ok = (road_ok and lat_active and not steering_pressed and not turning and not lane_changing and not others_busy
          and MIN_SPEED <= v <= MAX_SPEED and line_probs[1] < LINE_MAX_PROB and line_probs[2] < LINE_MAX_PROB
          and not rivian_line and edge_stds[0] <= EDGE_MAX_STD and edge_stds[1] <= EDGE_MAX_STD
          and WIDTH[0] <= width <= WIDTH[1] and yl < 0.0 < yr)
    self.on_time = self.on_time + DT if ok else 0.0
    self.active = self.on_time >= ARM_TIME - 1e-9

    target_k = 0.0
    if self.active:
      plan_see = _at(plan_x, plan_y, SEE_X)
      target = min(yl + SHARE * width, yr - HALF_WIDTH - CLEARANCE)
      target = max(target, yl + 0.5 * width)
      if park_right is not None and park_right < PARK_MIN:
        target = min(target, plan_see)
      self.offset = target - plan_see
      if self.offset > YIELD[1]:
        self.yielding = True
      elif self.offset < YIELD[0]:
        self.yielding = False
      error = 0.0 if self.yielding else float(np.clip(self.offset, 0.0, MAX_ERROR))  # only ever to the right of the model's path
      error = max(error - DEADBAND, 0.0)
      lookahead = max(v * LOOKAHEAD_TIME, MIN_LOOKAHEAD)
      target_k = float(np.clip(GAIN * 2.0 * error / lookahead ** 2, 0.0, MAX_CURVATURE))

    v2 = max(v, 1.0) ** 2
    build, release = 0.5 / v2 * DT, 2.0 / v2 * DT
    k = self.curvature
    if steering_pressed:
      k = 0.0
    else:
      rate = build if target_k > k else release
      k += float(np.clip(target_k - k, -rate, rate))
    self.curvature = k
    return k


def keep_right_from_model(kr: KeepRight, enabled: bool, desire, lane_change_state, v_ego: float, sm, model_output: dict,
                          others_busy: bool, carry_sign: int = 0) -> float:
  """modeld_v2's call, once per model frame."""
  import math
  from openpilot.cereal import log
  from openpilot.sunnypilot.modeld_v2.constants import ModelConstants, Plan
  from openpilot.sunnypilot.modeld_v2.fm_turn_landing import map_from_sm, rivian_from_sm
  if not enabled:
    return kr.update(False, v_ego, False, False, False, False, False, False, None, False, None, None, None, None, None, None)
  fresh, m = map_from_sm(sm)
  road_ok = fresh and kr.road_ok(True, bool(m.twoWay), str(m.roadClass), int(m.lanesTotal), bool(m.service))
  turning = desire in (log.Desire.turnLeft, log.Desire.turnRight) or carry_sign != 0
  others_busy = others_busy or bool(getattr(sm['carState'], 'rightBlindspot', False))  # a car alongside on the right
  riv = rivian_from_sm(sm)
  park = None
  seen = getattr(sm, 'seen', None)
  if seen and seen.get('fmCarState', False) and sm.alive['fmCarState'] and sm['fmCarState'].parkFresh:
    park = min(float(sm['fmCarState'].parkFrontRight), float(sm['fmCarState'].parkRearRight))
  lines = model_output['lane_lines_prob'][0, 1::2]
  edges = model_output['road_edges'][0, :, :, 0] if 'road_edges' in model_output else np.zeros((2, len(ModelConstants.X_IDXS)))
  edge_stds = model_output['road_edges_stds'][0, :, 0, 0] if 'road_edges_stds' in model_output else (math.inf, math.inf)
  plan = model_output['plan'][0, :, Plan.POSITION]
  return kr.update(True, v_ego, turning, lane_change_state != log.LaneChangeState.off, bool(sm['carControl'].latActive),
                   bool(sm['carState'].steeringPressed), others_busy, road_ok, lines, riv.any_line,
                   np.asarray(ModelConstants.X_IDXS), edges, edge_stds, plan[:, 0], plan[:, 1], park)
