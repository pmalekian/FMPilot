"""FM Pilot: Turn Landing (FM_TurnLanding).

Turning onto a road with two or more lanes going your way, the model sometimes lands in the wrong one: Dec 1-3, 2026,
3 of 11 openpilot-steered turns onto 2-lane roads (both rights from Schick onto County Farm Road went into the left
lane; the left from North County Farm onto Army Trail went into the right lane; Frankie confirmed all three). His rules
(Dec 3): a right turn ends in the right lane; a left turn ends in the leftmost lane going your way (just past the yellow
line or median), never an oncoming lane and never wide into the middle or right lanes.

How it knows:
  - Which lane: the map (fmMap from fm_mapd, OpenStreetMap) gives the lanes going your way on the road the turn signal
    points at, read while the turn desire is on, before the truck has turned 30 deg. One lane, not mapped, a service
    road, or two or more turn lanes for this turn (then the right lane depends on the one you turned from): nothing.
  - Where the truck is: openpilot's right road edge, once it runs along the truck (its distance at 0 and 6.75 m within
    1 m, std 1.1 m or less: in the Dec 1-3 turns that is the last 10-20 deg of the turn, 1-3 s after its middle), and
    Rivian's windshield camera (fmCarState): a yellow or double line on the left = the leftmost lane of a two-way road;
    a dashed white line on the left = a lane going your way to the left; a dashed white on the right = one to the right.
    Measured that way, the right lane sits ~1.9 m from the edge and the next lane ~4.3 m (2.4 m more; the model's edge
    reads lanes narrow). On Dec 1-3 this tells the 3 wrong landings from the 8 good ones with no false call.

What it does: once the wrong lane holds for 0.3 s, it aims the truck at the right lane: a point LOOK_TIME ahead (15-40 m)
that far in from the right road edge, blended in over 0.5 s in place of the model's request (and Blendful, Settle After
Turn and Keep Right, which would hold the truck in the lane it is in), never more than 1.2 m/s^2 of lateral
acceleration away from the model's own request. It hands back (over 1 s) when the truck is within 0.4 m of the target
lane for 0.3 s; after a left turn also as soon as Rivian's camera shows the yellow line on the left. It stops at once
when you steer while it aims (a press during the turn itself, as you often do at turn-in, doesn't stop it watching,
but it never starts aiming while you press), and on a lane change, openpilot not steering, over 45 mph, a lost edge
(0.5 s), a sure left road edge closer than 1.6 m while aiming left, the edge showing it went more than 1.3 m past the
lane it wanted while aiming left, Rivian's camera showing a double yellow on the right while aiming left (the oncoming
side), or after 6 s. It only starts within 8 s of the truck having turned 30 deg.

Replayed open loop on Dec 1-3 (tools/fm/map_research/replay_landing.py): no aim on the 8 good landings; an aim on all
3 confirmed wrong ones (the Army Trail one ended at once by Frankie's own steering) and on 2 more left turns onto Army
Trail westbound landing in the right lane (Dec 1 18:51, Dec 2 12:19), at most ~0.8 m/s^2 more than the model.

Blind spot (carState.left/rightBlindspot, Rivian's BSM_BlindSpotIndicator via sunnypilot's carstate_ext): a car in the
blind spot on the side it would move to keeps it from starting (it keeps watching), and while aiming lets go over 0.25 s.
It does not see a car further ahead in that lane; you are the check for that.

FM Pilot's own (Dec 3, 2026). Logged in fmModel.landing*.
"""
import math

import numpy as np

PARAM = "FM_TurnLanding"
DT = 0.05  # modeld's frame
ARM_RANGE = 80.0  # m: the mapped road on the turn's side must be this close
PICK_HOLD = 4.0  # s a pick is kept after fmMap stops showing it (the truck turns away from it)
WATCH_TURNED = math.radians(30.0)
WATCH_TIME = 8.0  # s after that to find the lane
AIM_TIME = 6.0  # s at most aiming
MAX_SPEED = 45 * 0.44704  # m/s (the truck is often at 35 mph 3 s after a turn onto a 45 mph road)
EDGE_MAX_STD = 1.1  # m
EDGE_STRAIGHT = 1.0  # m: |edge at 6.75 m - edge at 0| when the edge runs along the truck
EDGE_RANGE = (0.5, 15.0)  # m: a plausible right edge distance
SEE_X = 6.75  # m
CONFIRM = 0.3  # s a verdict must hold
E0 = 1.9  # m: right edge to the truck in the rightmost lane (Dec 1-3 good right turns, settled)
E_PITCH = 2.4  # m: one lane further left in the same measure (Dec 1-3: second lane ~4.3 m)
OK_BAND = 1.1  # m around the target lane that counts as in it
WRONG_MARGIN = 0.2  # m beyond OK_BAND before the edge alone calls it the wrong lane
REACHED = 0.4  # m
LOOK_TIME = 2.5  # s
LOOK = (15.0, 40.0)  # m
MAX_LAT_ACCEL = 1.2  # m/s^2 between the aim and the model's request
AIM_TAU = 0.2  # s, smoothing of the aim
RAMP_IN, RAMP_OUT = 0.5, 1.0  # s
RAMP_OUT_FAST = 0.25  # s: letting go for a car in the blind spot
EDGE_LOST = 0.5  # s
LEFT_EDGE_MIN = 1.6  # m
LEFT_EDGE_MAX_STD = 0.6  # m

# Rivian camera codes (fmCarState, rivian_front_object.dbc)
DASHED, SOLID, DOUBLE = 0, 1, 4
WHITE, YELLOW = 1, 2

# fmModel.LandingState / LandingReason
IDLE, ARMED, WATCHING, AIMING, DONE = range(5)
R_NONE, R_NOMAP, R_LANES, R_DUAL, R_INLANE, R_REACHED, R_HANDS, R_TIMEOUT, R_SPEED, R_YELLOW, R_EDGE, R_OTHER, \
  R_BLINDSPOT = range(13)
UNKNOWN = 255


def _at(xs, ys, x):
  return float(np.interp(x, xs, ys))


class Rivian:
  """What Rivian's windshield camera says about the near lines (fmCarState), with plain names."""
  def __init__(self, fresh=False, left_seen=False, left_type=0, left_color=0, right_seen=False, right_type=0, right_color=0):
    self.fresh = bool(fresh)
    lseen, rseen = self.fresh and bool(left_seen), self.fresh and bool(right_seen)
    self.leftmost = lseen and (left_color == YELLOW or left_type == DOUBLE)  # the left line is the center line
    self.lane_left = lseen and left_color == WHITE and left_type == DASHED  # a lane going our way to the left
    self.lane_right = rseen and right_color == WHITE and right_type == DASHED  # one to the right
    # a double yellow on the right: the oncoming side. Only double: Rivian sometimes reads the right curb line as solid
    # yellow (Dec 2 12:19:58, 12:45:29)
    self.yellow_right = rseen and right_color == YELLOW and right_type == DOUBLE
    self.any_line = lseen or rseen


class Pick:
  def __init__(self, lanes: int, two_way: bool, service: bool, dual: bool):
    self.lanes, self.two_way, self.service, self.dual = lanes, two_way, service, dual


class TurnLanding:
  def __init__(self):
    self.state = IDLE
    self.reason = R_NONE
    self.sign = 0
    self.turned = 0.0
    self.pick: Pick | None = None
    self.pick_age = 0.0
    self.lanes = 0
    self.target = 0  # lane wanted, from the right
    self.lane = -1
    self.edge = 0.0
    self.error = 0.0
    self.timer = 0.0
    self.wrong_t = self.ok_t = self.reach_t = self.lost_t = 0.0
    self.weight = 0.0
    self.aim = 0.0  # 1/m, the aimed curvature
    self.delta = 0.0  # 1/m, what it changed the request by (logged)

  # *** the turn and the map ***
  def _reset(self):
    """A fresh turn; a hand-back still fading keeps fading."""
    weight, aim = self.weight, self.aim
    self.__init__()
    self.weight, self.aim = weight, aim

  def _arm(self, sign):
    self._reset()
    self.state, self.sign = ARMED, sign

  def _done(self, reason):
    self.state, self.reason = DONE, reason

  def _note_pick(self, side_junction, turn_lanes_here: int):
    """side_junction: (valid, distance, lanes_our_way, two_way, service) of fmMap's junction on the turn's side."""
    valid, distance, lanes, two_way, service = side_junction
    if valid and distance <= ARM_RANGE:
      self.pick = Pick(int(lanes), bool(two_way), bool(service), turn_lanes_here != UNKNOWN and turn_lanes_here >= 2)
      self.pick_age = 0.0
    elif self.pick is not None:
      self.pick_age += DT
      if self.pick_age > PICK_HOLD:
        self.pick = None

  def update(self, enabled: bool, turn_sign: int, lane_changing: bool, v_ego: float, truck_curvature: float,
             lat_active: bool, steering_pressed: bool, map_fresh: bool, side_junction, turn_lanes_here: int,
             x_idxs, edges_y, edge_stds, rivian: Rivian, model_curvature: float,
             blindspot: tuple[bool, bool] = (False, False)) -> tuple[float, float]:
    """Once per model frame. side_junction: fmMap's junction toward the turn sign (valid, distance, lanesOurWay, twoWay,
    service); turn_lanes_here: fmMap's turnLanesLeft/Right for that side (255 = not mapped). edges_y: the 2 road edges'
    y at x_idxs (y positive right). blindspot: (left, right) from carState. Returns (aimed curvature, weight): the request becomes
    (1 - weight) * (model + other lane keeping) + weight * aimed."""
    if not enabled:
      self.__init__()
      return 0.0, 0.0
    v = max(v_ego, 0.0)
    # the side it moves to: right after a right turn (from a left lane), left after a left turn
    car_there = bool(blindspot[1] if self.sign > 0 else blindspot[0]) if self.sign != 0 else False
    fast_out = False

    # a new turn desire (or the other way) arms it
    if turn_sign != 0 and (self.state in (IDLE, DONE) and self.weight == 0.0 or turn_sign != self.sign) \
       and not (self.state == DONE and turn_sign == self.sign):
      self._arm(turn_sign)

    if self.state == ARMED:
      if turn_sign == self.sign:
        self.turned += self.sign * truck_curvature * v * DT
        self._note_pick(side_junction if map_fresh else (False, 0.0, 0, True, False), turn_lanes_here if map_fresh else UNKNOWN)
        if self.turned >= WATCH_TURNED:
          p = self.pick
          if p is None or p.service:
            self._done(R_NOMAP)
          elif p.lanes < 2:
            self._done(R_LANES)
          elif p.dual:
            self._done(R_DUAL)
          else:
            self.state, self.lanes, self.timer = WATCHING, p.lanes, 0.0
            self.target = 0 if self.sign > 0 else p.lanes - 1
      elif turn_sign == 0:  # the desire ended before a real turn
        self._reset()

    # what ends watching or aiming
    if self.state in (WATCHING, AIMING):
      self.timer += DT
      if steering_pressed and self.state == AIMING:  # a press while watching is you helping the turn: keep watching
        self._done(R_HANDS)
      elif lane_changing or not lat_active:
        self._done(R_OTHER)
      elif v > MAX_SPEED:
        self._done(R_SPEED)
      elif self.timer > (WATCH_TIME if self.state == WATCHING else AIM_TIME):
        self._done(R_TIMEOUT)

    # where the truck is
    e0, e7 = _at(x_idxs, edges_y[1], 0.0), _at(x_idxs, edges_y[1], SEE_X)
    cue = edge_stds[1] <= EDGE_MAX_STD and abs(e7 - e0) <= EDGE_STRAIGHT and EDGE_RANGE[0] < e7 < EDGE_RANGE[1]
    self.edge = e7 if cue else 0.0
    self.lane = int(np.clip(round((e7 - E0) / E_PITCH), 0, 9)) if cue else -1
    e_target = E0 + self.target * E_PITCH
    self.error = (e7 - e_target) if cue else 0.0  # + : the target is to the right

    if self.state == WATCHING:
      wrong, ok = self._verdict(cue, e7, rivian)
      self.wrong_t = self.wrong_t + DT if wrong and not ok else 0.0
      self.ok_t = self.ok_t + DT if ok and not wrong else 0.0
      if self.ok_t >= CONFIRM - 1e-9:
        self._done(R_INLANE)
      elif self.wrong_t >= CONFIRM - 1e-9 and not steering_pressed:
        if car_there:
          self.reason = R_BLINDSPOT  # waits: still watching
        else:
          self.state, self.timer, self.reason = AIMING, 0.0, R_NONE

    if self.state == AIMING:
      left_sure = edge_stds[0] <= LEFT_EDGE_MAX_STD
      if car_there:
        self._done(R_BLINDSPOT)
        fast_out = True
      elif self.sign < 0 and rivian.yellow_right:
        self._done(R_YELLOW)
      elif self.sign < 0 and rivian.leftmost:
        self._done(R_REACHED)
      elif self.sign < 0 and left_sure and _at(x_idxs, edges_y[0], SEE_X) > -LEFT_EDGE_MIN:
        self._done(R_EDGE)
      elif cue and self.error > OK_BAND + WRONG_MARGIN and self.sign < 0:  # past the lane it wanted (never further left)
        self._done(R_EDGE)
      else:
        self.lost_t = 0.0 if cue else self.lost_t + DT
        if self.sign > 0:  # right turn: at the target or closer to the edge, or Rivian shows the rightmost of two lanes
          there = (cue and self.error <= REACHED) or (rivian.lane_left and not rivian.lane_right and self.lanes == 2)
        else:
          there = cue and abs(self.error) <= REACHED
        self.reach_t = self.reach_t + DT if there else 0.0
        if self.lost_t > EDGE_LOST:
          self._done(R_EDGE)
        elif self.reach_t >= CONFIRM - 1e-9:
          self._done(R_REACHED)
        elif cue:
          look = float(np.clip(v * LOOK_TIME, *LOOK))
          y_t = _at(x_idxs, edges_y[1], look) - e_target
          aim = 2.0 * y_t / look ** 2
          cap = MAX_LAT_ACCEL / max(v, 1.0) ** 2
          aim = float(np.clip(aim, model_curvature - cap, model_curvature + cap))
          self.aim += (aim - self.aim) * DT / (AIM_TAU + DT) if self.weight > 0.0 else aim - self.aim

    # the blend: in while aiming, out otherwise; hands drop it at once
    if steering_pressed:
      self.weight = 0.0
    elif self.state == AIMING:
      self.weight = min(1.0, self.weight + DT / RAMP_IN)
    else:
      self.weight = max(0.0, self.weight - DT / (RAMP_OUT_FAST if fast_out or (car_there and self.weight > 0.0) else RAMP_OUT))
    if self.state == DONE and self.weight == 0.0 and turn_sign == 0:
      self.state, self.sign = IDLE, 0
    self.delta = self.weight * (self.aim - model_curvature)
    return self.aim, self.weight

  def _verdict(self, cue: bool, e7: float, rivian: Rivian) -> tuple[bool, bool]:
    """(wrong lane, right lane) from Rivian's lines first, then the road edge."""
    n = self.lanes
    if self.sign > 0:  # right turn: the rightmost lane
      rightmost_seen = rivian.lane_left and not rivian.lane_right and n == 2
      wrong = rivian.lane_right or (rivian.leftmost and self.pick is not None and self.pick.two_way) or \
              (cue and e7 > E0 + OK_BAND + WRONG_MARGIN and not rightmost_seen)
      ok = rightmost_seen or (cue and e7 <= E0 + OK_BAND and not rivian.lane_right)
    else:  # left turn: the leftmost lane going our way
      e_t = E0 + (n - 1) * E_PITCH
      wrong = rivian.lane_left or (cue and e7 < e_t - OK_BAND - WRONG_MARGIN and not rivian.leftmost)
      ok = rivian.leftmost or (cue and e7 >= e_t - OK_BAND and not rivian.lane_left)
    return wrong, ok


def turn_sign_from(desire, carry_sign: int = 0) -> int:
  from openpilot.cereal import log
  if desire == log.Desire.turnRight:
    return 1
  if desire == log.Desire.turnLeft:
    return -1
  return carry_sign


def rivian_from_sm(sm) -> Rivian:
  seen = getattr(sm, 'seen', None)
  if not seen or not seen.get('fmCarState', False) or not sm.alive['fmCarState']:
    return Rivian()
  f = sm['fmCarState']
  return Rivian(f.rivianLanesFresh, f.rivianLeftSeen, f.rivianLeftType, f.rivianLeftColor,
                f.rivianRightSeen, f.rivianRightType, f.rivianRightColor)


def map_from_sm(sm):
  """(fresh, fmMap) when fm_mapd's message is current and ok."""
  seen = getattr(sm, 'seen', None)
  if not seen or not seen.get('fmMap', False) or not sm.alive['fmMap']:
    return False, None
  m = sm['fmMap']
  return str(m.status) == 'ok', m


def landing_from_model(landing: TurnLanding, enabled: bool, desire, lane_change_state, v_ego: float, sm,
                       model_output: dict, model_curvature: float, carry_sign: int = 0) -> tuple[float, float]:
  """modeld_v2's call, once per model frame: (aimed curvature, weight)."""
  from openpilot.cereal import log
  from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
  if not enabled:
    return landing.update(False, 0, False, v_ego, 0.0, False, False, False, None, UNKNOWN, None, None, None, Rivian(), 0.0)
  sign = turn_sign_from(desire, carry_sign)
  fresh, m = map_from_sm(sm)
  side = (False, 0.0, 0, True, False)
  turn_here = UNKNOWN
  if fresh and sign != 0:
    j = m.right if sign > 0 else m.left
    side = (bool(j.valid), float(j.distance), int(j.lanesOurWay), bool(j.twoWay), str(j.roadClass) == 'service')
    turn_here = int(m.turnLanesRight if sign > 0 else m.turnLanesLeft)
  lines = model_output['lane_lines'][0, :, :, 0]
  edges = model_output['road_edges'][0, :, :, 0] if 'road_edges' in model_output else np.zeros((2, lines.shape[1]))
  edge_stds = model_output['road_edges_stds'][0, :, 0, 0] if 'road_edges_stds' in model_output else (math.inf, math.inf)
  cs = sm['carState']
  return landing.update(True, sign, lane_change_state != log.LaneChangeState.off, v_ego, float(sm['controlsState'].curvature),
                        bool(sm['carControl'].latActive), bool(cs.steeringPressed), fresh, side, turn_here,
                        np.asarray(ModelConstants.X_IDXS), edges, edge_stds, rivian_from_sm(sm), float(model_curvature),
                        (bool(getattr(cs, 'leftBlindspot', False)), bool(getattr(cs, 'rightBlindspot', False))))
