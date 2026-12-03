"""FM Pilot: Turn Lane Log (FM_TurnLaneLog). Logging only: it never steers.

For every turn onto a road the map says has two or more lanes going your way, it records which lane the truck ended in
against Frankie's rules (Dec 3, 2026): a right turn ends in the right lane; a left turn in the leftmost lane going your
way. Dec 1-3: 3 of 11 openpilot-steered turns onto 2-lane roads ended in the wrong lane (Frankie confirmed). It is the
record a future corner memory would learn from (which passes at a corner were good). An earlier build steered for the
right lane at the end of the turn; Frankie dropped that on Dec 3 (once the truck has turned into the wrong lane, a forced
lane change after it isn't necessarily safer; he can change lanes himself).

How it reads the turn:
  - The lanes: the map (fmMap from fm_mapd, OpenStreetMap) gives the lanes going your way on the road the turn points
    at, read while turning toward it (turn desire, Turn Assist's carry, or the blinker when openpilot isn't steering),
    before the truck has turned 30 deg. One lane, not mapped, a service road, or two or more turn lanes for this turn
    (then the right lane depends on the one you turned from): logged as such, nothing more.
  - Where the truck ended up: openpilot's right road edge once it runs along the truck (its distance at 0 and 6.75 m
    within 1 m, std 1.1 m or less: in the Dec 1-3 turns the last 10-20 deg of the turn, 1-3 s after its middle) and
    Rivian's windshield camera (fmCarState): a yellow or double line on the left = the leftmost lane of a two-way road;
    a dashed white line on the left = a lane going your way to the left; one on the right = a lane to the right. In
    that measure the right lane sits ~1.9 m from the edge and the next lane ~4.3 m. A verdict must hold 0.3 s, within
    8 s of the truck having turned 30 deg; a lane change or 45 mph ends the look. On Dec 1-3 this told the 3 wrong
    landings from the 8 good ones with no false call (tools/fm/map_research/replay_landing.py), and found 2 more wrong
    ones (left turns onto Army Trail westbound, Dec 1 18:51, Dec 2 12:19).

Logged in fmModel.turnLane* (state, lanes, the lane wanted, the lane seen, the edge distance, the result, whether
openpilot was steering). FM Pilot's own (Dec 3, 2026).
"""
import math

import numpy as np

PARAM = "FM_TurnLaneLog"
DT = 0.05  # modeld's frame
ARM_RANGE = 80.0  # m: the mapped road on the turn's side must be this close
PICK_HOLD = 4.0  # s a pick is kept after fmMap stops showing it (the truck turns away from it)
WATCH_TURNED = math.radians(30.0)
WATCH_TIME = 8.0  # s after that to read the lane
MAX_SPEED = 45 * 0.44704  # m/s
EDGE_MAX_STD = 1.1  # m
EDGE_STRAIGHT = 1.0  # m: |edge at 6.75 m - edge at 0| when the edge runs along the truck
EDGE_RANGE = (0.5, 15.0)  # m: a plausible right edge distance
SEE_X = 6.75  # m
CONFIRM = 0.3  # s a verdict must hold
E0 = 1.9  # m: right edge to the truck in the rightmost lane (Dec 1-3 good right turns, settled)
E_PITCH = 2.4  # m: one lane further left in the same measure (Dec 1-3: second lane ~4.3 m)
OK_BAND = 1.1  # m around the wanted lane that counts as in it
WRONG_MARGIN = 0.2  # m beyond OK_BAND before the edge alone calls it the wrong lane

# Rivian camera codes (fmCarState, rivian_front_object.dbc)
DASHED, SOLID, DOUBLE = 0, 1, 4
WHITE, YELLOW = 1, 2

# fmModel.TurnLaneState / TurnLaneResult
IDLE, ARMED, WATCHING, DONE = range(4)
R_NONE, R_NOMAP, R_LANES, R_DUAL, R_RIGHT_LANE, R_WRONG_LANE, R_TIMEOUT, R_SPEED, R_OTHER = range(9)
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
    self.any_line = lseen or rseen


class Pick:
  def __init__(self, lanes: int, two_way: bool, service: bool, dual: bool):
    self.lanes, self.two_way, self.service, self.dual = lanes, two_way, service, dual


class TurnLaneLog:
  def __init__(self):
    self.state = IDLE
    self.result = R_NONE
    self.sign = 0
    self.turned = 0.0
    self.pick: Pick | None = None
    self.pick_age = 0.0
    self.lanes = 0
    self.wanted = 0  # lane wanted, from the right
    self.lane = -1  # lane the truck is in, from the right (-1 = can't tell)
    self.edge = 0.0
    self.timer = 0.0
    self.wrong_t = self.ok_t = 0.0
    self.openpilot = False  # openpilot was steering when the lane was read

  def _done(self, result):
    self.state, self.result = DONE, result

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
             lat_active: bool, map_fresh: bool, side_junction, turn_lanes_here: int, x_idxs, edges_y, edge_stds,
             rivian: Rivian) -> None:
    """Once per model frame; logs only. turn_sign: +1 right / -1 left (turn desire, carry or blinker), 0 none.
    side_junction: fmMap's junction toward the turn sign (valid, distance, lanesOurWay, twoWay, service);
    turn_lanes_here: fmMap's turnLanesLeft/Right for that side (255 = not mapped). edges_y: the 2 road edges' y at
    x_idxs (y positive right)."""
    if not enabled:
      self.__init__()
      return
    v = max(v_ego, 0.0)

    # a new turn (or one the other way) starts a new look; the same one after it is done doesn't
    if turn_sign != 0 and (self.state == IDLE or turn_sign != self.sign):
      self.__init__()
      self.state, self.sign = ARMED, turn_sign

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
            self.wanted = 0 if self.sign > 0 else p.lanes - 1
      elif turn_sign == 0:  # the turn signal / desire ended before a real turn
        self.__init__()

    if self.state == WATCHING:
      self.timer += DT
      if lane_changing:
        self._done(R_OTHER)
      elif v > MAX_SPEED:
        self._done(R_SPEED)
      elif self.timer > WATCH_TIME:
        self._done(R_TIMEOUT)

    # where the truck is
    e0, e7 = _at(x_idxs, edges_y[1], 0.0), _at(x_idxs, edges_y[1], SEE_X)
    cue = edge_stds[1] <= EDGE_MAX_STD and abs(e7 - e0) <= EDGE_STRAIGHT and EDGE_RANGE[0] < e7 < EDGE_RANGE[1]
    if self.state in (ARMED, WATCHING):  # after a verdict, what it saw stays logged until the next turn
      self.edge = e7 if cue else 0.0
      self.lane = int(np.clip(round((e7 - E0) / E_PITCH), 0, 9)) if cue else -1

    if self.state == WATCHING:
      wrong, ok = self._verdict(cue, e7, rivian)
      self.wrong_t = self.wrong_t + DT if wrong and not ok else 0.0
      self.ok_t = self.ok_t + DT if ok and not wrong else 0.0
      self.openpilot = bool(lat_active)
      if self.ok_t >= CONFIRM - 1e-9:
        self._done(R_RIGHT_LANE)
      elif self.wrong_t >= CONFIRM - 1e-9:
        self._done(R_WRONG_LANE)

    if self.state == DONE and turn_sign == 0:
      self.state, self.sign = IDLE, 0  # the result stays logged until the next turn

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


def turn_sign_from(desire, carry_sign: int = 0, left_blinker: bool = False, right_blinker: bool = False) -> int:
  from openpilot.cereal import log
  if desire == log.Desire.turnRight:
    return 1
  if desire == log.Desire.turnLeft:
    return -1
  if carry_sign:
    return carry_sign
  return 1 if right_blinker and not left_blinker else (-1 if left_blinker and not right_blinker else 0)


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


def lane_log_from_model(lane_log: TurnLaneLog, enabled: bool, desire, lane_change_state, v_ego: float, sm,
                        model_output: dict, carry_sign: int = 0) -> None:
  """modeld_v2's call, once per model frame. Logging only."""
  from openpilot.cereal import log
  from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
  if not enabled:
    lane_log.update(False, 0, False, v_ego, 0.0, False, False, None, UNKNOWN, None, None, None, Rivian())
    return
  cs = sm['carState']
  sign = turn_sign_from(desire, carry_sign, bool(getattr(cs, 'leftBlinker', False)), bool(getattr(cs, 'rightBlinker', False)))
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
  lane_log.update(True, sign, lane_change_state != log.LaneChangeState.off, v_ego, float(sm['controlsState'].curvature),
                  bool(sm['carControl'].latActive), fresh, side, turn_here, np.asarray(ModelConstants.X_IDXS), edges,
                  edge_stds, rivian_from_sm(sm))
