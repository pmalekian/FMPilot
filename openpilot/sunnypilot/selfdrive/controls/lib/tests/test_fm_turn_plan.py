"""FM Pilot Turn Plan: the OSM road graph walk (fm_osm_map), the blinker decision, desire gate and slowdown
(fm_turn_plan), the DesireHelper hook (FM_TurnPlanDesire), the planner hook (FM_TurnPlanSlow) and the process gate
(FM_TurnPlan). FM Pilot original (FM c6f282951), ported onto
AdventurePilot with AP-specific checks: inert with the toggle off, and the hook with every Repeat the Turn Desire choice."""
import itertools
import math

import numpy as np

from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, FM_TURN_PLAN_DESIRE_PARAM, FM_TURN_REPEAT_PARAM
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib import fm_turn_plan as TP
from openpilot.sunnypilot.selfdrive.controls.lib.fm_osm_map import OsmGraph, edges_from_ways, lanes_our_way

TurnDirection = custom.ModelDataV2SP.TurnDirection
LAT0, LON0 = 41.9, -88.2
M = 111320.0


def ll(north_m, east_m):
  return LAT0 + north_m / M, LON0 + east_m / (M * math.cos(math.radians(LAT0)))


def graph(ways):
  """ways: list of (points [(north, east)], lanes, oneway, name)"""
  lat, lon, way_of, lanes, oneway, names = [], [], [], [], [], []
  for i, (pts, ln, ow, nm) in enumerate(ways):
    for n, e in pts:
      a, b = ll(n, e)
      lat.append(a)
      lon.append(b)
      way_of.append(i)
    lanes.append(ln)
    oneway.append(ow)
    names.append(nm)
  g = OsmGraph()
  g.add_area((0, 0), edges_from_ways(np.array(lat), np.array(lon), np.array(way_of), np.array(lanes), np.array(oneway), names))
  return g


# a road north from (0,0) to (0,300); a side road east at 100 m; a side road west at 200 m; it ends at a T at 300 m
TOWN = [([(0, 0), (50, 0), (100, 0), (200, 0), (300, 0)], 0, False, "Main"),
        ([(100, 0), (100, 80)], 0, False, "East St"),
        ([(200, 0), (200, -80)], 0, False, "West St"),
        ([(300, -100), (300, 0), (300, 100)], 0, False, "Cross Rd")]


def test_lanes_our_way():
  assert lanes_our_way(0, False) == 0
  assert lanes_our_way(2, False) == 1
  assert lanes_our_way(3, False) == 1  # a center turn lane
  assert lanes_our_way(4, False) == 2
  assert lanes_our_way(2, True) == 2


def test_side_roads_and_t_end():
  g = graph(TOWN)
  assert [round(x[0]) for x in g.look_ahead(*ll(10, 0), heading=0.0)["right"]] == [90]   # 200 m look-ahead by default
  r = g.look_ahead(*ll(10, 0), heading=0.0, max_dist=400.0)
  assert r is not None and r["name"] == "Main"
  assert [round(x[0]) for x in r["right"]] == [90, 290]   # East St, then the T's right branch
  assert [round(x[0]) for x in r["left"]] == [190, 290]   # West St, then the T's left branch
  assert abs(r["right"][0][1] - 90) < 2 and abs(r["left"][0][1] + 90) < 2
  assert round(r["end"]) == 290


def test_driving_the_other_way_mirrors_the_sides():
  g = graph(TOWN)
  r = g.look_ahead(*ll(250, 0), heading=180.0)
  assert [round(x[0]) for x in r["right"]] == [50]   # West St is on the right going south
  assert [round(x[0]) for x in r["left"]] == [150]


def test_own_road_bending_at_a_junction_counts():
  # Main bends 60 deg right at 100 m while another road carries straight on
  bend = [([(0, 0), (100, 0), (150, 87)], 0, False, "Main"), ([(100, 0), (200, 0)], 0, False, "Straight")]
  r = graph(bend).look_ahead(*ll(10, 0), heading=0.0)
  assert [round(x[0]) for x in r["right"]] == [90]
  assert abs(r["right"][0][1] - 60) < 3


def test_one_way_is_not_matched_against_traffic():
  g = graph([([(0, 0), (200, 0)], 1, True, "One Way")])
  assert g.look_ahead(*ll(50, 0), heading=0.0) is not None
  assert g.look_ahead(*ll(50, 0), heading=180.0) is None


def test_off_road_or_wrong_heading_is_none():
  g = graph(TOWN)
  assert g.look_ahead(*ll(50, 60), heading=0.0) is None     # 60 m off the road
  assert g.look_ahead(*ll(50, 0), heading=90.0) is None     # crossing it


def _osm(lanes=0, right=((80.0, 90.0, 0),), left=()):
  return {"lanes": lanes, "lanes_total": lanes, "one_way": False, "name": "x", "match_m": 1.0,
          "right": list(right), "left": list(left), "end": None}


def test_decide():
  p = TP.decide(_osm(), None, "right")
  assert (p.kind, p.source, p.distance) == (TP.TURN, "osm", 80.0)
  assert TP.decide(_osm(), None, "left").kind == TP.LANE_CHANGE          # nothing leaves left
  assert TP.decide(_osm(lanes=2), None, "right").kind == TP.LANE_CHANGE  # 2 lanes our way, no route
  assert TP.decide(None, None, "right").kind == TP.UNKNOWN
  assert TP.decide(_osm(), None, "").kind == TP.NONE
  nav = {"distance": 90.0, "type": "turn", "modifier": "right"}
  p = TP.decide(_osm(lanes=2), nav, "right")                             # the route says turn: a turn even on 2 lanes
  assert (p.kind, p.source, p.distance) == (TP.TURN, "navOsm", 80.0)
  p = TP.decide(None, nav, "right")
  assert (p.kind, p.source, p.distance) == (TP.TURN, "nav", 90.0)
  p = TP.decide(_osm(left=((60.0, -90.0, 0),)), nav, "left")             # blinker disagrees with the route: OSM decides
  assert (p.kind, p.source) == (TP.TURN, "osm")
  assert TP.nav_turn_side("continue", "slight right") == ""              # the road bending, not a turn
  assert TP.nav_turn_side("turn", "slight left") == "left"
  assert TP.nav_turn_side("depart", "right") == ""


def test_desire_gate_timing_and_speed_limits():
  g = TP.DesireGate()
  v = 25 * CV.MPH_TO_MS
  assert g.update(TP.TURN, "right", 150.0, "osm", "right", v, 0.05, False) == (False, True)   # blocked, not yet
  assert g.update(TP.TURN, "right", v * 5.0, "osm", "right", v, 0.05, False) == (True, True)  # within 5.5 s
  assert g.update(TP.LANE_CHANGE, "right", -1.0, "", "right", v, 0.05, False) == (True, True)  # latched for the blinker
  assert g.update(TP.TURN, "right", 50.0, "osm", "", v, 0.05, False) == (False, False)        # blinker off resets
  fast = 38 * CV.MPH_TO_MS
  assert g.update(TP.TURN, "left", 30.0, "osm", "left", fast, 0.05, False) == (False, True)   # map alone: no turn at 38
  g.reset()
  assert g.update(TP.TURN, "left", 30.0, "nav", "left", fast, 0.05, False) == (True, True)    # with the route: yes


def test_desire_gate_no_block_when_too_fast():
  g = TP.DesireGate()
  assert g.update(TP.TURN, "right", 120.0, "osm", "right", 50 * CV.MPH_TO_MS, 0.05, False) == (False, False)
  g = TP.DesireGate()
  assert g.update(TP.TURN, "right", 140.0, "osm", "right", 30 * CV.MPH_TO_MS, 0.05, False) == (False, True)
  assert g.update(TP.TURN, "right", 130.0, "osm", "right", 42 * CV.MPH_TO_MS, 0.05, False) == (False, False)  # sped up
  assert g.update(TP.TURN, "right", 120.0, "osm", "right", 30 * CV.MPH_TO_MS, 0.05, False) == (False, False)  # final


def test_desire_gate_block_is_latched_then_released_once():
  g = TP.DesireGate()
  v = 30 * CV.MPH_TO_MS
  assert g.update(TP.TURN, "right", 140.0, "osm", "right", v, 0.05, False) == (False, True)
  out = [g.update(TP.LANE_CHANGE, "right", -1.0, "", "right", v, 0.05, False) for _ in range(20)]   # plan flickers off
  assert all(o == (False, True) for o in out)                                                      # still blocked
  for _ in range(int((140 + TP.PASSED_M) / (v * 0.05)) + 2):                                       # drive past the road
    out = g.update(TP.LANE_CHANGE, "right", -1.0, "", "right", v, 0.05, False)
  assert out == (False, False)
  assert g.update(TP.TURN, "right", 40.0, "osm", "right", v, 0.05, False) == (False, False)        # stays released


def test_desire_gate_never_aborts_a_lane_change():
  g = TP.DesireGate()
  v = 30 * CV.MPH_TO_MS
  assert g.update(TP.TURN, "right", 30.0, "osm", "right", v, 0.05, False, lane_change_started=True) == (False, False)
  assert g.update(TP.TURN, "right", 20.0, "osm", "right", v, 0.05, False) == (False, False)


def test_desire_gate_nudge_passing_and_timeout():
  g = TP.DesireGate()
  v = 25 * CV.MPH_TO_MS
  assert g.update(TP.TURN, "right", 120.0, "osm", "right", v, 0.05, True) == (False, False)  # nudge: lane change
  assert g.update(TP.TURN, "right", 20.0, "osm", "right", v, 0.05, False) == (False, False)  # stays cancelled
  g = TP.DesireGate()
  assert g.update(TP.TURN, "right", 20.0, "osm", "right", v, 0.05, False) == (True, True)
  assert g.update(TP.TURN, "right", 20.0, "osm", "right", v, 0.05, True) == (True, True)     # a nudge mid-turn is help
  for _ in range(int((20 + TP.PASSED_M) / (v * 0.05)) + 2):                                  # went straight past it
    out = g.update(TP.LANE_CHANGE, "right", -1.0, "", "right", v, 0.05, False)
  assert out == (False, False)
  g = TP.DesireGate()
  assert g.update(TP.TURN, "right", 20.0, "osm", "right", v, 0.05, False) == (True, True)
  for _ in range(int(TP.MAX_LATCH_S / 0.05) + 2):                                            # turned, blinker left on
    out = g.update(TP.TURN, "right", 20.0, "osm", "right", 3.0, 0.05, False, turned=True)
  assert out == (False, False)


def _release(s, **kw):
  caps = []
  for _ in range(200):
    c = s.update(**kw)
    if c is None:
      return caps
    caps.append(c)
  raise AssertionError("never released")


def _slow(s, d, v, blinker="right", nav="right", nav_d=None, a=-0.5, gas=False, long=True, lc=False, kind=None):
  """one TurnSlow step: a blinker turn (plan from the route + OSM) and the route's next turn"""
  kind = (TP.TURN if blinker else TP.NONE) if kind is None else kind
  ang = 90.0 if blinker == "right" else -90.0
  return s.update(kind, blinker, d if blinker else -1.0, ang, blinker, v, a, gas, long, 0.05, "navOsm", lc,
                  nav, d if nav_d is None else nav_d, 0.0, False)


def test_turn_slow():
  s = TP.TurnSlow()
  v = 30 * CV.MPH_TO_MS
  assert _slow(s, 140.0, v, a=0.0) is not None
  caps = [_slow(s, d, v) for d in np.linspace(120, 40, 40)]
  assert all(c is not None and c >= TP.SLOW_A_MIN for c in caps)
  assert all(b >= a - TP.SLOW_JERK * 0.05 - 1e-9 for a, b in itertools.pairwise(caps))          # tightens at most 1 m/s^3
  rel = _release(s, plan_kind=TP.TURN, plan_side="right", plan_distance=40.0, plan_angle=90.0, side="right", v_ego=v,
                 a_prev=-0.5, gas_pressed=True, long_active=True, dt=0.05, plan_source="navOsm", nav_side="right",
                 nav_distance=40.0)                                                           # gas: ramps off, no step
  assert rel and rel[0] <= caps[-1] + TP.SLOW_RELEASE_JERK * 0.05 + 1e-9
  assert all(b >= a for a, b in itertools.pairwise(rel))
  assert _slow(s, 30.0, v) is None                                                             # cancelled for this turn
  s = TP.TurnSlow()
  assert _slow(s, 100.0, 5.0, a=0.0) is None                                                   # already slow
  assert _slow(s, 100.0, 50 * CV.MPH_TO_MS, a=0.0) is None                                     # too fast
  assert _slow(s, 100.0, v, a=0.0, long=False) is None                                         # no openpilot long
  assert TP.turn_speed(90.0, "right") < TP.turn_speed(-90.0, "left") < TP.turn_speed(45.0, "right")


def test_turn_slow_needs_blinker_and_route():
  v = 35 * CV.MPH_TO_MS
  assert _slow(TP.TurnSlow(), 100.0, v, blinker="") is None                                    # route alone: no
  assert _slow(TP.TurnSlow(), 100.0, v, nav="") is None                                        # blinker + OSM alone: no
  assert _slow(TP.TurnSlow(), 100.0, v, blinker="left", nav="right") is None                   # they disagree: no
  assert _slow(TP.TurnSlow(), 100.0, v, nav_d=400.0, kind=TP.TURN) is None                     # route turn too far
  assert _slow(TP.TurnSlow(), 100.0, v, a=0.0) is not None


def test_turn_slow_jerk_limited_and_holds_at_the_junction():
  s = TP.TurnSlow()
  v = 30 * CV.MPH_TO_MS
  first = _slow(s, 60.0, v, a=0.8)
  assert first is not None and first >= 0.8 - TP.SLOW_JERK * 0.05 - 1e-6   # starts from the current accel, no step
  for d in np.linspace(55, 7, 30):
    _slow(s, d, v)
  held = [_slow(s, 3.0, TP.V_TURN_RIGHT + 2, nav_d=250.0) for _ in range(5)]  # the route already shows the next turn
  assert all(c is not None and c < 0 for c in held)                        # through the junction: hold turn speed
  rel = _release(s, plan_kind=TP.NONE, plan_side="", plan_distance=-1.0, plan_angle=0.0, side="", v_ego=TP.V_TURN_RIGHT,
                 a_prev=0.0, gas_pressed=False, long_active=True, dt=0.05)  # blinker off: ramps off
  assert all(b >= a for a, b in itertools.pairwise(rel))


def _drive(s, v0, d0, side="left", blinker_at=None, lane_change_at=None, dt=0.05):
  """closed loop: the truck follows the cap exactly (else holds speed); returns speed at the junction"""
  v, d, a = v0, d0, 0.0
  while d > 0.0:
    bl = side if blinker_at is not None and d <= blinker_at else ""
    lc = lane_change_at is not None and lane_change_at[0] >= d >= lane_change_at[1]
    c = s.update(TP.TURN if bl else TP.NONE, bl, d if bl else -1.0, -90.0 if side == "left" else 90.0, bl, v, a, False,
                 True, dt, "navOsm", lc, side, d, 0.0, False)
    a = min(c, 0.0) if c is not None else 0.0
    v = max(v + a * dt, 0.0)
    d -= v * dt
  return v


def test_turn_slow_closed_loop():
  v0 = 40 * CV.MPH_TO_MS
  assert _drive(TP.TurnSlow(), v0, 300.0) == v0                                       # no blinker: never slows
  assert _drive(TP.TurnSlow(), v0, 300.0, blinker_at=120.0) < TP.V_TURN_LEFT + 1.0    # blinker at 120 m: turn speed
  # Dec 14 left (28 mph, blinker 56 m): the old -1.0 cap reached the corner at ~17 mph
  assert _drive(TP.TurnSlow(), 28 * CV.MPH_TO_MS, 300.0, blinker_at=56.0) < TP.V_TURN_LEFT + 1.0
  v = _drive(TP.TurnSlow(), 30 * CV.MPH_TO_MS, 300.0, "right", blinker_at=200.0, lane_change_at=(190.0, 150.0))
  assert abs(v - TP.V_TURN_RIGHT) < 1.5                                               # a lane change only pauses it


def test_decide_nav_angle():
  osm = {"lanes": 1, "one_way": False, "name": "", "left": [(80.0, -70.0, 1)], "right": [], "match_m": 1.0}
  p = TP.decide(osm, {"distance": 90.0, "type": "turn", "modifier": "left"}, "")
  assert p.nav_side == "left" and p.nav_angle == -70.0 and not p.nav_slight
  p = TP.decide(osm, {"distance": 200.0, "type": "turn", "modifier": "slight right"}, "")
  assert p.nav_side == "right" and p.nav_angle == 0.0 and p.nav_slight
  assert TP.turn_speed(TP.nav_turn_angle("right", 0.0, True), "right") == TP.V_TURN_SLIGHT


# ---- DesireHelper hook
class FakeParams:
  def __init__(self, values):
    self.values = values

  def get(self, key, return_default=False):
    return int(self.values.get(key, 0))  # FM_TurnDesireRepeat (a selector); 0 = Off

  def get_bool(self, key):
    return bool(self.values.get(key, False))


def _plan(kind="turn", side=1, distance=60.0, source="osm"):
  p = log.Event.new_message(fmTurnPlan={}).fmTurnPlan
  p.kind, p.side, p.distance, p.source = kind, side, distance, source
  return p


def _cs(v_mph=25.0, right=True, pressed=False, torque=0.0):
  cs = log.Event.new_message(carState={}).carState
  cs.vEgo = v_mph * CV.MPH_TO_MS
  cs.rightBlinker = right
  cs.steeringPressed = pressed
  cs.steeringTorque = torque
  return cs


def _dh(on: bool, repeat: int = 0):
  dh = DesireHelper()
  dh.fm_params = FakeParams({FM_TURN_PLAN_DESIRE_PARAM: on, FM_TURN_REPEAT_PARAM: repeat})
  dh.alc.update_params = lambda: None
  dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
  dh.alc.lane_change_bsm_delay = False
  dh.lane_turn_controller.update_params = lambda: None
  dh.lane_turn_controller.enabled = True  # sunnypilot's LaneTurnDesire (off by default on AP), for the below-20 mph case
  dh.lane_turn_controller.lane_turn_value = 20 * CV.MPH_TO_MS
  return dh


def test_dh_off_is_unchanged():
  dh = _dh(False)
  for _ in range(5):
    dh.update(_cs(), True, 0.0, fm_turn_plan=_plan(distance=20.0), fm_turn_plan_age=0.0)
  assert dh.lane_turn_direction == TurnDirection.none
  assert dh.lane_change_state == log.LaneChangeState.preLaneChange


def test_dh_planned_turn_above_20_mph():
  dh = _dh(True)
  dh.update(_cs(), True, 0.0, fm_turn_plan=_plan(distance=120.0), fm_turn_plan_age=0.0)
  assert dh.lane_turn_direction == TurnDirection.none and dh.desire == log.Desire.none
  assert dh.lane_change_state == log.LaneChangeState.off          # no lane change toward a turn
  dh.update(_cs(), True, 0.0, fm_turn_plan=_plan(distance=40.0), fm_turn_plan_age=0.0)
  assert dh.lane_turn_direction == TurnDirection.turnRight and dh.desire == log.Desire.turnRight
  dh.update(_cs(), True, 0.0, fm_turn_plan=None)                  # fm_turnd gone mid-turn: the turn stays
  assert dh.lane_turn_direction == TurnDirection.turnRight
  dh.update(_cs(right=False), True, 0.0, fm_turn_plan=None)
  assert dh.lane_turn_direction == TurnDirection.none


def test_dh_nudge_means_lane_change():
  dh = _dh(True)
  dh.update(_cs(), True, 0.0, fm_turn_plan=_plan(distance=120.0), fm_turn_plan_age=0.0)
  assert dh.lane_change_state == log.LaneChangeState.off
  for _ in range(3):
    dh.update(_cs(pressed=True, torque=-1.0), True, 0.0, fm_turn_plan=_plan(distance=110.0), fm_turn_plan_age=0.0)
  assert dh.lane_turn_direction == TurnDirection.none
  assert dh.lane_change_state in (log.LaneChangeState.preLaneChange, log.LaneChangeState.laneChangeStarting)


def test_dh_stale_or_lane_change_plan_keeps_lane_change():
  dh = _dh(True)
  dh.update(_cs(), True, 0.0, fm_turn_plan=_plan(distance=40.0), fm_turn_plan_age=5.0)   # stale
  assert dh.lane_turn_direction == TurnDirection.none
  assert dh.lane_change_state == log.LaneChangeState.preLaneChange
  dh = _dh(True)
  dh.update(_cs(), True, 0.0, fm_turn_plan=_plan(kind="laneChange"), fm_turn_plan_age=0.0)
  assert dh.lane_change_state == log.LaneChangeState.preLaneChange


def test_dh_below_20_mph_is_sunnypilots():
  dh = _dh(True)
  dh.update(_cs(v_mph=12.0), True, 0.0, fm_turn_plan=_plan(distance=150.0), fm_turn_plan_age=0.0)
  assert dh.lane_turn_direction == TurnDirection.turnRight   # sunnypilot's own turn desire, as before


def test_dh_never_aborts_a_started_lane_change():
  dh = _dh(True)
  dh.update(_cs(right=False), True, 0.0)
  dh.lane_change_state = log.LaneChangeState.laneChangeStarting   # e.g. Nudgeless ALC, before fm_turnd caught up
  dh.lane_change_direction = log.LaneChangeDirection.right
  dh.prev_one_blinker = True
  dh.update(_cs(), True, 0.5, fm_turn_plan=_plan(distance=40.0), fm_turn_plan_age=0.0)
  assert dh.lane_change_state == log.LaneChangeState.laneChangeStarting
  assert dh.lane_turn_direction == TurnDirection.none


# ---- AdventurePilot port: every Repeat the Turn Desire choice, inert when off, process gate

def test_dh_planned_turn_with_every_repeat_choice():
  """the turn-started latch runs for every repeat choice (Off included), so a planned turn behaves the same with each:
  the turn desire starts at the planned distance, survives driving past the turn point once the truck has turned, and
  is let go when it went straight past without turning"""
  v = 25 * CV.MPH_TO_MS
  for repeat in (0, 1, 2, 3):
    # turned: wheel far into the turn -> the started latch trips -> passing the turn point does not cancel it
    dh = _dh(True, repeat)
    dh.update(_cs(), True, 0.0, fm_turn_plan=_plan(distance=30.0), fm_turn_plan_age=0.0)
    assert dh.lane_turn_direction == TurnDirection.turnRight and dh.desire == log.Desire.turnRight, repeat
    cs = _cs()
    cs.steeringAngleDeg = -200.0  # positive left: a hard right
    for _ in range(int((30.0 + TP.PASSED_M) / (v * 0.05)) + 20):
      dh.update(cs, True, 0.0, fm_turn_plan=_plan(kind="laneChange", distance=-1.0), fm_turn_plan_age=0.0)
      assert dh.lane_turn_direction == TurnDirection.turnRight, repeat
    assert dh.turn_started and dh.lane_change_state == log.LaneChangeState.off, repeat
    # straight past: no latch -> the plan lets go 15 m past the turn point, the blinker is a lane change again
    dh = _dh(True, repeat)
    dh.update(_cs(), True, 0.0, fm_turn_plan=_plan(distance=30.0), fm_turn_plan_age=0.0)
    for _ in range(int((30.0 + TP.PASSED_M) / (v * 0.05)) + 5):
      dh.update(_cs(), True, 0.0, fm_turn_plan=_plan(kind="laneChange", distance=-1.0), fm_turn_plan_age=0.0)
    assert dh.lane_turn_direction == TurnDirection.none and not dh.turn_started, repeat
    assert dh.lane_change_state == log.LaneChangeState.preLaneChange, repeat


def _random_plan(rng):
  if rng.random() < 0.2:
    return None, math.inf
  kind = str(rng.choice(["none", "turn", "laneChange", "unknown"]))
  return _plan(kind=kind, side=int(rng.choice([-1, 0, 1])), distance=float(rng.choice([-1.0, rng.uniform(0., 200.)])),
               source=str(rng.choice(["nav", "navOsm", "osm", ""]))), float(rng.choice([0.0, 0.3, 2.0]))


def test_dh_off_is_inert_on_random_drives():
  """FM_TurnPlanDesire off: fed any fmTurnPlan, every DesireHelper output is the one it gives without a plan (the
  integration tip's behaviour), every frame, for every repeat choice and lane change mode"""
  from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_fm_turns_inert import _drive, _setup
  for repeat in (0, 1, 2, 3):
    for timer in (AutoLaneChangeMode.NUDGE, AutoLaneChangeMode.NUDGELESS):
      ref, fm = _setup(DesireHelper(3.08, 15.2), timer), _setup(DesireHelper(3.08, 15.2), timer)
      ref.fm_params = FakeParams({FM_TURN_REPEAT_PARAM: repeat})
      fm.fm_params = FakeParams({FM_TURN_REPEAT_PARAM: repeat, FM_TURN_PLAN_DESIRE_PARAM: False})
      rng = np.random.default_rng(repeat * 10 + int(timer))
      for cs, lat, prob, ledge, redge in _drive(repeat, frames=3000):
        ref.update(cs, lat, prob, ledge, redge)
        plan, age = _random_plan(rng)
        fm.update(cs, lat, prob, ledge, redge, fm_turn_plan=plan, fm_turn_plan_age=age)
        assert (fm.desire, fm.lane_change_state, fm.lane_change_direction, fm.lane_turn_direction, fm.turn_cancelled,
                fm.turn_started) == \
               (ref.desire, ref.lane_change_state, ref.lane_change_direction, ref.lane_turn_direction, ref.turn_cancelled,
                ref.turn_started)
        assert not fm.fm_plan_turn and not fm.fm_plan_block


def test_fm_turnd_only_runs_with_turn_plan_on():
  from openpilot.system.manager.process_config import fm_turn_plan, managed_processes
  assert "fm_turnd" in managed_processes
  assert not fm_turn_plan(True, FakeParams({}), None)
  assert not fm_turn_plan(False, FakeParams({"FM_TurnPlan": True}), None)
  assert fm_turn_plan(True, FakeParams({"FM_TurnPlan": True}), None)


# ---- Turn Slow on AdventurePilot's planner (FM_TurnPlanSlow)

class _FakeSM:
  """just enough of SubMaster for LongitudinalPlanner.update (every service the planner reads, default messages)"""
  SERVICES = ['carControl', 'carState', 'controlsState', 'radarState', 'modelV2', 'selfdriveState', 'vehicleParameters',
              'liveMapDataSP', 'carStateSP', 'selfdriveStateSP', 'gpsLocation', 'gpsLocationExternal', 'fmTurnPlan']

  def __init__(self, msgs):
    self.data = msgs
    self.seen = {s: s != 'fmTurnPlan' for s in self.SERVICES}
    self.alive = dict(self.seen)
    self.valid = dict(self.seen)
    self.updated = dict(self.seen)
    self.recv_time = dict.fromkeys(self.SERVICES, 0.0)
    self.logMonoTime = dict.fromkeys(self.SERVICES, 0)
    self.recv_frame = dict.fromkeys(self.SERVICES, 0)
    self.frame = 0

  def __getitem__(self, s):
    return self.data[s]

  def all_checks(self, service_list=None):
    return True


def _planner_inputs(rng, n=600):
  from openpilot.selfdrive.modeld.constants import ModelConstants
  """random drives: speed, set speed, the model's accel request, a lead now and then, engaged or not, blinkers"""
  out, seg = [], None
  for i in range(n):
    if i % 60 == 0:
      seg = {'v': float(rng.uniform(0., 25.)), 'cruise': float(rng.uniform(20., 120.)), 'a': float(rng.uniform(-2., 1.5)),
             'lead': bool(rng.random() < 0.4), 'd': float(rng.uniform(5., 80.)), 'engaged': bool(rng.random() < 0.85),
             'left': bool(rng.random() < 0.3), 'right': bool(rng.random() < 0.3)}
    m = {s: getattr(log.Event.new_message(**{s: {}}), s) for s in _FakeSM.SERVICES if s not in ('carStateSP', 'liveMapDataSP',
                                                                                                'selfdriveStateSP')}
    m['carStateSP'] = custom.CarStateSP.new_message()
    m['liveMapDataSP'] = custom.LiveMapDataSP.new_message()
    m['selfdriveStateSP'] = custom.SelfdriveStateSP.new_message()
    cs = m['carState']
    cs.vEgo = max(seg['v'] + float(rng.normal(0, 0.1)), 0.)
    cs.aEgo = seg['a']
    cs.vCruise = seg['cruise']
    cs.standstill = cs.vEgo < 0.1
    cs.leftBlinker, cs.rightBlinker = seg['left'], seg['right']
    m['controlsState'].longControlState = 'pid' if seg['engaged'] else 'off'
    m['selfdriveState'].enabled = seg['engaged']
    m['carControl'].longActive = seg['engaged']
    m['modelV2'].action.desiredAcceleration = seg['a'] + float(rng.normal(0, 0.1))
    n_lead = len(ModelConstants.LEAD_T_IDXS)
    for ml in m['modelV2'].init('leadsV3', 2):
      ml.x, ml.v, ml.a, ml.prob = [seg['d']] * n_lead, [max(seg['v'] - 2., 0.)] * n_lead, [0.] * n_lead, 0.5
    lead = m['radarState'].leadOne
    lead.present, lead.dRel, lead.vLead, lead.modelProb = seg['lead'], seg['d'], max(seg['v'] - 2., 0.), 0.9
    tp = m['fmTurnPlan']  # a planned right turn the route agrees with, 120 m out (never read with the toggle off)
    tp.kind, tp.side, tp.distance, tp.source = 'turn', 1, 120.0, 'navOsm'
    tp.navValid, tp.navSide, tp.navDistance = True, 1, 120.0
    out.append(m)
  return out


def _planner():
  from opendbc.car.structs import car
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  CP = car.CarParams.new_message()
  CP.openpilotLongitudinalControl = True
  CP.longitudinalActuatorDelay = 0.3
  return LongitudinalPlanner(CP, custom.CarParamsSP.new_message())


class _NoTurnSlow:
  """the integration tip's planner: no Turn Slow hook at all"""
  def update_from_sm(self, sm, a_prev):
    return None


def test_turn_slow_off_planner_output_is_the_tips():
  """FM_TurnPlanSlow off (its default): the planner's output is bit-identical to the planner without the hook, every
  frame, even with a planned turn on fmTurnPlan; TurnSlowPlanner reads nothing from sm while off"""
  rng = np.random.default_rng(3)
  fm, tip = _planner(), _planner()
  fm.fm_turn_slow.params = FakeParams({})   # FM_TurnPlanSlow off
  tip.fm_turn_slow = _NoTurnSlow()
  for m in _planner_inputs(rng):
    sm_fm, sm_tip = _FakeSM(m), _FakeSM(m)
    sm_fm.seen['fmTurnPlan'] = sm_fm.alive['fmTurnPlan'] = True
    sm_fm.recv_time['fmTurnPlan'] = __import__('time').monotonic()
    fm.update(sm_fm)
    tip.update(sm_tip)
    assert fm.fm_turn_slow.cap is None
    assert float(fm.output_a_target) == float(tip.output_a_target)
    assert fm.output_should_stop == tip.output_should_stop
    assert fm.mpc.source == tip.mpc.source
    assert np.array_equal(fm.v_desired_trajectory, tip.v_desired_trajectory)
    assert np.array_equal(fm.a_desired_trajectory, tip.a_desired_trajectory)


class _RaisingSM:
  def __getitem__(self, s):
    raise AssertionError(f"read {s} while off")


def test_turn_slow_planner_off_reads_nothing():
  tsp = TP.TurnSlowPlanner(0.05)
  tsp.params = FakeParams({})
  for _ in range(50):
    assert tsp.update_from_sm(_RaisingSM(), 0.0) is None


def test_turn_slow_on_caps_the_planner():
  """FM_TurnPlanSlow on, engaged, 35 mph, blinker right, the route turning right 120 m out: the planner's output is the
  Turn Slow cap (a cruise limit), never below -1.5 m/s^2"""
  import time
  fm = _planner()
  fm.fm_turn_slow.params = FakeParams({TP.SLOW_PARAM: True})
  rng = np.random.default_rng(5)
  capped = 0
  for i, m in enumerate(_planner_inputs(rng, n=40)):
    cs = m['carState']
    cs.vEgo, cs.aEgo, cs.vCruise, cs.standstill = 35 * CV.MPH_TO_MS, 0.0, 100.0, False
    cs.leftBlinker, cs.rightBlinker = False, True
    m['controlsState'].longControlState = 'pid'
    m['selfdriveState'].enabled = m['carControl'].longActive = True
    m['modelV2'].action.desiredAcceleration = 0.5
    m['radarState'].leadOne.present = False
    m['fmTurnPlan'].distance = m['fmTurnPlan'].navDistance = 120.0 - i * 0.05 * cs.vEgo
    sm = _FakeSM(m)
    sm.seen['fmTurnPlan'] = sm.alive['fmTurnPlan'] = True
    sm.recv_time['fmTurnPlan'] = time.monotonic()
    fm.update(sm)
    if fm.fm_turn_slow.cap is not None:
      capped += 1
      assert float(fm.output_a_target) <= fm.fm_turn_slow.cap + 1e-6
      assert fm.fm_turn_slow.cap >= TP.SLOW_A_MIN
  assert capped > 20
