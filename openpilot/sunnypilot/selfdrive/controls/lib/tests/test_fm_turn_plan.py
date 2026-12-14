"""FM Pilot Turn Plan: the OSM road graph walk (fm_osm_map), the blinker decision, desire gate and slowdown
(fm_turn_plan), and the DesireHelper hook (FM_TurnPlanDesire)."""
import itertools
import math

import numpy as np

from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, FM_TURN_PLAN_DESIRE_PARAM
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


def test_turn_slow():
  s = TP.TurnSlow()
  v = 30 * CV.MPH_TO_MS
  assert s.update(TP.TURN, "right", 140.0, 90.0, "right", v, 0.0, False, True, 0.05) is not None
  caps = [s.update(TP.TURN, "right", d, 90.0, "right", v, -0.5, False, True, 0.05) for d in np.linspace(120, 40, 40)]
  assert all(c is not None and c >= TP.SLOW_A_MIN for c in caps)
  assert all(b >= a - TP.SLOW_JERK * 0.05 - 1e-9 for a, b in itertools.pairwise(caps))          # tightens at most 1 m/s^3
  rel = _release(s, plan_kind=TP.TURN, plan_side="right", plan_distance=40.0, plan_angle=90.0, side="right", v_ego=v,
                 a_prev=-0.5, gas_pressed=True, long_active=True, dt=0.05)                   # gas: ramps off, no step
  assert rel and rel[0] <= caps[-1] + TP.SLOW_RELEASE_JERK * 0.05 + 1e-9
  assert all(b >= a for a, b in itertools.pairwise(rel))
  assert s.update(TP.TURN, "right", 30.0, 90.0, "right", v, -0.5, False, True, 0.05) is None   # cancelled for the blinker
  s = TP.TurnSlow()
  assert s.update(TP.TURN, "right", 100.0, 90.0, "right", 5.0, 0.0, False, True, 0.05) is None  # already slow
  assert s.update(TP.TURN, "right", 100.0, 90.0, "right", 40 * CV.MPH_TO_MS, 0.0, False, True, 0.05) is None  # map, 40 mph
  assert s.update(TP.TURN, "right", 100.0, 90.0, "right", v, 0.0, False, False, 0.05) is None  # no openpilot long
  assert s.update(TP.TURN, "right", 100.0, 90.0, "right", v, 0.0, False, True, 0.05, "osm", True) is None  # lane change
  assert TP.turn_speed(90.0, "right") < TP.turn_speed(-90.0, "left") < TP.turn_speed(45.0, "right")


def test_turn_slow_jerk_limited_and_holds_at_the_junction():
  s = TP.TurnSlow()
  v = 30 * CV.MPH_TO_MS
  first = s.update(TP.TURN, "right", 60.0, 90.0, "right", v, 0.8, False, True, 0.05)
  assert first is not None and first >= 0.8 - TP.SLOW_JERK * 0.05 - 1e-6   # starts from the current accel, no step
  for d in np.linspace(55, 7, 30):
    s.update(TP.TURN, "right", d, 90.0, "right", v, -0.5, False, True, 0.05)
  held = [s.update(TP.TURN, "right", 3.0, 90.0, "right", TP.V_TURN_RIGHT + 2, -0.5, False, True, 0.05) for _ in range(5)]
  assert all(c is not None and c < 0 for c in held)                        # through the junction: hold turn speed
  rel = _release(s, plan_kind=TP.NONE, plan_side="", plan_distance=-1.0, plan_angle=0.0, side="", v_ego=TP.V_TURN_RIGHT,
                 a_prev=0.0, gas_pressed=False, long_active=True, dt=0.05)  # blinker off: ramps off
  assert all(b >= a for a, b in itertools.pairwise(rel))


def _drive_route(s, v0, d0, nav_side="left", blinker_at=None, gas_at=None, lane_change_at=None, dt=0.05):
  """closed loop: the truck follows the cap exactly (else holds speed); returns (speed at the junction, caps)"""
  v, d, caps, a = v0, d0, [], 0.0
  while d > 0.0:
    side = nav_side if blinker_at is not None and d <= blinker_at else ""
    if side:
      kind, p_side, p_dist, p_ang, src = TP.TURN, nav_side, d, (-90.0 if nav_side == "left" else 90.0), "navOsm"
    else:
      kind, p_side, p_dist, p_ang, src = TP.NONE, "", -1.0, 0.0, ""
    gas = gas_at is not None and d <= gas_at
    lc = lane_change_at is not None and lane_change_at[0] >= d >= lane_change_at[1]
    c = s.update(kind, p_side, p_dist, p_ang, side, v, a, gas, True, dt, src, lc, nav_side, d, 0.0, False)
    caps.append(c)
    a = min(c, 0.0) if c is not None else 0.0
    v = max(v + a * dt, 0.0)
    d -= v * dt
    if v == 0.0:
      break
  return v, caps


def test_route_slows_before_the_blinker():
  for mph in (25, 30, 35, 40, 45):
    v_end, caps = _drive_route(TP.TurnSlow(), mph * CV.MPH_TO_MS, 320.0, "left")
    assert abs(v_end - TP.V_TURN_LEFT) < 1.0, (mph, v_end)            # at turn speed at the corner, no blinker needed
    on = [c for c in caps if c is not None]
    assert on and min(on) >= TP.SLOW_A_MIN
    if mph <= 40:
      assert min(on) > -0.8, (mph, min(on))                          # started early: gentle all the way
  # Dec 14 left (40 mph, blinker 56 m): the old blinker-only -1.0 cap reached the corner ~17 mph
  v_end, _ = _drive_route(TP.TurnSlow(), 40 * CV.MPH_TO_MS, 320.0, "left", blinker_at=56.0)
  assert v_end < TP.V_TURN_LEFT + 1.0


def test_route_slowing_cancels_and_pauses():
  v0 = 35 * CV.MPH_TO_MS
  v_end, _ = _drive_route(TP.TurnSlow(), v0, 300.0, "right", gas_at=150.0)
  assert v_end > 10.0                                                # gas: cancelled for this turn
  s = TP.TurnSlow()
  assert s.update(TP.NONE, "", -1.0, 0.0, "left", v0, 0.0, False, True, 0.05, "", False, "right", 120.0) is None  # blinker the other way wins
  v_end, _ = _drive_route(TP.TurnSlow(), v0, 300.0, "right", lane_change_at=(200.0, 150.0))
  assert abs(v_end - TP.V_TURN_RIGHT) < 1.5                          # lane change into the turn lane only pauses it
  s = TP.TurnSlow()
  assert s.update(TP.NONE, "", -1.0, 0.0, "", v0, 0.0, False, True, 0.05, "", False, "right", 400.0) is None    # too far
  assert s.update(TP.NONE, "", -1.0, 0.0, "", 50 * CV.MPH_TO_MS, 0.0, False, True, 0.05, "", False, "right", 250.0) is None  # too fast
  assert s.update(TP.NONE, "", -1.0, 0.0, "", v0, 0.0, False, False, 0.05, "", False, "right", 120.0) is None   # no op long


def test_route_moving_on_releases_smoothly():
  s, v = TP.TurnSlow(), 30 * CV.MPH_TO_MS
  caps = [s.update(TP.NONE, "", -1.0, 0.0, "", v, -0.5, False, True, 0.05, "", False, "right", d) for d in np.linspace(140, 40, 60)]
  assert caps[-1] is not None and caps[-1] < 0
  rel = _release(s, plan_kind=TP.NONE, plan_side="", plan_distance=-1.0, plan_angle=0.0, side="", v_ego=v, a_prev=-0.5,
                 gas_pressed=False, long_active=True, dt=0.05, nav_side="left", nav_distance=900.0)  # route recalculated
  assert all(b >= a for a, b in itertools.pairwise(rel)) and rel[0] <= caps[-1] + TP.SLOW_RELEASE_JERK * 0.05 + 1e-9
  s = TP.TurnSlow()
  for d in np.linspace(140, 7, 60):
    s.update(TP.NONE, "", -1.0, 0.0, "", v, -0.5, False, True, 0.05, "", False, "right", d)
  held = [s.update(TP.NONE, "", -1.0, 0.0, "", TP.V_TURN_RIGHT + 2, -0.5, False, True, 0.05, "", False, "right", 250.0) for _ in range(5)]
  assert all(c is not None and c < 0 for c in held)                  # next maneuver already showing: still held through the junction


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
    return 0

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


def _dh(on: bool):
  dh = DesireHelper()
  dh.fm_params = FakeParams({FM_TURN_PLAN_DESIRE_PARAM: on})
  dh.alc.update_params = lambda: None
  dh.lane_turn_controller.update_params = lambda: None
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
