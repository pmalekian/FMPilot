"""FM Pilot Turn Slow by Corner Shape (FM_TurnPlanSlowGeometry, off by default): Turn Slow's target lowered to the speed
Junction Turn can steer the corner at, v = max(4, sqrt(A x R x scale)), when the junction is the slow turn's. It never
raises the target, and off (or without a junction for the turn) Turn Slow is exactly what it was."""
import math
from itertools import pairwise
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive import fm_turnd
from openpilot.sunnypilot.selfdrive.controls.lib import fm_junction_turn as JT
from openpilot.sunnypilot.selfdrive.controls.lib import fm_turn_plan as TP

REPO = Path(__file__).resolve().parents[6]
DT = 0.05
NO_GEO = object()  # call TurnSlow.update without the argument at all (the code before this feature)


def geo(ok=True, j_side=-1, j_dist=80.0, radius=8.5, t_side="left", t_dist=80.0, a_lat=2.5, scale=1.3):
  return TP.geometry_turn_speed(ok, j_side, j_dist, radius, t_side, t_dist, a_lat, scale)


# --- the closed form ---

def test_the_speed_junction_turn_can_steer_the_corner_at():
  assert geo() == pytest.approx(math.sqrt(2.5 * 8.5 * 1.3)) == pytest.approx(5.26, abs=0.005)   # A 2.5, 130 %, R 8.5 m
  assert geo(scale=1.0) == pytest.approx(math.sqrt(2.5 * 8.5))                                   # 4.61 m/s
  assert geo(a_lat=3.2, scale=1.3, radius=9.0) == pytest.approx(math.sqrt(3.2 * 9.0 * 1.3))
  # that is exactly where Junction Turn's cap stops binding: A / v^2 = 1 / (R x scale)
  v = geo()
  assert 2.5 / v ** 2 == pytest.approx(1.0 / (8.5 * 1.3))
  assert geo(j_side=1, t_side="right") == pytest.approx(5.26, abs=0.005)


def test_floor_at_4_ms():
  assert geo(radius=3.0, scale=1.0) == TP.GEO_V_MIN == 4.0      # sqrt(2.5 x 3) = 2.7: not that slow
  assert geo(radius=6.4, scale=1.0) == pytest.approx(4.0)      # sqrt(16) = 4: right at the floor
  assert geo(radius=6.5, scale=1.0) > 4.0


@pytest.mark.parametrize("kw", [
  {"ok": False},                                  # no valid junction / no path
  {"j_side": 1},                                  # the junction turns right, the slow turn is a left
  {"j_side": 0},                                  # a slight junction (no side)
  {"t_side": ""},                                 # no slow turn
  {"j_dist": 105.0}, {"j_dist": 55.0},            # 25 m or more apart: not the same corner
  {"t_dist": 110.0},
  {"radius": 0.0}, {"radius": -5.0}, {"radius": float('nan')},
  {"j_dist": float('nan')}, {"a_lat": 0.0}, {"scale": 0.0},
])
def test_no_target_unless_the_junction_is_the_slow_turns(kw):
  assert geo(**kw) == 0.0


def test_distance_window():
  assert geo(j_dist=80.0 + 24.9) > 0.0 and geo(j_dist=80.0 - 24.9) > 0.0
  assert geo(j_dist=80.0 + 25.0) == 0.0 and geo(j_dist=80.0 - 25.0) == 0.0


@pytest.mark.parametrize("side, angle", [("left", -90.0), ("right", 90.0), ("left", -45.0), ("right", 40.0)])
def test_it_only_ever_lowers_the_target(side, angle):
  const = TP.turn_speed(angle, side)
  assert TP.slow_target(angle, side, None) == const and TP.slow_target(angle, side, 0.0) == const   # off / none: the constant
  for radius in np.linspace(1.0, 60.0, 119):
    v = TP.slow_target(angle, side, geo(radius=float(radius), j_side=-1 if side == "left" else 1, t_side=side))
    assert TP.GEO_V_MIN <= v <= const                    # never above the constant, never under 4 m/s
  assert TP.slow_target(-90.0, "left", 5.26) == 5.26     # a tight left: 6.1 -> 5.26
  assert TP.slow_target(-90.0, "left", 8.7) == TP.V_TURN_LEFT   # a wide one (R 30 m): the constant stands


# --- TurnSlow with the geometric target ---

def step(s, d, v, a, side="left", geo_v=NO_GEO, blinker=True):
  bl = side if blinker else ""
  args = (TP.TURN if bl else TP.NONE, bl, d if bl else -1.0, -90.0 if side == "left" else 90.0, bl, v, a, False, True,
          DT, "navOsm", False, side, d, 0.0, False, True)
  return s.update(*args) if geo_v is NO_GEO else s.update(*args, geo_v)


def approach(geo_at, v0=30 * CV.MPH_TO_MS, d0=200.0, side="left"):
  """closed loop from d0: the truck follows the cap; geo_at(d) -> the geo_v_turn argument (NO_GEO: not passed).
  Returns (caps, speed at the junction, the TurnSlow)"""
  s = TP.TurnSlow()
  v, d, a, caps = v0, d0, 0.0, []
  while d > 0.0:
    c = step(s, d, v, a, side, geo_at(d))
    caps.append(c)
    a = min(c, 0.0) if c is not None else 0.0
    v = max(v + a * DT, 0.0)
    d -= v * DT
  return caps, v, s


def test_off_and_no_junction_are_exactly_turn_slow_as_it_was():
  before, v_before, _ = approach(lambda d: NO_GEO)
  for name, arg in (("off", None), ("on, no junction for this turn", 0.0), ("on, a wide corner", 8.7)):
    caps, v, s = approach(lambda d, arg=arg: arg)
    assert caps == before and v == v_before, name        # the same floats, frame for frame
    assert s.v_turn == TP.V_TURN_LEFT
  assert v_before == pytest.approx(TP.V_TURN_LEFT, abs=0.6)


def test_a_tight_corner_lowers_the_arrival_speed():
  _, v_const, _ = approach(lambda d: None)
  caps, v_geo, s = approach(lambda d: 5.26)
  assert s.v_turn == 5.26 and s.v_geo == 5.26
  assert v_geo == pytest.approx(5.26, abs=0.6) and v_geo < v_const - 0.5     # ~1.9 mph slower into the corner
  real = [c for c in caps if c is not None]
  assert min(real) >= TP.SLOW_A_MIN                                          # still Turn Slow's own limits
  steps = [b - a for a, b in pairwise(real)]
  assert min(steps) >= -TP.SLOW_JERK * DT - 1e-9                             # and its jerk limit


def test_a_frame_without_the_junction_keeps_this_turns_target():
  # the junction drops out between 120 and 90 m: the target doesn't bounce back to the constant
  caps, v, s = approach(lambda d: 0.0 if 90.0 < d < 120.0 else 5.26)
  steady, v_steady, _ = approach(lambda d: 5.26)
  assert caps == steady and v == v_steady
  # it turns up late (from 60 m): lowered from there, without a step in the cap
  caps, v, s = approach(lambda d: 5.26 if d < 60.0 else 0.0)
  real = [c for c in caps if c is not None]
  assert s.v_turn == 5.26 and min(b - a for a, b in pairwise(real)) >= -TP.SLOW_JERK * DT - 1e-9
  assert v < TP.V_TURN_LEFT


def test_the_target_is_per_turn_and_cleared_when_off():
  s = TP.TurnSlow()
  v = 30 * CV.MPH_TO_MS
  for d in np.linspace(150.0, 100.0, 30):
    step(s, d, v, 0.0, "left", 5.26)
  assert s.v_geo == 5.26
  step(s, 140.0, v, 0.0, "right", 0.0)       # a different turn (the other side), no junction for it yet
  assert s.v_geo is None and s.v_turn == TP.V_TURN_RIGHT
  for d in np.linspace(150.0, 100.0, 30):
    step(s, d, v, 0.0, "right", 4.8)
  assert s.v_geo == 4.8 and s.v_turn == 4.8
  step(s, 99.0, v, 0.0, "right", None)       # the setting turned off: the constant again
  assert s.v_geo is None and s.v_turn == TP.V_TURN_RIGHT
  # the route moving on to the next turn the same way (distance jumps up): a fresh start too
  s = TP.TurnSlow()
  for d in np.linspace(150.0, 100.0, 30):
    step(s, d, v, 0.0, "left", 5.26)
  step(s, 280.0, v, 0.0, "left", 0.0)
  assert s.v_geo is None


# --- fm_turnd: the junction from the last loop ---

class FakeParams:
  def __init__(self, values):
    self.values = values

  def get_bool(self, k):
    return bool(self.values.get(k, False))

  def get(self, k, return_default=False):
    return self.values.get(k)


def junction(valid=True, path=True, angle=-88.0, dist=80.0, radius=8.5):
  return SimpleNamespace(valid=valid, pathValid=path, turnAngle=angle, distance=dist, pathRadius=radius)


def test_fm_turnd_reads_the_settings_and_uses_last_loops_junction():
  g = fm_turnd.SlowGeometry(FakeParams({}))
  g.refresh()
  assert (g.on, g.a_lat, g.radius_scale) == (False, JT.A_LAT_CAP, 1.0)        # defaults: off, 2.5, the map's radius
  g = fm_turnd.SlowGeometry(FakeParams({TP.GEO_PARAM: True, JT.PARAM_A_LAT: 25, JT.PARAM_RADIUS_SCALE: 130}))
  g.refresh()
  assert (g.on, g.a_lat, g.radius_scale) == (True, 2.5, 1.3)
  assert g.target("left", 80.0, 10.0, 100.0) == 0.0                           # nothing described yet
  g.remember(junction(), 100.0)
  assert g.target("left", 80.0, 0.0, 100.2) == pytest.approx(5.26, abs=0.005)
  assert g.target("right", 80.0, 0.0, 100.2) == 0.0                           # the other side
  assert g.target("left", 120.0, 0.0, 100.2) == 0.0                           # not the same corner
  # the junction's distance is moved on by what was driven since it was described (0.2 s at 15 m/s = 3 m)
  g.remember(junction(dist=107.0), 100.0)
  assert g.target("left", 80.0, 0.0, 100.2) == 0.0 and g.target("left", 80.0, 15.0, 100.2) > 0.0
  g.remember(junction(), 100.0)
  assert g.target("left", 80.0, 0.0, 101.5) == 0.0                            # a stale junction
  g.remember(junction(path=False), 100.0)
  assert g.target("left", 80.0, 0.0, 100.2) == 0.0
  g.remember(junction(), 100.0)
  g.remember(None, 100.2)                                                     # not described this loop (off / failed)
  assert g.target("left", 80.0, 0.0, 100.4) == 0.0

  class Broken:
    def get_bool(self, k):
      raise RuntimeError("params")
  g = fm_turnd.SlowGeometry(Broken())
  g.refresh()
  assert g.on is False


# --- plannerd's Turn Slow takes it from fmTurnPlan ---

def planner_sm(dist, geo_target, v=30 * CV.MPH_TO_MS):
  cs = SimpleNamespace(leftBlinker=True, rightBlinker=False, vEgo=v, gasPressed=False, steeringPressed=False, steeringTorque=0.0)
  cc = SimpleNamespace(longActive=True, cruiseControl=SimpleNamespace(override=False))
  tp = SimpleNamespace(kind="turn", side=-1, distance=dist, angle=-90.0, source="navOsm", navValid=True, navSide=-1,
                       navDistance=dist, navAngle=-90.0, navSlight=False, slowTargetGeometry=geo_target)
  data = {'carState': cs, 'carControl': cc, 'fmTurnPlan': tp, 'modelV2': SimpleNamespace(meta=SimpleNamespace(laneChangeState=0))}
  return SimpleNamespace(seen={'fmTurnPlan': True}, alive={'fmTurnPlan': True}, recv_time={'fmTurnPlan': time.monotonic()},
                         __getitem__=None, data=data)


class _SM:
  def __init__(self, ns):
    self.seen, self.alive, self.recv_time, self.data = ns.seen, ns.alive, ns.recv_time, ns.data

  def __getitem__(self, k):
    return self.data[k]


@pytest.mark.parametrize("on, geo_target, expected", [(False, 5.26, TP.V_TURN_LEFT), (True, 5.26, 5.26),
                                                       (True, 0.0, TP.V_TURN_LEFT), (True, 8.7, TP.V_TURN_LEFT)])
def test_planner_uses_the_published_target_only_when_on(on, geo_target, expected):
  tsp = TP.TurnSlowPlanner(DT)
  tsp.params = FakeParams({TP.SLOW_PARAM: True, TP.GEO_PARAM: on, TP.SLOW_BLINKER_PARAM: True})
  for d in np.linspace(120.0, 100.0, 20):
    cap = tsp.update_from_sm(_SM(planner_sm(float(d), geo_target)), 0.0)
  assert tsp.geometry is on and cap is not None
  assert tsp.slow.v_turn == pytest.approx(expected)


def test_planner_off_is_frame_for_frame_the_planner_before():
  def caps(on, geo_target):
    tsp = TP.TurnSlowPlanner(DT)
    tsp.params = FakeParams({TP.SLOW_PARAM: True, TP.GEO_PARAM: on, TP.SLOW_BLINKER_PARAM: True})
    out, a = [], 0.0
    for d in np.linspace(150.0, 20.0, 130):
      sm = _SM(planner_sm(float(d), geo_target))
      sm.recv_time['fmTurnPlan'] = time.monotonic()
      c = tsp.update_from_sm(sm, a)
      a = c if c is not None else 0.0
      out.append(None if c is None else round(c, 3))   # (the plan's age is wall time: sub-ms differences)
    return out
  off = caps(False, 5.26)
  assert off == caps(False, 0.0) == caps(True, 0.0)
  assert caps(True, 5.26) != off


# --- wiring ---

def test_wiring_params_and_log_field():
  turnd = (REPO / "openpilot/sunnypilot/selfdrive/fm_turnd.py").read_text()
  pick = turnd.index("t_side, t_dist, t_angle, _, _ = TP.pick_slow_turn(require_blinker)(")
  target = turnd.index("geo = slow_geo.target(t_side, t_dist, cs.vEgo, now) if t_side else 0.0")
  slow = turnd.index("plan.nav_angle, plan.nav_slight, require_blinker, geo if slow_geo.on else None)")
  used = turnd.index("tp.slowTarget = TP.slow_target(t_angle, t_side, slow.v_geo) if t_side else 0.0")
  junction_log = turnd.index("jlog.update(sm, osm.graph, look, SIDE[side], lat, lon, h, cs.vEgo, dt, tp)")
  remember = turnd.index("slow_geo.remember(tp.junction if described else None, now)")
  assert pick < target < slow < used < junction_log < remember   # last loop's junction feeds this loop's slowdown
  assert "tp.slowTargetGeometry = geo" in turnd and "slow_geo.refresh()" in turnd
  plan = (REPO / "openpilot/sunnypilot/selfdrive/controls/lib/fm_turn_plan.py").read_text()
  assert "self.geometry = self.params.get_bool(GEO_PARAM)" in plan and "self.require_blinker, geo)" in plan
  keys = (REPO / "openpilot/common/params_keys.h").read_text()
  assert '{"FM_TurnPlanSlowGeometry", {PERSISTENT | BACKUP, BOOL, "0"}}' in keys   # off by default
  from openpilot.cereal import custom
  assert custom.FmTurnPlan.schema.fields['slowTargetGeometry'].proto.ordinal.explicit == 26
  assert custom.FmTurnPlan.new_message().slowTargetGeometry == 0.0
