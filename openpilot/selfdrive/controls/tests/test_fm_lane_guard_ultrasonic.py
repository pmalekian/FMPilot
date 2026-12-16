"""FM Pilot Lane Guard: Watch the Side Sensors (fm_lane_guard_ultrasonic.py, the hooks in lane_guard.py, controlsd). FM Pilot
c6f282951's tests; AdventurePilot port: the controlsd wiring check reads AP's read_lane_guard_params."""
import math
import re
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from openpilot.cereal import messaging
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.lane_guard import OBJECT, TUNES, LaneGuard, LaneGuardStatus, get_lane_guard_curvature, \
  fill_lane_guard_state, GuardInfo
from openpilot.selfdrive.controls.tests.test_lane_guard import V_EGO, make_model
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.fm_lane_guard_ultrasonic import BLIND_ROOM, HOLD_T, NONE_M, OBJECT_MARGIN, \
  PARAM, PERSIST_T, SideGap, UltrasonicObjects

REPO = Path(__file__).resolve().parents[4]
RIVIAN = TUNES["rivian"]
FRAMES = int(round(PERSIST_T / DT_CTRL))
HOLD = int(round(HOLD_T / DT_CTRL))
WIDE = SimpleNamespace(**{**RIVIAN.__dict__, "max_lat_accel": 100.0})  # no clip, to see the raw push


def fm(fl=NONE_M, rl=NONE_M, fr=NONE_M, rr=NONE_M, fresh=True):
  return SimpleNamespace(parkFresh=fresh, parkFrontLeftSide=fl, parkRearLeftSide=rl, parkFrontRightSide=fr, parkRearRightSide=rr)


def settle(guard, md, objects, steps=600, blinker=False):
  c = 0.0
  for _ in range(steps):
    c = guard.update(V_EGO, md, True, blinker, objects=objects)
  return c


def test_off_by_default_on_sunnylink_and_wired():
  keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
  assert re.search(rf'"{PARAM}", {{PERSISTENT \| BACKUP, BOOL, "0"}}', keys)
  ui = (REPO / "openpilot" / "sunnypilot" / "sunnylink" / "settings_ui_src" / "pages" / "steering.yaml").read_text()
  assert f"key: {PARAM}" in ui
  src = (REPO / "openpilot" / "selfdrive" / "controls" / "controlsd.py").read_text()
  # Rivian only (AdventurePilot port: read with LaneGuardEnabled in read_lane_guard_params)
  assert "self.fm_lane_guard_us = self.CP.brand == 'rivian' and self.params.get_bool(FM_LG_US_PARAM)" in src
  assert "'fmCarState'" in src and "objects=objects, centering=centering)" in src


def test_a_short_echo_is_ignored_a_steady_one_counts():
  g = SideGap()
  assert all(g.update(0.4) == NONE_M for _ in range(FRAMES - 1))
  assert g.update(0.4) == 0.4  # after PERSIST_T, not before
  g = SideGap()
  out = [g.update(0.4 if i < FRAMES - 1 else NONE_M) for i in range(FRAMES + 20)]
  assert all(x == NONE_M for x in out)  # one frame short of PERSIST_T
  # a post passing the front then the rear side sensor: two short echoes, the miss between them bridged, still short
  g = SideGap()
  out = [g.update(0.4 if i < 8 or 14 <= i < 22 else NONE_M) for i in range(60)]
  assert all(x == NONE_M for x in out)


def test_it_lets_go_hold_t_after_the_last_close_reading():
  g = SideGap()
  for _ in range(FRAMES):
    g.update(0.4)
  out = [g.update(NONE_M) for _ in range(HOLD + 2)]
  assert all(x == 0.4 for x in out[:HOLD]) and all(x == NONE_M for x in out[HOLD:])
  # a miss longer than HOLD_T starts it over
  out = [g.update(0.4) for _ in range(FRAMES)]
  assert out[-2] == NONE_M and out[-1] == 0.4


def test_dropped_frames_dont_break_it_and_the_farthest_reading_counts():
  g = SideGap()
  out = [g.update(NONE_M if i % 10 == 9 else 0.4) for i in range(FRAMES + 10)]  # a missed frame every 0.1 s
  assert out[-1] == 0.4
  g = SideGap()
  out = [g.update(0.3 if i < FRAMES else 0.5) for i in range(2 * FRAMES)]  # moving away: the farther reading wins
  assert out[-1] == 0.5


def test_objects_per_side_within_the_margin_only():
  u = UltrasonicObjects()
  out = None
  for _ in range(FRAMES):
    out = u.update(fm(fl=0.5, rr=0.9), True)
  assert out == (0.5, None)
  assert u.update(fm(fl=0.5, fresh=False), True) == (None, None)
  assert u.update(fm(fl=0.5), False) == (None, None)


def test_pushes_away_from_something_close_beside():
  md = make_model()
  assert settle(LaneGuard(RIVIAN), md, (None, None)) == 0.0
  assert settle(LaneGuard(RIVIAN), md, (0.4, None)) > 0.0  # left: steer right
  assert settle(LaneGuard(RIVIAN), md, (None, 0.4)) < 0.0
  one = settle(LaneGuard(RIVIAN), md, (0.4, None))
  assert abs(settle(LaneGuard(RIVIAN), md, (0.4, 0.4))) < 0.05 * one  # squeezed: no side wins


def _first_point(md, objects, tune=RIVIAN, left=True, right=True, edges=True):
  info = GuardInfo()
  lines = md.laneLines
  c = get_lane_guard_curvature(V_EGO, md.position.x, md.position.y,
                               (lines[1].x, lines[1].y) if left else None, (lines[2].x, lines[2].y) if right else None,
                               (md.roadEdges[0].x, md.roadEdges[0].y) if edges else None,
                               (md.roadEdges[1].x, md.roadEdges[1].y) if edges else None,
                               tune=tune, info=info, objects=objects)
  return c, info


def test_the_push_never_takes_more_than_the_room_on_the_other_side():
  x = np.interp(1.0, ModelConstants.T_IDXS, make_model().position.x)
  wide = WIDE
  # lane 3.0 m: 0.49 m from the right body side to the right line, less the 0.25 m line margin = 0.24 m of room
  c, info = _first_point(make_model(), (0.1, None), wide)
  assert math.isclose(c, 2 / x ** 2 * (1.5 - RIVIAN.half_width - RIVIAN.line_margin), rel_tol=0.05)
  assert info.source == OBJECT and info.left_object == 0.1
  # a narrower lane leaves less room
  c2, _ = _first_point(make_model(lane_width=2.6), (0.1, None), wide)
  assert 0.0 <= c2 < c
  # nothing seen on the other side: BLIND_ROOM at most
  c3, _ = _first_point(make_model(), (0.1, None), wide, right=False, edges=False)
  assert math.isclose(c3, 2 / x ** 2 * BLIND_ROOM, rel_tol=0.05)
  # only within the margin
  assert _first_point(make_model(), (OBJECT_MARGIN + 0.05, None), wide)[0] == 0.0


def test_the_other_line_never_pushes_toward_the_object():
  # 0.3 m right of centre in a 3.0 m lane: 0.19 m to the right line, inside its 0.25 m margin. Lane Guard alone steers
  # left; with something 0.2 m off the left side it doesn't (and the object can't push into the right line's margin).
  md = make_model(car_y=0.3)
  assert _first_point(md, (None, None), WIDE)[0] < 0.0
  assert _first_point(md, (0.2, None), WIDE)[0] == 0.0
  assert settle(LaneGuard(RIVIAN), md, (0.2, None)) == 0.0
  # mirrored
  md = make_model(car_y=-0.3)
  assert _first_point(md, (None, None), WIDE)[0] > 0.0
  assert _first_point(md, (None, 0.2), WIDE)[0] == 0.0


def test_an_edge_pushes_toward_the_object_only_to_within_its_margin():
  # the edge pushes left, but only until the body is MARGIN (0.15 m) from the object
  x = np.interp(1.0, ModelConstants.T_IDXS, make_model().position.x)
  md = make_model(car_y=0.45, edge=0.0, curve=0.0)  # 0.04 m to the right edge: 0.11 m inside its margin
  free, _ = _first_point(md, (None, None), WIDE, left=False, right=False)
  assert math.isclose(free, -2 / x ** 2 * 0.11, rel_tol=0.05)
  c, _ = _first_point(md, (0.2, None), WIDE, left=False, right=False)
  assert math.isclose(c, -2 / x ** 2 * 0.05, rel_tol=0.05)  # 0.2 - 0.15 of room toward the object


def _shifted(md, per_s):
  # the plan moving right by per_s m each second (left when negative), the lane straight on
  y = np.array(md.position.y) + per_s * np.array(ModelConstants.T_IDXS)
  md.position.y = y.tolist()
  return md


def test_the_gap_ahead_follows_the_plan_against_the_lane():
  x = np.interp(1.0, ModelConstants.T_IDXS, make_model().position.x)
  base, _ = _first_point(make_model(lane_width=3.6, curve=0.0), (0.4, None), WIDE)
  assert math.isclose(base, 2 / x ** 2 * 0.3, rel_tol=0.05)
  # in a curve the lane and the plan bend together: the same
  bent, _ = _first_point(make_model(lane_width=3.6), (0.4, None), WIDE)
  assert math.isclose(bent, base, rel_tol=0.05)
  # the plan already moving away (0.2 m by 1 s): only what's left of the margin
  away, _ = _first_point(_shifted(make_model(lane_width=3.6, curve=0.0), 0.2), (0.4, None), WIDE)
  assert math.isclose(away, 2 / x ** 2 * 0.1, rel_tol=0.05)
  # the plan drifting toward it: more
  toward, _ = _first_point(_shifted(make_model(lane_width=3.6, curve=0.0), -0.1), (0.4, None), WIDE)
  assert toward > base


def test_paused_with_the_blinker():
  assert settle(LaneGuard(RIVIAN), make_model(), (0.4, None), blinker=True) == 0.0


def test_without_objects_lane_guard_is_unchanged():
  rng = np.random.default_rng(0)
  for _ in range(20):
    md = make_model(car_y=float(rng.uniform(-0.6, 0.6)), lane_width=float(rng.uniform(2.4, 4.0)), edge=float(rng.uniform(0.0, 1.5)))
    a, b = LaneGuard(RIVIAN), LaneGuard(RIVIAN)
    for _ in range(100):
      assert a.update(V_EGO, md, True) == b.update(V_EGO, md, True, objects=(None, None))


def test_logged():
  msg = messaging.new_message('carControlSP')
  info = GuardInfo(left_object=0.4, source=OBJECT)
  fill_lane_guard_state(msg.carControlSP.laneGuard, True, LaneGuardStatus(active=True, curvature=0.001, info=info))
  lg = msg.carControlSP.laneGuard
  assert str(lg.source) == "ultrasonic" and math.isclose(lg.leftObjectGap, 0.4, rel_tol=1e-6) and lg.rightObjectGap == 0.0
