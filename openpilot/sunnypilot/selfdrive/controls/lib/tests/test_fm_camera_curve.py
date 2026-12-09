"""FM Pilot Camera Curve Speed (fm_camera_curve.py) and its planner wiring."""
import math
import re
from pathlib import Path
from types import SimpleNamespace

from openpilot.cereal import messaging
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.fm_camera_curve import (
  CAPPING, FmCameraCurveSpeed, JERK_DOWN, JERK_UP, LEAVE_ACCEL, LEAVING, MAX_BRAKE, OFF, PARAM, WATCHING)

REPO = Path(__file__).resolve().parents[6]
HW = 65 * CV.MPH_TO_MS  # 29.1 m/s


def k_for(lat, v=HW):
  return lat / v ** 2


def fm(k=0.0, kr=None, left=True, right=True, fresh=True, offl=-1.6, offr=1.9):
  return SimpleNamespace(rivianLanesFresh=fresh, rivianLeftSeen=left, rivianRightSeen=right,
                         rivianLeftCurvature=k, rivianRightCurvature=k if kr is None else kr,
                         rivianLeftOffset=offl, rivianRightOffset=offr)


def curve(on=True):
  c = FmCameraCurveSpeed()
  c.enabled = on
  return c


def run(c, n, msg, v=HW, long_active=True, override=False, maneuver=False, a_prev=1.0):
  caps = []
  for _ in range(n):
    caps.append(c.update(msg, True, v, long_active, override, maneuver, a_prev))
  return caps


def test_off_by_default_and_on_sunnylink():
  keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
  assert re.search(rf'"{PARAM}", {{PERSISTENT \| BACKUP, BOOL, "0"}}', keys)
  ui = (REPO / "openpilot" / "sunnypilot" / "sunnylink" / "settings_ui_src" / "pages" / "cruise.yaml").read_text()
  assert f"key: {PARAM}" in ui


def test_off_does_nothing_in_a_curve():
  c = curve(on=False)
  assert all(math.isinf(x) for x in run(c, 60, fm(k_for(2.5))))
  assert c.state == OFF


def test_straight_road_never_caps():
  c = curve()
  assert all(math.isinf(x) for x in run(c, 200, fm(k_for(0.3))))
  assert c.state == WATCHING


def test_curve_stops_acceleration_without_a_step():
  c = curve()
  caps = run(c, 60, fm(k_for(1.7)), a_prev=1.2)
  first = next(i for i, x in enumerate(caps) if math.isfinite(x))
  assert first <= 9  # the median needs 7 of 9 frames
  assert caps[first] >= 1.2 - JERK_DOWN * DT_MDL - 1e-9  # starts from the accel already asked for
  assert all(b - a >= -JERK_DOWN * DT_MDL - 1e-9 for a, b in zip(caps[first:], caps[first + 1:], strict=False))
  assert caps[-1] == 0.0 and c.state == CAPPING


def test_already_braking_is_left_alone():
  c = curve()
  caps = run(c, 40, fm(k_for(1.7)), a_prev=-0.8)
  assert all(x >= 0.0 for x in caps if math.isfinite(x))  # never asks for braking below the 2.0 target


def test_sharper_curve_eases_off_no_harder_than_half():
  c = curve()
  caps = run(c, 200, fm(k_for(3.0)), a_prev=0.0)
  assert min(x for x in caps if math.isfinite(x)) >= MAX_BRAKE - 1e-9
  assert caps[-1] == MAX_BRAKE


def test_one_line_alone_or_disagreeing_lines_do_nothing():
  c = curve()
  assert all(math.isinf(x) for x in run(c, 60, fm(k_for(2.5), right=False)))
  assert all(math.isinf(x) for x in run(c, 60, fm(k_for(2.5), kr=k_for(2.5) - 5e-4)))
  assert all(math.isinf(x) for x in run(c, 60, fm(k_for(2.5), fresh=False)))


def test_single_bad_frames_are_filtered():
  c = curve()
  caps = []
  for i in range(200):
    caps.append(c.update(fm(k_for(3.0) if i % 5 == 0 else 0.0), True, HW, True, False, False, 1.0))
  assert all(math.isinf(x) for x in caps)


def test_gates_speed_long_gas():
  msg = fm(k_for(2.0, 35 * CV.MPH_TO_MS))
  assert all(math.isinf(x) for x in run(curve(), 60, msg, v=35 * CV.MPH_TO_MS))
  assert all(math.isinf(x) for x in run(curve(), 60, fm(k_for(2.0)), long_active=False))
  c = curve()
  assert all(math.isinf(x) for x in run(c, 60, fm(k_for(2.0)), override=True))
  assert math.isfinite(run(c, 1, fm(k_for(2.0)), override=False)[0])  # back once the gas is released


def test_release_then_gentle_speed_up():
  c = curve()
  run(c, 60, fm(k_for(1.8)), a_prev=0.0)
  assert c.state == CAPPING
  caps = run(c, int(0.9 / DT_MDL), fm(k_for(1.0)))
  assert c.state == CAPPING and caps[-1] == 0.0  # not yet: 1 s below 1.2 needed
  caps = run(c, int(1.5 / DT_MDL), fm(k_for(1.0)))
  assert c.state == LEAVING
  assert all(b - a <= JERK_UP * DT_MDL + 1e-9 for a, b in zip(caps, caps[1:], strict=False))
  assert max(caps) <= LEAVE_ACCEL + 1e-9
  caps = run(c, int(4.0 / DT_MDL), fm(k_for(1.0)))
  assert c.state == WATCHING and math.isinf(caps[-1])
  finite = [x for x in caps if math.isfinite(x)]
  assert all(b - a <= JERK_UP * DT_MDL + 1e-9 for a, b in zip(finite, finite[1:], strict=False))


def test_curve_returns_while_leaving():
  c = curve()
  run(c, 60, fm(k_for(1.8)), a_prev=0.0)
  run(c, int(2.0 / DT_MDL), fm(k_for(1.0)))  # ~0.7 s of filter lag, then 1 s below 1.2
  assert c.state == LEAVING
  run(c, 15, fm(k_for(1.8)))
  assert c.state == CAPPING


def test_lane_change_holds_the_value_from_before():
  # straight road, then a lane change during which the lines report a sharp curve: no cap
  c = curve()
  run(c, 100, fm(0.0))
  assert all(math.isinf(x) for x in run(c, 80, fm(k_for(2.5)), maneuver=True))
  # 2 s after the blinker the live value counts again
  caps = run(c, int(2.6 / DT_MDL), fm(k_for(2.5)))
  assert all(math.isinf(x) for x in caps[:int(1.9 / DT_MDL)]) and math.isfinite(caps[-1])


def test_lane_change_in_a_curve_keeps_capping():
  c = curve()
  run(c, 100, fm(k_for(1.8)), a_prev=0.0)
  assert c.state == CAPPING
  run(c, 80, fm(0.0, right=False), maneuver=True)  # lines lost mid lane change
  assert c.state == CAPPING and c.lane.holding


def test_line_offset_jump_holds():
  c = curve()
  run(c, 100, fm(0.0))
  run(c, 1, fm(0.0, offl=-1.6, offr=1.9))
  caps = run(c, 20, fm(k_for(2.5), offl=1.9, offr=5.4))  # the camera jumped a lane
  assert all(math.isinf(x) for x in caps) and c.lane.holding


def _sm(k, v=HW, blinker=False, lcs=0, fresh=True):
  fm_msg = messaging.new_message('fmCarState')
  f = fm_msg.fmCarState
  f.rivianLanesFresh = True
  f.rivianLeftSeen = f.rivianRightSeen = True
  f.rivianLeftCurvature = f.rivianRightCurvature = k
  f.rivianLeftOffset, f.rivianRightOffset = -1.6, 1.9
  cs = messaging.new_message('carState')
  cs.carState.vEgo = v
  cs.carState.leftBlinker = blinker
  cc = messaging.new_message('carControl')
  cc.carControl.longActive = True
  md = messaging.new_message('modelV2')
  md.modelV2.meta.laneChangeState = lcs
  msgs = {'fmCarState': f, 'carState': cs.carState, 'carControl': cc.carControl, 'modelV2': md.modelV2}

  class SM(dict):
    seen = {'fmCarState': fresh}
    alive = {'fmCarState': fresh}
  return SM(msgs)


def test_planner_wiring_reads_the_messages():
  c = curve()
  c.params = SimpleNamespace(get_bool=lambda key: key == PARAM)
  caps = [c.update_from_sm(_sm(k_for(1.8)), 0.5) for _ in range(40)]
  assert math.isfinite(caps[-1]) and c.state == CAPPING
  c2 = curve()
  c2.params = c.params
  assert all(math.isinf(c2.update_from_sm(_sm(k_for(1.8), fresh=False), 0.5)) for _ in range(40))
  c3 = curve()
  c3.params = c.params
  assert all(math.isinf(c3.update_from_sm(_sm(k_for(1.8), blinker=True), 0.5)) for _ in range(40))


def test_off_reads_nothing_from_sm():
  c = curve(on=False)
  c.params = SimpleNamespace(get_bool=lambda key: False)
  assert math.isinf(c.update_from_sm({}, 0.5))


def test_planner_output_respects_the_cap():
  src = (REPO / "openpilot" / "selfdrive" / "controls" / "lib" / "longitudinal_planner.py").read_text()
  # the cap joins the candidates before the min, so it bounds every source
  assert src.index("self.fm_curve.update_from_sm") < src.index("min(candidates")
