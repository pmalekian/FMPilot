"""FM Pilot Camera Curve Speed (fm_camera_curve.py) and its planner wiring."""
import math
import re
from pathlib import Path
from types import SimpleNamespace

from openpilot.cereal import log, messaging
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.fm_camera_curve import (
  CAPPING, FmCameraCurveSpeed, JERK_DOWN, JERK_UP, LEAVE_ACCEL, LEAVING, MAX_BRAKE, OFF, PARAM, WATCHING)
import itertools

import numpy as np
import pytest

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
  assert all(b - a <= JERK_UP * DT_MDL + 1e-9 for a, b in itertools.pairwise(caps))
  assert max(caps) <= LEAVE_ACCEL + 1e-9
  caps = run(c, int(4.0 / DT_MDL), fm(k_for(1.0)))
  assert c.state == WATCHING and math.isinf(caps[-1])
  finite = [x for x in caps if math.isfinite(x)]
  assert all(b - a <= JERK_UP * DT_MDL + 1e-9 for a, b in itertools.pairwise(finite))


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


# The real planner on a closed-loop synthetic highway curve (fm_long_scenarios "gentle_curve_with_camera": 58 mph, the
# model asking +0.15 then easing to -0.2 while Rivian's camera reports a 2.0 m/s² lane curve and the model's plan 1.3 m/s²).
# Rule with the Curve Speed dropdown: the camera cap joins the planner's min(), so the lowest cap wins in every mode and it
# never adds acceleration.

def _drive(curve_mode, camera):
  from openpilot.common.params import Params
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.selfdrive.controls.tests import fm_long_scenarios as S
  with OpenpilotPrefix(shared_download_cache=True):
    Params().put("FM_CurveBoost", curve_mode, block=True)
    Params().put_bool(PARAM, camera, block=True)
    return S.run_planner("gentle_curve_with_camera", record=lambda p: {
      "cap": float(p.fm_camera_curve.cap) if p.fm_camera_curve.active else 99., "state": p.fm_camera_curve.state})


@pytest.mark.parametrize("curve_mode", [0, 1, 2, 3])  # Off, Hold, Light Boost, AP Curve Speed Control
def test_planner_lowest_cap_wins_with_every_curve_mode(curve_mode):
  without, cam = _drive(curve_mode, False), _drive(curve_mode, True)
  assert all(c == 99. for c in without["cap"])  # off: no cap, nothing read
  assert CAPPING in cam["state"]
  a, cap = np.array(cam["aTarget"]), np.array(cam["cap"])
  capped = cap < 99.
  assert np.all(a[capped] <= cap[capped] + 1e-6)  # the camera cap bounds the output in every mode
  # it never asks for more than the same mode without it while capping (the plant diverges after, so compare while capping
  # first starts)
  first = int(np.argmax(capped))
  assert np.all(a[:first] == np.array(without["aTarget"][:first]))
  assert np.max(a[capped]) <= 0.5 + 1e-6  # no speeding up through the curve beyond the leave ramp


def test_planner_camera_cap_holds_back_light_boost():
  """As the curve ends the model asks to speed up again and Light Boost adds to it; the camera, still in the curve for its
  1 s release, holds the acceleration at 0, then lets it rise at most +0.5 m/s² while leaving."""
  light, light_cam = _drive(2, False), _drive(2, True)
  end = slice(int(10.1 / DT_MDL), int(10.8 / DT_MDL))
  assert np.min(np.array(light["aTarget"][end])) > 0.1
  assert np.max(np.array(light_cam["aTarget"][end])) <= 1e-6


def test_planner_unchanged_with_camera_off_publishes_state():
  from openpilot.selfdrive.controls.tests import fm_long_scenarios as S
  import json
  with open(S.GOLDEN) as f:
    golden = json.load(f)["planner"]["gentle_curve_with_camera"]
  assert S.compare(_drive(0, False), golden) < 1e-5


def test_curve_comparison_uses_independent_inputs_and_does_not_change_live_cap():
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_camera_curve import CameraCurveComparison
  shadows = CameraCurveComparison()
  live = curve(False)
  live.params = SimpleNamespace(get_bool=lambda _: False)
  sm = _sm(0.)
  f = sm['fmCarState']
  f.rivianGeometryValid = True
  for line in (f.rivianLeftGeometry, f.rivianRightGeometry):
    line.quadratic = 32753 + round(k_for(2.5) / 2.24e-6)
    line.cubic = 60000  # must have no effect on curvature at the truck
  for _ in range(50):
    assert math.isinf(live.update_from_sm(sm, 0.5))
    assert shadows.update(sm, 0.5) is None
  msg = messaging.new_message('longitudinalPlanSP')
  shadows.fill(msg.longitudinalPlanSP)
  with log.Event.from_bytes(msg.to_bytes()) as wire:
    lp = wire.longitudinalPlanSP
    assert lp.fmCameraShadowValid
    assert lp.fmCameraCurveShadow.curvatureValid and lp.fmCameraCurveShadow.curvature == 0
    assert lp.fmCameraCurveTrial.curvatureValid
    assert not lp.fmCameraCurve.active and not lp.fmCameraCurveShadow.active
    assert lp.fmCameraCurveTrial.active and lp.fmCameraCurveTrial.aCap == MAX_BRAKE
    assert lp.fmCameraCurveTrial.lateralAccel == pytest.approx(2.5, abs=0.002)
  sm['carState'].gasPressed = True
  shadows.update(sm, 0.5)
  assert not shadows.current.active and not shadows.trial.active
  f.rivianGeometryValid = False
  for _ in range(50):
    shadows.update(sm, 0.5)
  plan = messaging.new_message('longitudinalPlanSP').longitudinalPlanSP
  shadows.fill(plan)
  assert plan.fmCameraShadowValid and plan.fmCameraCurveShadow.curvatureValid
  assert not plan.fmCameraCurveTrial.curvatureValid and plan.fmCameraCurveTrial.curvature == 0


def test_curve_comparison_closed_loop_matches_no_comparison(monkeypatch):
  from openpilot.common.params import Params
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.selfdrive.controls.tests import fm_long_scenarios as S

  messages = S.messages

  def with_trial(*args, **kwargs):
    msgs = messages(*args, **kwargs)
    fm_msg = msgs['fmCarState']
    fm_msg.rivianGeometryValid = True
    for line in (fm_msg.rivianLeftGeometry, fm_msg.rivianRightGeometry):
      line.quadratic = 32753 + 1800
    return msgs

  def without_comparison(cp, cp_sp, sc):
    planner = LongitudinalPlanner(cp, cp_sp, init_v=sc["v0"])
    planner.fm_curve_comparison = None
    return planner

  monkeypatch.setattr(S, 'messages', with_trial)
  with OpenpilotPrefix(shared_download_cache=True):
    Params().put_bool(PARAM, False, block=True)
    baseline = S.run_planner("gentle_curve_with_camera", planner_factory=without_comparison)
    tested = S.run_planner("gentle_curve_with_camera", record=lambda p: {
      "live": p.fm_camera_curve.active, "old": p.fm_curve_comparison.current.active, "trial": p.fm_curve_comparison.trial.active})
  assert any(tested["old"]) and any(tested["trial"]) and not any(tested["live"])
  for key in baseline:
    np.testing.assert_array_equal(tested[key], baseline[key])
