"""FM Pilot: EVPilot's Speed Limit Follow on AdventurePilot. Speed Limit Mode is the one choice: Off / Information / Warning
act on nothing, Assist (3) runs AP's Speed Limit Assist, Follow (4) runs EVPilot's Speed Limit Follow, never both. The
resolver (what the screen and the driving model read) is the same in every mode. A lower map limit ahead is handed on to
Follow early (FollowLimit). The car port moves the set speed on each new counter (card -> carcontroller -> CarStateExt)."""
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.rivian.values import CAR as RIVIAN
from opendbc.sunnypilot.car.rivian.carstate_ext import MAX_SET_SPEED, MIN_SET_SPEED
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import approach_handon_distance
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.helpers import set_speed_limit_assist_availability, \
  speed_limit_follow_available
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_follow import FollowLimit, FmSpeedLimitFollow

FollowState = custom.LongitudinalPlanSP.SpeedLimit.FollowState
MPH = CV.MPH_TO_MS


@pytest.fixture(autouse=True)
def prefix():
  with OpenpilotPrefix(shared_download_cache=True):
    yield


def _cp(brand_rivian=True, op_long=True):
  from openpilot.selfdrive.controls.tests.fm_long_scenarios import rivian_cp
  CP, CP_SP = rivian_cp(op_long)
  if not brand_rivian:
    CP.brand = "toyota"
  return CP, CP_SP


@pytest.mark.parametrize("rivian, op_long, ok", [(True, True, True), (True, False, False), (False, True, False)])
def test_follow_only_on_the_rivian_with_openpilot_long(rivian, op_long, ok):
  CP, CP_SP = _cp(rivian, op_long)
  assert speed_limit_follow_available(CP) == ok
  Params().put("SpeedLimitMode", int(Mode.follow), block=True)
  set_speed_limit_assist_availability(CP, CP_SP, Params())
  assert Params().get("SpeedLimitMode", return_default=True) == (Mode.follow if ok else Mode.warning)


def _resolver(current_mph=45., next_mph=0., dist=0.):
  return SimpleNamespace(speed_limit_final_last=current_mph * MPH, next_speed_limit_final=next_mph * MPH, distance=dist,
                         is_metric=False)


def test_follow_limit_is_the_current_limit_without_a_lower_one_ahead():
  fl = FollowLimit()
  assert fl.update(_resolver(45.), 50 * MPH, True) == pytest.approx(45 * MPH) and not fl.ahead
  assert fl.update(_resolver(45.), 50 * MPH, False) == 0.


def test_follow_limit_hands_a_lower_limit_ahead_on_in_time_and_keeps_it():
  fl, v = FollowLimit(), 55 * MPH
  d_on = approach_handon_distance(v, 35 * MPH)
  assert fl.update(_resolver(55., 35., d_on + 20.), v, True) == pytest.approx(55 * MPH)  # too far yet
  assert fl.update(_resolver(55., 35., d_on - 1.), v, True) == pytest.approx(35 * MPH) and fl.ahead
  # slowing down doesn't flick it back, even once below the hand-on distance's speed
  assert fl.update(_resolver(55., 35., 300.), 40 * MPH, True) == pytest.approx(35 * MPH)
  # reached: the map's current limit is the new one, nothing ahead
  assert fl.update(_resolver(35.), 36 * MPH, True) == pytest.approx(35 * MPH) and not fl.ahead
  # a different limit ahead starts over
  fl.update(_resolver(55., 35., d_on - 1.), v, True)
  assert fl.update(_resolver(55., 45., 900.), v, True) == pytest.approx(55 * MPH)


def test_follow_limit_ignores_a_limit_ahead_already_below_our_speed_target():
  fl = FollowLimit()
  assert fl.update(_resolver(55., 35., 10.), 30 * MPH, True) == pytest.approx(55 * MPH)  # already slower than it


@pytest.mark.parametrize("mode, acts", [(Mode.off, False), (Mode.information, False), (Mode.warning, False), (Mode.assist, False),
                                        (Mode.follow, True)])
def test_fm_follow_runs_only_on_follow(mode, acts):
  from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
  Params().put("SpeedLimitMode", int(mode), block=True)
  f = FmSpeedLimitFollow()
  for _ in range(int((5. + 1.) / DT_MDL)):
    f.update(_resolver(45.), True, 55 * MPH, 55 * MPH, True, EventsSP())
  assert (f.slf.counter == 1) == acts
  assert (f.slf.state != FollowState.off) == acts


def _drive(mode, name="speed_limit_below_set_speed", record=None):
  from openpilot.selfdrive.controls.tests import fm_long_scenarios as S
  Params().put("SpeedLimitMode", int(mode), block=True)
  Params().put_bool("IsMetric", False, block=True)
  rec = record or (lambda p: {"resolver": float(p.resolver.speed_limit), "sla": bool(p.sla.is_active),
                               "slf": int(p.slf.slf.counter) if p.slf else -1, "slfState": int(p.slf.slf.state) if p.slf else -1})
  return S.run_planner(name, record=rec)


def test_planner_one_actor_at_a_time_and_the_resolver_is_the_same_in_every_mode():
  """The truck's camera shows 45 mph (20 m/s) with the set speed at 69 mph: Assist caps (AP), Follow chimes and moves the set
  speed after its window (EVPilot), the others do neither. The resolver's limit, which the screen and the driving model's
  speed-limit input read, is identical in all five modes."""
  outs = {m: _drive(m) for m in Mode}
  base = outs[Mode.off]["resolver"]
  assert max(base) > 19.
  for m, o in outs.items():
    assert o["resolver"] == base, m
    assert any(o["sla"]) == (m == Mode.assist), m
    assert (max(o["slf"]) >= 1) == (m == Mode.follow), m
    assert not (any(o["sla"]) and max(o["slf"]) >= 1)


def test_planner_unchanged_without_follow_at_info():
  import json
  from openpilot.selfdrive.controls.tests import fm_long_scenarios as S
  with open(S.GOLDEN) as f:
    golden = json.load(f)["planner"]["speed_limit_below_set_speed"]
  assert S.compare(_drive(Mode.information), golden) < 1e-5  # AP's default Speed Limit Mode


def _rivian_ci():
  from openpilot.selfdrive.controls.tests.fm_long_scenarios import rivian_cp
  CP, CP_SP = rivian_cp(True)
  return interfaces[RIVIAN.RIVIAN_R1](CP, CP_SP)


def test_car_port_moves_the_set_speed_on_a_new_counter_only():
  CI = _rivian_ci()
  CS = CI.CS
  CS.out = structs.CarState(cruiseState=structs.CarState.CruiseState(enabled=True))
  CS.set_speed = 55 * MPH
  cc = CI.CC
  apply = cc.set_speed_request
  assert apply == (0., 0)
  # what carcontroller.update does first; the rest of update needs a full CAN state
  def step(req):
    cc.set_speed_request = req
    speed, counter = cc.set_speed_request
    if counter != cc.set_speed_counter:
      cc.set_speed_counter = counter
      if cc.CP.openpilotLongitudinalControl:
        CS.apply_set_speed(speed, CS.out.cruiseState.enabled)
  step((45 * MPH, 0))
  assert CS.set_speed == pytest.approx(55 * MPH)  # same counter: nothing
  step((45 * MPH, 1))
  assert CS.set_speed == pytest.approx(45 * MPH)
  step((65 * MPH, 1))
  assert CS.set_speed == pytest.approx(45 * MPH)  # same counter again
  CS.out = structs.CarState(cruiseState=structs.CarState.CruiseState(enabled=False))
  step((65 * MPH, 2))
  assert CS.set_speed == pytest.approx(45 * MPH)  # cruise off: never
  CS.out = structs.CarState(cruiseState=structs.CarState.CruiseState(enabled=True))
  step((200 * MPH, 3))
  assert CS.set_speed == pytest.approx(MAX_SET_SPEED)
  step((5 * MPH, 4))
  assert CS.set_speed == pytest.approx(MIN_SET_SPEED)
  step((0., 5))
  assert CS.set_speed == pytest.approx(MIN_SET_SPEED)  # no target: untouched


def test_carcontroller_update_applies_it_first():
  import inspect
  from opendbc.car.rivian.carcontroller import CarController
  src = inspect.getsource(CarController.update)
  assert src.index("self.set_speed_request") < src.index("actuators = CC.actuators")
  assert "CS.apply_set_speed(speed, CS.out.cruiseState.enabled)" in src


def test_alert_wording_and_sounds():
  from openpilot.cereal import messaging
  from openpilot.sunnypilot.selfdrive.selfdrived.events import speed_limit_follow_alert, AudibleAlertSP
  msg = messaging.new_message('longitudinalPlanSP')
  follow = msg.longitudinalPlanSP.speedLimit.follow
  sm = {'longitudinalPlanSP': msg.longitudinalPlanSP}
  follow.target, follow.keep = 35 * MPH, 55 * MPH
  follow.ahead = True
  a = speed_limit_follow_alert(None, None, sm, False, 0, None)
  assert a.alert_text_1.startswith("Limit ahead: set speed to 35") and a.audible_alert == AudibleAlertSP.promptSingleHigh
  follow.ahead = False
  assert speed_limit_follow_alert(None, None, sm, False, 0, None).alert_text_1.startswith("Set speed changing to 35")
  follow.target, follow.keep, follow.confirm = 45 * MPH, 35 * MPH, True
  a = speed_limit_follow_alert(None, None, sm, False, 0, None)
  assert "click + to set" in a.alert_text_1 and a.audible_alert == AudibleAlertSP.promptSpeedLimitRaise
  assert np.isfinite(follow.target)
