"""FM Pilot Curve Speed (FM_CurveBoost): Off = openpilot, Hold = openpilot's boost without its curve slowdown (backstop
at 3.2), Light Boost = Hold plus part of the boost in gentle road curves (never less boost than Off), AP Curve Speed
Control = AdventurePilot's controllers with openpilot's slowdown as in Off. Only one at a time.
FM Pilot's tests (c6f282951) plus the AP Curve Speed Control mode."""
import pytest

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, MAX_ACCEL_OFFSET, MAX_LAT_ACCEL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.fm_curve_boost import (BACKSTOP_LAT_ACCEL, CURVE_AP_CSC, CURVE_HOLD, CURVE_LIGHT,
                                                                      CURVE_OFF, LIGHT_GATE, PARAM_CURVE_BOOST, CurveAccelBoost,
                                                                      FmCurveBoost, ap_curve_speed_control_enabled, parse_curve_mode,
                                                                      predicted_lat_accel)
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.curve_speed_controller import CurveSpeedController
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.lateral_load_governor import LateralLoadGovernor
from openpilot.sunnypilot.selfdrive.controls.lib.fm_evp_long_modes import FmEvpLongModes

V = 20.0  # m/s, 45 mph


def _sm(lat_accel, v=V, plan_v=None, model_a=0.0, lead=False, blinker=False, stop=False,
        personality=log.LongitudinalPersonality.aggressive):
  plan_v = v if plan_v is None else plan_v
  model = log.ModelDataV2.new_message()
  t = ModelConstants.T_IDXS
  model.init('position').t = list(t)
  model.position.x = [plan_v * ti for ti in t]
  model.init('velocity').x = [plan_v] * len(t)
  model.init('orientationRate').z = [lat_accel / plan_v] * len(t)
  model.init('action').desiredAcceleration = model_a
  model.action.shouldStop = stop
  return {'modelV2': model, 'vehicleParameters': log.VehicleParameters.new_message(roll=0.0),
          'carState': car.CarState.new_message(vEgo=v, leftBlinker=blinker),
          'radarState': log.RadarState.new_message(leadOne={'present': lead}),
          'selfdriveState': log.SelfdriveState.new_message(personality=personality)}


def _run(fm, sm, mode, seconds=2.0, scc_vision=False):
  comma = CurveSpeed(DT_MDL)
  for _ in range(round(seconds / DT_MDL)):
    offset = 0.0 if scc_vision else comma.update(sm['modelV2'], 0.0)
    fm.update(sm, offset, mode, scc_vision=scc_vision)
  return offset


def _boost(sm, mode, seconds=3.0, model_a=0.3):
  """Total boost after `seconds` in a steady state, through FmCurveBoost + CurveAccelBoost as the planner wires them."""
  fm, boost, comma = FmCurveBoost(), CurveAccelBoost(), CurveSpeed(DT_MDL)
  for _ in range(round(seconds / DT_MDL)):
    fm.update(sm, comma.update(sm['modelV2'], 0.0), mode)
    out = boost.update(sm, model_a, fm.boost_curve_offset, fm.gate_floor)
  return out - model_a


@pytest.mark.parametrize("stored, mode", [(None, CURVE_OFF), (0, CURVE_OFF), (1, CURVE_HOLD), (2, CURVE_LIGHT), (3, CURVE_AP_CSC),
                                          (7, CURVE_OFF)])
def test_param_values(stored, mode):
  assert parse_curve_mode(stored) == mode


def test_param_read_default_off():
  with OpenpilotPrefix(shared_download_cache=True):
    assert FmEvpLongModes().curve_mode == CURVE_OFF
    Params().put(PARAM_CURVE_BOOST, CURVE_LIGHT, block=True)
    assert FmEvpLongModes().curve_mode == CURVE_LIGHT


def test_predicted_lat_accel_matches_curvespeed_measure():
  assert predicted_lat_accel(_sm(2.0)['modelV2'], 0.0) == pytest.approx(2.0)
  assert predicted_lat_accel(_sm(2.0)['modelV2'], 0.05) == pytest.approx(abs(2.0 - 9.81 * 0.05), rel=1e-3)


@pytest.mark.parametrize("lat, plan_v", [(0.5, V + 2), (1.2, V), (2.5, V - 1), (3.0, V + 2)])
def test_curve_accel_boost_without_floor_is_openpilots(lat, plan_v):
  sm = _sm(lat, plan_v=plan_v)
  ours, theirs = CurveAccelBoost(), AccelBoost()
  for i in range(60):
    off = -0.1 if i > 30 and lat >= MAX_LAT_ACCEL else 0.0
    assert ours.update(sm, 0.4, off) == pytest.approx(theirs.update(sm, 0.4, off))


@pytest.mark.parametrize("mode", [CURVE_OFF, CURVE_AP_CSC])
def test_off_is_openpilot(mode):
  fm = FmCurveBoost()
  offset = _run(fm, _sm(3.0), mode)
  assert offset == pytest.approx(-MAX_ACCEL_OFFSET)
  assert fm.slow_offset == fm.boost_curve_offset == fm.assist_curve_offset == offset and fm.gate_floor == 0.0


@pytest.mark.parametrize("mode", [CURVE_HOLD, CURVE_LIGHT])
def test_hold_and_light_skip_openpilot_slowdown_below_backstop(mode):
  fm = FmCurveBoost()
  assert _run(fm, _sm(3.0), mode) < 0.0  # openpilot would slow here
  assert fm.slow_offset == 0.0
  assert fm.boost_curve_offset < 0.0 and fm.assist_curve_offset < 0.0  # no boost, no Set Speed Assist past 2.8


@pytest.mark.parametrize("mode", [CURVE_HOLD, CURVE_LIGHT])
def test_backstop_slows_in_sharp_curves(mode):
  fm = FmCurveBoost()
  _run(fm, _sm(BACKSTOP_LAT_ACCEL + 0.2), mode)
  assert fm.slow_offset == pytest.approx(-MAX_ACCEL_OFFSET)


@pytest.mark.parametrize("mode", [CURVE_HOLD, CURVE_LIGHT])
def test_scc_vision_owns_curve_slowing(mode):
  fm = FmCurveBoost()
  _run(fm, _sm(BACKSTOP_LAT_ACCEL + 0.5), mode, scc_vision=True)
  assert fm.slow_offset == 0.0 and fm.boost_curve_offset < 0.0


def test_light_boost_in_gentle_curve_when_plan_holds_speed():
  sm = _sm(1.2, plan_v=V - 0.5)  # plan slightly below current speed: openpilot's gate is closed
  assert _boost(sm, CURVE_OFF) == pytest.approx(0.0, abs=1e-3)
  assert _boost(sm, CURVE_HOLD) == pytest.approx(0.0, abs=1e-3)
  bias, gain = 0.3, 0.2  # aggressive
  assert _boost(sm, CURVE_LIGHT) == pytest.approx(LIGHT_GATE * (bias * (1 - 0.05) + gain * 0.3), abs=0.03)


@pytest.mark.parametrize("kw", [{'lat': 0.5}, {'lat': 2.0}, {'lat': 2.5}, {'lat': 1.2, 'v': 8.0}, {'lat': 1.2, 'lead': True},
                                {'lat': 1.2, 'blinker': True}, {'lat': 1.2, 'stop': True}, {'lat': 1.2, 'model_a': -0.8}])
def test_light_boost_stays_off(kw):
  lat = kw.pop('lat')
  v = kw.pop('v', V)
  fm = FmCurveBoost()
  _run(fm, _sm(lat, v=v, plan_v=v - 0.5, **kw), CURVE_LIGHT)
  assert fm.gate_floor == 0.0


@pytest.mark.parametrize("lat, plan_v", [(0.5, V + 2), (0.5, V - 0.5), (1.2, V + 2), (1.2, V - 0.5), (1.8, V), (2.5, V + 2),
                                         (3.0, V + 2), (3.5, V + 2)])
def test_never_less_boost_than_off(lat, plan_v):
  sm = _sm(lat, plan_v=plan_v)
  off, hold, light = (_boost(sm, m) for m in (CURVE_OFF, CURVE_HOLD, CURVE_LIGHT))
  assert hold >= off - 1e-6 and light >= hold - 1e-6


def test_light_boost_is_bounded():
  """At most LIGHT_GATE of the aggressive boost: +0.15 m/s² bias plus 10 % of the model's accel."""
  sm = _sm(1.2, plan_v=V - 0.5)
  assert _boost(sm, CURVE_LIGHT, seconds=10.0, model_a=1.0) <= LIGHT_GATE * (0.3 + 0.2 * 1.0) + 1e-6


def test_light_boost_fades_with_speed_and_curve():
  fm = FmCurveBoost()
  _run(fm, _sm(1.75, plan_v=V - 0.5), CURVE_LIGHT)
  assert fm.gate_floor == pytest.approx(LIGHT_GATE / 2, abs=0.01)
  fm = FmCurveBoost()
  v = 22.5 * CV.MPH_TO_MS
  _run(fm, _sm(1.2, v=v, plan_v=v - 0.5), CURVE_LIGHT)
  assert fm.gate_floor == pytest.approx(LIGHT_GATE / 2, abs=0.01)


@pytest.mark.parametrize("mode, csc", [(CURVE_OFF, False), (CURVE_HOLD, False), (CURVE_LIGHT, False), (CURVE_AP_CSC, True)])
def test_ap_curve_speed_control_only_from_the_dropdown(mode, csc):
  """AP's Curve Speed Control and its governor run only on "AP Curve Speed Control", whatever AP's old toggle says, so the
  four modes never combine."""
  with OpenpilotPrefix(shared_download_cache=True):
    params = Params()
    for old_toggle in (False, True):
      params.put_bool("CurveSpeedControl", old_toggle, block=True)
      params.put(PARAM_CURVE_BOOST, mode, block=True)
      assert ap_curve_speed_control_enabled(params) == csc
      assert CurveSpeedController().enabled == csc
      assert LateralLoadGovernor().enabled == csc
      assert FmEvpLongModes().curve_mode == mode


def test_ap_curve_speed_control_off_by_default():
  with OpenpilotPrefix(shared_download_cache=True):
    assert not ap_curve_speed_control_enabled(Params())
    assert not CurveSpeedController().enabled and not LateralLoadGovernor().enabled


def _drive(name, mode, **params):
  from openpilot.selfdrive.controls.tests import fm_long_scenarios as S
  with OpenpilotPrefix(shared_download_cache=True):
    Params().put(PARAM_CURVE_BOOST, mode, block=True)
    for k, v in params.items():
      Params().put(k, v, block=True)
    return S.run_planner(name)


def test_planner_modes_in_a_sharp_curve():
  """3.1 m/s² predicted at ~48 mph through the real planner: Off slows 0.5 for the curve; Hold leaves the model's speed
  (3.1 is under its 3.2 backstop); AP Curve Speed Control slows by its own speed profile (planner source curveSpeed)."""
  import numpy as np
  from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanSource as TargetSource
  off, hold, csc = (_drive("curve_slowdown_standard", m) for m in (CURVE_OFF, CURVE_HOLD, CURVE_AP_CSC))
  curve = slice(int(5. / DT_MDL), int(9. / DT_MDL))
  assert np.min(off["aTarget"][curve]) < -0.3
  assert np.min(hold["aTarget"][curve]) > np.min(off["aTarget"][curve]) + 0.3
  assert TargetSource.curveSpeed not in off["spSource"] and TargetSource.curveSpeed not in hold["spSource"]
  assert TargetSource.curveSpeed in csc["spSource"]


def test_planner_light_boost_in_a_gentle_curve():
  """1.3 m/s² predicted, model easing off slightly: Light Boost gives more acceleration than Off or Hold, never less."""
  import numpy as np
  off, hold, light = (np.array(_drive("gentle_curve_with_camera", m)["aTarget"]) for m in (CURVE_OFF, CURVE_HOLD, CURVE_LIGHT))
  assert np.all(light >= off - 1e-6) and np.all(hold >= off - 1e-6)
  assert np.max(light - off) > 0.05
