"""StarPilot Tuned: the ported law gives StarPilot's torque, frame by frame, on the vectors recorded from its own code
(tools/gen_sp_controller.py). PLAN 4.4 and 6.2."""
import json

import numpy as np
import pytest

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.tests import port_side as P

SCENARIOS = ('city', 'highway', 'engage', 'saturated')
TOL = 1e-6


@pytest.fixture(autouse=True)
def own_params():
  with OpenpilotPrefix():
    yield


def starpilot(values=None, headroom=None, turn_assist=None, dual_intercept=True):
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.controller import LatControlTorqueStarPilot
  CP, CP_SP = P.car_params(dual_intercept)
  return LatControlTorqueStarPilot(CP, CP_SP, P.interface(CP, CP_SP), 0.01, values=values, headroom=headroom, turn_assist=turn_assist), CP


def saved(values, CP=None):
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.values import SurfaceValues
  surface, status = SurfaceValues.from_params(P.params_getter(values), CP or P.car_params()[0])
  assert surface is not None, status
  return surface


def headroom(tune):
  from opendbc.car.rivian import steer_tune
  return {'stock': None, 'fm_max': steer_tune.PRESETS[steer_tune.PRESET_FM_MAX].headroom}[tune] if tune != 'stock' else None


def turn_assist(CP):
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.torque_turn_assist import TorqueTurnAssist
  return TorqueTurnAssist(CP)


def meta():
  return P.meta(P.load('sp_controller.vec'))


def test_generated_car_matches_the_one_the_vectors_used():
  """If the car's numbers differ, a parity failure below is not the law's."""
  CP, _ = P.car_params()
  tune, want = CP.lateralTuning.torque, meta()['car']
  got = {'wheelbase': CP.wheelbase, 'steer_ratio': CP.steerRatio, 'center_to_front': CP.centerToFront, 'tire_front_per_mass': CP.tireStiffnessFrontPerMass,
             'tire_rear_per_mass': CP.tireStiffnessRearPerMass, 'lat_accel_factor': tune.latAccelFactor, 'lat_accel_offset': tune.latAccelOffset,
             'friction': tune.friction, 'deadzone_deg': tune.steeringAngleDeadzoneDeg, 'min_steer_speed': CP.minSteerSpeed}
  for k, v in got.items():
    assert v == pytest.approx(want[k], rel=1e-6, abs=1e-9), k


@pytest.mark.parametrize('tune', ['stock', 'fm_max'])
@pytest.mark.parametrize('values', ['none', 'frankie'])
@pytest.mark.parametrize('name', SCENARIOS)
def test_law(name, values, tune):
  c, CP = starpilot(saved(meta()['frankie']) if values == 'frankie' else None, headroom(tune))
  got = P.drive(c, CP, P.scenario(name), meta()['torque_params'].get(name, ()))
  P.assert_same(got, P.expected(name, 'starpilot', values, tune), name, TOL)


@pytest.mark.parametrize('tune', ['stock', 'fm_max'])
@pytest.mark.parametrize('values', ['none', 'frankie'])
def test_law_with_turn_assist_maneuvers(values, tune):
  CP, _ = P.car_params()
  c, CP = starpilot(saved(meta()['frankie']) if values == 'frankie' else None, headroom(tune), turn_assist(CP))
  P.assert_same(P.drive(c, CP, P.scenario('turns')), P.expected('turns', 'starpilot', values, tune), 'turns', TOL)


def test_the_turn_vectors_do_exercise_the_assist():
  with_it, without = (P.expected('turns', 'starpilot', 'none', k)['torque'] for k in ('stock', 'stock_no_assist'))
  x, change = P.scenario('turns'), np.abs(with_it - without)
  assert change[x['maneuver']].max() > 0.05 and change[x['pressed'] & ~x['maneuver']].max() > 0.05
  c, CP = starpilot()
  P.assert_same(P.drive(c, CP, x), P.expected('turns', 'starpilot', 'none', 'stock_no_assist'), 'no object', TOL)


@pytest.mark.parametrize('name', ['city', 'engage'])
def test_turn_assist_without_a_maneuver_changes_nothing(name):
  c, CP = starpilot(turn_assist=turn_assist(P.car_params()[0]))
  P.assert_same(P.drive(c, CP, P.scenario(name), meta()['torque_params'].get(name, ())), P.expected(name, 'starpilot', 'none', 'stock'), name, TOL)


def cases():
  return json.loads(str(P.load('sp_values.vec')['cases']))


@pytest.mark.parametrize('case', cases())
def test_each_saved_value(case):
  data = P.load('sp_values.vec')
  c, CP = starpilot(saved(cases()[case]))
  got = P.drive(c, CP, P.inputs(data, 'in/', int(data['n'])))
  want = dict(zip(('torque', 'f'), data['out/starpilot'][list(cases()).index(case)], strict=True))
  P.assert_same(got, want, case, TOL, ('torque', 'f'))


def test_every_value_has_a_case_that_changes_the_torque():
  """Otherwise its parity case proves nothing. The listed ones do nothing by StarPilot's own rules."""
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot import value_table
  effect, acting = json.loads(str(P.load('sp_values.vec')['effect'])), set()
  for case, change in effect.items():
    if min(change.values()) > 2e-6:
      acting.add(case.split('@')[0].removesuffix('+helpers'))
  assert set(value_table.NAMES) <= acting


def test_no_values_is_the_plain_law():
  data = P.load('sp_values.vec')
  c, CP = starpilot()
  want = dict(zip(('torque', 'f'), data['base/starpilot'], strict=True))
  P.assert_same(P.drive(c, CP, P.inputs(data, 'in/', int(data['n']))), want, 'plain', TOL, ('torque', 'f'))


def test_values_only_act_unlimited_and_hands_off():
  """StarPilot's gates: not steeringPressed, not safety- or curvature-limited. One gate on for the whole drive: no change."""
  data = P.load('sp_values.vec')
  strong = {'ff_gain_left': 0.2, 'ff_gain_right': -0.2, 'low_speed_angle_assist_max_torque': 0.2, 'center_deadband_highway_deg': 0.05}
  for gate in ('pressed', 'safety_limited', 'curvature_limited'):
    x = P.inputs(data, 'in/', int(data['n']))
    x[gate] = np.ones_like(x[gate])
    runs = [P.drive(*starpilot(values), x)['torque'] for values in (None, saved(strong))]
    assert np.array_equal(*runs), gate


def test_settings_of_the_stock_laws_do_not_reach_this_one():
  """NNLC, the jerk-aware option and the torque override live in `extension`; controlsd keeps calling it every frame."""
  params = Params()
  for key in ('LateralJerkTorqueController', 'EnforceTorqueControl', 'TorqueParamsOverrideEnabled'):
    params.put_bool(key, True, block=True)
  params.put('TorqueParamsOverrideLatAccelFactor', 1.5, block=True)
  params.put('TorqueParamsOverrideFriction', 0.2, block=True)
  c, CP = starpilot()

  def call(controller, *args):
    controller.extension.update_limits()
    controller.extension.update_lateral_lag(args[-1])
    return P.update(controller, *args)
  P.assert_same(P.drive(c, CP, P.scenario('city'), call=call), P.expected('city', 'starpilot', 'none', 'stock'), 'extension on', TOL)


def test_version_type_and_unused_output():
  c, CP = starpilot()
  assert isinstance(c, LatControlTorque)
  versions, angles = set(), set()

  def call(controller, *args):
    torque, angle, log = P.update(controller, *args)
    versions.add(log.version)
    angles.add(angle)
    return torque, angle, log
  P.drive(c, CP, P.scenario('engage'), call=call)
  assert versions == {2} and angles == {0.0}


@pytest.mark.parametrize('tune', ['stock', 'fm_max'])
def test_active_below_walking_pace_is_bounded(tune):
  """AP's angle harness keeps lateral on at a stop, StarPilot's did not: no reference, only sane output (review S10)."""
  n = 1500
  x = {k: np.zeros(n, bool if k in P.V.BOOLS else np.float32) for k in P.V.INPUTS}
  s = np.arange(n) / 100
  x['v_ego'][:] = x['v_ego_raw'][:] = np.interp(s, [0, 3, 5, 9, 12, 15], [2.0, 0.0, 0.0, 0.3, 0.05, 4.0])
  x['curvature'][:], x['angle'][:] = 0.1 * np.sin(s), 200 * np.cos(s * 1.3)
  x['standstill'][:] = x['v_ego'] < 0.01
  x['delay'][:], x['active'][:] = 0.3, True
  c, CP = starpilot(saved(meta()['frankie']), headroom(tune), turn_assist(P.car_params()[0]))
  out = P.drive(c, CP, x)
  assert all(np.isfinite(v).all() for v in out.values())
  limit = 580 / 385 if tune == 'fm_max' else 1.0
  assert np.abs(out['torque']).max() <= limit + 0.002  # the tune's cap over its rounded scale
  stopped = x['v_ego'] < 0.29
  assert np.abs(out['i'][stopped]).max() == 0.0  # PID reset below 0.3 m/s: nothing winds up at a stop
