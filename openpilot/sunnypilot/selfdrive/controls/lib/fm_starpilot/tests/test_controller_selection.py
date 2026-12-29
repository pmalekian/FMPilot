"""Which controller runs, and the saved values and FM Max headroom on each of them. PLAN section 3, 4.2, 4.4, 6.2, 6.3.

Needs the Stage 2 wiring in controlsd_ext, latcontrol_torque(.v0) and the FM Max tune. The first test does not."""
import json
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.tests import port_side as P
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.tests import seam
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0

FM_MAX, V2 = 4, 5
TOL = 1e-6


@pytest.fixture(autouse=True)
def own_params():
  with OpenpilotPrefix():
    yield


def meta():
  return P.meta(P.load('sp_controller.vec'))


def drive(built, name):
  return P.drive(*built, P.scenario(name), meta()['torque_params'].get(name, ()))


SCENARIOS = ('city', 'highway', 'engage', 'saturated')


@pytest.mark.parametrize('name', SCENARIOS)
def test_stock_law_is_starpilots_standard_mode(name):
  """The base of the "values on the stock law" reference: without values the two are the same law."""
  CP, CP_SP = P.car_params()
  got = P.drive(LatControlTorque(CP, CP_SP, P.interface(CP, CP_SP), 0.01), CP, P.scenario(name), meta()['torque_params'].get(name, ()))
  P.assert_same(got, P.expected(name, 'standard', 'none', 'stock'), name, TOL)


def test_class_built():
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.controller import LatControlTorqueStarPilot
  for v0 in (False, True):
    assert type(seam.build(controller=0, v0=v0)[0]) is (LatControlTorqueV0 if v0 else LatControlTorque)
    assert type(seam.build(controller=1, v0=v0)[0]) is LatControlTorqueStarPilot  # before the V0 branch
    for unknown in (2, -1, 77):
      assert type(seam.build(controller=unknown, v0=v0)[0]) is (LatControlTorqueV0 if v0 else LatControlTorque)


@pytest.mark.parametrize('change', [lambda cp: setattr(cp, 'brand', 'toyota'), lambda cp: cp.lateralTuning.init('pid')], ids=['brand', 'pid'])
def test_other_cars_never_get_it(change):
  from_controlsd = object()
  assert seam.build(controller=1, change=change, handed_in=from_controlsd)[0] is from_controlsd


@pytest.mark.parametrize('dual_intercept', [True, False])
def test_stock_torque_harness_gets_it_too(dual_intercept):
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.controller import LatControlTorqueStarPilot
  assert type(seam.build(controller=1, dual_intercept=dual_intercept)[0]) is LatControlTorqueStarPilot


@pytest.mark.parametrize('tune', [0, FM_MAX])
@pytest.mark.parametrize('values', ['none', 'frankie'])
@pytest.mark.parametrize('controller,mode', [(0, 'standard'), (1, 'starpilot')])
@pytest.mark.parametrize('name', SCENARIOS)
def test_parity_through_the_settings(name, controller, mode, values, tune):
  built = seam.build(controller=controller, values=meta()['frankie'] if values == 'frankie' else None, tune=tune)
  P.assert_same(drive(built, name), P.expected(name, mode, values, 'fm_max' if tune else 'stock'), name, TOL)


def cases():
  return json.loads(str(P.load('sp_values.vec')['cases']))


@pytest.mark.parametrize('case', cases())
def test_each_saved_value_on_the_stock_law(case):
  data = P.load('sp_values.vec')
  got = P.drive(*seam.build(controller=0, values=cases()[case]), P.inputs(data, 'in/', int(data['n'])))
  want = dict(zip(('torque', 'f'), data['out/standard'][list(cases()).index(case)], strict=True))
  P.assert_same(got, want, case, TOL, ('torque', 'f'))


@pytest.mark.parametrize('settings', [{'v0': True}, {'LateralJerkTorqueController': True}], ids=['v0', 'jerk_aware'])
def test_values_do_nothing_where_the_plan_says_so(settings):
  strong = {'ff_gain_left': 0.2, 'ff_gain_right': 0.2, 'center_deadband_highway_deg': 0.05, 'low_speed_angle_assist_max_torque': 0.2}
  runs = []
  for values in (None, strong):
    x = P.scenario('city')
    c, CP = seam.build(controller=0, values=values, **settings)

    def call(controller, *args):
      controller.extension.update_limits()  # as controlsd does with live torque values
      return P.update(controller, *args)
    runs.append(P.drive(c, CP, x, call=call)['torque'])
  assert np.array_equal(*runs)


def test_refused_values_leave_the_stock_law_alone():
  refused = {'turn_in_boost_left': 0.20, 'unwind_taper_left': 0.10}  # 30 % on one side, StarPilot's limit is 25
  got = drive(seam.build(controller=0, values=refused), 'city')
  P.assert_same(got, P.expected('city', 'standard', 'none', 'stock'), 'refused', TOL)


@pytest.mark.parametrize('settings', [{'controller': 0}, {'controller': 0, 'v0': True},
                                      {'controller': 0, 'LateralJerkTorqueController': True}, {'controller': 1}],
                         ids=['stock', 'v0', 'jerk_aware', 'starpilot'])
def test_fm_max_headroom_reaches_every_controller(settings):
  """Past 1.0 only with FM Max, up to cap / scale at vEgoRaw, blended in over the first second (review S5: the
  jerk-aware option and NNLC have limits of their own)."""
  n = 600
  x = {k: np.zeros(n, bool if k in P.V.BOOLS else np.float32) for k in P.V.INPUTS}
  x['v_ego'][:] = x['v_ego_raw'][:] = 9.0
  x['curvature'][:], x['delay'][:], x['active'][:] = 0.1, 0.2, True  # 8.1 m/s^2 with a straight wheel: saturates
  want = {0: 1.0, 1: 1.0, 2: 1.0, FM_MAX: 580 / 385, V2: 580 / 440}
  for tune, limit in want.items():
    peak = np.abs(P.drive(*seam.build(tune=tune, **settings), x)['torque'])
    assert peak.max() == pytest.approx(limit, abs=1e-6), tune
    assert (peak <= 1.0 + (limit - 1.0) * np.minimum(np.arange(1, n + 1) * 0.01, 1.0) + 1e-6).all(), tune
  # and it comes back down with speed
  x['v_ego'][300:] = x['v_ego_raw'][300:] = 20.0
  for tune in (FM_MAX, V2):
    assert np.abs(P.drive(*seam.build(tune=tune, **settings), x)['torque'][301:]).max() <= 1.0 + 1e-6


@pytest.mark.parametrize('model_from', [0, 250], ids=['model_at_once', 'model_after_the_blend'])
@pytest.mark.parametrize('v0', [False, True], ids=['stock', 'v0'])
def test_fm_max_headroom_reaches_nnlc(v0, model_from):
  """NNLC replaces the torque with its own PID's, which has limits of its own, and only once modelV2 arrives. modeld
  starts later than controlsd: headroom has finished blending in by then."""
  n = 600
  x = {k: np.zeros(n, bool if k in P.V.BOOLS else np.float32) for k in P.V.INPUTS}
  x['v_ego'][:] = x['v_ego_raw'][:] = 8.0
  x['curvature'][:], x['delay'][:], x['active'][:] = 0.12, 0.2, True
  model = SimpleNamespace(orientation=SimpleNamespace(x=[0.0] * 33, y=[0.0] * 33), acceleration=SimpleNamespace(y=[7.7] * 33))
  peaks = {}
  for tune in (0, FM_MAX, V2):
    c, CP = seam.build(tune=tune, v0=v0, nnlc=True)
    frame = iter(range(n))

    def call(controller, *args, frame=frame):
      if next(frame) >= model_from:
        controller.extension.update_model_v2(model)
      controller.extension.update_lateral_lag(0.2)
      return P.update(controller, *args)
    out = np.abs(P.drive(c, CP, x, call=call)['torque'])
    assert c.extension._nnlc_enabled
    peaks[tune] = out[model_from + 150:].max()
  assert peaks[0] == pytest.approx(1.0, abs=1e-6)
  assert (peaks[FM_MAX], peaks[V2]) == pytest.approx((580 / 385, 580 / 440), abs=1e-6)


@pytest.mark.parametrize('tune', [0, FM_MAX])
@pytest.mark.parametrize('controller,mode', [(0, 'standard'), (1, 'starpilot')])
def test_turn_assist_torque_in_both_laws(controller, mode, tune):
  """T1: `apply` in both, before the final clip; `driver_limit` only with StarPilot Tuned."""
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.torque_turn_assist import TorqueTurnAssist
  c, CP = seam.build(controller=controller, tune=tune)
  c.turn_assist = TorqueTurnAssist(CP)
  P.assert_same(P.drive(c, CP, P.scenario('turns')), P.expected('turns', mode, 'none', 'fm_max' if tune else 'stock'), 'turns', TOL)
