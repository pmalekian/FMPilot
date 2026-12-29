"""Saved steering values: the table, loading from params, the limits, and Frankie's export. PLAN section 2, 4.4, 6.2."""
import json

import pytest

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot import value_table
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.tests import port_side as P

LIMITS = json.loads((P.FIXTURES / 'sp_values_limits.json').read_text())
EXPORT = json.loads((P.FIXTURES / 'starpilot_export.json').read_text())
NINE = {'turn_in_boost_left', 'turn_in_boost_right', 'unwind_taper_left', 'unwind_taper_right', 'center_taper_max', 'highway_center_taper_max',
        'center_deadband_mid_deg', 'center_deadband_fast_deg', 'center_deadband_highway_deg'}


@pytest.fixture(autouse=True)
def own_params():
  with OpenpilotPrefix():
    yield


def load(values, CP=None, **others):
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.values import SurfaceValues
  return SurfaceValues.from_params(P.params_getter(values, **others), CP or P.car_params()[0])


def torque(surface):
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.controller import LatControlTorqueStarPilot
  data, (CP, CP_SP) = P.load('sp_values.vec'), P.car_params()
  c = LatControlTorqueStarPilot(CP, CP_SP, P.interface(CP, CP_SP), 0.01, values=surface)
  return P.drive(c, CP, P.inputs(data, 'in/', int(data['n'])))


def frankie_vector():
  data = P.load('sp_values.vec')
  return dict(zip(('torque', 'f'), data['out/starpilot'][list(json.loads(str(data['cases']))).index('frankie')], strict=True))


def test_table_is_starpilots():
  assert value_table.NAMES == tuple(LIMITS['bounds']) and len(value_table.NAMES) == 30
  for v in value_table.VALUES:
    assert (v.lower, v.upper) == pytest.approx(LIMITS['bounds'][v.name], abs=1e-12), v.name
    assert v.param_key == 'FM_SteerVal_' + v.name
    low, high = v.percent_range
    assert v.lower * 100 - 1e-9 <= low <= 0 <= high <= v.upper * 100 + 1e-9
    assert (low / 0.25).is_integer() and (high / 0.25).is_integer()
  assert not set(value_table.FIXED_NAMES) & set(value_table.NAMES) and len(value_table.FIXED_NAMES) == 5


def test_labels_name_the_real_side():
  """The stored _left keys act on right turns (setpoint >= 0 is right)."""
  for v in value_table.VALUES:
    if v.name.endswith(('_left', '_right')):
      real, wrong = ('right', 'left') if v.name.endswith('_left') else ('left', 'right')
      assert real in v.label.lower() and wrong not in v.label.lower(), v


def test_defaults_are_frankies_export():
  exported = json.loads(EXPORT['recovery']['manualProfile'])['values']
  assert {n for n, v in exported.items() if v} == NINE
  shown = {r['key'].rsplit(':', 1)[1]: float(r['value']) for r in EXPORT['manual']}
  params = Params()
  for v in value_table.VALUES:
    stored = params.get(v.param_key, return_default=True)
    assert stored == v.default_percent == shown[v.name] == (0.5 if v.name in NINE else 0.0), v.name
    assert value_table.to_internal(stored) == pytest.approx(exported[v.name], abs=1e-15)
  assert not any(exported[n] for n in value_table.FIXED_NAMES)


def test_default_params_drive_like_his_starpilot_tune():
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.values import SurfaceValues
  params = Params()
  surface, status = SurfaceValues.from_params(lambda k: params.get(k, return_default=True), P.car_params()[0])
  assert surface is not None, status
  P.assert_same(torque(surface), frankie_vector(), 'param defaults', 1e-6, ('torque', 'f'))


def test_export_import_reads_the_numbers_and_ignores_the_hashes():
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.values import SurfaceValues
  surface = SurfaceValues.from_starpilot_export(EXPORT)
  P.assert_same(torque(surface), frankie_vector(), 'export', 1e-6, ('torque', 'f'))


@pytest.mark.parametrize('row', LIMITS['sets'], ids=lambda r: ('ok' if r['accepted'] else 'refused') + str(len(r['values'])))
def test_combined_limits_refuse_the_same_sets(row):
  surface, status = load(row['values'])
  assert (surface is not None) == row['accepted'], (status, row)


def test_single_values_are_clamped_not_refused():
  data = P.load('sp_values.vec')
  cases = list(json.loads(str(data['cases'])))
  for name, asked in (('ff_gain_left', 0.9), ('turn_in_boost_right', -0.9), ('curvy_turn_in_trim_left', 5.0)):
    surface, status = load({name: asked})
    assert surface is not None, status
    bound = LIMITS['bounds'][name][asked > 0]
    want = dict(zip(('torque', 'f'), data['out/starpilot'][cases.index(f'{name}@{bound:.6f}')], strict=True))
    P.assert_same(torque(surface), want, name, 1e-6, ('torque', 'f'))


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), 'abc'])
def test_unreadable_value_refuses_the_set(bad):
  assert load({}, FM_SteerVal_ff_gain_left=bad)[0] is None


def test_values_belong_to_the_stock_torque_numbers():
  """StarPilot's basis check: with another latAccelFactor / offset / friction they don't load."""
  for field, value in (('latAccelFactor', 2.6), ('latAccelOffset', 0.1), ('friction', 0.08)):
    CP, _ = P.car_params(change=lambda cp, field=field, value=value: setattr(cp.lateralTuning.torque, field, value))
    assert load({'ff_gain_left': 0.01}, CP)[0] is None, field


def test_all_zero_is_the_plain_law():
  surface, _ = load({})
  data = P.load('sp_values.vec')
  P.assert_same(torque(surface), dict(zip(('torque', 'f'), data['base/starpilot'], strict=True)), 'zero', 1e-6, ('torque', 'f'))


def test_gates():
  """CONTRACTS-controller: the values reach the other hooks only through frame_values."""
  from types import SimpleNamespace as NS
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.stock_hooks import frame_values
  surface, _ = load({'ff_gain_left': 0.01})
  gate = lambda active, pressed, safety, curvature: frame_values(surface, active, NS(steeringPressed=pressed, vEgo=10.0), safety, curvature)  # noqa: E731
  assert gate(True, False, False, False) is surface
  for blocked in ((False, False, False, False), (True, True, False, False), (True, False, True, False), (True, False, False, True)):
    assert gate(*blocked) is None, blocked
  assert frame_values(None, True, NS(steeringPressed=False, vEgo=10.0), False, False) is None
