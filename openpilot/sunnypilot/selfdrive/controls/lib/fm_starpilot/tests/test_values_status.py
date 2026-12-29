"""What becomes of the saved values for each set-up, as controlsd builds it and logs it (carControlSP). PLAN section 3."""
import numpy as np
import pytest

from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.tests import port_side as P
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.tests import seam

GOOD = {'ff_gain_left': 0.1, 'ff_gain_right': 0.1}
OVER = {'turn_in_boost_left': 0.20, 'unwind_taper_left': 0.10}  # each in range, 30 % together on one side: the limit is 25
STOCK, V0, STARPILOT = {'controller': 0}, {'controller': 0, 'v0': True}, {'controller': 1}
NNLC, JERK = {'controller': 0, 'nnlc': True}, {'controller': 0, 'LateralJerkTorqueController': True}


@pytest.fixture(autouse=True)
def own_params():
  with OpenpilotPrefix():
    yield


CASES = [
  (STOCK, 'stock', None, 'off'), (V0, 'stockV0', None, 'off'), (STARPILOT, 'starPilot', None, 'off'), (NNLC, 'stock', None, 'off'),
  (STOCK, 'stock', GOOD, 'applied'), (STARPILOT, 'starPilot', GOOD, 'applied'), (STOCK, 'stock', {}, 'applied'),
  (STOCK, 'stock', OVER, 'refused'), (STARPILOT, 'starPilot', OVER, 'refused'),
  (V0, 'stockV0', GOOD, 'notSupported'), (NNLC, 'stock', GOOD, 'notSupported'), (JERK, 'stock', GOOD, 'notSupported'),
  # these two replace the stock law's output; StarPilot Tuned runs neither
  ({**NNLC, 'controller': 1}, 'starPilot', GOOD, 'applied'), ({**JERK, 'controller': 1}, 'starPilot', GOOD, 'applied'),
  # the setting on without a network to run: the stock law is still the one steering
  ({'controller': 0, 'NeuralNetworkLateralControl': True}, 'stock', GOOD, 'applied'),
  ({'controller': 7}, 'stock', GOOD, 'applied'), ({'controller': -1, 'v0': True}, 'stockV0', GOOD, 'notSupported'),
]


@pytest.mark.parametrize('settings,name,values,status', CASES)
def test_status(settings, name, values, status):
  ext, lac, CP = seam.build_ext(values=values, **settings)
  assert (ext.fm_steer_controller, ext.fm_values_status) == (name, status)
  assert (getattr(lac, 'values', None) is not None) == (status == 'applied')
  acting = []

  def call(controller, *args):
    result = P.update(controller, *args)
    logged = custom.CarControlSP.new_message(**ext.fm_steering_log()).as_reader()
    assert (str(logged.fmSteerController), str(logged.fmValuesStatus), logged.fmTorqueHeadroom) == (name, status, 1.0)
    acting.append(logged.fmValuesActive)
    return result
  x = P.scenario('city')
  P.drive(lac, CP, x, call=call)
  gates = x['active'] & ~x['pressed'] & ~x['safety_limited'] & ~x['curvature_limited']
  assert np.array_equal(acting, gates if status == 'applied' else np.zeros(len(gates), bool))


@pytest.mark.parametrize('bad', ['over the limit', 'nan', 'inf'])
@pytest.mark.parametrize('settings', [STOCK, STARPILOT], ids=['stock', 'starpilot'])
def test_a_refused_set_leaves_the_law_alone(settings, bad):
  x = P.scenario('city')
  plain = P.drive(*seam.build(**settings), x)
  if bad == 'over the limit':
    ext, lac, CP = seam.build_ext(values=OVER, **settings)
  else:
    params = seam.set_params(values=GOOD, **settings)
    params.put('FM_SteerVal_ff_gain_left', float(bad), block=True)
    ext = seam.ControlsExt.__new__(seam.ControlsExt)
    ext.CP, ext.CP_SP = P.car_params()
    ext.params, CP, CI = params, ext.CP, P.interface(ext.CP, ext.CP_SP)
    lac = ext.initialize_lateral_control(seam.LatControlTorque(ext.CP, ext.CP_SP, CI, 0.01), CI, 0.01)
  assert ext.fm_values_status == 'refused'
  got = P.drive(lac, CP, x)
  for k, v in plain.items():
    assert np.array_equal(got[k], v), k


@pytest.mark.parametrize('unknown', [2, -1, 77])
def test_an_unknown_controller_steers_like_stock(unknown):
  got, want = (P.drive(*seam.build(controller=c), P.scenario('highway')) for c in (unknown, 0))
  assert all(np.array_equal(got[k], want[k]) for k in want)


def test_read_once_per_drive():
  """Changing the settings while driving changes nothing until controlsd starts again."""
  ext, lac, _ = seam.build_ext(values=GOOD, controller=1)
  before = lac.values
  Params().put_bool('FM_SteerValuesApply', False, block=True)
  Params().put('FM_SteerVal_ff_gain_left', 20.0, block=True)
  Params().put('FM_SteerController', 0, block=True)
  assert lac.values is before and ext.fm_steering_log()['fmValuesStatus'] == 'applied'
