"""FM_SmoothingMode 0 / 1 and FM_AngleCrawlHold: AdventurePilot's low-speed curvature smoothing (with the delay that goes
with it) and its crawl hold, each on by default and off for the whole drive in every steering path. PLAN v3 item 1."""
import json
import math
import os
import shutil
import tempfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import CrawlHold, get_lat_smooth_seconds
from openpilot.sunnypilot.fm_tests import truck
from openpilot.sunnypilot.fm_tests.controls_bench import ControlsBench

SMOOTHING, HOLD = 'FM_SmoothingMode', 'FM_AngleCrawlHold'
SMOOTH_S, HOLD_SPEED = 0.4, 3.0
OFF = {SMOOTHING: 0, HOLD: False}
STOCK = Path(__file__).parent / 'fixtures' / 'stock_7176ee58a.vec'
X = np.linspace(0, 30, 33)


@pytest.fixture(autouse=True)
def own_params(monkeypatch):
  folder = tempfile.mkdtemp(prefix='fmtest', dir='/dev/shm' if os.path.isdir('/dev/shm') else None)
  monkeypatch.setenv('PARAMS_ROOT', folder + '/params')
  monkeypatch.delenv('OPENPILOT_PREFIX', raising=False)
  yield
  shutil.rmtree(folder, ignore_errors=True)


def car(harness=truck.DUAL, **settings):
  truck.write_settings(settings)
  return truck.build_car(harness)[0]


def with_switches(CP, *params):
  """setup_interfaces with the params exactly as given, missing and unreadable ones included."""
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.rivian.values import CAR
  from opendbc.sunnypilot.car.interfaces import setup_interfaces
  from opendbc.car import structs
  setup_interfaces(interfaces[CAR.RIVIAN_R1], CP, structs.CarParamsSP(), list(params))
  return CP.to_dict()


def bare(harness):
  from opendbc.car.rivian.interface import CarInterface
  from opendbc.car.rivian.values import CAR
  return CarInterface.get_params(CAR.RIVIAN_R1, truck.fingerprint(harness), [], False, False, False)


STORED = {'missing': {}, 'on': {SMOOTHING: 1, HOLD: True}, 'text': {SMOOTHING: '1', HOLD: b'1'}, 'reserved': {SMOOTHING: 3, HOLD: True},
          'too big': {SMOOTHING: 99, HOLD: True}, 'negative': {SMOOTHING: -1, HOLD: True}, 'none': {SMOOTHING: None, HOLD: None},
          'empty': {SMOOTHING: '', HOLD: b''}, 'garbage': {SMOOTHING: 'x', HOLD: b'\xff'}}


@pytest.mark.parametrize('stored', STORED.values(), ids=STORED)
@pytest.mark.parametrize('harness', [truck.DUAL, truck.XNOR])
def test_on_changes_nothing(harness, stored):
  assert with_switches(bare(harness), stored) == bare(harness).to_dict()


def test_on_is_stock_adventurepilot():
  with np.load(STOCK) as f:
    stock = json.loads(str(f['car/xnor/0']))['CP']
  assert json.loads(json.dumps(car(truck.XNOR).to_dict(), default=str)) == stock
  assert stock['lateralSmoothSeconds'] == pytest.approx(SMOOTH_S) and stock['lateralCrawlHoldSpeed'] == pytest.approx(HOLD_SPEED)


@pytest.mark.parametrize('switch,field,off', [*((SMOOTHING, 'lateralSmoothSeconds', v) for v in (0, '0', b'0', 2, '2')),  # 2: DD Softness instead
                                              *((HOLD, 'lateralCrawlHoldSpeed', v) for v in (False, '0', b'0', 'False'))])
def test_off_zeroes_its_own_field_only(switch, field, off):
  want = bare(truck.DUAL).to_dict()
  assert want[field] > 0
  want[field] = 0.0
  assert with_switches(bare(truck.DUAL), {switch: off}) == want


@pytest.mark.parametrize('angle_steering', [True, False], ids=['angle', 'torque_only'])
@pytest.mark.parametrize('tune', [0, 1, 2, 3, 4, 5])
def test_whatever_the_mode_and_tune(tune, angle_steering):
  """Aggressive and Custom carry a smoothing flag of their own: on the angle harness only the switches count."""
  same = {'RivianSteerTune': tune, 'RivianSteerSmoothing': True, 'RivianEnableAngleSteering': angle_steering}
  on, off = car(**same, **{SMOOTHING: 1, HOLD: True}), car(**same, **OFF)
  assert (on.lateralSmoothSeconds, on.lateralCrawlHoldSpeed) == (pytest.approx(SMOOTH_S), pytest.approx(HOLD_SPEED))
  assert (off.lateralSmoothSeconds, off.lateralCrawlHoldSpeed) == (0.0, 0.0)


def smoothed(module, CP, v):
  """One model frame through get_action_from_model, stepping from 0 to a 0.010 1/m request, as modeld calls it."""
  raw = 0.010
  prev = log.ModelDataV2.Action(desiredCurvature=0.0, desiredAcceleration=0.0)
  if module == 'modeld_v2':
    from openpilot.sunnypilot.modeld_v2.modeld import ModelState
    state = SimpleNamespace(generation=12, LAT_SMOOTH_SECONDS=0.0, LONG_SMOOTH_SECONDS=0.3, MIN_LAT_CONTROL_SPEED=0.3, PLANPLUS_CONTROL=1.0, mlsim=False,
                            constants=None)
    seconds = max(state.LAT_SMOOTH_SECONDS, get_lat_smooth_seconds(v, CP.lateralSmoothSeconds))
    output = {'action': np.array([[raw * max(1.0, v) ** 2, 0.0]], dtype=np.float32)}
    return ModelState.get_action_from_model(state, output, prev, 0.3, 0.3, v, None, lat_smooth_seconds=seconds).desiredCurvature
  from openpilot.selfdrive.modeld.modeld import get_action_from_model
  output = {'action': np.array([[raw * max(2.5, v) ** 2, 0.0]], dtype=np.float32)}
  return get_action_from_model(output, prev, 0.3, 0.3, v, get_lat_smooth_seconds(v, CP.lateralSmoothSeconds)).desiredCurvature


@pytest.mark.parametrize('module', ['modeld_v2', 'modeld'])
@pytest.mark.parametrize('v,seconds', [(1.0, 0.4), (2.0, 0.4), (5.0, 0.2), (8.0, 0.0), (20.0, 0.0)])
def test_the_models_curvature_is_filtered_only_with_smoothing_on(module, v, seconds):
  filtered = 0.010 * (1 - math.exp(-DT_MDL / seconds)) if seconds else 0.010
  assert smoothed(module, car(), v) == pytest.approx(filtered, rel=1e-4)
  assert smoothed(module, car(**{SMOOTHING: 0}), v) == pytest.approx(0.010, rel=1e-4)


@pytest.mark.parametrize('controller', [{'FM_SteerController': 0}, {'FM_SteerController': 0, 'TorqueControlTune': 0.0}, {'FM_SteerController': 1}],
                         ids=['stock', 'v0', 'starpilot'])
@pytest.mark.parametrize('angle_steering', [True, False], ids=['angle', 'torque_only'])
def test_the_controllers_delay_goes_with_it(angle_steering, controller):
  """controlsd itself: the delay it hands to the controller, below and above 8 m/s."""
  for on in (True, False):
    bench = ControlsBench(settings={'RivianEnableAngleSteering': angle_steering, SMOOTHING: int(on), **controller})
    law, delays = bench.controls.LaC, []
    update = law.update
    law.update = lambda *a, update=update, delays=delays: (delays.append(a[-1]), update(*a))[1]
    for v, extra in ((1.0, 0.4), (5.0, 0.2), (12.0, 0.0)):
      bench.step(v=v)
      assert delays[-1] == pytest.approx(ControlsBench.LIVE_DELAY + (extra if on else 0.0), abs=1e-6), (on, v)


def held(CP, v, curve):
  hold, out = CrawlHold(), 0.0
  for _ in range(200):  # 10 s
    out = hold.update(0.010, out, v, X, curve * X ** 2 / 2, CP.lateralCrawlHoldSpeed, True)
  return out


@pytest.mark.parametrize('angle_steering', [True, False], ids=['angle', 'torque_only'])
def test_crawl_hold_swallows_a_nudge_on_a_straight_plan_only_when_on(angle_steering):
  on, off = (car(RivianEnableAngleSteering=angle_steering, **{HOLD: value}) for value in (True, False))
  for v in (0.7, 1.5, 2.5, 2.9):
    assert held(on, v, 0.0) == pytest.approx(0.0, abs=1e-9)
    assert held(off, v, 0.0) == pytest.approx(0.010)
    assert held(on, v, 0.02) == held(off, v, 0.02) == pytest.approx(0.010)  # a plan that bends is never held
  assert held(on, 3.1, 0.0) == held(off, 3.1, 0.0) == pytest.approx(0.010)


@pytest.mark.parametrize('angle_steering', [True, False], ids=['angle', 'torque_only'])
def test_a_drive_with_both_off_differs_only_below_8_m_s(angle_steering):
  """The whole loop, panda included: the switches reach the truck through the delay at low speed and nowhere else."""
  runs = {}
  for name, switches in (('on', {}), ('off', OFF)):
    for v in (4.0, 14.0):
      t = truck.Truck(truck.DUAL, {'RivianEnableAngleSteering': angle_steering, **switches}, speed=v)
      t.run(300, speed=v, curvature=lambda i, v=v: 1.2 * math.sin(i / 40) / v ** 2, driver=lambda i: 2.0 * (120 <= i < 150), hands=lambda i: 120 <= i < 150)
      assert not t.refused
      runs[name, v] = np.array(t.log)
  assert np.array_equal(runs['on', 14.0], runs['off', 14.0])
  assert not np.array_equal(runs['on', 4.0], runs['off', 4.0])
