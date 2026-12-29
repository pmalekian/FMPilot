"""The options together, against the real panda safety code: steering mode x torque tune x steering controller x saved
values, every angle -> torque case, and the way back. PLAN section 3, 6.3, 6.4.

truck.Truck closes the loop: the car port's CAN goes through the panda (libsafety built from this tree), the panda's
refusals come back to the car port, and the wheel follows what was sent. The numbers below are the plan's, not read from
steer_tune.py. Stock tune + stock controller against clean AdventurePilot is test_stock_equivalence.py.
"""
import json
import os
import shutil
import tempfile
from pathlib import Path

import numpy as np
import pytest

from openpilot.sunnypilot.fm_tests import drives, truck
from openpilot.sunnypilot.fm_tests.controls_bench import ControlsBench

SP = json.loads((Path(truck.__file__).parents[3] / 'opendbc_repo/opendbc/car/rivian/tests/data/sp_fm_max_tune.json').read_text())
BP = (9.0, 13.0, 25.0, 27.0)
FAST = 25 * 0.44704
FRANKIE = dict.fromkeys(('turn_in_boost_left', 'turn_in_boost_right', 'unwind_taper_left', 'unwind_taper_right', 'center_taper_max', 'highway_center_taper_max',
                         'center_deadband_mid_deg', 'center_deadband_fast_deg', 'center_deadband_highway_deg'), 0.5)
CUSTOM = {'RivianSteerTune': 3, 'RivianSteerLowBoost': 60, 'RivianSteerHighBoost': 40, 'RivianSteerDeltaUp': 4, 'RivianSteerDeltaDown': 6,
          'RivianSteerSmoothing': True}


class Tune:
  """PLAN section 3: what 1.0 means, the most torque sent, and the steps per 10 ms."""
  def __init__(self, settings, scale, up, high=None, up_fast=None):
    self.settings, self.scale_v, self.up, self.high, self.up_fast = settings, scale, up, high, up_fast or up

  def scale(self, v):
    return np.round(np.interp(v, BP, self.scale_v))

  def cap(self, v):
    return self.scale(v) if self.high is None else np.maximum(self.scale(v), np.round(np.interp(v, (9, 17, 25, 27), self.high)))

  def step(self, v):
    return np.where(v < FAST, self.up_fast, self.up)


STOCK_V = (385, 350, 295, 275)
TUNES = {
  'stock': Tune({'RivianSteerTune': 0}, STOCK_V, 3),
  'highway': Tune({'RivianSteerTune': 1}, STOCK_V, 3),  # not offered on the angle harness: a stored 1 or 3 is Stock there
  'aggressive': Tune({'RivianSteerTune': 2}, (440, 420, 325, 305), 4),
  'custom': Tune(CUSTOM, STOCK_V, 3),
  'fm_max': Tune({'RivianSteerTune': 4}, STOCK_V, 3, high=(580, 332, 295, 275), up_fast=5),
}
CONTROLLERS = {'stock': {'FM_SteerController': 0, 'TorqueControlTune': 1.0}, 'v0': {'FM_SteerController': 0, 'TorqueControlTune': 0.0},
               'starpilot': {'FM_SteerController': 1, 'TorqueControlTune': 1.0}}
MAIN = ('stock', 'aggressive', 'fm_max')


@pytest.fixture(autouse=True)
def own_params(monkeypatch):
  """A store of its own, in memory: the port writes params while it drives."""
  folder = tempfile.mkdtemp(prefix='fmtest', dir='/dev/shm' if os.path.isdir('/dev/shm') else None)
  monkeypatch.setenv('PARAMS_ROOT', folder + '/params')
  monkeypatch.delenv('OPENPILOT_PREFIX', raising=False)
  yield
  shutil.rmtree(folder, ignore_errors=True)


def settings(tune='stock', controller='stock', values=False, mode='angle', **more):
  saved = {'FM_SteerVal_' + n: v for n, v in FRANKIE.items()}
  return {**TUNES[tune].settings, **CONTROLLERS[controller], **saved, 'FM_SteerValuesApply': values, 'RivianEnableAngleSteering': mode == 'angle', **more}


def check(t, tune, what=''):
  """No refused frame, torque inside the tune's cap and steps, and reported as a share of the scale."""
  assert not t.refused, f'{what}: {len(t.refused)} refused, first {t.refused[:4]}'
  x, tune = t.trace(), TUNES[tune]
  v, sent = x['speed'], x['torque_limited']
  over = np.abs(sent) - tune.cap(v)
  assert over.max() <= 1.0, f'{what}: {over.max():.0f} over the cap at frame {over.argmax()}'  # the rack's CAN speed is a rounding step off
  step, last = tune.step(v), 0.0
  for i in range(len(sent)):
    if not x['torque_active'][i] + x['overlap'][i]:
      last = 0.0
    elif x['toi'][i]:  # a 2-frame release sends 0 and torque resumes where it was: the panda holds the last real one too
      wire = x['torque'][i]
      assert min(last, 0) - step[i] <= wire <= max(last, 0) + step[i], f'{what}: step {last:.0f} -> {wire:.0f} at frame {i}'
      last = wire
  np.testing.assert_allclose(x['reported'] * tune.scale(v), x['torque'], atol=2.0, err_msg=what)
  assert not (x['angle_active'] * (x['torque_active'] > 0)).any()
  return x


@pytest.mark.parametrize('values', [False, True], ids=['plain', 'values'])
@pytest.mark.parametrize('controller', CONTROLLERS)
@pytest.mark.parametrize('tune', MAIN)
@pytest.mark.parametrize('mode', ['angle', 'torque'])
def test_matrix(mode, tune, controller, values):
  drive(mode, tune, controller, values, 'steady' if mode == 'torque' else 'override')


@pytest.mark.parametrize('tune', ['highway', 'custom'])
@pytest.mark.parametrize('mode', ['angle', 'torque'])
def test_matrix_smoke(mode, tune):
  drive(mode, tune, 'starpilot', True, 'steady' if mode == 'torque' else 'override')


def assert_class(lac, controller):
  assert type(lac).__module__.rsplit('.', 1)[1] == {'stock': 'latcontrol_torque', 'v0': 'latcontrol_torque_v0', 'starpilot': 'controller'}[controller]


def drive(mode, tune, controller, values, name):
  options, extra, *_ = drives.DRIVES[name]
  t = truck.Truck(truck.DUAL, settings(tune, controller, values, mode, **extra), **options)
  assert_class(t.lac, controller)
  for _ in drives.drive(t, name):
    assert [d for a, d, b in t.sends if (a, b) == (0x110, 0)] == [d for a, d, b in t.sends if (a, b) == (0x110, 4)]
  x = check(t, tune, f'{name} {mode} {tune} {controller}')
  assert x['angle_active'].any() == (mode == 'angle') and x['torque_active'].any()
  return x


CASES = ('override', 'override_highway', 'epas_dead', 'late_rack', 'error_at_start', 'below_speed', 'below_speed_tight', 'icon_tap')


@pytest.mark.parametrize('controller', CONTROLLERS)
@pytest.mark.parametrize('tune', MAIN)
@pytest.mark.parametrize('name', CASES)
def test_fallback(name, tune, controller):
  options, extra, *_ = drives.DRIVES[name]
  t = truck.Truck(truck.DUAL, settings(tune, controller, True, **extra), **options)
  lac = t.lac
  assert_class(lac, controller)
  for _ in drives.drive(t, name):
    pass
  x = check(t, tune, f'{name} {tune} {controller}')
  assert t.lac is lac and t.ci.CC.erc is t.erc
  # angle -> torque: starts from 0 (cut) or from what built up under the held angle (overlap); the integral carries on
  integral = np.array(t.integral)
  for i in np.flatnonzero(np.diff(x['torque_active']) > 0) + 1:
    assert abs(x['torque_limited'][i] - x['torque_limited'][i - 1]) <= TUNES[tune].step(x['speed'][i]), i
    if name not in ('late_rack', 'error_at_start') and not (x['speed'][i] < 0.3):
      kept = 0.75 if controller == 'starpilot' else 0.98  # StarPilot takes 20 % off when the driver lets go
      assert abs(integral[i]) >= kept * abs(integral[i - 1]) - 0.02, (i, integral[i - 1:i + 1])
  # back to angle: the torque request ends on the frame the angle request starts (stock)
  back = np.flatnonzero((np.diff(x['angle_active']) > 0) & (x['torque_active'][:-1] > 0)) + 1
  assert len(back) >= 1
  assert not x['torque'][back].any() and x['torque'][back - 1].any()
  if name in ('below_speed', 'below_speed_tight', 'icon_tap'):
    assert x['overlap'].sum() > 10 and t.erc.prearm_last_outcome == 'reached'
    assert t.erc.prearm_last_hold <= TUNES[tune].cap(0.0)


@pytest.mark.parametrize('tune', TUNES)
def test_full_requests_are_never_refused(tune):
  """Python limits against the panda's: the largest request the controller may make, both ways, wheel past 90 deg with its
  releases, speed through every step of the curves."""
  top = float(TUNES[tune].cap(0.0) / TUNES[tune].scale(0.0))
  for phase in range(3):
    rng = np.random.default_rng(phase)
    t = truck.Truck(truck.DUAL, settings(tune, mode='torque'), speed=3.0, phase=phase * 7)
    ask = 0.0
    for i in range(2200):
      if i % 90 == 0:
        ask = float(rng.choice((-top, top, rng.uniform(-top, top))))
      t.step(speed=float(np.interp(i, [0, 800, 1500, 1900, 2200], [3, 5, 14, 28, 10])), torque=ask)
    x = check(t, tune, f'{tune} phase {phase}')
    assert np.abs(x['angle']).max() > 95 and ((x['toi'] == 0) & (x['torque_active'] > 0)).any()


@pytest.mark.parametrize('pull_ms', [50, 100, 200, 400])
@pytest.mark.parametrize('tune', TUNES)
def test_a_driver_pulling_against_it_is_never_refused(tune, pull_ms):
  """The panda wants torque to come down at its own step once the driver pulls past the allowance. A slower step in python
  is one refused frame and all torque gone at once: AdventurePilot's Highway and Custom, 5 against 7, which is why the
  angle harness doesn't offer them."""
  for speed, curvature in ((8.0, 0.012), (20.0, 0.0035)):
    t = truck.Truck(truck.DUAL, settings(tune, mode='torque'), speed=speed)
    t.run(200, speed=speed, curvature=curvature)
    side = -np.sign(t.trace()['torque'][-1])
    t.run(150, speed=speed, curvature=curvature, driver=lambda i, side=side: float(side * 5.0 * min(1.0, (i + 1) * 10 / pull_ms)), hands=True)
    check(t, tune, f'{tune} at {speed} m/s')


@pytest.mark.parametrize('name', ['override', 'below_speed', 'torque_only', 'torque_only_override'])
@pytest.mark.parametrize('preset', ['highway', 'custom'])
def test_highway_and_custom_drive_exactly_like_stock(preset, name):
  options, extra, *_ = drives.DRIVES[name]
  runs = []
  for tune in ('stock', preset):
    t = truck.Truck(truck.DUAL, {**settings(tune), **extra}, **options)
    runs.append([list(t.sends) for _ in drives.drive(t, name)])
    check(t, tune, f'{name} {tune}')
    assert t.CP_SP.safetyParam & 6 == 0
  assert runs[0] == runs[1]


@pytest.mark.parametrize('tune', MAIN)
def test_random_requests_and_driver(tune):
  for phase in range(3):
    rng, ask, hand = np.random.default_rng(10 + phase), 0.0, 0.0
    t = truck.Truck(truck.DUAL, settings(tune, mode='torque'), speed=5.0, phase=phase * 7)
    for i in range(1800):
      if i % 45 == 0:
        ask, hand = float(rng.uniform(-1.6, 1.6)), float(rng.choice((0.0, rng.uniform(-6, 6))))
      t.step(speed=float(np.interp(i, [0, 600, 1200, 1800], [4, 10, 26, 6])), torque=ask, driver=hand)
    check(t, tune, f'{tune} phase {phase}')


@pytest.mark.parametrize('speed', [5.0, 10.0, 11.5, 14.0, 22.0])
@pytest.mark.parametrize('tune', TUNES)
def test_reaches_its_cap(tune, speed):
  """The matching lower bound: each tune does deliver its cap, primary or fallback, at any wheel angle."""
  expected = TUNES[tune].cap(speed)
  t = truck.Truck(truck.DUAL, settings(tune, mode='torque'), speed=speed)
  t.run(400, speed=speed, torque=1.6 if tune == 'fm_max' else 1.0)
  x = check(t, tune, tune)
  # past 90 deg every tune but FM Max stops at 95 % (the rack is saturated there)
  assert np.abs(x['torque']).max() >= expected - 1
  past = np.abs(x['angle']) > 91
  if past[-100:].all():
    assert np.abs(x['torque'][-100:]).max() == pytest.approx(expected if tune == 'fm_max' else round(0.95 * expected), abs=1)


def test_both_panda_flags_mean_stock():
  """Our code never sets both (neither envelope holds the other); python and panda agree on stock limits."""
  t = truck.Truck(truck.DUAL, settings('fm_max', mode='torque'), speed=8.0, safety_param_sp=2 | 4)
  t.run(300, speed=8.0, torque=1.5)
  check(t, 'stock', 'both flags')
  assert t.panda.c.get_controls_allowed()


@pytest.mark.parametrize('settings_, granted', [(0, 0), (1, 0), (2, 2), (3, 0), (4, 4), (9, 0)])
def test_the_panda_gets_the_tunes_flag_on_the_angle_harness(settings_, granted):
  t = truck.Truck(truck.DUAL, {'RivianSteerTune': settings_}, panda=False)
  assert t.CP_SP.safetyParam & 6 == granted
  # and the tune leaves the harness's own smoothing alone: that has its two switches
  assert t.CP.lateralSmoothSeconds == pytest.approx(0.4) and t.CP.lateralCrawlHoldSpeed == pytest.approx(3.0)


@pytest.mark.parametrize('controller', CONTROLLERS)
def test_the_bench_runs_controlsd_in_its_own_order(controller):
  """truck.py repeats a few lines of controlsd. Fed the same carState and carOutput, the real Controls object asks for the
  same torque and curvature on every frame, and calls the same frames safety-limited."""
  chosen = settings('fm_max', controller, True)
  t = truck.Truck(truck.DUAL, chosen, speed=9.0, panda=False)
  bench = ControlsBench(settings=chosen)
  for _ in range(150):  # both past the first second, where headroom blends in
    t.step(lat=False)
    bench.step(v=t.cs.vEgo, lat=False, returned=t.published)
  limited = 0
  for i in range(900):
    pull = 2.5 if 200 <= i < 330 else 0.0
    curvature = 0.012 * np.sin(i / 60)
    t.step(speed=9.0, curvature=curvature, driver=pull, hands=pull > 0)
    CC, _ = bench.step(v=t.cs.vEgo, angle=t.cs.steeringAngleDeg, curvature=curvature, pressed=t.cs.steeringPressed, returned=t.published)
    assert CC.latActive == t.active
    assert (CC.actuators.torque, CC.actuators.curvature) == pytest.approx((t.torque_request, t.request), abs=1e-6), i
    assert bench.controls.steer_limited_by_safety == t.limited, i
    limited += t.limited
  assert 100 < limited < 900


def test_fm_max_numbers_used_here_are_the_starpilot_ports():
  v = np.array(SP['speed'])
  assert np.array_equal(TUNES['fm_max'].cap(v), SP['cap']) and np.array_equal(TUNES['fm_max'].step(v), SP['up'])
