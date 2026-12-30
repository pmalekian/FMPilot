"""The options together, against the real panda safety code: steering mode x torque tune x steering controller x saved
values, every angle -> torque case, and the way back. PLAN section 3, 6.3, 6.4.

truck.Truck closes the loop: the car port's CAN goes through the panda (libsafety built from this tree), the panda's
refusals come back to the car port, and the wheel follows what was sent. The numbers below are the plan's, not read from
steer_tune.py. Stock tune + stock controller against clean AdventurePilot is test_stock_equivalence.py.
"""
import contextlib
import json
import os
import shutil
import tempfile
from pathlib import Path
from unittest import mock

import numpy as np
import pytest

from opendbc.car.rivian import ext_controller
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
  'highway': Tune({'RivianSteerTune': 1}, (385, 350, 325, 305), 3),
  'aggressive': Tune({'RivianSteerTune': 2}, (440, 420, 325, 305), 4),
  'custom': Tune(CUSTOM, (418, 392, 307, 287), 4),  # 60 % and 40 % of the way from stock to Aggressive
  'fm_max': Tune({'RivianSteerTune': 4}, STOCK_V, 3, high=(580, 332, 295, 275), up_fast=5),
  'fm_max_v2': Tune({'RivianSteerTune': 5}, (440, 420, 325, 305), 4, high=(580, 332, 295, 275), up_fast=5),
}
CONTROLLERS = {'stock': {'FM_SteerController': 0, 'TorqueControlTune': 1.0}, 'v0': {'FM_SteerController': 0, 'TorqueControlTune': 0.0},
               'starpilot': {'FM_SteerController': 1, 'TorqueControlTune': 1.0}}
MAIN = ('stock', 'aggressive', 'fm_max', 'fm_max_v2')
FM = ('fm_max', 'fm_max_v2')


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


def check(t, tune, what='', resumes=False):
  """No refused frame, torque inside the tune's cap and steps, and reported as a share of the scale. resumes: torque may go on
  from where it was if angle had the wheel for 30 frames at most (DD-Angle); otherwise it starts from zero."""
  assert not t.refused, f'{what}: {len(t.refused)} refused, first {t.refused[:4]}'
  x, tune = t.trace(), TUNES[tune]
  v, sent = x['speed'], x['torque_limited']
  over = np.abs(sent) - tune.cap(v)
  assert over.max() <= 1.0, f'{what}: {over.max():.0f} over the cap at frame {over.argmax()}'  # the rack's CAN speed is a rounding step off
  step, last, kept, away = tune.step(v), 0.0, 0.0, 0
  for i in range(len(sent)):
    if not x['torque_active'][i] + x['overlap'][i] + t.preparing[i]:
      assert x['torque'][i] == 0, f'{what}: torque without a request at frame {i}'
      kept, last, away = last or kept, 0.0, away + 1
      continue
    if away and resumes and away <= 30 and abs(x['torque'][i]) > step[i]:
      last = float(np.clip(kept, -tune.cap(v[i]), tune.cap(v[i])))
    kept, away = 0.0, 0
    if x['toi'][i]:  # a 2-frame release sends 0 and torque resumes where it was: the panda holds the last real one too
      wire = x['torque'][i]
      assert min(last, 0) - step[i] <= wire <= max(last, 0) + step[i], f'{what}: step {last:.0f} -> {wire:.0f} at frame {i}'
      last = wire
  # openpilot reads back what steers: nothing while torque only builds up for a driver's push
  steers = np.where(t.unsmoothed, x['request'] * tune.scale(v), np.where(t.preload, 0, x['torque']))  # or its own request, if only smoothing is between
  np.testing.assert_allclose(x['reported'] * tune.scale(v), steers, atol=2.0, err_msg=what)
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


def pulled(t, speed, curvature, pull_ms, newton_metres=5.0):
  """Settled in a curve, then the driver pulls against the torque harder and harder."""
  t.run(200, speed=speed, curvature=curvature)
  side = -np.sign(t.trace()['torque'][-1])
  t.run(150, speed=speed, curvature=curvature, driver=lambda i: float(side * newton_metres * min(1.0, (i + 1) * 10 / pull_ms)), hands=True)
  return t


@pytest.mark.parametrize('tune', FM)
@pytest.mark.parametrize('per_frame', [0.005, 0.02, 0.08])
def test_full_torque_while_the_speed_changes(per_frame, tune):
  """The panda allows for a speed 1 m/s slower. Rising and falling through its tables' corners, up to a hard 8 m/s^2."""
  for low, high in ((8.0, 12.0), (19.0, 23.0), (23.5, 28.5)):
    for phase in range(2):
      t = truck.Truck(truck.DUAL, settings(tune, mode='torque'), speed=low, phase=phase * 7)
      t.run(250, speed=low, torque=1.6)
      frames = int(min((high - low) / per_frame, 500))
      for sign, start in ((1, low), (-1, low + frames * per_frame), (1, low)):
        t.run(frames, speed=lambda i, sign=sign, start=start: start + sign * per_frame * i, torque=1.6)
      x = check(t, tune, f'{tune} {low} to {high} by {per_frame}')
      assert np.abs(x['torque_limited'][-1]) >= TUNES[tune].cap(x['speed'][-1]) - 8


@pytest.mark.parametrize('pull_ms', [50, 100, 200, 400])
@pytest.mark.parametrize('tune,down', [*((tune, None) for tune in TUNES), ('custom', 5), ('custom', 7)])
def test_a_driver_pulling_against_it_is_never_refused(tune, down, pull_ms):
  """The panda wants torque to come down at its own step once the driver pulls past the allowance: 7 on the extended limits.
  Highway steps down 5 and Custom 5 to 7: on clean AdventurePilot that is one refused frame and all torque gone at once."""
  chosen = {**settings(tune, mode='torque'), **({'RivianSteerDeltaDown': down} if down else {})}
  # the panda reads the driver's torque itself: a few frames before or after the car port does
  for speed, curvature, lag in ((8.0, 0.012, 0), (28.0, 0.002, 0), *((20.0, 0.0035, lag) for lag in (0, 1, 3, 5, -1, -3, -5))):
    t = pulled(truck.Truck(truck.DUAL, chosen, speed=speed, driver_lag=lag), speed, curvature, pull_ms)
    check(t, tune, f'{tune} {down} at {speed} m/s, lag {lag}')


@pytest.mark.parametrize('tune', TUNES)
def test_the_release_rule_only_acts_against_a_pulling_driver(tune):
  """What makes Highway and Custom follow the panda's step changes nothing with the driver at 1 Nm or less, and nothing at all
  on the other tunes. Compared with the same car port without it."""
  runs = []
  for rule in (True, False):
    with contextlib.nullcontext() if rule else mock.patch.object(ext_controller, 'panda_driver_release', lambda torque, *_: torque):
      light, rng = truck.Truck(truck.DUAL, settings(tune, mode='torque'), speed=6.0, panda=False), np.random.default_rng(3)
      ask = hand = 0.0
      for i in range(1500):
        if i % 60 == 0:
          ask, hand = float(rng.uniform(-1.5, 1.5)), float(rng.uniform(-1, 1))
        light.step(speed=float(np.interp(i, [0, 750, 1500], [6, 28, 6])), torque=ask, driver=hand)
      hard = pulled(truck.Truck(truck.DUAL, settings(tune, mode='torque'), speed=20.0, panda=False), 20.0, 0.0035, 100)
      runs.append((np.array(light.log), np.array(hard.log)))
  assert np.array_equal(runs[0][0], runs[1][0])
  needs_it = tune in ('highway', 'custom')
  assert np.array_equal(runs[0][1], runs[1][1]) == (not needs_it)
  with mock.patch.object(ext_controller, 'panda_driver_release', lambda torque, *_: torque):  # what it is there for
    refused = pulled(truck.Truck(truck.DUAL, settings(tune, mode='torque'), speed=20.0), 20.0, 0.0035, 100).refused
  assert bool(refused) == needs_it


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
  t.run(400, speed=speed, torque=1.6 if tune in FM else 1.0)
  x = check(t, tune, tune)
  # past 90 deg every tune but the two FM Max stops at 95 % (the rack is saturated there)
  assert np.abs(x['torque']).max() >= expected - 1
  past = np.abs(x['angle']) > 91
  if past[-100:].all():
    assert np.abs(x['torque'][-100:]).max() == pytest.approx(expected if tune in FM else round(0.95 * expected), abs=1)


@pytest.mark.parametrize('flags', [2 | 4, 2 | 8, 4 | 8, 2 | 4 | 8])
@pytest.mark.parametrize('tune', ['aggressive', 'fm_max', 'fm_max_v2'])
def test_several_panda_flags_mean_stock(tune, flags):
  """Our code never sets two (no set of limits holds the others); python and panda agree on stock limits."""
  t = truck.Truck(truck.DUAL, settings(tune, mode='torque'), speed=8.0, safety_param_sp=flags)
  t.run(300, speed=8.0, torque=1.5)
  check(t, 'stock', f'flags {flags}')
  assert t.panda.c.get_controls_allowed()


@pytest.mark.parametrize('preset,granted', [(0, 0), (1, 2), (2, 2), (3, 2), (4, 4), (5, 8), (6, 0), (9, 0)])
def test_the_panda_gets_the_tunes_flag_on_the_angle_harness(preset, granted):
  t = truck.Truck(truck.DUAL, {**CUSTOM, 'RivianSteerTune': preset}, panda=False)
  assert t.CP_SP.safetyParam & 14 == granted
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
