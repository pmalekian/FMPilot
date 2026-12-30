"""FM_TorqueSmoothingNotLimit: with a tune that smooths the torque request (all but Stock and FM Max), openpilot reads its own request
back while the smoothing is all that keeps the torque away from it, so controlsd doesn't take it for a limit. What goes out on the
bus is the same."""
import numpy as np
import pytest

from openpilot.sunnypilot.fm_tests import truck
from openpilot.sunnypilot.fm_tests.controls_bench import ControlsBench
from openpilot.sunnypilot.fm_tests.test_closed_loop import CONTROLLERS, CUSTOM, FRANKIE, TUNES, check, own_params, settings  # noqa: F401

SMOOTHED = ('highway', 'aggressive', 'custom', 'fm_max_v2')
FULL_CUSTOM = {**CUSTOM, 'RivianSteerLowBoost': 100, 'RivianSteerHighBoost': 100}
VALUES = {'FM_SteerVal_' + n: v for n, v in FRANKIE.items()} | {'FM_SteerValuesApply': True}


def build(tune, on, *, speed=6.0, mode='torque', harness=truck.DUAL, **kw):
  return truck.Truck(harness, settings(tune, mode=mode, FM_TorqueSmoothingNotLimit=on), speed=speed, **kw)


def limited(t):
  """What controlsd makes of the frame: its request two frames ago against what came back."""
  return abs(t.log[-1][9] - t.out.torque) > 1e-2


@pytest.mark.parametrize('mode', ['torque', 'angle'])
@pytest.mark.parametrize('tune', TUNES)
def test_the_bus_carries_the_same(tune, mode):
  """Requests at random up to the tune's headroom, a driver pushing, the wheel past 90 deg, speeds from 3 to 28 m/s."""
  runs = []
  for on in (False, True):
    t, rng, ask, hand, sent, back, told = build(tune, on, mode=mode, speed=3.0), np.random.default_rng(4), 0.0, 0.0, [], [], []
    for i in range(2400):
      if i % 40 == 0:
        ask, hand = float(rng.uniform(-1.4, 1.4)), float(rng.choice((0.0, 0.0, rng.uniform(-5, 5))))
      t.step(speed=float(np.interp(i, [0, 900, 1700, 2400], [3, 8, 28, 5])), torque=ask + 0.2 * np.sin(i / 7), driver=hand, hands=100 * (hand != 0))
      sent.append([(a, b, bytes(d)) for a, d, b in t.sends])
      back.append((t.out.torque, t.out.torqueOutputCan))
      told.append(t.ci.CC.erc.unsmoothed_request is not None)
    if not on:
      check(t, tune, f'{tune} {mode}')
    assert not t.refused
    runs.append((sent, np.array(back), np.array(told), t))
  (a, reported, never, _), (b, with_it, told, t) = runs
  assert a == b and np.array_equal(reported[:, 1], with_it[:, 1])  # the frames, and torqueOutputCan
  assert not never.any() and told.any() == (tune in SMOOTHED)
  assert np.array_equal(reported[~told, 0], with_it[~told, 0])
  if told.any():
    request = np.array(t.log)[:, 9]
    np.testing.assert_allclose(with_it[told, 0], request[told], atol=2.5 / 275)  # a count of rounding, either way
    assert not told[np.array(t.log)[:, 6] > 0].any()  # never while angle steers


@pytest.mark.parametrize('tune', TUNES)
def test_real_limits_still_count(tune):
  flags = {}

  def run(name, frames, skip, on=True, **kw):
    t = build(tune, on, speed=kw.pop('speed', 6.0))
    before = kw.pop('before', 0.0)
    t.run(250, speed=t.speed, torque=before)
    out = []
    for _ in range(frames):
      t.step(speed=t.speed, torque=kw['torque'], driver=kw.get('driver', 0.0))
      out.append(limited(t))
    assert not t.refused
    flags[name] = np.array(out[skip:])
    return t
  top = float(TUNES[tune].cap(6.0) / TUNES[tune].scale(6.0))
  run('saturated', 200, 5, torque=top + 0.3)
  assert flags['saturated'].all()
  run('ramp', 40, 5, torque=0.95)  # 40 frames of 5 counts are not half of it
  assert flags['ramp'].all()
  # the smoothed torque is still under the cap, the request itself isn't
  run('a little over', 60, 1, torque=top + 0.04, before=top - 0.06)
  assert flags['a little over'].all()
  run('driver', 150, 40, torque=0.9, before=0.9, driver=-4.0)
  assert flags['driver'].all()
  t = run('steady', 100, 50, torque=0.3, before=0.3)
  assert not flags['steady'].any()
  # past 90 deg every tune but the two FM Max stops at 95 % of its cap
  t = build(tune, True, speed=3.0)
  t.run(500, speed=3.0, torque=1.0)
  assert abs(t.angle) > 91
  seen = []
  for _ in range(80):
    t.step(speed=3.0, torque=1.0)
    seen.append(limited(t))
  if tune not in ('fm_max', 'fm_max_v2'):
    assert all(seen)


@pytest.mark.parametrize('controller', CONTROLLERS)
@pytest.mark.parametrize('tune', TUNES)
def test_a_turn_through_the_real_controls(tune, controller):
  """Turns at 6 m/s that build up over 3 s, torque only. On the smoothing tunes the flag was up for most of a turn-in, which stops the integral and the
  saved values; with the option it is up about as little as without smoothing."""
  share = {}
  for on in (False, True):
    chosen = {**settings(tune, controller, mode='torque', FM_TorqueSmoothingNotLimit=on), **VALUES, **(FULL_CUSTOM if tune == 'custom' else {})}
    t = truck.Truck(truck.DUAL, chosen, speed=6.0, controlsd=ControlsBench(settings=chosen))
    flag, active, turning = [], [], []
    for i in range(1700):
      phase = i % 800
      t.step(speed=6.0, curvature=float(np.interp(phase, [0, 60, 360, 480, 780], [0, 0, 0.035, 0.035, 0])))
      flag.append(t.limited)
      active.append(t.controlsd.logged().fmValuesActive)
      turning.append(i > 100 and 70 <= phase < 360)
    assert not t.refused
    turning = np.array(turning)
    share[on] = np.mean(np.array(flag)[turning]), np.mean(np.array(active)[turning]), np.array(t.log)
  print(tune, controller, *(f'{name} {share[False][k]:.0%} -> {share[True][k]:.0%}' for k, name in enumerate(('limited', 'values'))))
  if tune in SMOOTHED:
    assert share[False][0] > 0.7 and share[True][0] < 0.15
    if controller != 'v0':  # it has no saved values
      assert share[False][1] < 0.3 and share[True][1] > 0.6
  else:
    assert np.array_equal(share[False][2], share[True][2])


def test_logged_a_frame_later():
  t = build('aggressive', True)
  t.run(200, speed=6.0, torque=0.2)
  seen = []
  for i in range(60):
    t.step(speed=6.0, torque=0.2 + 0.004 * i)
    seen.append((bool(t.ci.CC.erc.unsmoothed_request is not None), bool(t.ci.CS.handover_log['fmRequestReported'])))
  assert any(a for a, _ in seen) and all(a == b for a, b in seen)
  cs_sp = t.ci.update([(2_000_000_000 + t.n * 10_000_000, [])])[1]
  assert bool(cs_sp.fmRequestReported) == seen[-1][1]
