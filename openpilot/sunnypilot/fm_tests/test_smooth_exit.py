"""Smooth Exit After a Correction (FM_SmoothExit) with the real controller, hand-over and panda code on a wheel that moves as the truck's.

MeasuredWheel: fitted to the owner's drives of Dec 30 and 31, 2026 (hands off, torque steering, 2.5 to 11 m/s; R2 0.83 to 0.93 over 0.1 s on
each of the larger drives left out of the fit). Without the setting it swings past openpilot's angle as in the logs."""
import math

import numpy as np
import pytest

from opendbc.car.rivian import fm_smooth_exit
from opendbc.car.rivian.fm_smooth_exit import SmoothExit
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.fm_tests import truck

OWNER = {'RivianEnableAngleSteering': True, 'RivianSteerTune': 5, 'FM_TorqueSmoothingNotLimit': True, 'FM_SteerController': 1, 'FM_SteerValuesApply': True,
         'FM_HandoverMode': 1, 'FM_AngleTorqueOverlap': True, 'FM_AssistYield': True}
SIDES = pytest.mark.parametrize('side', [1, -1], ids=['left', 'right'])


@pytest.fixture(autouse=True)
def own_params():
  with OpenpilotPrefix():
    yield


class MeasuredWheel(truck.Truck):
  torque_gain = 2.234   # deg/s^2 per count
  lag = 3               # frames
  held = None           # the driver holds the wheel at this angle

  def _move(self, *, driver, epas_dead):
    self.sent = [*getattr(self, 'sent', [0] * 12), self.erc.torque_cmd]
    was = self.angle
    super()._move(driver=driver, epas_dead=epas_dead)  # the rack's state, and the wheel while angle steers
    if self.held is not None:
      self.angle = was + float(np.clip(self.held - was, -4, 4))
      self.rate = (self.angle - was) * 100
    elif not (self.erc.angle_active and self.eac == 2):
      rate = getattr(self, 'free_rate', 0.0)
      rate += 0.01 * (-4.914 * rate + self.torque_gain * self.sent[-1 - self.lag] + (4.13 - 1.719 * self.speed) * was - 66.6 * math.tanh(rate / 5))
      self.angle, self.rate = float(np.clip(was + rate * 0.01, -480, 480)), rate
    self.free_rate = self.rate


def correction(on, side=1, *, speed=5.5, held=270.0, wanted=-0.02, settings=None, torque_gain=2.234, lag=3, after=500):
  """A turn to `side`, tightened by hand to `held` deg for 2 s and let go while openpilot wants `wanted` (1/m, a left turn's sign)."""
  t = MeasuredWheel(truck.DUAL, {**OWNER, 'FM_SmoothExit': on, **(settings or {})}, speed=speed, strict_rack=True)
  t.torque_gain, t.lag = torque_gain, lag
  t.run(100, curvature=side * wanted)
  t.held = side * held
  t.run(200, curvature=side * wanted, driver=side * 3.0, hands=True)
  t.held, start = None, len(t.log)
  damped, target = [], []
  for _ in range(after):
    t.step(curvature=side * wanted)
    damped.append(t.erc.smooth_exit.damped * side)
    target.append(t.erc.desired_angle * side)
  x = {k: v[start:] * (side if k in ('angle', 'torque', 'request') else 1) for k, v in t.trace().items()}
  return t, x, np.array(damped), np.array(target)


def past(x, target):
  return float(np.max(target - x['angle']))


@SIDES
@pytest.mark.parametrize('speed,wanted', [(4.0, -0.02), (5.5, -0.02), (5.5, 0.0), (8.0, -0.01)])
def test_it_stops_at_openpilots_angle(speed, wanted, side):
  held = 270.0 if speed < 7 else 200.0
  t, off, none, target = correction(False, side, speed=speed, wanted=wanted, held=held)
  assert past(off, target) > 20 and not none.any()
  t, on, damped, target = correction(True, side, speed=speed, wanted=wanted, held=held)
  assert past(on, target) < 0.5 * past(off, target) and past(on, target) < 20 and damped.any()
  assert not t.refused
  assert abs(on['angle'][-1] - target[-1]) < 8  # and it gets there


@pytest.mark.parametrize('torque_gain,lag', [(1.3, 3), (3.4, 3), (2.9, 8)], ids=['weak', 'strong', 'strong and slow'])
def test_on_another_rack(torque_gain, lag):
  _, off, _, target = correction(False, torque_gain=torque_gain, lag=lag)
  t, on, _, target_on = correction(True, torque_gain=torque_gain, lag=lag)
  assert past(on, target_on) < 0.7 * past(off, target) and not t.refused
  late = on['angle'][300:] - target_on[300:]
  assert np.ptp(late) < 12  # no lasting swing


def test_never_against_a_hand_that_pushes():
  t = MeasuredWheel(truck.DUAL, {**OWNER, 'FM_SmoothExit': True}, speed=5.5, strict_rack=True)
  t.run(100, curvature=-0.02)
  seen = []
  for held in (200, 270, 150, 300):  # both ways, always pushed
    t.held = held
    for _ in range(60):
      t.step(curvature=-0.02, driver=3.0 if held > t.angle else -3.0, hands=True)
      seen.append((t.erc.smooth_exit.weight, t.erc.torque_active))
  assert max(w for w, torque in seen[10:] if torque) == 0.0


def test_gone_once_angle_steers_or_steering_stops():
  t, on, damped, _ = correction(True, after=700)
  steering = on['angle_active'] > 0
  assert steering.any() and not damped[steering].any() and not t.erc.smooth_exit.exiting
  t, *_ = correction(True, after=20)
  assert t.erc.smooth_exit.exiting
  t.run(5, lat=False)
  assert not t.erc.smooth_exit.exiting and t.erc.smooth_exit.damped == 0.0


def test_a_turn_he_does_not_touch_is_the_same():
  runs = []
  for on in (False, True):
    t = MeasuredWheel(truck.DUAL, {**OWNER, 'FM_SmoothExit': on}, speed=5.5, strict_rack=True)
    t.run(600, curvature=lambda i: -0.05 if 100 < i < 350 else 0.0)
    runs.append(t.trace())
  assert all(np.array_equal(runs[0][k], runs[1][k]) for k in runs[0])


def test_live_and_logged():
  from openpilot.common.params import Params
  t, *_ = correction(False, after=1)
  assert not t.erc.smooth_exit.enabled
  Params().put_bool('FM_SmoothExit', True, block=True)
  t.run(60)
  assert t.erc.smooth_exit.enabled and t.erc.handover_log()['fmExitDamping'] == 0.0
  t, _, damped, _ = correction(True, after=30)
  assert t.erc.handover_log()['fmExitDamping'] == pytest.approx(damped[-1]) and damped[-1] != 0.0


def test_the_damping_is_bounded():
  s = SmoothExit()
  s.enabled, s.weight, s.rate = True, 1.0, -5000.0
  assert s.shape(-508) == -508 + fm_smooth_exit.MAX_DAMPING
  s.weight = 0.0
  assert s.shape(-508) == -508 and s.damped == 0.0
