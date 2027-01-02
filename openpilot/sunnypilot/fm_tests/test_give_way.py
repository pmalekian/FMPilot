"""Give Way to Your Hand (FM_GiveWay), with the real controller, hand-over and panda code."""
import numpy as np
import pytest

from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.fm_tests import truck
from openpilot.sunnypilot.fm_tests.test_smooth_exit import OWNER, MeasuredWheel


@pytest.fixture(autouse=True)
def own_params():
  with OpenpilotPrefix():
    yield


def push(on, nm, side=1, *, speed=9.0, wanted=-0.012, wheel=5.0):
  """openpilot wants a bend to `side`, the driver holds the wheel nearly straight against it with `nm`. -> torque toward the bend, the truck"""
  t = MeasuredWheel(truck.DUAL, {**OWNER, 'FM_GiveWay': on}, speed=speed, strict_rack=True)
  t.held = side * wheel
  t.run(30, curvature=side * wanted, driver=-side * 3.0, hands=True)  # takes the wheel
  t.run(250, curvature=side * wanted, driver=-side * nm, hands=True)
  return t.trace()['torque'][-50:] * side, t


@pytest.mark.parametrize('side', [1, -1], ids=['left bend', 'right bend'])
def test_torque_against_the_hand_goes_away(side):
  off, _ = push(False, 1.6, side)
  on, t = push(True, 1.6, side)
  assert off.mean() > 150 and np.abs(on).max() < 15 and not t.refused


def test_a_light_hand_changes_nothing():
  (off, _), (on, t) = push(False, 0.8), push(True, 0.8)
  assert t.erc.give_way.scale == 1.0 and np.abs(off - on)[-15:].max() <= 3  # what taking the wheel left has faded


def test_not_on_the_highway():
  (off, _), (on, _) = push(False, 1.6, speed=20.0, wanted=-0.003, wheel=1.0), push(True, 1.6, speed=20.0, wanted=-0.003, wheel=1.0)
  assert np.array_equal(off, on)


def test_torque_with_the_hand_stays_and_it_comes_back_gently():
  _, t = push(True, 1.6)
  t.held = None
  scale = []
  for _ in range(100):
    t.step(curvature=-0.012)
    scale.append(t.erc.give_way.scale)
  assert np.diff(scale).max() <= 0.02 + 1e-9 and scale[-1] == 1.0 and not t.refused
  g = t.erc.give_way
  g.push = 2.0
  assert g.shape(300, 9.0) == 300


def test_logged_and_live():
  from openpilot.common.params import Params
  _, t = push(True, 1.6)
  assert t.erc.handover_log()['fmGiveWay'] < 0.1
  Params().put_bool('FM_GiveWay', False, block=True)
  t.run(60, curvature=-0.012, driver=-1.6, hands=True)
  assert t.erc.handover_log()['fmGiveWay'] == 1.0
