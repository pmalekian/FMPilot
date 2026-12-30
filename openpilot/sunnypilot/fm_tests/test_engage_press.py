"""openpilot #39549, always on: a steering press that is there when lateral comes on doesn't count as the lane change nudge until the
driver lets go and presses again. Everything else about lane changes is AdventurePilot's (test_stock_equivalence.py)."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.sunnypilot.fm_tests.test_closed_loop import own_params  # noqa: F401
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AUTO_LANE_CHANGE_TIMER, AutoLaneChangeMode as Auto

State, Desire = log.LaneChangeState, log.Desire


class Drive:
  def __init__(self, auto=Auto.NUDGE):
    Params().put('AutoLaneChangeTimer', int(auto), block=True)
    self.helper, self.active = DesireHelper(), True

  def run(self, frames=1, *, press=0, left=False, right=False, active=None, v=28.0, turn_wins=False, spot=False):
    """press: 1 to the left, -1 to the right."""
    self.active = self.active if active is None else active
    cs = SimpleNamespace(vEgo=v, leftBlinker=left, rightBlinker=right, steeringPressed=press != 0, steeringTorque=2.0 * press,
                         leftBlindspot=spot and left, rightBlindspot=spot and right, brakePressed=False)
    for _ in range(frames):
      self.helper.update(cs, self.active, 0.5, turn_wins=turn_wins)
    return self.helper.lane_change_state


@pytest.mark.parametrize('side', [1, -1])
def test_a_press_held_through_engaging_is_no_nudge(side):
  d, signal = Drive(), {'left': side > 0, 'right': side < 0}
  d.run(20, active=False, press=side)
  assert d.run(5, active=True, press=side) == State.off
  assert d.run(60, press=side, **signal) == State.preLaneChange and d.helper.desire == Desire.none  # waits for a nudge
  assert d.run(1, press=0, **signal) == State.preLaneChange
  assert d.run(1, press=side, **signal) == State.laneChangeStarting
  assert d.helper.desire == (Desire.laneChangeLeft if side > 0 else Desire.laneChangeRight)


def test_signal_already_on_when_engaging():
  """The case it was made for: signal on, hands on the wheel, engage."""
  d = Drive()
  d.run(20, active=False, press=1, left=True)
  assert d.run(100, active=True, press=1, left=True) in (State.off, State.preLaneChange) and d.helper.desire == Desire.none


@pytest.mark.parametrize('held', [1, 10, 200])
def test_a_fresh_press_still_nudges(held):
  d = Drive()
  d.run(20, active=False)
  d.run(held, active=True)
  assert d.run(3, left=True) == State.preLaneChange
  assert d.run(1, left=True, press=1) == State.laneChangeStarting


def test_a_press_begun_after_engaging_counts_when_the_signal_comes_later():
  d = Drive()
  d.run(5, active=False)
  d.run(5, active=True)
  d.run(20, press=1)
  assert d.run(2, press=1, left=True) == State.laneChangeStarting


def test_the_wrong_way_does_not_nudge_and_a_pause_starts_over():
  d = Drive()
  assert d.run(30, left=True, press=-1) == State.preLaneChange
  d = Drive()
  d.run(5, press=1)
  d.run(5, active=False, press=1)  # lateral paused with the press going on
  assert d.run(60, active=True, press=1, left=True) in (State.off, State.preLaneChange)


@pytest.mark.parametrize('pressed', [0, 1])
@pytest.mark.parametrize('auto', [Auto.NUDGELESS, Auto.HALF_SECOND, Auto.ONE_SECOND, Auto.THREE_SECONDS])
def test_automatic_lane_changes_need_no_press(auto, pressed):
  """As without the change: they start after their delay, a held press doesn't stop them."""
  d = Drive(auto)
  d.run(20, active=False, press=pressed)
  d.run(5, active=True, press=pressed)
  frames = next(i for i in range(200) if d.run(1, left=True, press=pressed) == State.laneChangeStarting)
  assert abs(frames * DT_MDL - AUTO_LANE_CHANGE_TIMER[auto]) <= 3 * DT_MDL


def test_blind_spot_and_turn_wins_as_before():
  d = Drive()
  d.run(5)
  assert d.run(20, left=True, spot=True, press=1) == State.preLaneChange
  d = Drive()
  d.run(5)
  assert d.run(20, left=True, v=10.0) == State.preLaneChange
  assert d.run(1, left=True, v=10.0, turn_wins=True) == State.off  # the forecast turn takes it back
  assert d.run(20, left=True, v=10.0, turn_wins=True, press=1) == State.off
  d = Drive()
  d.run(5)
  d.run(5, left=True)
  d.run(2, left=True, press=1)
  assert d.run(1, left=True, turn_wins=True) == State.laneChangeStarting  # one that moves the car goes on
