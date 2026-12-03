"""FM Pilot: Dashed Line Lane Change (fm_dashed_lane_change.py) and its DesireHelper wiring."""
import math
import re
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.fm_dashed_lane_change import (FmDashedLaneChange, PARAM, DASHED_HOLD,
                                                                                MIN_SPEED, TURN_BACK)

REPO = Path(__file__).resolve().parents[6]
V = 12 * CV.MPH_TO_MS


class FakeParams:
  def __init__(self, on=True):
    self.on = on

  def get_bool(self, key):
    return self.on if key == PARAM else False


def fm(left=(True, 0, 1), right=(True, 1, 1), fresh=True):
  return SimpleNamespace(rivianLanesFresh=fresh, rivianLeftSeen=left[0], rivianLeftType=left[1], rivianLeftColor=left[2],
                         rivianRightSeen=right[0], rivianRightType=right[1], rivianRightColor=right[2])


def run(d, lanes, n, left=False, right=False, v=V, k=0.0, probs=(0.9, 0.9, 0.9, 0.9)):
  out = 0
  for _ in range(n):
    out = d.update(lanes, True, left, right, v, k, list(probs), 0.05)
  return out


HOLD_N = int(DASHED_HOLD / 0.05) + 1


def test_off_by_default():
  keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
  assert re.search(rf'"{PARAM}", {{PERSISTENT \| BACKUP, BOOL, "0"}}', keys)
  d = FmDashedLaneChange(FakeParams(False))
  run(d, fm(), HOLD_N)
  assert run(d, fm(), 5, left=True) == 0


def test_dashed_white_on_the_blinker_side_is_a_lane_change():
  d = FmDashedLaneChange(FakeParams())
  run(d, fm(), HOLD_N)
  assert run(d, fm(), 5, left=True) == -1


def test_solid_yellow_unseen_or_short_stays_a_turn():
  for lanes in (fm(left=(True, 1, 1)), fm(left=(True, 0, 2)), fm(left=(False, 0, 1)), fm(fresh=False)):
    d = FmDashedLaneChange(FakeParams())
    run(d, lanes, HOLD_N)
    assert run(d, lanes, 5, left=True) == 0
  d = FmDashedLaneChange(FakeParams())
  run(d, fm(), HOLD_N - 4)  # not a second yet
  assert run(d, fm(), 5, left=True) == 0
  d = FmDashedLaneChange(FakeParams())
  run(d, fm(), HOLD_N)
  assert run(d, fm(), 5, right=True) == 0  # the right line is solid


def test_model_must_see_the_line_too():
  d = FmDashedLaneChange(FakeParams())
  run(d, fm(), HOLD_N, probs=(0.9, 0.2, 0.9, 0.9))
  assert run(d, fm(), 5, left=True, probs=(0.9, 0.2, 0.9, 0.9)) == 0


def test_decided_at_the_blinker_and_kept():
  d = FmDashedLaneChange(FakeParams())
  run(d, fm(), HOLD_N)
  assert run(d, fm(), 2, left=True) == -1
  assert run(d, fm(left=(True, 1, 1)), 20, left=True) == -1  # the line reads solid mid lane change: kept
  run(d, fm(), 5)  # blinker off
  d2 = FmDashedLaneChange(FakeParams())
  run(d2, fm(left=(True, 1, 1)), HOLD_N)
  assert run(d2, fm(left=(True, 1, 1)), 2, left=True) == 0
  assert run(d2, fm(), 40, left=True) == 0  # turns dashed after the blinker came on: stays a turn


def test_turning_that_way_goes_back_to_a_turn_and_crawl_too():
  d = FmDashedLaneChange(FakeParams())
  run(d, fm(), HOLD_N)
  assert run(d, fm(), 2, left=True) == -1
  k = -0.1  # turning left (curvature positive right)
  n = int(TURN_BACK / (0.1 * V * 0.05)) + 2
  assert run(d, fm(), n, left=True, k=k) == 0
  d = FmDashedLaneChange(FakeParams())
  run(d, fm(), HOLD_N, v=MIN_SPEED - 0.5)
  assert run(d, fm(), 5, left=True, v=MIN_SPEED - 0.5) == 0


@pytest.fixture
def lane_turn_on():
  p = Params()
  p.put("LaneTurnDesire", True)
  p.put("LaneTurnValue", 20.0)
  yield


class Car:
  def __init__(self, left=False, steering=0.0):
    self.vEgo, self.leftBlinker, self.rightBlinker = V, left, False
    self.leftBlindspot = self.rightBlindspot = False
    self.steeringPressed, self.steeringTorque, self.brakePressed = steering != 0.0, steering, False


def test_desire_helper_lane_change_below_20_mph(lane_turn_on):
  dh = DesireHelper()
  dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
  dh.fm_dashed.enabled = True  # Params writes land asynchronously; the 50-frame re-read is past this test
  for _ in range(HOLD_N):
    dh.update(Car(), True, 1.0, fm_car_state=fm(), fm_fresh=True, lane_line_probs=[0.9] * 4)
  for _ in range(3):
    dh.update(Car(left=True), True, 1.0, fm_car_state=fm(), fm_fresh=True, lane_line_probs=[0.9] * 4)
  assert dh.desire == log.Desire.none and dh.lane_change_state == LaneChangeState.preLaneChange  # waits for the nudge
  for _ in range(3):
    dh.update(Car(left=True, steering=1.0), True, 1.0, fm_car_state=fm(), fm_fresh=True, lane_line_probs=[0.9] * 4)
  assert dh.desire == log.Desire.laneChangeLeft


def test_desire_helper_turn_without_a_dashed_line(lane_turn_on):
  dh = DesireHelper()
  dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
  dh.fm_dashed.enabled = True
  solid = fm(left=(True, 1, 1))
  for _ in range(HOLD_N):
    dh.update(Car(), True, 1.0, fm_car_state=solid, fm_fresh=True, lane_line_probs=[0.9] * 4)
  for _ in range(3):
    dh.update(Car(left=True), True, 1.0, fm_car_state=solid, fm_fresh=True, lane_line_probs=[0.9] * 4)
  assert dh.desire == log.Desire.turnLeft
  assert math.isclose(dh.fm_dashed_side, 0)


def test_both_modelds_pass_the_camera():
  for p in ("openpilot/selfdrive/modeld/modeld.py", "openpilot/sunnypilot/modeld_v2/modeld.py"):
    src = (REPO / p).read_text()
    assert "fm_car_state=sm['fmCarState']" in src and "lane_line_probs=list(modelv2_send.modelV2.laneLineProbs)" in src, p
