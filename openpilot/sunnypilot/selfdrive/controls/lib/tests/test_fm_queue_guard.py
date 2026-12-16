"""FM Pilot: Queue Guard (fm_queue_guard.py) and its wiring in DesireHelper.
EVPilot port (fm-evp-dev): FM's tests unchanged except the Turn Assist and model-refresh ones (no Turn Assist here), plus
modeld's call and modelDataV2SP fields.

Ported from fm-dev-nav-settle ca08aac9 (test_fm_queue_guard.py), plus: off by default, the DesireHelper call modeld
makes, and Turn Assist never taking a hold for the blinker cancelling mid-turn (no carry from a hold).
"""
import math
import re
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.cereal import log, custom
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.fm_queue_guard import FmQueueGuard, PARAM, LEAD_CLOSE, LEAD_CLEAR, QUEUE_SPEED
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LANE_CHANGE_SPEED_MIN

TurnDirection = custom.ModelDataV2SP.TurnDirection


class FakeParams:
  def __init__(self, enabled=True):
    self.values = {PARAM: enabled}

  def get_bool(self, key):
    return bool(self.values.get(key))

  def get(self, key, return_default=False):
    return self.values.get(key)


def step(g, v, lead, sign=-1, k=0.0, n=1):
  out = None
  for _ in range(n):
    out = g.update(sign, v, k, DT_MDL, lead is not None, lead if lead is not None else math.inf)
  return out


class TestFmQueueGuard:
  def test_off_never_holds(self):
    g = FmQueueGuard(FakeParams(False))
    assert not step(g, 0.0, 3.0, n=40)

  def test_holds_when_stopped_close_behind_a_car(self):
    g = FmQueueGuard(FakeParams())
    assert step(g, 0.0, 3.0)

  def test_does_not_start_while_moving(self):
    g = FmQueueGuard(FakeParams())
    assert not step(g, 1.0, 3.0, n=20)  # creeping up behind it, not yet stopped
    assert step(g, 0.0, 3.0)

  def test_far_lead_or_none_never_holds(self):
    g = FmQueueGuard(FakeParams())
    assert not step(g, 0.0, LEAD_CLOSE + 0.5, n=20)
    assert not step(g, 0.0, None, n=20)

  def test_keeps_holding_through_a_creep_then_lets_go(self):
    """000000af--3: stopped 2.4-3.6 m behind, creeps at 1-5 mph with the car 4-9 m ahead, it pulls away."""
    g = FmQueueGuard(FakeParams())
    assert step(g, 0.0, 2.5, n=20)
    assert step(g, 1.5, 5.4, n=20)  # creep, car still close
    assert step(g, 0.0, 3.8, n=20)
    assert step(g, 1.0, 8.9)  # car pulling away, still within 10 m
    assert not step(g, 1.5, LEAD_CLEAR + 0.5)  # more than 10 m: the turn comes back
    assert not step(g, 1.5, 14.5, n=20)

  def test_lets_go_at_10_mph(self):
    g = FmQueueGuard(FakeParams())
    assert step(g, 0.0, 3.0)
    assert not step(g, QUEUE_SPEED + 0.01, 3.0)

  def test_car_gone_lets_go(self):
    g = FmQueueGuard(FakeParams())
    assert step(g, 0.0, 3.0)
    assert not step(g, 0.0, None)

  def test_keeps_holding_through_a_fast_creep(self):
    """000000af--3 +22.3 s: a 5.5 mph creep with the car 6-7 m ahead, which slowed again."""
    g = FmQueueGuard(FakeParams())
    assert step(g, 0.0, 3.0)
    assert step(g, 5.5 * 0.44704, 6.5, n=10)

  def test_lets_go_when_you_steer_the_turn(self):
    g = FmQueueGuard(FakeParams())
    assert step(g, 0.0, 3.0)
    assert not step(g, 2.0, 4.0, k=-0.1, n=20)  # 2 m/s at 10 m radius toward the left turn for 1 s: 11 degrees

  @pytest.mark.parametrize("sign", [1, -1])
  def test_never_holds_a_turn_already_under_way(self, sign):
    g = FmQueueGuard(FakeParams())
    step(g, 3.0, None, sign=sign, k=sign * 0.1, n=20)  # 3 m/s at 10 m radius for 1 s: about 17 degrees turned
    assert not step(g, 0.0, 3.0, sign=sign, n=20)  # stops behind a car mid-turn: keeps going

  def test_turning_the_other_way_does_not_count(self):
    g = FmQueueGuard(FakeParams())
    step(g, 3.0, None, sign=-1, k=0.1, n=20)  # a left turn desire while the truck turns right
    assert step(g, 0.0, 3.0, sign=-1)

  def test_no_turn_resets(self):
    g = FmQueueGuard(FakeParams())
    assert step(g, 0.0, 3.0)
    assert not step(g, 0.0, 3.0, sign=0)
    assert g.turned == 0.0


def cs(v, left=False):
  return SimpleNamespace(vEgo=v, leftBlinker=left, rightBlinker=False, steeringPressed=False, steeringTorque=0.0, steeringAngleDeg=0.0,
                         leftBlindspot=False, rightBlindspot=False, brakePressed=False)


class TestDesireHelperQueueGuard:
  def make(self, enabled):
    from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
    dh = DesireHelper()
    dh.lane_turn_controller.enabled = True
    dh.lane_turn_controller.lane_turn_value = LANE_CHANGE_SPEED_MIN
    dh.lane_turn_controller.read_params = lambda: None
    dh.fm_queue_guard.params = FakeParams(enabled=enabled)
    dh.fm_queue_guard.read_params()
    return dh

  @staticmethod
  def lead(d):
    return SimpleNamespace(present=d is not None, dRel=d if d is not None else 0.0)

  def test_off_turn_stays(self):
    dh = self.make(False)
    dh.update(cs(0.0, left=True), False, 0.0, lead=self.lead(3.0))
    assert dh.lane_turn_direction == TurnDirection.turnLeft
    assert dh.desire == log.Desire.turnLeft
    assert not dh.fm_queue_hold

  def test_on_turn_waits_then_comes_back_fresh(self):
    dh = self.make(True)
    dh.update(cs(0.0, left=True), False, 0.0, lead=self.lead(3.0))
    assert dh.fm_queue_hold
    assert dh.lane_turn_direction == TurnDirection.none
    assert dh.desire == log.Desire.none
    assert dh.fm_queue_straight == -1
    dh.update(cs(1.0, left=True), True, 0.0, lead=self.lead(12.0))
    assert not dh.fm_queue_hold
    assert dh.lane_turn_direction == TurnDirection.turnLeft
    assert dh.desire == log.Desire.turnLeft

  def test_no_lead_message_never_holds(self):
    dh = self.make(True)
    dh.update(cs(0.0, left=True), False, 0.0)
    assert dh.lane_turn_direction == TurnDirection.turnLeft


REPO = Path(__file__).resolve().parents[6]


class TestDefaultOff:
  def test_param_declared_off(self):
    keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
    assert re.search(r'\{"FM_TurnQueueGuard", \{PERSISTENT \| BACKUP, BOOL, "0"\}\}', keys)

  def test_unset_param_reads_off(self):
    g = FmQueueGuard(FakeParams(None))
    assert not g.enabled
    assert not step(g, 0.0, 3.0, n=60)

  def test_switched_on_while_driving_is_read_on_the_50th_frame(self):
    params = FakeParams(False)
    g = FmQueueGuard(params)
    params.values[PARAM] = True
    assert not step(g, 0.0, 3.0, n=49)
    assert step(g, 0.0, 3.0)  # the setting is read every 50 model frames (2.5 s)



def test_modeld_wiring():
  for path in ("openpilot/sunnypilot/modeld_v2/modeld.py", "openpilot/selfdrive/modeld/modeld.py"):
    src = (REPO / path).read_text()
    assert '"radarState"' in src
    assert "lead=sm['radarState'].leadOne if sm.seen['radarState'] else None, curvature=sm['controlsState'].curvature" in src
    assert "modelDataV2SP.fmQueueHold = DH.fm_queue_hold" in src
    assert "modelDataV2SP.fmQueueStraight = DH.fm_queue_straight" in src


class TestCatchRollingUpToAQueue:
  """Dec 9 2026, from 00000154 --11 +42.4 s: rolling up at 9-15 mph to a car stopped 19-25 m ahead, left blinker on."""

  @staticmethod
  def guard(approach=True, creep=False):
    from openpilot.sunnypilot.selfdrive.controls.lib.fm_queue_guard import PARAM_APPROACH, PARAM_CREEP
    p = FakeParams()
    p.values[PARAM_APPROACH] = approach
    p.values[PARAM_CREEP] = creep
    return FmQueueGuard(p)

  @staticmethod
  def roll(g, v, lead, lead_speed=0.0, wheel=0.0, n=1, sign=-1, confirmed=True):
    out = None
    for _ in range(n):
      out = g.update(sign, v, 0.0, DT_MDL, lead is not None, lead if lead is not None else math.inf, lead_speed, wheel,
                     confirmed and lead is not None)
    return out

  def test_param_declared_off(self):
    text = (Path(__file__).parents[5] / "common" / "params_keys.h").read_text()
    assert re.search(r'"FM_TurnQueueGuardApproach", \{PERSISTENT \| BACKUP, BOOL, "0"\}', text)

  def test_off_never_holds_while_rolling(self):
    assert not self.roll(self.guard(approach=False), 4.0, 20.0, n=40)

  def test_holds_after_0_5_s(self):
    g = self.guard()
    assert not self.roll(g, 4.0, 20.0, n=9)  # 0.45 s
    assert self.roll(g, 4.0, 20.0, n=1)

  @pytest.mark.parametrize("v, lead, lead_speed, wheel", [
    (7.0, 20.0, 0.0, 0.0),    # over 15 mph
    (4.0, 31.0, 0.0, 0.0),    # car too far
    (4.0, 20.0, 0.8, 0.0),    # car moving (00000155 --0 +36.6 s: 0.7-2 m/s)
    (0.5, 20.0, 0.0, 0.0),    # stopped further back
    (4.0, 20.0, 0.0, 35.0),   # already turning left (angle positive left)
    (4.0, None, 0.0, 0.0),    # no car
  ])
  def test_does_not_start(self, v, lead, lead_speed, wheel):
    assert not self.roll(self.guard(), v, lead, lead_speed, wheel, n=40)

  def test_car_only_the_radar_or_only_the_model_sees_does_not_count(self):
    assert not self.roll(self.guard(), 4.0, 20.0, n=40, confirmed=False)

  def test_rides_out_a_short_radar_dropout_then_lets_go(self):
    g = self.guard()
    assert self.roll(g, 4.0, 20.0, n=10)
    assert self.roll(g, 3.0, None, n=25)  # 1.25 s gone
    assert self.roll(g, 3.0, 18.0)
    assert self.roll(g, 3.0, None, n=29)
    assert not self.roll(g, 3.0, None, n=2)  # 1.5 s gone

  def test_lets_go_when_the_car_is_32_m_ahead_or_at_15_mph(self):
    g = self.guard()
    assert self.roll(g, 4.0, 25.0, n=10)
    assert self.roll(g, 4.0, 31.5)
    assert not self.roll(g, 4.0, 32.5)
    g = self.guard()
    assert self.roll(g, 6.0, 25.0, n=10)  # 13 mph: held past the 10 mph limit
    assert not self.roll(g, 15 * 0.44704 + 0.1, 25.0)

  def test_hands_over_to_the_creep_rules_in_the_queue(self):
    g = self.guard()
    assert self.roll(g, 4.0, 20.0, n=10)
    assert self.roll(g, 1.0, 8.0)  # creeping close behind it
    assert g.creep_hold and not g.approach_hold
    assert self.roll(g, 1.0, 11.5)
    assert not self.roll(g, 1.0, 12.5)  # 12 m clear now, not 32 m
