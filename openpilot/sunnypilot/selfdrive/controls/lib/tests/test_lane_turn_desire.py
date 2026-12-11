from openpilot.cereal import log, custom
from openpilot.common.params import Params
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState, LaneChangeDirection, TURN_COOLDOWN
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LaneTurnController, LANE_CHANGE_SPEED_MIN
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode


TurnDirection = custom.ModelDataV2SP.TurnDirection


class TestLaneTurnDesire(OpenpilotTestCase):
  @parameterized.expand([
    (True, False, 5, False, False, TurnDirection.turnLeft),
    (False, True, 6, False, False, TurnDirection.turnRight),
    (True, False, 9, False, False, TurnDirection.none),
    (True, False, 7, True, False, TurnDirection.none),
    (False, True, 6, False, True, TurnDirection.none),
    (False, False, 5, False, False, TurnDirection.none),
    (True, True, 5, False, False, TurnDirection.none),
  ])
  def test_lane_turn_desire_conditions(self, left_blinker, right_blinker, v_ego, blindspot_left, blindspot_right, expected):
    dh = DesireHelper()
    controller = LaneTurnController(dh)
    controller.enabled = True
    controller.lane_turn_value = LANE_CHANGE_SPEED_MIN
    controller.turn_direction = TurnDirection.none
    controller.update_lane_turn(blindspot_left, blindspot_right, left_blinker, right_blinker, v_ego)
    assert controller.get_turn_direction() == expected

  def test_lane_turn_desire_disabled(self):
    dh = DesireHelper()
    controller = LaneTurnController(dh)
    controller.enabled = False
    controller.lane_turn_value = LANE_CHANGE_SPEED_MIN
    controller.turn_direction = TurnDirection.none
    controller.update_lane_turn(False, False, True, False, 7)
    assert controller.get_turn_direction() == TurnDirection.none

  def test_lane_turn_overrides_lane_change(self):
    dh = DesireHelper()
    controller = LaneTurnController(dh)
    controller.enabled = True
    controller.lane_turn_value = LANE_CHANGE_SPEED_MIN
    controller.turn_direction = TurnDirection.none
    # left turn desire
    controller.update_lane_turn(False, False, True, False, 5)
    assert controller.get_turn_direction() == TurnDirection.turnLeft
    # right turn desire
    controller.update_lane_turn(False, False, False, True, 6)
    assert controller.get_turn_direction() == TurnDirection.turnRight
    # no turn
    controller.update_lane_turn(False, False, False, False, 7)
    assert controller.get_turn_direction() == TurnDirection.none

  @parameterized.expand([
    (8.93, TurnDirection.turnLeft),  # just below threshold
    (8.96, TurnDirection.none),  # above threshold
    (8.95, TurnDirection.none),  # just above threshold
  ])
  def test_lane_turn_desire_speed_boundary(self, v_ego, expected):
    dh = DesireHelper()
    controller = LaneTurnController(dh)
    controller.enabled = True
    controller.lane_turn_value = LANE_CHANGE_SPEED_MIN
    controller.turn_direction = TurnDirection.none
    controller.update_lane_turn(False, True, True, False, v_ego)
    assert controller.get_turn_direction() == expected


class DummyCarState:
  def __init__(self, vEgo=0, leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False,
               steeringPressed=False, steeringTorque=0, brakePressed=False, steeringAngleDeg=0.):
    self.vEgo = vEgo
    self.steeringAngleDeg = steeringAngleDeg  # the turn re-pulse reads it
    self.leftBlinker = leftBlinker
    self.rightBlinker = rightBlinker
    self.leftBlindspot = leftBlindspot
    self.rightBlindspot = rightBlindspot
    self.steeringPressed = steeringPressed
    self.steeringTorque = steeringTorque
    self.brakePressed = brakePressed


def set_lane_turn_params():
  params = Params()
  params.put("LaneTurnDesire", True)
  params.put("LaneTurnValue", 20.0)


class TestDesireHelperIntegration(OpenpilotTestCase):
  @parameterized.expand([
    # Lane turn desire overrides lane change desire
    (DummyCarState(vEgo=5, leftBlinker=True, rightBlinker=False, leftBlindspot=False, rightBlindspot=False), True, 1.0,
     log.Desire.turnLeft),
    (DummyCarState(vEgo=7, leftBlinker=False, rightBlinker=True, leftBlindspot=False, rightBlindspot=False), True, 1.0,
     log.Desire.turnRight),
    # Lane change desire only (no turn desires)
    (DummyCarState(vEgo=9, leftBlinker=True, rightBlinker=False, leftBlindspot=False, rightBlindspot=False,
                   steeringPressed=True, steeringTorque=1), True, 1.0, log.Desire.laneChangeLeft),
    (DummyCarState(vEgo=9, leftBlinker=False, rightBlinker=True, leftBlindspot=False, rightBlindspot=False,
                   steeringPressed=True, steeringTorque=-1), True, 1.0, log.Desire.laneChangeRight),
    # No desire (inactive)
    (DummyCarState(vEgo=9, leftBlinker=False, rightBlinker=False), False, 1.0, log.Desire.none),
    (DummyCarState(vEgo=4, leftBlinker=False, rightBlinker=False), True, 1.0, log.Desire.none),  # No blinkers? no desire!
  ], names=["carstate", "lateral_active", "lane_change_prob", "expected_desire"])
  def test_desire_helper_integration(self, carstate, lateral_active, lane_change_prob, expected_desire, set_lane_turn_params):
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
    for _ in range(10):
      dh.update(carstate, lateral_active, lane_change_prob,
                left_edge_detected=False, right_edge_detected=False)
    assert dh.desire == expected_desire

  def test_nudge_overrides_edge_detection(self, set_lane_turn_params):
    """Manual steering nudge should override road edge detection and allow lane change."""
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
    carstate = DummyCarState(vEgo=15, leftBlinker=True, steeringPressed=True, steeringTorque=1)
    for _ in range(10):
      dh.update(carstate, True, 1.0, left_edge_detected=True, right_edge_detected=False)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting
    assert dh.lane_change_direction == LaneChangeDirection.left
    assert dh.desire == log.Desire.laneChangeLeft

  def test_nudge_does_not_override_bsm(self, set_lane_turn_params):
    """Manual steering nudge must NOT override BSM blindspot detection."""
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
    carstate = DummyCarState(vEgo=15, leftBlinker=True, leftBlindspot=True, steeringPressed=True, steeringTorque=1)
    for _ in range(10):
      dh.update(carstate, True, 1.0, left_edge_detected=False, right_edge_detected=False)
    assert dh.lane_change_state == LaneChangeState.preLaneChange
    assert dh.desire == log.Desire.none

  def test_edge_blocks_auto_lane_change(self, set_lane_turn_params):
    """Road edge detection should still block auto (nudgeless) lane changes."""
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGELESS
    dh.alc.param_read_counter = 1
    carstate = DummyCarState(vEgo=15, leftBlinker=True)
    for _ in range(10):
      dh.update(carstate, True, 1.0, left_edge_detected=True, right_edge_detected=False)
    assert dh.lane_change_state == LaneChangeState.preLaneChange
    assert dh.desire == log.Desire.none

  def test_auto_lane_change_allowed_without_edge(self, set_lane_turn_params):
    """Auto lane change should proceed when no edge and no BSM detected."""
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGELESS
    dh.alc.param_read_counter = 1
    carstate = DummyCarState(vEgo=15, leftBlinker=True)
    for _ in range(10):
      dh.update(carstate, True, 1.0, left_edge_detected=False, right_edge_detected=False)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting
    assert dh.desire == log.Desire.laneChangeLeft

  def test_right_edge_does_not_block_left_lane_change(self, set_lane_turn_params):
    """Edge on opposite side should not affect lane change direction."""
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGELESS
    dh.alc.param_read_counter = 1
    carstate = DummyCarState(vEgo=15, leftBlinker=True)
    for _ in range(10):
      dh.update(carstate, True, 1.0, left_edge_detected=False, right_edge_detected=True)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting
    assert dh.desire == log.Desire.laneChangeLeft


class TestTurnCooldown(OpenpilotTestCase):
  """A blinker back on soon after a completed turn gets no second turn desire (route 2e5e/00000057, 488.5 s).
  FM Pilot: EVPilot's repeat + cooldown runs only with Repeat the Turn Desire = EVPilot (FM_TurnDesireRepeat 2)."""

  @staticmethod
  def _evp_dh(mode=2):
    Params().put("FM_TurnDesireRepeat", mode)
    return DesireHelper()

  @staticmethod
  def _run(dh, frames, **cs):
    out = []
    for _ in range(frames):
      dh.update(DummyCarState(vEgo=7., **cs), True, 0., left_edge_detected=False, right_edge_detected=False)
      out.append(dh.desire)
    return out

  def _turn_right(self, dh):
    self._run(dh, 10, rightBlinker=True)
    out = self._run(dh, 40, rightBlinker=True, steeringAngleDeg=-200.)  # a real turn trips the started latch
    assert dh.turn_started
    return out

  def test_blinker_back_on_right_after_a_turn_gets_no_turn_desire(self, set_lane_turn_params):
    dh = self._evp_dh()
    self._turn_right(dh)
    self._run(dh, 30)  # blinker off 1.5 s
    out = self._run(dh, 120, rightBlinker=True)  # longer than the cooldown: stays suppressed for the episode
    assert all(d == log.Desire.none for d in out)
    assert dh.lane_turn_direction == TurnDirection.none

  def test_blinker_on_after_the_cooldown_turns(self, set_lane_turn_params):
    dh = self._evp_dh()
    self._turn_right(dh)
    self._run(dh, int(TURN_COOLDOWN / DT_MDL) + 2)
    out = self._run(dh, 5, rightBlinker=True)
    assert out[-1] == log.Desire.turnRight

  def test_suppressed_episode_ends_with_the_blinker(self, set_lane_turn_params):
    dh = self._evp_dh()
    self._turn_right(dh)
    self._run(dh, 20)
    self._run(dh, 20, rightBlinker=True)  # suppressed
    self._run(dh, int(TURN_COOLDOWN / DT_MDL) + 2)  # off long enough
    assert self._run(dh, 5, leftBlinker=True)[-1] == log.Desire.turnLeft

  def test_no_cooldown_without_a_completed_turn(self, set_lane_turn_params):
    dh = self._evp_dh()
    self._run(dh, 40, rightBlinker=True, steeringAngleDeg=-60.)  # lining up only
    assert not dh.turn_started
    self._run(dh, 20)
    assert self._run(dh, 5, rightBlinker=True)[-1] == log.Desire.turnRight

  def test_turn_desire_held_through_the_turn(self, set_lane_turn_params):
    dh = self._evp_dh()
    out = self._turn_right(dh)
    assert all(d == log.Desire.turnRight for d in out)

  def test_off_by_default_no_cooldown(self, set_lane_turn_params):
    # FM Pilot: with the selector Off (the default) a blinker right after a turn turns as before
    dh = self._evp_dh(0)
    self._turn_right(dh)
    self._run(dh, 30)
    assert self._run(dh, 5, rightBlinker=True)[-1] == log.Desire.turnRight

  def test_sunnypilot_repeat_has_no_cooldown(self, set_lane_turn_params):
    dh = self._evp_dh(1)
    self._turn_right(dh)
    self._run(dh, 30)
    assert self._run(dh, 5, rightBlinker=True)[-1] == log.Desire.turnRight


class TestTurnHeadingWheelbase(OpenpilotTestCase):
  """FM Pilot: the 'turn started' heading estimate uses the car's own wheelbase (R1S 3.08 m, R1T 3.45 m)."""

  @staticmethod
  def _heading(dh, frames=20):
    Params().put("FM_TurnDesireRepeat", 2)
    for _ in range(frames):
      dh.update(DummyCarState(vEgo=4., rightBlinker=True, steeringAngleDeg=-100.), True, 0.)
    return dh.turn_heading

  def test_shorter_wheelbase_turns_faster(self, set_lane_turn_params):
    r1s, r1t = self._heading(DesireHelper(3.08, 15.2)), self._heading(DesireHelper(3.45, 15.2))
    assert r1s > r1t > 0.
    assert abs(r1s / r1t - 3.45 / 3.08) < 0.02

  def test_defaults_without_car_params(self, set_lane_turn_params):
    for wb in (None, 0.0):
      assert DesireHelper(wb).turn_heading_wheelbase == 3.45
