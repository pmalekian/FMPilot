"""FM Pilot Forget a Cancelled Turn (FM_TurnDesireClear): DesireHelper.turn_cancelled is set for the one frame the turn
request ends (or changes side) before the turn started; never mid-turn, never on the repeats' one-frame desire gaps or a
Queue Guard hold. modeld_v2/fm_turn_clear.py acts on it (tests there)."""
import math

from openpilot.cereal import log, custom
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, FM_TURN_REPEAT_PARAM, FM_TURN_REPEAT_SP, \
  FM_TURN_REPEAT_EVP, TURN_STARTED_HEADING

TurnDirection = custom.ModelDataV2SP.TurnDirection
LANE_TURN_VALUE = 8.9  # m/s (20 mph)


class FakeParams:
  def __init__(self, values):
    self.values = values

  def get(self, key, return_default=False):
    return int(self.values.get(key, 0))

  def get_bool(self, key):
    return bool(self.values.get(key, False))


def _cs(left=False, right=False, v_ego=4.0, angle=0.0):
  cs = log.Event.new_message(carState={}).carState
  cs.vEgo = v_ego
  cs.leftBlinker = left
  cs.rightBlinker = right
  cs.steeringAngleDeg = angle
  return cs


def _dh(repeat=0):
  dh = DesireHelper(3.08, 15.2)
  dh.fm_params = FakeParams({FM_TURN_REPEAT_PARAM: repeat})
  dh.alc.update_params = lambda: None
  dh.lane_turn_controller.update_params = lambda: None
  dh.lane_turn_controller.enabled = True
  dh.lane_turn_controller.lane_turn_value = LANE_TURN_VALUE
  return dh


def _run(dh, frames, **cs):
  flags, desires = [], []
  for _ in range(frames):
    dh.update(_cs(**cs), True, 0.0)
    flags.append(dh.turn_cancelled)
    desires.append(dh.desire)
  return flags, desires


def _step(dh, **cs):
  dh.update(_cs(**cs), True, 0.0)
  return dh.turn_cancelled


def test_cancel_before_the_turn_sets_the_flag_once():
  for repeat in (0, FM_TURN_REPEAT_SP, FM_TURN_REPEAT_EVP):
    dh = _dh(repeat)
    flags, desires = _run(dh, 10, left=True)
    assert not any(flags) and desires[0] == log.Desire.turnLeft
    assert _step(dh)  # blinker cancelled, wheel straight, under 20 mph
    assert dh.desire == log.Desire.none
    assert not any(_run(dh, 20)[0])  # one frame only


def test_cancel_a_right_turn():
  dh = _dh()
  _run(dh, 10, right=True)
  assert _step(dh)


def test_no_flag_without_a_turn_request():
  dh = _dh()
  assert not any(_run(dh, 20)[0])
  assert not any(_run(dh, 20, left=True, v_ego=15.0)[0])  # above the turn-desire speed: a lane change, never a turn
  assert not any(_run(dh, 5, v_ego=15.0)[0])


def test_heading_40_deg_then_blinker_ends_no_flag():
  for repeat in (0, FM_TURN_REPEAT_SP, FM_TURN_REPEAT_EVP):  # the started latch runs for every repeat mode
    dh = _dh(repeat)
    for _ in range(400):
      _step(dh, left=True, angle=100.)  # wheel under 150 deg: only the heading trips the latch
      if dh.turn_heading > math.radians(40.):
        break
    assert dh.turn_heading > math.radians(40.) > TURN_STARTED_HEADING and dh.turn_started
    _run(dh, 5, left=True, angle=10.)  # unwinding, blinker still on
    assert not _step(dh, angle=10.)  # blinker times out / self-cancels near centre: the turn still finishes


def test_wheel_200_deg_then_blinker_ends_no_flag():
  dh = _dh()
  _run(dh, 10, left=True)
  _run(dh, 5, left=True, angle=200.)
  assert dh.turn_started
  assert not _step(dh, angle=0.)


def test_wheel_200_deg_on_the_cancel_frame_no_flag():
  dh = _dh()
  _run(dh, 10, right=True)
  assert not _step(dh, angle=-200.)


def test_wheel_45_deg_toward_the_turn_at_cancel_no_flag():
  dh = _dh()
  _run(dh, 10, left=True, angle=45.)
  assert not dh.turn_started  # 45 deg alone isn't the started latch
  assert not _step(dh, angle=45.)  # angle positive left: toward the left turn
  dh = _dh()
  _run(dh, 10, right=True, angle=-45.)
  assert not _step(dh, angle=-45.)


def test_wheel_45_deg_away_from_the_turn_at_cancel_flags():
  dh = _dh()
  _run(dh, 10, left=True, angle=-45.)  # steering right with the left blinker on (lining up, avoiding something)
  assert _step(dh, angle=-45.)


def test_sunnypilot_repeat_gaps_no_flag():
  dh = _dh(FM_TURN_REPEAT_SP)
  flags, desires = _run(dh, 3 * dh.turn_repulse, left=True)
  assert desires.count(log.Desire.none) == 3  # the one-frame gaps happened
  assert not any(flags)


def test_evpilot_repeat_gaps_no_flag():
  dh = _dh(FM_TURN_REPEAT_EVP)
  flags, desires = _run(dh, 200, left=True)
  assert desires.count(log.Desire.none) >= 3  # a gap every 60 frames until the truck turns
  assert not any(flags)


def test_speed_above_the_turn_desire_speed_before_turning_flags():
  dh = _dh()
  _run(dh, 10, left=True, v_ego=8.0)
  assert _step(dh, left=True, v_ego=9.5)  # blinker still on: now a lane change request, the turn request ended
  assert not any(_run(dh, 10, left=True, v_ego=9.5)[0])


def test_side_change_before_turning_flags():
  dh = _dh()
  _run(dh, 10, left=True)
  assert _step(dh, right=True)
  assert dh.desire == log.Desire.turnRight


def test_queue_guard_hold_no_flag_and_cancel_during_the_hold_flags():
  dh = _dh()
  _run(dh, 10, left=True)
  real_update = dh.fm_queue_guard.update
  dh.fm_queue_guard.update = lambda *a, **k: True  # hold: the turn desire is withheld
  flags, desires = _run(dh, 20, left=True)
  assert dh.lane_turn_direction == TurnDirection.none and all(d == log.Desire.none for d in desires)
  assert not any(flags)
  dh.fm_queue_guard.update = real_update
  flags, desires = _run(dh, 5, left=True)  # the hold ends: a fresh turn, still no flag
  assert desires[0] == log.Desire.turnLeft and not any(flags)
  dh.fm_queue_guard.update = lambda *a, **k: True
  _run(dh, 5, left=True)
  assert _step(dh)  # blinker cancelled during a hold, before turning


def test_started_latch_survives_a_queue_guard_hold():
  dh = _dh()
  _run(dh, 5, left=True, angle=200.)
  assert dh.turn_started
  dh.fm_queue_guard.update = lambda *a, **k: True  # a hold resets DesireHelper's own latch
  _run(dh, 5, left=True)
  assert not dh.turn_started
  assert not _step(dh)


def test_cooldown_suppressed_blinker_no_flag():
  dh = _dh(FM_TURN_REPEAT_EVP)
  _run(dh, 5, left=True, angle=200.)  # a completed turn
  _step(dh)
  assert dh.turn_cooldown > 0.
  flags, desires = _run(dh, 10, right=True)  # back on within the cooldown: no turn request at all
  assert all(d == log.Desire.none for d in desires) and not any(flags)
  assert not _step(dh)


def test_new_request_after_a_completed_turn_is_judged_on_its_own():
  dh = _dh()
  _run(dh, 5, left=True, angle=200.)
  assert not _step(dh)  # completed turn
  _run(dh, 10, left=True)  # the next blinker, cancelled before turning
  assert _step(dh)
