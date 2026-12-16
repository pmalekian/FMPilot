"""FM Pilot's Repeat the Turn Desire (FM_TurnDesireRepeat 3): EVPilot's repeat, but none while stopped, one right away
when moving again (unless one just went out). Ported from FM c6f282951 (Smooth the Turn Request's test left out: not
ported)."""
import itertools

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, FM_TURN_REPEAT_PARAM, FM_TURN_REPEAT_EVP, \
  FM_TURN_REPEAT_FM, FM_REPEAT_MOVE_MIN_GAP, TURN_REPULSE_INTERVAL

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
  desires = []
  for _ in range(frames):
    dh.update(_cs(**cs), True, 0.0)
    desires.append(dh.desire)
  return None, desires


def _pulses(desires):
  """frames where a fresh turn desire edge starts (the frame after a gap, plus the first)"""
  return [i for i, d in enumerate(desires) if d != log.Desire.none and (i == 0 or desires[i - 1] == log.Desire.none)]


def test_no_repeats_while_stopped():
  dh = _dh(FM_TURN_REPEAT_FM)
  _, desires = _run(dh, 400, left=True, v_ego=0.0)        # 20 s at a red light
  assert _pulses(desires) == [0]                           # only the turn desire coming on
  dh = _dh(FM_TURN_REPEAT_EVP)
  _, desires = _run(dh, 400, left=True, v_ego=0.0)
  assert len(_pulses(desires)) > 5                         # EVPilot's keeps repeating


def test_repeat_right_away_when_moving_then_every_3s():
  dh = _dh(FM_TURN_REPEAT_FM)
  _run(dh, 200, left=True, v_ego=0.0)
  _, desires = _run(dh, 200, left=True, v_ego=2.0)
  p = _pulses(desires)
  assert p[0] <= 2                                         # within a frame or two of starting to move
  assert all(b - a == TURN_REPULSE_INTERVAL for a, b in itertools.pairwise(p))


def test_creeping_queue_isnt_a_pulse_per_inch():
  dh = _dh(FM_TURN_REPEAT_FM)
  desires = []
  for _ in range(10):                                      # stop / creep every 0.5 s for 10 s
    desires += _run(dh, 10, left=True, v_ego=0.0)[1]
    desires += _run(dh, 10, left=True, v_ego=1.0)[1]
  p = _pulses(desires)
  assert all(b - a > FM_REPEAT_MOVE_MIN_GAP for a, b in itertools.pairwise(p))
  assert len(p) <= 1 + 200 // FM_REPEAT_MOVE_MIN_GAP


def test_slow_roll_under_the_move_speed_never_flickers():
  dh = _dh(FM_TURN_REPEAT_FM)
  desires = _run(dh, 100, left=True, v_ego=0.0)[1] + _run(dh, 200, left=True, v_ego=0.4)[1]  # between stop and move speeds
  assert _pulses(desires) == [0]                           # still counts as stopped: no repeat


def test_no_repeat_once_turned():
  dh = _dh(FM_TURN_REPEAT_FM)
  _run(dh, 100, left=True, v_ego=0.0)
  _, desires = _run(dh, 200, left=True, v_ego=2.0, angle=60.0)  # wheel already turned in: no pulse mid-turn
  assert _pulses(desires) == [0] and desires[0] != log.Desire.none


def test_off_is_one_pulse_and_the_latch_still_runs():
  # FM Pilot (AP port): with the picker Off the turn desire is held (one pulse for the model), and EVPilot's started latch
  # still trips, since Forget a Cancelled Turn and Turn Plan read it with any repeat choice
  dh = _dh(0)
  _, desires = _run(dh, 300, left=True, v_ego=3.0)
  assert _pulses(desires) == [0] and all(d == log.Desire.turnLeft for d in desires)
  assert not dh.turn_started
  _run(dh, 5, left=True, v_ego=3.0, angle=200.0)
  assert dh.turn_started
  _run(dh, 1)
  assert not dh.turn_started and dh.turn_cooldown == 0.0  # no EVPilot cooldown without its repeat
