"""FM Pilot's Repeat the Turn Desire (FM_TurnDesireRepeat 3): EVPilot's repeat, but none while stopped, one right away
when moving again (unless one just went out); and Smooth the Turn Request (FM_TurnDesireSmooth)."""
import itertools

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import FM_TURN_REPEAT_EVP, FM_TURN_REPEAT_FM, FM_REPEAT_MOVE_MIN_GAP, \
  TURN_REPULSE_INTERVAL
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn_smooth import FmTurnSmooth, PARAM as SMOOTH_PARAM
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_fm_turn_desire_clear import FakeParams, _dh, _run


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


def test_smooth():
  s = FmTurnSmooth(FakeParams({SMOOTH_PARAM: True}))
  assert s.update(0.01, 0, True) == 0.01                   # no turn desire: untouched
  assert s.update(0.01, -1, True) == 0.01                  # turn starts: no step
  out = [s.update(0.03, -1, True) for _ in range(50)]
  assert 0.01 < out[0] < 0.013                             # a step in the request is eased
  assert abs(out[-1] - 0.03) < 3e-4                        # caught up within 0.5 s
  assert abs(out[29] - 0.03) < 0.02 * 0.06                 # ~95 % within 0.3 s: tiny lag
  ends = [s.update(0.0, 0, True) for _ in range(200)]      # desire ends: keeps easing, then hands back
  assert ends[0] > 0.0 and ends[-1] == 0.0
  assert s.update(0.02, 0, True) == 0.02
  off = FmTurnSmooth(FakeParams({}))
  assert off.update(0.01, -1, True) == 0.01 and off.update(0.03, -1, True) == 0.03
  s.update(0.01, -1, True)
  assert s.update(0.05, -1, False) == 0.05                 # not engaged: untouched
