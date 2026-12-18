from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn_start import FmTurnStart, PARAM, MARGIN, WINDOW_DIST
import itertools

LEFT, RIGHT = -1, 1


class FakeParams:
  def __init__(self, on):
    self.on = on

  def get_bool(self, k):
    return self.on if k == PARAM else False


def step(ts, req, sign, v=1.5, angle=0.0, lat=True, lc=False, n=1):
  out = req
  for _ in range(n):
    out = ts.update(req, sign, v, lat, lc, angle)
  return out


def approach(ts, req=0.0, secs=1.0):
  step(ts, req, 0, n=int(secs / DT_CTRL))


def test_off_by_default_unchanged():
  ts = FmTurnStart(FakeParams(False))
  approach(ts)
  assert step(ts, 0.024, LEFT, n=50) == 0.024


def test_left_turn_swing_right_capped_to_margin():
  ts = FmTurnStart(FakeParams(True))
  approach(ts)
  step(ts, 0.0, LEFT)  # the turn desire starts
  out = step(ts, 0.024, LEFT, n=50)  # then the model asks right (positive)
  assert abs(out - MARGIN) < 1e-6
  assert abs(ts.cut - (0.024 - MARGIN)) < 1e-6


def test_right_turn_swing_left_capped_and_into_the_turn_never_limited():
  ts = FmTurnStart(FakeParams(True))
  approach(ts)
  step(ts, 0.0, RIGHT)
  assert abs(step(ts, -0.02, RIGHT, n=50) + MARGIN) < 1e-6
  assert step(ts, 0.08, RIGHT) == 0.08  # into the turn: untouched
  ts = FmTurnStart(FakeParams(True))
  approach(ts)
  assert step(ts, -0.08, LEFT, n=50) == -0.08


def test_approach_steering_away_is_allowed():
  # the road bends right before a left turn: the model was already asking 0.009 right
  ts = FmTurnStart(FakeParams(True))
  approach(ts, 0.009)
  assert step(ts, 0.009, LEFT, n=50) == 0.009
  out = step(ts, 0.02, LEFT, n=200)  # more than the approach: held to it + margin
  assert abs(out - (0.009 + MARGIN)) < 1e-4


def test_no_step_when_already_past_at_the_start():
  ts = FmTurnStart(FakeParams(True))
  approach(ts, 0.0)
  first = ts.update(0.02, LEFT, 1.5, True, False, 0.0)
  assert first > 0.0195  # the limit starts at the request and eases down (no step)
  out = step(ts, 0.02, LEFT, n=20)
  assert MARGIN < out < 0.02
  assert abs(step(ts, 0.02, LEFT, n=300) - MARGIN) < 1e-6


def test_window_ends_after_distance_and_lifts_without_a_step():
  ts = FmTurnStart(FakeParams(True))
  approach(ts)
  v = 2.0
  step(ts, 0.0, LEFT, v=v)
  n = int(WINDOW_DIST / v / DT_CTRL) - 5
  assert abs(step(ts, 0.02, LEFT, v=v, n=n) - MARGIN) < 1e-6
  outs = [step(ts, 0.02, LEFT, v=v) for _ in range(100)]
  assert all(b >= a - 1e-9 for a, b in itertools.pairwise(outs))
  assert max(b - a for a, b in itertools.pairwise(outs)) < 0.001  # no jump
  assert outs[-1] == 0.02
  assert step(ts, 0.02, LEFT, v=v, n=50) == 0.02  # done for this turn


def test_window_ends_once_the_wheel_is_turned_in():
  ts = FmTurnStart(FakeParams(True))
  approach(ts)
  step(ts, -0.05, LEFT, angle=40.0, n=10)  # turning left, wheel 40 deg left
  assert step(ts, 0.01, LEFT, angle=40.0, n=100) == 0.01  # widening mid-turn: untouched


def test_rearms_only_after_the_desire_ends():
  ts = FmTurnStart(FakeParams(True))
  approach(ts)
  step(ts, -0.05, LEFT, angle=40.0, n=10)
  assert step(ts, 0.02, LEFT, angle=0.0, n=100) == 0.02
  approach(ts, 0.0, 0.5)
  step(ts, 0.0, LEFT)
  assert abs(step(ts, 0.02, LEFT, n=50) - MARGIN) < 1e-6


def test_inactive_over_20mph_lateral_off_and_lane_change():
  ts = FmTurnStart(FakeParams(True))
  approach(ts)
  assert step(ts, 0.02, LEFT, v=9.5, n=50) == 0.02
  ts = FmTurnStart(FakeParams(True))
  approach(ts)
  assert step(ts, 0.02, LEFT, lat=False, n=50) == 0.02
  ts = FmTurnStart(FakeParams(True))
  approach(ts)
  assert step(ts, 0.02, LEFT, lc=True, n=50) == 0.02


def test_fades_between_15_and_20_mph():
  ts = FmTurnStart(FakeParams(True))
  approach(ts)
  step(ts, 0.0, LEFT, v=17.5 * 0.44704)
  out = step(ts, 0.02, LEFT, v=17.5 * 0.44704, n=20)
  assert MARGIN < out < 0.02


def test_dec18_swing_15_m_after_the_turn_desire_is_still_capped():
  """Dec 18 00000193 --74 +4481 s: right turn desire at ~14 mph, the swing left (-0.0127, 35 deg) came ~15 m later,
  after the old 10 m window had ended. It must still be capped until the wheel is turned in."""
  ts = FmTurnStart(FakeParams(True))
  approach(ts, 0.0008)
  v = 4.3                                                        # ~9.6 mph when the swing came
  step(ts, -0.003, RIGHT, v=v, n=int(15.0 / v / DT_CTRL))       # 15 m of mild left
  out = step(ts, -0.0127, RIGHT, v=v, n=20)
  assert abs(out + MARGIN) < 1e-6                               # held to the margin
  assert step(ts, 0.06, RIGHT, v=v, angle=-40.0, n=10) == 0.06  # turning in: never limited


def test_base_is_not_learned_with_the_blinker_on():
  """Dec 18 --74 +4464 s: the swing right started between the left blinker and the turn desire; the base must stay at
  the approach's steering from before the blinker."""
  ts = FmTurnStart(FakeParams(True))
  for _ in range(int(1.0 / DT_CTRL)):
    ts.update(0.0, 0, 3.0, True, False, 0.0, blinker=0)
  for _ in range(int(0.8 / DT_CTRL)):                           # blinker on, no turn desire yet, the swing starts
    ts.update(0.005, 0, 3.0, True, False, 0.0, blinker=LEFT)
  out = None
  for _ in range(50):
    out = ts.update(0.008, LEFT, 3.0, True, False, 0.0, blinker=LEFT)
  assert abs(out - MARGIN) < 1e-6                               # base stayed 0: capped at the margin, not 0.005 + margin


def test_base_frozen_near_a_junction_and_guard_holds_while_the_blinker_stays_on():
  """Dec 18 0000019a --1: the swing began before the blinker (base took it), then a Queue Guard hold dropped the turn
  desire with the blinker still on, the guard lifted and the wheel swung 75 deg."""
  ts = FmTurnStart(FakeParams(True))
  for _ in range(int(1.0 / DT_CTRL)):
    ts.update(0.0, 0, 3.0, True, False, 0.0)
  for _ in range(int(1.0 / DT_CTRL)):                         # junction armed, no blinker yet: the swing starts
    ts.update(0.01, 0, 3.0, True, False, 0.0, junction_near=True)
  out = None
  for _ in range(100):                                        # the limit eases down from the request (no step)
    out = ts.update(0.03, LEFT, 3.0, True, False, 0.0, blinker=LEFT, junction_near=True)
  assert abs(out - MARGIN) < 1e-6                             # base stayed 0
  for _ in range(100):                                        # turn desire gone (hold), blinker still on
    out = ts.update(0.03, 0, 3.0, True, False, 0.0, blinker=LEFT, junction_near=True)
  assert abs(out - MARGIN) < 1e-6
