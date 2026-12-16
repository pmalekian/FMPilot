"""FM Pilot: Keep Steering Straight During a Hold (FM_TurnQueueStraight, off by default)."""
import re
from pathlib import Path

import pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib.fm_queue_straight import (FmQueueStraight, PARAM, CAP, EASE_RATE,
                                                                          RELEASE_TIME)
import itertools

REPO = Path(__file__).resolve().parents[6]


class FakeParams:
  def __init__(self, on=True):
    self.values = {PARAM: on}

  def get_bool(self, key):
    return bool(self.values.get(key))


def run(q, k, side, n=1, lat=True):
  outs = [q.update(k, side, lat) for _ in range(n)]
  return outs[-1] if n == 1 else outs


def test_off_by_default():
  keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
  assert re.search(rf'"{PARAM}", {{PERSISTENT \| BACKUP, BOOL, "0"}}', keys)
  q = FmQueueStraight(FakeParams(False))
  assert run(q, -0.2, -1, n=50)[-1] == -0.2 and not q.active


@pytest.mark.parametrize("side", [-1, 1])
def test_caps_toward_the_held_turn_without_a_step(side):
  """0000013e --4: a left (side -1, curvature negative) asked 0.1-0.46 1/m in a queue."""
  q = FmQueueStraight(FakeParams())
  k = side * 0.2
  outs = run(q, k, side, n=int(3.0 / DT_CTRL))
  assert outs[0] == pytest.approx(k)  # starts from the request itself
  steps = [abs(b - a) for a, b in itertools.pairwise(outs)]
  assert max(steps) <= EASE_RATE * DT_CTRL + 1e-9  # eases down, never a jump
  assert outs[-1] == pytest.approx(side * CAP) and q.active and q.cut == pytest.approx(0.2 - CAP)


def test_starts_from_the_wheel_when_the_request_is_past_full_lock():
  """At a crawl the model can ask 0.46 1/m (0000013e --4 +3.5 s), far past full lock: the cap starts where the wheel
  is (its own curvature 0.15), not from the request, so the wheel starts coming back at once."""
  q = FmQueueStraight(FakeParams())
  assert q.update(-0.46, -1, True, -0.15) == pytest.approx(-0.15)
  assert abs(q.update(-0.46, -1, True, -0.15)) < 0.15


def test_wheel_already_past_the_request_starts_from_the_request():
  q = FmQueueStraight(FakeParams())
  assert q.update(-0.05, -1, True, -0.2) == pytest.approx(-0.05)


def test_small_requests_pass_untouched():
  q = FmQueueStraight(FakeParams())
  assert run(q, -0.008, -1, n=20)[-1] == -0.008


def test_never_limits_steering_away_from_the_turn():
  q = FmQueueStraight(FakeParams())
  assert run(q, 0.15, -1, n=200)[-1] == 0.15  # a left being held: steering right isn't touched


def test_lifts_smoothly_when_the_hold_ends():
  q = FmQueueStraight(FakeParams())
  run(q, -0.2, -1, n=400)  # capped at 0.01
  outs = run(q, -0.2, 0, n=int(2 * RELEASE_TIME / DT_CTRL))
  assert outs[0] == pytest.approx(-CAP - (0.2 - CAP) / RELEASE_TIME * DT_CTRL)
  steps = [abs(b - a) for a, b in itertools.pairwise(outs)]
  assert max(steps) <= (0.2 - CAP) / RELEASE_TIME * DT_CTRL + 1e-9
  done = next(i for i, o in enumerate(outs) if o == -0.2)
  assert done * DT_CTRL <= RELEASE_TIME + 2 * DT_CTRL and q.side == 0


def test_lateral_off_resets():
  q = FmQueueStraight(FakeParams())
  run(q, -0.2, -1, n=400)
  assert run(q, -0.2, -1, lat=False) == -0.2 and q.side == 0
  assert run(q, -0.2, -1) == pytest.approx(-0.2)  # starts over from the request, no step


def test_switched_on_mid_hold_starts_from_the_request():
  params = FakeParams(False)
  q = FmQueueStraight(params)
  run(q, -0.2, -1, n=49)
  params.values[PARAM] = True
  assert run(q, -0.2, -1) == pytest.approx(-0.2)  # read on the 50th frame: no step


def test_controlsd_wiring():
  src = (REPO / "openpilot/selfdrive/controls/controlsd.py").read_text()
  i = src.index("self.fm_queue_straight.update(new_desired_curvature, side, CC.latActive, self.curvature)")
  # AdventurePilot: after its off-tracking (RivianOfftrack), before the curvature limits; controlsd itself subscribes
  assert src.index("self.rivian_offtrack.update(new_desired_curvature") < i < src.index("clip_curvature(CS.vEgo")
  assert "self.sm['modelDataV2SP'].fmQueueStraight" in src
  assert "'modelDataV2SP'" in src
