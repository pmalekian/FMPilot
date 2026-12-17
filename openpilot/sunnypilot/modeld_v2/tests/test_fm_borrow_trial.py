"""The corrected Rivian lane calculation only writes to its own log fields."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import custom, log
from openpilot.sunnypilot.modeld_v2 import fm_lane_borrow as flb
from openpilot.sunnypilot.modeld_v2.tests.test_fm_lane_borrow import V, frame


def inputs(left, right):
  fm = custom.FmCarState.new_message(rivianLanesFresh=True, rivianGeometryValid=True,
                                     rivianLeftSeen=True, rivianRightSeen=True,
                                     rivianLeftDetected=3, rivianRightDetected=3,
                                     rivianLeftRange=40, rivianRightRange=40)
  fm.rivianLeftGeometry.offset, fm.rivianRightGeometry.offset = 855, 1193
  fm.rivianLeftGeometry.heading, fm.rivianRightGeometry.heading = left, right
  return fm


def step(test, fm, raw, blinker=False):
  cs = SimpleNamespace(leftBlinker=blinker, rightBlinker=False)
  dh = SimpleNamespace(fm_queue_hold=False, lane_change_state=log.LaneChangeState.off,
                       lane_turn_controller=SimpleNamespace(get_turn_direction=lambda: custom.ModelDataV2SP.TurnDirection.none))
  msg = custom.ModelDataV2SP.new_message()
  test.log(msg, raw, fm, True, V, cs, dh, True, True, False, 0.0, 5.0)
  return msg


@pytest.mark.parametrize("center", [320, 363, 448])
@pytest.mark.parametrize("gap", [-11, -10, -9, 9, 10, 11])
def test_exact_cutoff_across_signed_wraps(center, gap):
  headings = (center - 5, center - 5 + abs(gap))
  fm = inputs(*headings) if gap > 0 else inputs(*headings[::-1])
  test = flb.BorrowTrial()
  clear, missing = frame(), frame(probs=(0.9, 0.1), center=0.2)
  snapshot = {k: v.copy() for k, v in missing.items()}
  for _ in range(60):
    step(test, fm, clear)
  for _ in range(30):
    msg = step(test, fm, missing)
  out = msg.fmBorrowTrial
  assert out.valid and out.geometryAvailable and out.blendful and out.headingDelta == gap
  assert out.weight == (1.0 if abs(gap) <= 10 else 0.0)
  if out.weight:
    assert out.width == pytest.approx(3.0, abs=0.01) and out.side == 1
    assert out.curvature != 0 and out.scaleSamples >= flb.RATIO_MIN_N
  assert not msg.fmBorrowOn and msg.fmBorrowWeight == msg.blendfulCurvature == msg.fmBorrowAltCurvature == 0
  assert flb.borrowed_model_v2(missing, msg, True) is missing
  for k in snapshot:
    np.testing.assert_array_equal(missing[k], snapshot[k])
  assert step(test, fm, missing, blinker=True).fmBorrowTrial.weight == 0


def test_no_legacy_or_stale_inputs_in_trial():
  fm, test = inputs(365, 365), flb.BorrowTrial()
  for _ in range(60):
    step(test, fm, frame())
  for key in ("rivianLanesFresh", "rivianGeometryValid"):
    setattr(fm, key, False)
    msg = step(test, fm, frame(probs=(0.9, 0.1)))
    assert msg.fmBorrowTrial.valid and not msg.fmBorrowTrial.geometryAvailable
    assert msg.fmBorrowTrial.reason == flb.STALE and msg.fmBorrowTrial.weight == 0
    setattr(fm, key, True)


def test_trial_failure_leaves_driving_output_alone(monkeypatch):
  test = flb.BorrowTrial()
  monkeypatch.setattr(test.blend, "update", lambda *args, **kw: 1 / 0)
  msg = step(test, inputs(365, 365), frame())
  assert not msg.fmBorrowTrial.valid
  assert step(test, inputs(365, 365), frame()).fmBorrowTrial.valid
