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
  test = flb.BorrowTrial(in_process=True)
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
  fm, test = inputs(365, 365), flb.BorrowTrial(in_process=True)
  for _ in range(60):
    step(test, fm, frame())
  for key in ("rivianLanesFresh", "rivianGeometryValid"):
    setattr(fm, key, False)
    msg = step(test, fm, frame(probs=(0.9, 0.1)))
    assert msg.fmBorrowTrial.valid and not msg.fmBorrowTrial.geometryAvailable
    assert msg.fmBorrowTrial.reason == flb.STALE and msg.fmBorrowTrial.weight == 0
    setattr(fm, key, True)


def test_trial_failure_leaves_driving_output_alone(monkeypatch):
  test = flb.BorrowTrial(in_process=True)
  monkeypatch.setattr(test.core.blend, "update", lambda *args, **kw: 1 / 0)
  msg = step(test, inputs(365, 365), frame())
  assert not msg.fmBorrowTrial.valid
  assert step(test, inputs(365, 365), frame()).fmBorrowTrial.valid


def test_worker_process_matches_in_process():
  """The worker process on cores 0-3 (shared memory, no wake-ups) gives the in-process results, a frame or so later."""
  import time
  fm = inputs(360, 370)
  frames = [frame()] * 20 + [frame(probs=(0.9, 0.1), center=0.2)] * 20
  ref, worker = flb.BorrowTrial(in_process=True), flb.BorrowTrial()
  try:
    expected, got = [], []
    for raw in frames:
      expected.append(step(ref, fm, raw).fmBorrowTrial.to_dict())
      deadline = time.monotonic() + 10
      while int(worker.hdr[1]) < worker.written and time.monotonic() < deadline:  # the test waits; modeld never does
        time.sleep(0.001)
      got.append(step(worker, fm, raw).fmBorrowTrial.to_dict())
    # model outputs are float32 in modeld; this test's frames are float64, so allow float32 rounding
    assert len(got) == len(expected)
    for g, e in zip(got[1:], expected[:-1], strict=True):
      assert g.keys() == e.keys()
      for key in g:
        assert g[key] == (pytest.approx(e[key], rel=1e-5, abs=1e-9) if isinstance(e[key], float) else e[key])
  finally:
    worker._stop()


def test_pack_round_trip():
  fm = inputs(360, 370)
  lanes = flb.ShadowLanes(fm)
  raw = frame()
  slot = np.zeros(flb.SLOT)
  flb._pack(slot, (raw, lanes, True, 12.5, False, True, True, 0.002, 5.0))
  mo, l2, a, v, sup, act, blend, k, mins = flb._unpack(slot)
  for key in flb.TRIAL_KEYS:
    src = raw[key][..., :1] if raw[key].ndim == 4 else raw[key][..., :2] if key == 'plan' else raw[key]
    assert np.array_equal(mo[key], src.astype(np.float32))
  assert all(getattr(l2, f) == getattr(lanes, f) for f in flb.LANE_FIELDS)
  assert (a, v, sup, act, blend, k, mins) == (True, 12.5, False, True, True, 0.002, 5.0)
