"""FM Pilot Borrow a Missing Lane Line on AdventurePilot (row 19): the borrowed line also serves AdventurePilot's Lane
Centering (fm_lane_borrow.borrowed_model_v2, controlsd), so it sees two lines and One-Line Mode has nothing to do; with
the toggle off Lane Centering gets modelV2 itself. One-Line Mode never reaches Blendful."""
from pathlib import Path

import numpy as np
import pytest

from openpilot.cereal import custom, log
from openpilot.sunnypilot.modeld_v2 import fm_lane_borrow as flb
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.lane_centering import LaneCenteringController

REPO = Path(__file__).resolve().parents[4]
X = np.array(ModelConstants.X_IDXS)
T = np.array(ModelConstants.T_IDXS)
V = 20.0


class FakeParams:
  def __init__(self, **values):
    self.values = {"LaneCenteringEnabled": True, "LaneCenteringOffset": 0.0, "LaneCenteringE2EAuthority": 1.0,
                   "LaneCenteringGain": 0.6, "LaneCenteringDeadband": 0.02, "LaneCenteringSingleLine": False,
                   "LaneCenteringSingleLineEdgeDist": 1.5, "LaneCenteringSingleLineLaneDist": 1.5} | values

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key, return_default=False):
    return self.values.get(key)


def model_v2(left=-1.3, right=1.7, probs=(0.9, 0.9), stds=(0.1, 0.1)):
  """A real modelV2 reader: straight lane lines at `left` / `right` (m, + right), the path straight ahead."""
  msg = log.ModelDataV2.new_message()
  ys = (left - 3.0, left, right, right + 3.0)
  msg.init('laneLines', 4)
  for i, y in enumerate(ys):
    msg.laneLines[i].x = X.tolist()
    msg.laneLines[i].y = [float(y)] * len(X)
    msg.laneLines[i].t = T.tolist()
  msg.laneLineProbs = [0.5, probs[0], probs[1], 0.5]
  msg.laneLineStds = [0.5, stds[0], stds[1], 0.5]
  msg.init('roadEdges', 2)
  for i, y in enumerate((left - 4.0, right + 4.0)):
    msg.roadEdges[i].x = X.tolist()
    msg.roadEdges[i].y = [float(y)] * len(X)
  msg.roadEdgeStds = [0.5, 0.5]
  msg.position.x = (V * T).tolist()
  msg.position.y = [0.0] * len(T)
  msg.position.yStd = [0.1] * len(T)
  msg.meta.laneChangeState = log.LaneChangeState.off
  return msg.as_reader()


def mdv2sp(on=True, side=1, weight=1.0, width=3.0):
  msg = custom.ModelDataV2SP.new_message()
  msg.fmBorrowOn, msg.fmBorrowSide, msg.fmBorrowWeight, msg.fmBorrowWidth = on, side, weight, width
  return msg.as_reader()


def centering(model, frames=200, **params):
  lc = LaneCenteringController(FakeParams(**params))
  lc.get_params()
  out = [lc.update(0.0, model, V, False, True, True) for _ in range(frames)]
  return out, lc


@pytest.mark.parametrize("kw, ok", [({'on': False}, True), ({'side': 0}, True), ({'weight': 0.0}, True),
                                    ({'width': float('nan')}, True), ({'width': 6.0}, True), ({}, False)])
def test_off_or_idle_is_modelv2_itself(kw, ok):
  m = model_v2(probs=(0.9, 0.1))
  assert flb.borrowed_model_v2(m, mdv2sp(**kw), ok) is m
  assert flb.borrowed_model_v2(m, mdv2sp(), False) is m  # modelDataV2SP not alive


@pytest.mark.parametrize("width", [flb.BORROW_WIDTH[0], flb.BORROW_WIDTH[1]])
def test_widths_at_the_clip_ends_survive_float32(width):
  # modeld clips the width to Blendful's 2.8-4.5 m; through the Float32 log field 2.8 reads 2.79999995
  b = flb.borrowed_model_v2(model_v2(left=-1.3, probs=(0.9, 0.1)), mdv2sp(width=width), True)
  assert isinstance(b, flb.BorrowedModelV2)
  assert np.allclose(b.laneLines[2].y, -1.3 + width)


def test_blend_is_modelds():
  m = model_v2(left=-1.3, right=5.0, probs=(0.9, 0.1), stds=(0.12, 0.5))
  b = flb.borrowed_model_v2(m, mdv2sp(side=1, weight=0.5, width=3.0), True)
  assert b is not m
  assert np.allclose(b.laneLines[2].y, 0.5 * 5.0 + 0.5 * (-1.3 + 3.0))
  assert b.laneLineProbs[2] == pytest.approx(0.5 * 0.1 + 0.5 * min(0.9, flb.BORROW_PROB))
  assert b.laneLineStds[2] == pytest.approx(0.5 * 0.5 + 0.5 * max(0.12, flb.BORROW_STD_MIN))
  assert list(b.laneLines[1].y) == list(m.laneLines[1].y) and b.laneLineProbs[1] == m.laneLineProbs[1]
  assert b.position is m.position or list(b.position.y) == list(m.position.y)  # the rest is modelV2's
  left = flb.borrowed_model_v2(model_v2(left=-9.0, right=1.7, probs=(0.1, 0.9)), mdv2sp(side=-1, width=3.0), True)
  assert np.allclose(left.laneLines[1].y, 1.7 - 3.0)


@pytest.mark.parametrize("single_line", [False, True])
def test_lane_centering_sees_two_lines(single_line):
  # the right comma line is gone; Rivian supplies it 3.0 m right of the left line: Lane Centering centers as on the
  # real two-line lane, One-Line Mode (on or off) has nothing to do
  full, lc_full = centering(model_v2(left=-1.3, right=1.7), LaneCenteringSingleLine=single_line)
  borrowed = flb.borrowed_model_v2(model_v2(left=-1.3, right=1.7, probs=(0.9, 0.05)), mdv2sp(side=1, width=3.0), True)
  got, lc = centering(borrowed, LaneCenteringSingleLine=single_line)
  assert lc.active and not lc.single_line
  assert got == pytest.approx(full, rel=1e-9, abs=1e-12) and lc_full.correction > 0.0  # toward the center, 0.2 m right


def test_without_the_borrow_ap_is_unchanged():
  missing = model_v2(left=-1.3, right=1.7, probs=(0.9, 0.05))
  for single_line in (False, True):
    ref, lc_ref = centering(missing, LaneCenteringSingleLine=single_line)
    via, lc_via = centering(flb.borrowed_model_v2(missing, mdv2sp(on=False), True), LaneCenteringSingleLine=single_line)
    assert via == ref and lc_via.single_line == lc_ref.single_line
  _, lc_off = centering(missing)
  assert not lc_off.active  # AP: one line, One-Line Mode off -> nothing


def test_one_line_mode_never_reaches_blendful():
  for f in ("blendful.py", "fm_lane_borrow.py", "modeld.py"):
    assert "LaneCenteringSingleLine" not in (REPO / "openpilot" / "sunnypilot" / "modeld_v2" / f).read_text()


def test_glue():
  modeld = (REPO / "openpilot" / "sunnypilot" / "modeld_v2" / "modeld.py").read_text()
  assert "blendful_enabled or lane_centering_enabled, fm_borrow_on)" in modeld  # runs for either centering
  controlsd = (REPO / "openpilot" / "selfdrive" / "controls" / "controlsd.py").read_text()
  assert "self.lane_centering.update(new_desired_curvature, lc_model," in controlsd
  keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
  assert '{"FM_BlendfulBorrowLine", {PERSISTENT | BACKUP, BOOL, "0"}}' in keys
