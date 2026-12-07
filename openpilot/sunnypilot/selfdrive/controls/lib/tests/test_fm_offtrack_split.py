"""FM Pilot: a separate rear-axle off-tracking gain for left turns (FM_OfftrackSplit, FM_OfftrackLeftGain)."""
import re
from pathlib import Path

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.rivian_offtrack import offtrack_curvature, offtrack_side_gain

REPO = Path(__file__).resolve().parents[6]
L = 3.075  # R1S wheelbase


@pytest.mark.parametrize("k, gain", [(0.1, 1.0), (-0.1, 0.2), (0.0, 1.0)])
def test_side_gain(k, gain):
  assert offtrack_side_gain(k, 1.0, 0.2) == gain


def test_left_gets_less_widening_than_right():
  right = offtrack_curvature(0.1, L, offtrack_side_gain(0.1, 1.0, 0.2))
  left = offtrack_curvature(-0.1, L, offtrack_side_gain(-0.1, 1.0, 0.2))
  assert 0.0 < 0.1 - right
  assert abs(-0.1 - left) < abs(0.1 - right)  # less change on the left
  assert left < 0.0 < right  # direction kept


def test_same_gain_is_symmetric():
  assert offtrack_curvature(-0.1, L, offtrack_side_gain(-0.1, 0.5, 0.5)) == pytest.approx(
    -offtrack_curvature(0.1, L, offtrack_side_gain(0.1, 0.5, 0.5)))


def test_left_gain_zero_leaves_lefts_alone():
  assert offtrack_curvature(-0.1, L, offtrack_side_gain(-0.1, 1.0, 0.0)) == -0.1


def test_params_default_off():
  keys = (REPO / "openpilot/common/params_keys.h").read_text()
  assert re.search(r'\{"FM_OfftrackSplit", \{PERSISTENT \| BACKUP, BOOL, "0"\}\}', keys)
  assert '"FM_OfftrackLeftGain", {PERSISTENT | BACKUP, FLOAT, "0.5"}' in keys


def test_controlsd_uses_the_left_gain_only_when_split():
  src = (REPO / "openpilot/selfdrive/controls/controlsd.py").read_text()
  assert 'split = on and self.params.get_bool("FM_OfftrackSplit")' in src
  assert "if split else self.offtrack_gain" in src
  assert "offtrack_side_gain(new_desired_curvature, self.offtrack_gain, self.offtrack_left_gain)" in src
