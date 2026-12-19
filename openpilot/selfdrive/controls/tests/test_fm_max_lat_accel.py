"""FM Pilot Max Sideways Acceleration (FM_MaxLateralAccel): clip_curvature's lateral cap as a setting."""
import math

import pytest

from openpilot.selfdrive.controls.lib import drive_helpers as DH


@pytest.mark.parametrize("v", [3.0, 6.0, 10.0, 20.0])
def test_default_is_openpilot_exactly(v):
  for new in (-0.3, -0.05, 0.0, 0.02, 0.08, 0.3):
    prev = new  # no rate limit in play
    assert DH.clip_curvature(v, prev, new, 0.01) == DH.clip_curvature(v, prev, new, 0.01, DH.MAX_LATERAL_ACCEL_NO_ROLL)


@pytest.mark.parametrize("a", [3.0, 3.25, 3.6])
def test_cap_follows_the_setting(a):
  v = 6.5
  k, limited = DH.clip_curvature(v, 0.2, 0.2, 0.0, a)
  assert limited and math.isclose(k, a / v ** 2, rel_tol=1e-9)
  k_neg, _ = DH.clip_curvature(v, -0.2, -0.2, 0.0, a)
  assert math.isclose(k_neg, -a / v ** 2, rel_tol=1e-9)


def test_his_corner_fits_under_3_25_but_not_3_0():
  v, R = 6.5, 13.0          # his typical apex (14.5 mph) and radius: a_lat 3.25
  k = 1 / R
  assert DH.clip_curvature(v, k, k, 0.0)[1]               # clipped at openpilot's 3.0
  assert not DH.clip_curvature(v, k, k, 0.0, 3.3)[1]      # fits under 3.3


@pytest.mark.parametrize("raw,expected", [("30", 3.0), ("32", 3.2), (33, 3.3), ("36", 3.6), ("50", 3.6), ("10", 3.0),
                                          (None, 3.0), ("x", 3.0), ("nan", 3.0)])
def test_param_parsing(raw, expected):
  assert math.isclose(DH.max_lat_accel_from_param(raw), expected)


def test_controlsd_passes_the_setting():
  import inspect
  from openpilot.selfdrive.controls import controlsd
  src = inspect.getsource(controlsd)
  assert "lp.roll,\n" in src and "self.fm_max_lat_accel)" in src
  assert "self.fm_max_lat_accel = MAX_LATERAL_ACCEL_NO_ROLL" in src
