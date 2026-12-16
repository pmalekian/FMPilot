"""
Tests for the Rivian rear-axle off-tracking compensation.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
from itertools import pairwise
from types import SimpleNamespace

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.rivian_offtrack import RivianOfftrack, offtrack_curvature


class FakeParams:
  def __init__(self, enabled, gain):
    self.values = {"RivianOfftrackCompensationEnabled": bool(enabled), "RivianOfftrackCompensationGain": float(gain)}

  def get_bool(self, key):
    return bool(self.values[key])

  def get(self, key, return_default=False):
    return self.values[key]


def _offtrack(enabled=True, gain=0.5, brand="rivian", wheelbase=3.45):
  offtrack = RivianOfftrack(SimpleNamespace(brand=brand, wheelbase=wheelbase), FakeParams(enabled, gain))
  offtrack.get_params()
  return offtrack


@pytest.mark.parametrize("curvature", [1 / 10, -1 / 10, 1 / 50])
def test_widens_the_turn_by_gain_times_the_rear_cut_in(curvature):
  radius, wheelbase, gain = 1 / abs(curvature), 3.45, 0.5
  out = offtrack_curvature(curvature, wheelbase, gain)
  assert math.copysign(1, out) == math.copysign(1, curvature)
  assert 1 / abs(out) == pytest.approx(radius + gain * (radius - math.sqrt(radius ** 2 - wheelbase ** 2)))


def test_leaves_straight_and_impossible_turns_alone():
  assert offtrack_curvature(0.0, 3.45, 0.5) == 0.0
  assert offtrack_curvature(1 / 3.0, 3.45, 0.5) == 1 / 3.0  # tighter than the wheelbase: no real geometry
  assert offtrack_curvature(1 / 10, 3.45, 0.0) == 1 / 10


def test_off_by_default_other_brands_and_lateral_off():
  assert _offtrack(enabled=False).update(1 / 10, True) == 1 / 10
  assert _offtrack(brand="tesla").update(1 / 10, True) == 1 / 10
  assert _offtrack().update(1 / 10, False) == 1 / 10
  assert abs(_offtrack().update(1 / 10, True)) < 1 / 10


def test_gain_is_clamped_and_uses_the_cars_wheelbase():
  assert _offtrack(gain=5.0).gain == 1.0
  # the longer R1T cuts in more than the R1S at the same radius, so it is widened more
  assert abs(_offtrack(wheelbase=3.45).update(1 / 10, True)) < abs(_offtrack(wheelbase=3.08).update(1 / 10, True))


def _ap_radius_form(curvature, wheelbase, gain):
  # AP's original form (before the EVPilot fix), kept here as the reference the fix must match
  radius = 1. / abs(curvature) if curvature else math.inf
  if gain <= 0. or not wheelbase < radius < math.inf:
    return curvature
  return math.copysign(1. / (radius + gain * (radius - math.sqrt(radius ** 2 - wheelbase ** 2))), curvature)


def _curvatures():
  # near-zero to beyond the wheelbase limit, both signs, plus the band right around 1 / wheelbase
  mags = [10. ** e for e in range(-150, 1)] + [m * 10. ** e for e in range(-6, 0) for m in (1.3, 2.7, 5.1, 8.9)]
  for wheelbase in (3.08, 3.45):
    mags += [(1. / wheelbase) * (1. + d) for d in (-1e-3, -1e-9, -1e-15, 0., 1e-15, 1e-9, 1e-3)]
  return [s * m for m in mags for s in (1., -1.)] + [0., -0.]


@pytest.mark.parametrize("wheelbase", [3.08, 3.45])
@pytest.mark.parametrize("gain", [0.0, 0.05, 0.5, 1.0])
def test_same_result_as_the_radius_form_wherever_it_was_finite(wheelbase, gain):
  compared = 0
  for k in _curvatures():
    try:
      ref = _ap_radius_form(k, wheelbase, gain)
    except OverflowError:
      continue  # the old form crashed here; covered by the near-zero test below
    out = offtrack_curvature(k, wheelbase, gain)
    assert math.copysign(1, out) == math.copysign(1, ref)
    # Both forms take sqrt(1 - (L*k)^2) in effect, which is ill-conditioned only as the radius nears the wheelbase
    # itself (a 3 m turn radius the truck can't drive): there either form's rounding is ~eps / sqrt(1 - (L*k)^2)
    u = max(1. - (wheelbase * k) ** 2, 1e-300)
    assert out == pytest.approx(ref, rel=1e-12 + 1e-15 / math.sqrt(u), abs=0.0), (k, wheelbase, gain)
    compared += 1
  assert compared > 200


@pytest.mark.parametrize("curvature", [1e-155, -1e-155, 1e-200, 1e-300, -1e-300])
def test_near_zero_curvature_does_not_raise(curvature):
  # the old form raised OverflowError here (lane guard's low-pass tail), crashing controlsd mid-drive
  with pytest.raises(OverflowError):
    _ap_radius_form(curvature, 3.45, 0.5)
  assert offtrack_curvature(curvature, 3.45, 0.5) == pytest.approx(curvature, rel=1e-15)


@pytest.mark.parametrize("curvature", [5e-324, -5e-324])
def test_subnormal_curvature_left_alone(curvature):
  # 1/|k| is inf here, so both forms leave it unchanged
  assert offtrack_curvature(curvature, 3.45, 0.5) == curvature == _ap_radius_form(curvature, 3.45, 0.5)


@pytest.mark.parametrize("curvature", [math.nan, math.inf, -math.inf])
def test_non_finite_curvature_passed_through(curvature):
  out = offtrack_curvature(curvature, 3.45, 0.5)
  assert (math.isnan(out) and math.isnan(curvature)) or out == curvature


# FM Pilot: both settings can be changed while driving (read once a second, the gain in use ramps at 1.0 per second)

def _live(enabled=True, gain=0.5):
  params = FakeParams(enabled, gain)
  offtrack = RivianOfftrack(SimpleNamespace(brand="rivian", wheelbase=3.08), params)
  offtrack.get_params()
  return offtrack, params


def test_drive_starts_with_the_stored_gain_and_an_unchanged_setting_never_moves_it():
  for enabled, gain in ((False, 0.5), (True, 0.5), (True, 1.0), (True, 0.05)):
    offtrack, _ = _live(enabled, gain)
    expected = gain if enabled else 0.0
    for i in range(500):
      k = 0.08 * math.sin(i / 40)
      if i % 100 == 0:
        offtrack.get_params()
      # exactly the old result every frame: offtrack_curvature at the stored gain
      assert offtrack.update(k, True) == offtrack_curvature(k, 3.08, expected)
      assert offtrack.gain == expected


@pytest.mark.parametrize("change", [("off", None), ("on", None), ("gain", 1.0), ("gain", 0.0), ("gain", 0.25)])
def test_a_change_mid_turn_ramps_over_at_most_a_second(change):
  start_enabled = change[0] != "on"
  offtrack, params = _live(start_enabled, 0.5)
  k = 1 / 8  # a tight 8 m turn, where the compensation is largest
  out = [offtrack.update(k, True) for _ in range(10)]
  if change[0] == "off":
    params.values["RivianOfftrackCompensationEnabled"] = False
  elif change[0] == "on":
    params.values["RivianOfftrackCompensationEnabled"] = True
  else:
    params.values["RivianOfftrackCompensationGain"] = change[1]
  offtrack.get_params()
  target = 0.0 if change[0] == "off" else (0.5 if change[0] == "on" else change[1])
  for _ in range(150):
    out.append(offtrack.update(k, True))
  final = offtrack_curvature(k, 3.08, target)
  assert out[-1] == final and offtrack.gain == target
  steps = [abs(b - a) for a, b in pairwise(out)]
  total = abs(final - out[0])
  assert total > 0.0
  # no step: spread over at least |change| * 100 frames, each frame a small share of the whole change
  n_ramp = round(abs(target - (0.5 if start_enabled else 0.0)) * 100)  # 1.0 gain per second at 100 Hz
  assert sum(1 for s in steps if s > 0) >= n_ramp - 1
  assert max(steps) <= 1.5 * total / n_ramp
  # monotonic: it never overshoots on the way
  sign = math.copysign(1, final - out[0])
  assert all(sign * (b - a) >= 0 for a, b in pairwise(out))


def test_ramp_keeps_moving_with_lateral_off():
  offtrack, params = _live(True, 0.5)
  params.values["RivianOfftrackCompensationEnabled"] = False
  offtrack.get_params()
  for _ in range(60):
    assert offtrack.update(1 / 10, False) == 1 / 10  # lateral off: request untouched
  assert offtrack.gain == 0.0


def test_controlsd_reads_it_once_a_second(monkeypatch):
  from openpilot.sunnypilot.selfdrive.controls import controlsd_ext
  from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
  offtrack, params = _live(False, 0.5)
  ext = ControlsExt.__new__(ControlsExt)  # just the params polling (the full init waits for CarParamsSP)
  ext.CP = SimpleNamespace(lateralTuning=SimpleNamespace(which=lambda: "pid"))
  ext.params = params
  ext._param_update_time = ext._offtrack_update_time = 0.0
  ext.blinker_pause_lateral = ext.lane_centering = SimpleNamespace(get_params=lambda: None)
  ext.rivian_offtrack = offtrack
  now = [1000.0]
  monkeypatch.setattr(controlsd_ext.time, "monotonic", lambda: now[0])
  ext.get_params_sp(None)
  params.values["RivianOfftrackCompensationEnabled"] = True
  now[0] += 0.5
  ext.get_params_sp(None)
  assert offtrack.gain_target == 0.0
  now[0] += 0.6
  ext.get_params_sp(None)
  assert offtrack.gain_target == 0.5
