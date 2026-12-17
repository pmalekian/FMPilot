import numpy as np
import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn_boost import TurnBoost, apply_turn_boost, model_turn_boost, scale_from_param


def test_scale_from_param():
  assert scale_from_param(100) == 1.0
  assert scale_from_param(50) == 0.5
  assert scale_from_param(0) == 0.0
  assert scale_from_param(150) == 1.0
  assert scale_from_param(None) == 1.0  # unreadable: unchanged


@pytest.mark.parametrize("available,active", [(False, True), (True, False)])
def test_no_change_without_boost_or_lateral(available, active):
  assert apply_turn_boost(0.05, 0.02, 0.0, available, active) == 0.05


def test_full_scale_is_unchanged():
  assert apply_turn_boost(0.05, 0.02, 1.0, True, True) == 0.05


def test_scaling_removes_share():
  assert apply_turn_boost(0.05, 0.02, 0.0, True, True) == pytest.approx(0.03)
  assert apply_turn_boost(0.05, 0.02, 0.5, True, True) == pytest.approx(0.04)
  assert apply_turn_boost(-0.05, -0.02, 0.0, True, True) == pytest.approx(-0.03)


def test_boost_as_curvature_and_smoothing():
  tb = TurnBoost()
  tb.update(2.0, 4.0, 0.0, False, 1.0)  # 2 m/s^2 at 4 m/s -> 0.125 1/m, no smoothing
  assert tb.available and tb.curvature == pytest.approx(0.125)
  tb.update(0.0, 4.0, 0.4, False, 1.0)  # smoothed like the request: decays, not a step
  assert 0.0 < tb.curvature < 0.125
  tb.update(2.0, 0.1, 0.0, False, 1.0)  # below 0.3 m/s modeld holds the request, so the boost in it too
  assert 0.0 < tb.curvature < 0.125


def test_crawl_hold_and_missing_output():
  tb = TurnBoost()
  tb.update(2.0, 4.0, 0.0, True, 1.0)
  assert tb.curvature == 0.0
  tb.update(None, 4.0, 0.0, False, 1.0)
  assert not tb.available and tb.curvature == 0.0
  tb.update(float('nan'), 4.0, 0.0, False, 1.0)
  assert not tb.available


def test_scale_eases():
  tb = TurnBoost(dt=0.05)
  tb.update(0.0, 4.0, 0.0, False, 0.0)
  assert tb.scale == pytest.approx(0.95)  # 1/s
  for _ in range(40):
    tb.update(0.0, 4.0, 0.0, False, 0.0)
  assert tb.scale == 0.0


def test_model_turn_boost_reads_extra_output():
  class Out:
    def __init__(self, v): self.v = v
    def numpy(self): return np.array([[self.v]], dtype=np.float16)
  class Adapter:
    outputs = {'outputs': Out(0.0), 'fm_turn_boost': Out(-1.5)}
  class Plain:
    outputs = {'outputs': Out(0.0)}
  assert model_turn_boost(Adapter()) == pytest.approx(-1.5)
  assert model_turn_boost(Plain()) is None
  assert model_turn_boost(object()) is None
