"""FM Pilot: AdventurePilot's slow-speed smoothing and crawl hold as two toggles (FM_AngleLowSpeedSmoothing,
FM_AngleCrawlHold), both on by default = AdventurePilot."""
import pytest

from opendbc.car import structs
from opendbc.car.rivian.interface import CarInterface
from opendbc.car.rivian.values import CAR
from opendbc.sunnypilot.car.interfaces import setup_interfaces


def _fp(xnor_box=True):
  fp = {i: {} for i in range(8)}
  fp[0][0x321] = 7
  if xnor_box:
    fp[1][0x1310] = 8
  return fp


def _cp(params, xnor_box=True):
  CP = CarInterface.get_params(CAR.RIVIAN_R1, _fp(xnor_box), [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR.RIVIAN_R1, _fp(xnor_box), [], False, False, False)
  setup_interfaces(CarInterface, CP, CP_SP, [{k: v} for k, v in params.items()])
  return CP


AP = (0.4, 3.0)


@pytest.mark.parametrize("params", [{}, {"FM_AngleLowSpeedSmoothing": True, "FM_AngleCrawlHold": True},
                                    {"FM_AngleLowSpeedSmoothing": "1", "FM_AngleCrawlHold": "1"},
                                    {"FM_AngleLowSpeedSmoothing": None, "FM_AngleCrawlHold": "garbage"}])
def test_default_is_adventurepilot(params):
  CP = _cp(params)
  assert (CP.lateralSmoothSeconds, CP.lateralCrawlHoldSpeed) == pytest.approx(AP)


@pytest.mark.parametrize("smooth, hold", [(False, True), (True, False), (False, False), ("0", "0")])
def test_each_toggle_alone(smooth, hold):
  CP = _cp({"FM_AngleLowSpeedSmoothing": smooth, "FM_AngleCrawlHold": hold})
  on = (str(smooth) not in ("False", "0"), str(hold) not in ("False", "0"))
  assert CP.lateralSmoothSeconds == pytest.approx(AP[0] if on[0] else 0.0)
  assert CP.lateralCrawlHoldSpeed == pytest.approx(AP[1] if on[1] else 0.0)


def test_base_truck_unchanged():
  # without angle hardware both are already 0 (off): the toggles never turn them on
  for params in ({}, {"FM_AngleLowSpeedSmoothing": True, "FM_AngleCrawlHold": True}):
    CP = _cp(params, xnor_box=False)
    assert (CP.lateralSmoothSeconds, CP.lateralCrawlHoldSpeed) == (0.0, 0.0)


def test_other_brands_ignored():
  from opendbc.sunnypilot.car.interfaces import _initialize_rivian_low_speed_steering
  CP = structs.CarParams(brand="tesla", lateralSmoothSeconds=0.4, lateralCrawlHoldSpeed=3.0)
  _initialize_rivian_low_speed_steering(CP, {"FM_AngleLowSpeedSmoothing": False, "FM_AngleCrawlHold": False})
  assert (CP.lateralSmoothSeconds, CP.lateralCrawlHoldSpeed) == pytest.approx(AP)
