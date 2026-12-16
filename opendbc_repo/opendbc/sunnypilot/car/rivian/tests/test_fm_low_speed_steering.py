"""FM Pilot: AdventurePilot's slow-speed smoothing and crawl hold as two toggles (FM_AngleLowSpeedSmoothing,
FM_AngleCrawlHold), both on by default = AdventurePilot. They can be changed while driving, so CarParams always keep
AdventurePilot's values for the drive and modeld applies the toggles live (openpilot fm_low_speed_steering.py); the
onroad-start snapshot no longer touches CarParams."""
import pytest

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
                                    {"FM_AngleLowSpeedSmoothing": False, "FM_AngleCrawlHold": True},
                                    {"FM_AngleLowSpeedSmoothing": True, "FM_AngleCrawlHold": False},
                                    {"FM_AngleLowSpeedSmoothing": "0", "FM_AngleCrawlHold": "0"},
                                    {"FM_AngleLowSpeedSmoothing": None, "FM_AngleCrawlHold": "garbage"}])
def test_carparams_keep_adventurepilots_values_whatever_the_toggles(params):
  CP = _cp(params)
  assert (CP.lateralSmoothSeconds, CP.lateralCrawlHoldSpeed) == pytest.approx(AP)


def test_base_truck_unchanged():
  # without angle hardware both are 0 (off): the toggles never turn them on
  for params in ({}, {"FM_AngleLowSpeedSmoothing": True, "FM_AngleCrawlHold": True}):
    CP = _cp(params, xnor_box=False)
    assert (CP.lateralSmoothSeconds, CP.lateralCrawlHoldSpeed) == (0.0, 0.0)
