"""FM Pilot "Torque Limit" (FM_TorqueLimitMode: AdventurePilot / EVPilot / FM Max Torque) and FM's Max Torque slider
(FM_CustomMaxTorque, from FM Pilot fm-dev-sync-a). Set once per drive. AdventurePilot (default) sets nothing; FM Max Torque
sets the car flag and the panda's safety bits together, and only on a build whose panda enforces the levels."""
from unittest import mock

import pytest

from opendbc.car import structs
from opendbc.sunnypilot.car import interfaces as sp_interfaces
from opendbc.sunnypilot.car.interfaces import _initialize_rivian_torque_limit
from opendbc.sunnypilot.car.rivian import values as sp_values
from opendbc.sunnypilot.car.rivian.values import (MAX_TORQUE_LEVELS, RivianFlagsSP, RivianSafetyFlagsSP, high_torque_cap,
                                                 max_torque_grid, max_torque_level)


def _init(brand, mode, value=None, panda_support=False):
  CP = structs.CarParams(brand=brand)
  CP_SP = structs.CarParamsSP()
  params = {} if mode is None else {"FM_TorqueLimitMode": mode}
  if value is not None:
    params["FM_CustomMaxTorque"] = value
  with mock.patch.object(sp_values, "MAX_TORQUE_PANDA_SUPPORT", panda_support):
    _initialize_rivian_torque_limit(CP, CP_SP, params)
  return CP_SP


def test_this_build_has_the_max_torque_panda():
  # with the panda change (safety/modes/rivian.h enforces the levels), FM Max Torque reaches the panda
  assert sp_values.MAX_TORQUE_PANDA_SUPPORT is True


@pytest.mark.parametrize("mode", [None, 0, "0", "junk", 7, -1])
def test_adventurepilot_by_default(mode):
  for value in (None, 385, 580):
    CP_SP = _init('rivian', mode, value)
    assert CP_SP.flags == 0 and CP_SP.safetyParam == 0


def test_evpilot_is_car_side_only():
  for mode in (1, "1"):
    CP_SP = _init('rivian', mode, 580)
    assert CP_SP.flags == RivianFlagsSP.EVP_TORQUE_LIMIT
    assert CP_SP.safetyParam == 0  # no panda change


@pytest.mark.parametrize("value", [None, 385, 400, 475, 580, 900])
def test_fm_max_torque_without_panda_support_is_adventurepilot(value):
  CP_SP = _init('rivian', 2, value, panda_support=False)
  assert CP_SP.flags == 0 and CP_SP.safetyParam == 0
  assert high_torque_cap(CP_SP.safetyParam) == 385


def test_fm_max_torque_with_panda_support_385_or_unset_sets_nothing():
  for value in (385, "385", None, 300, "junk", float("nan"), "nan", float("inf"), float("-inf"), "inf", "-inf"):
    assert max_torque_grid(value) == 385, value
    CP_SP = _init('rivian', 2, value, panda_support=True)
    assert CP_SP.flags == 0 and CP_SP.safetyParam == 0, value


def test_fm_max_torque_with_panda_support_each_step_goes_to_the_panda():
  for value in range(400, 581, 15):
    CP_SP = _init('rivian', 2, value, panda_support=True)
    assert CP_SP.flags == RivianFlagsSP.HIGH_TORQUE_PANDA
    assert CP_SP.safetyParam & RivianSafetyFlagsSP.HIGH_TORQUE
    assert high_torque_cap(CP_SP.safetyParam) == value
    assert not CP_SP.safetyParam & RivianSafetyFlagsSP.ENHANCED_MADS


def test_rounding_and_clamping():
  def cap(v):
    return high_torque_cap(_init('rivian', 2, v, panda_support=True).safetyParam)
  assert cap("520") == 520
  assert cap(522) == 520
  assert cap(523) == 520  # 523 is 138/15 = 9.2 steps over 385
  assert cap(900) == 580
  assert cap(392) == 385  # rounds down to stock
  assert cap(393) == 400


def test_other_brands_ignored():
  for mode in (1, 2):
    for value in (400, 580):
      CP_SP = _init('tesla', mode, value, panda_support=True)
      assert CP_SP.flags == 0 and CP_SP.safetyParam == 0


def test_bits_do_not_collide():
  # sunnypilot safety param (CarParamsSP.safetyParam): bit 0 Enhanced MADS, bit 1 Max Torque, bits 2-5 its level
  level_bits = RivianSafetyFlagsSP.TORQUE_LEVEL_MASK << RivianSafetyFlagsSP.TORQUE_LEVEL_SHIFT
  assert not level_bits & (RivianSafetyFlagsSP.ENHANCED_MADS | RivianSafetyFlagsSP.HIGH_TORQUE)
  assert not RivianSafetyFlagsSP.HIGH_TORQUE & RivianSafetyFlagsSP.ENHANCED_MADS
  assert MAX_TORQUE_LEVELS <= RivianSafetyFlagsSP.TORQUE_LEVEL_MASK
  flags = [RivianFlagsSP.LONGITUDINAL_HARNESS_UPGRADE, RivianFlagsSP.ENHANCED_MADS, RivianFlagsSP.HIGH_TORQUE_PANDA,
           RivianFlagsSP.EVP_TORQUE_LIMIT]
  assert len({int(f) for f in flags}) == len(flags) and all(bin(int(f)).count("1") == 1 for f in flags)


def test_enhanced_mads_and_max_torque_together():
  CP = structs.CarParams(brand='rivian')
  CP_SP = structs.CarParamsSP()
  with mock.patch.object(sp_values, "MAX_TORQUE_PANDA_SUPPORT", True):
    sp_interfaces._initialize_rivian_enhanced_mads(CP, CP_SP, {"RivianEnhancedMads": True})
    _initialize_rivian_torque_limit(CP, CP_SP, {"FM_TorqueLimitMode": 2, "FM_CustomMaxTorque": 475})
  assert CP_SP.safetyParam & RivianSafetyFlagsSP.ENHANCED_MADS
  assert high_torque_cap(CP_SP.safetyParam) == 475


def test_secondary_tx_is_a_different_word():
  # the red panda's SECONDARY_TX is bit 1 of CarParams.safetyConfigs[1].safetyParam, Max Torque is bit 1 of
  # CarParamsSP.safetyParam: setting one never touches the other
  from opendbc.car.rivian.interface import CarInterface
  from opendbc.car.rivian.values import CAR, RivianSafetyFlags
  fp = {i: {} for i in range(8)}
  fp[0][0x321] = 7
  fp[4][0x7a0] = 64
  CP = CarInterface.get_params(CAR.RIVIAN_R1, fp, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR.RIVIAN_R1, fp, [], False, False, False)
  before = [cfg.safetyParam for cfg in CP.safetyConfigs]
  with mock.patch.object(sp_values, "MAX_TORQUE_PANDA_SUPPORT", True):
    _initialize_rivian_torque_limit(CP, CP_SP, {"FM_TorqueLimitMode": 2, "FM_CustomMaxTorque": 580})
  assert [cfg.safetyParam for cfg in CP.safetyConfigs] == before
  assert CP.safetyConfigs[1].safetyParam & RivianSafetyFlags.SECONDARY_TX
  assert high_torque_cap(CP_SP.safetyParam) == 580


def test_grid_and_levels():
  assert [max_torque_grid(v) for v in range(385, 581, 15)] == list(range(385, 581, 15))
  assert [max_torque_level(v) for v in range(385, 581, 15)] == list(range(14))


def test_cap_decoding_matches_the_panda_rules():
  # flag + level 1-13 only; anything else is stock 385 (a Max Torque panda reads the same)
  shift = RivianSafetyFlagsSP.TORQUE_LEVEL_SHIFT
  assert high_torque_cap(0) == 385
  assert high_torque_cap(RivianSafetyFlagsSP.HIGH_TORQUE) == 385
  assert high_torque_cap(5 << shift) == 385
  assert high_torque_cap(RivianSafetyFlagsSP.HIGH_TORQUE | (14 << shift)) == 385
  assert high_torque_cap(RivianSafetyFlagsSP.HIGH_TORQUE | (13 << shift)) == 580
