"""FM Pilot "Torque Limit" in the Rivian car code: AdventurePilot's curve by default, EVPilot's curve, and the FM Max Torque
plumbing (reachable only with a CarParamsSP from a panda that enforces the level)."""
import numpy as np
import pytest

from opendbc.car import Bus, structs
from opendbc.car.rivian.carcontroller import CarController
from opendbc.car.rivian.ext_controller import HIGH_ANGLE_CAP_FRAC
from opendbc.car.rivian.tests.test_harness_configs import _actuators, _cs_frame, _get_cp, _mock_cs
from opendbc.car.rivian.values import CarControllerParams as CCP
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.rivian.values import RivianFlagsSP, RivianSafetyFlagsSP, max_torque_level

# AdventurePilot's panda envelope (safety/modes/rivian.h, unchanged on this build)
PANDA_LOOKUP = [9, 25, 27], [385, 295, 275]
SPEEDS = [x * 0.5 for x in range(80)]


def _drive(erc, request, v_ego, frames=300, angle=0.0):
  """The most torque sent over the last 100 frames of a sustained request (settled on the cap)."""
  erc.torque_active = True
  sent = []
  for _ in range(frames):
    erc._update_torque(_cs_frame(v_ego=v_ego, angle=angle), _actuators(torque=request))
    sent.append(abs(erc.torque_limited))
  return max(sent[-100:])


def _ramp(erc, request, v_ego, frames=10):
  erc.torque_active = True
  out = []
  for _ in range(frames):
    erc._update_torque(_cs_frame(v_ego=v_ego), _actuators(torque=request))
    out.append(erc.torque_limited)
  return out


def _cp_sp(evp=False, max_torque=None):
  cp_sp = structs.CarParamsSP()
  if evp:
    cp_sp.flags |= RivianFlagsSP.EVP_TORQUE_LIMIT.value
  if max_torque is not None:
    level = max_torque_level(max_torque)
    cp_sp.flags |= RivianFlagsSP.HIGH_TORQUE_PANDA.value
    cp_sp.safetyParam |= RivianSafetyFlagsSP.HIGH_TORQUE | (level << RivianSafetyFlagsSP.TORQUE_LEVEL_SHIFT)
  return cp_sp


def _controller(cp_sp, xnor_box=True):
  return CarController({Bus.pt: "rivian_primary_actuator"}, _get_cp(xnor_box=xnor_box), cp_sp)


def test_default_is_adventurepilot():
  erc = _controller(structs.CarParamsSP()).erc
  assert erc.steer_max_lookup is CCP.STEER_MAX_LOOKUP
  assert not erc.high_torque
  for v in SPEEDS:
    ap = round(float(np.interp(v, CCP.STEER_MAX_LOOKUP[0], CCP.STEER_MAX_LOOKUP[1])))
    assert erc.steer_max_at(v) == ap
    assert erc.steer_cap_at(v, ap) == ap
  assert _drive(erc, 2.0, 3.0) == 385
  assert _ramp(_controller(structs.CarParamsSP()).erc, 1.0, 3.0, 5) == [3, 6, 9, 12, 15]  # AP's 3 per frame


def test_evpilot_curve_stays_inside_the_panda_envelope():
  for v in SPEEDS:
    evp = float(np.interp(v, *CCP.STEER_MAX_LOOKUP_EVP))
    assert evp <= float(np.interp(v, *PANDA_LOOKUP))


@pytest.mark.parametrize("v_ego, expected", [(3.0, 350), (9.0, 350), (13.0, 300), (17.0, 250), (30.0, 250)])
def test_evpilot_scales_and_caps_on_its_curve(v_ego, expected):
  controller = _controller(_cp_sp(evp=True))
  erc = controller.erc
  assert erc.steer_max_lookup is CCP.STEER_MAX_LOOKUP_EVP and not erc.high_torque
  assert erc.steer_max_at(v_ego) == expected
  assert _drive(erc, 2.0, v_ego) == expected


def test_evpilot_reported_torque_uses_its_curve():
  # carOutput's normalized torque must divide by the same curve that scaled the request (steer_limited_by_safety)
  controller = _controller(_cp_sp(evp=True), xnor_box=False)  # a torque truck: the torque channel steers
  cc = structs.CarControl()
  cc.latActive = cc.enabled = True
  cc.actuators.torque = 0.1
  cc_sp = structs.CarControlSP()
  cc_sp.mads.available = True
  cs = _mock_cs(_get_cp(), v_ego=3.0)
  out = None
  for _ in range(5):
    out, _ = controller.update(cc.as_reader(), cc_sp, cs, 0)
  assert out.torqueOutputCan != 0
  assert out.torque == pytest.approx(out.torqueOutputCan / 350)


def test_fm_max_torque_through_setup_interfaces():
  # with the Max Torque panda: each slider value reaches the car code as the cap the panda enforces
  fp = {i: {} for i in range(8)}
  fp[0][0x321] = 7
  fp[1][0x1310] = 8
  from opendbc.car.rivian.interface import CarInterface
  from opendbc.car.rivian.values import CAR
  for value in (385, 400, 475, 580):
    CP = CarInterface.get_params(CAR.RIVIAN_R1, fp, [], alpha_long=False, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.RIVIAN_R1, fp, [], False, False, False)
    setup_interfaces(CarInterface, CP, CP_SP, [{"FM_TorqueLimitMode": 2}, {"FM_CustomMaxTorque": value}])
    controller = CarController({Bus.pt: "rivian_primary_actuator"}, CP, CP_SP)
    assert controller.erc.high_torque == (value > 385)
    assert _drive(controller.erc, 3.0, 2.0) == value
    expected_past_90 = value if value > 385 else round(385 * HIGH_ANGLE_CAP_FRAC)
    assert _drive(controller.erc, 3.0, 2.0, angle=120.0) == expected_past_90


# --- the plumbing a Max Torque panda unlocks (CarParamsSP built by hand here) ---

@pytest.mark.parametrize("max_torque", [400, 475, 580])
def test_high_torque_cap_and_shape(max_torque):
  erc = _controller(_cp_sp(max_torque=max_torque)).erc
  assert erc.high_torque
  assert erc.steer_max_lookup is CCP.STEER_MAX_LOOKUP  # the request still scales on AP's curve
  assert _drive(erc, 3.0, 3.0) == max_torque
  assert _drive(erc, 3.0, 3.0, angle=120.0) == max_torque  # no 95 % cap past 90 deg
  assert _drive(erc, 3.0, 30.0) == 275  # highway unchanged
  for v in SPEEDS:
    ap = erc.steer_max_at(v)
    assert erc.steer_cap_at(v, ap) >= ap


def test_high_torque_fast_ramp_only_under_25_mph():
  erc = _controller(_cp_sp(max_torque=475)).erc
  assert _ramp(erc, 1.0, 3.0, 4) == [5, 10, 15, 20]
  erc = _controller(_cp_sp(max_torque=475)).erc
  assert _ramp(erc, 1.0, 12.0, 4) == [3, 6, 9, 12]


def test_high_flag_without_a_level_is_stock():
  cp_sp = structs.CarParamsSP()
  cp_sp.flags |= RivianFlagsSP.HIGH_TORQUE_PANDA.value  # no HIGH_TORQUE bit / level: the panda would enforce 385
  erc = _controller(cp_sp).erc
  assert not erc.high_torque
  assert _drive(erc, 3.0, 3.0) == 385
