"""FM Pilot "Hand-Back Between Torque and Angle" (FM_AngleHandBack): AdventurePilot's (default) or EVPilot's (evpilotgo
adbd5d2b4, lukasloetkolben, MIT)."""
import math
import sys
import types
from unittest import mock

from opendbc.car import Bus, structs
from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.rivian.carcontroller import CarController, read_handback_mode
from opendbc.car.rivian.ext_controller import (EPAS_FW_ANGLE_MARGIN, EPAS_FW_MAX_ANGLE_BP, EPAS_FW_MAX_ANGLE_V,
                                               EVP_BAR_STIFFNESS, EVP_HANDS_OFF_EXIT_FRAMES, HANDBACK_AP, HANDBACK_EVP,
                                               HANDOFF_MAX_ANGLE_DEG, HANDS_OFF_EXIT_FRAMES, ExternalController)
from opendbc.car.rivian.tests.test_harness_configs import _actuators, _cs_frame, _curv_for_angle, _enter_torque, _get_cp
from opendbc.car.rivian.values import CarControllerParams as CCP

import numpy as np


class _Params:
  def __init__(self, values=None):
    self.values = values or {}

  def get(self, key, return_default=False):
    return self.values.get(key, {"RivianAngleSteerMinSpeed": 0}.get(key))

  def get_bool(self, key):
    return bool(self.values.get(key, key == "RivianEnableAngleSteering"))

  def put(self, key, value):
    pass

  def put_bool(self, key, value):
    pass


def _controller(cp, values):
  fake = types.ModuleType("openpilot.common.params")
  fake.Params = lambda: _Params(values)
  with mock.patch.dict(sys.modules, {"openpilot.common.params": fake}):
    return CarController({Bus.pt: "rivian_primary_actuator"}, cp, structs.CarParamsSP())


def _frames_to_handback(erc, v_ego=2.0, angle=0.0, curvature=0.0, max_frames=400):
  _enter_torque(erc, v_ego=v_ego, angle=angle, curvature=curvature)
  for frame in range(1, max_frames + 1):
    erc.update(_cs_frame(v_ego=v_ego, angle=angle, eac_status=1), True, _actuators(curvature=curvature))
    if not erc.torque_active:
      return frame
  return None


def test_default_is_adventurepilot():
  assert ExternalController(_get_cp(xnor_box=True)).handback_mode == HANDBACK_AP
  assert read_handback_mode(_Params()) == HANDBACK_AP
  for stored, expected in ((0, HANDBACK_AP), (1, HANDBACK_EVP), ("1", HANDBACK_EVP), (2, HANDBACK_AP), ("x", HANDBACK_AP)):
    assert read_handback_mode(_Params({"FM_AngleHandBack": stored})) == expected, stored


def test_carcontroller_reads_it_once_on_angle_hardware_only():
  assert _controller(_get_cp(xnor_box=True), {"FM_AngleHandBack": 1}).erc.handback_mode == HANDBACK_EVP
  assert _controller(_get_cp(xnor_box=True), {}).erc.handback_mode == HANDBACK_AP
  # a base truck never hands back: the setting is ignored there
  assert _controller(_get_cp(), {"FM_AngleHandBack": 1}).erc.handback_mode == HANDBACK_AP


def test_hands_off_dwell():
  ap = ExternalController(_get_cp(xnor_box=True))
  evp = ExternalController(_get_cp(xnor_box=True))
  evp.handback_mode = HANDBACK_EVP
  f_ap, f_evp = _frames_to_handback(ap), _frames_to_handback(evp)
  assert f_ap is not None and f_evp is not None
  assert f_ap >= HANDS_OFF_EXIT_FRAMES
  assert EVP_HANDS_OFF_EXIT_FRAMES <= f_evp < HANDS_OFF_EXIT_FRAMES


def test_evp_no_handback_past_the_lateral_accel_limit():
  # at 25 m/s the lateral-accel limit is tighter than the 25 deg cap: AP hands back there, EVPilot does not
  v_ego = 25.0
  probe = ExternalController(_get_cp(xnor_box=True))
  iso_max = get_max_angle_vm(v_ego, probe.VM_safety, CCP)
  fw_max = float(np.interp(v_ego, EPAS_FW_MAX_ANGLE_BP, EPAS_FW_MAX_ANGLE_V)) * EPAS_FW_ANGLE_MARGIN
  assert iso_max + 4.0 < min(fw_max, HANDOFF_MAX_ANGLE_DEG)
  angle = (iso_max + min(fw_max, HANDOFF_MAX_ANGLE_DEG)) / 2
  results = {}
  for mode in (HANDBACK_AP, HANDBACK_EVP):
    erc = ExternalController(_get_cp(xnor_box=True))
    erc.handback_mode = mode
    for _ in range(20):
      erc.rate_budget.push(angle)  # wheel settled at this angle
    results[mode] = _frames_to_handback(erc, v_ego=v_ego, angle=angle, curvature=_curv_for_angle(erc, angle, v_ego))
  assert results[HANDBACK_AP] is not None
  assert results[HANDBACK_EVP] is None


def test_evp_observer_subtracts_the_wheels_own_reaction():
  # a static wheel: the estimate is the measured torque
  erc = ExternalController(_get_cp(xnor_box=True))
  erc.handback_mode = HANDBACK_EVP
  for _ in range(50):
    est = erc._update_driver_torque_evp(_cs_frame(angle=10.0, torque=2.5))
  assert math.isclose(est, 2.5, abs_tol=1e-6)
  # the angle servo swinging the column: the bar twists by the rim's inertia, which the model predicts; the same
  # torque reading counts as no hand torque at all
  model = ExternalController(_get_cp(xnor_box=True))
  model.handback_mode = HANDBACK_EVP
  erc = ExternalController(_get_cp(xnor_box=True))
  erc.handback_mode = HANDBACK_EVP
  evp = ExternalController(_get_cp(xnor_box=True))
  evp.handback_mode = HANDBACK_EVP
  ap = ExternalController(_get_cp(xnor_box=True))
  peak = 0.0
  for i in range(60):
    angle = 120.0 * math.sin(i * 0.25)
    model._update_driver_torque_evp(_cs_frame(angle=angle))
    reaction = EVP_BAR_STIFFNESS * (model.wheel_angle - math.radians(angle))  # what the torsion bar reads
    peak = max(peak, abs(reaction))
    cs = _cs_frame(angle=angle, torque=reaction)
    assert abs(erc._update_driver_torque_evp(cs)) < 1e-3  # float32 CarState fields
    evp._update_hands_on(cs)
    ap._update_hands_on(cs)
  assert peak > 4.0      # enough self-load to read as hands on to AdventurePilot's raw-torque test
  assert ap.hands_on
  assert not evp.hands_on


def test_evp_hands_on_threshold():
  # a steady 3.5 Nm hand: hands on for EVPilot (3.0), not for AdventurePilot (4.0)
  ap = ExternalController(_get_cp(xnor_box=True))
  evp = ExternalController(_get_cp(xnor_box=True))
  evp.handback_mode = HANDBACK_EVP
  for _ in range(40):
    cs = _cs_frame(angle=5.0, torque=3.5)
    ap._update_hands_on(cs)
    evp._update_hands_on(cs)
  assert evp.hands_on
  assert not ap.hands_on
