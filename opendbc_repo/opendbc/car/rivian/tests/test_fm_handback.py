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
from opendbc.car.rivian.tests.test_harness_configs import _actuators, _cs_frame, _curv_for_angle, _enter_torque, _get_cp, _mock_cs
from opendbc.car.rivian.values import CarControllerParams as CCP

import numpy as np
import pytest


class _Params:
  def __init__(self, values=None):
    self.values = values if values is not None else {}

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


def test_carcontroller_reads_it_at_start_on_angle_hardware_only():
  assert _controller(_get_cp(xnor_box=True), {"FM_AngleHandBack": 1}).erc.handback_mode == HANDBACK_EVP
  assert _controller(_get_cp(xnor_box=True), {}).erc.handback_mode == HANDBACK_AP
  # a base truck never hands back: the setting is ignored there
  assert _controller(_get_cp(), {"FM_AngleHandBack": 1}).erc.handback_mode == HANDBACK_AP


def _drive(controller, frames, lat_active=False):
  cc = structs.CarControl()
  cc.latActive = cc.enabled = lat_active
  cc = cc.as_reader()
  cs = _mock_cs(controller.CP)
  for _ in range(frames):
    controller.update(cc, structs.CarControlSP(), cs, 0)


def test_carcontroller_polls_it_once_a_second():
  values = {}
  controller = _controller(_get_cp(xnor_box=True), values)
  _drive(controller, 5)
  assert controller.erc.handback_mode == HANDBACK_AP
  # changed mid-drive (here with lateral off, so nothing is in a hand-over): in force within a second
  values["FM_AngleHandBack"] = 1
  _drive(controller, 100)
  assert controller.erc.handback_request == HANDBACK_EVP
  assert controller.erc.handback_mode == HANDBACK_EVP
  values["FM_AngleHandBack"] = 0
  _drive(controller, 100)
  assert controller.erc.handback_mode == HANDBACK_AP
  # a base truck ignores it mid-drive too
  values["FM_AngleHandBack"] = 1
  base = _controller(_get_cp(), values)
  _drive(base, 200)
  assert base.erc.handback_mode == HANDBACK_AP and base.erc.handback_request is None


def test_change_on_angle_applies_on_the_next_frame():
  for old, new in ((HANDBACK_AP, HANDBACK_EVP), (HANDBACK_EVP, HANDBACK_AP)):
    erc = ExternalController(_get_cp(xnor_box=True))
    erc.handback_mode = old
    erc.update(_cs_frame(v_ego=10.0, eac_status=1), True, _actuators())  # engage with the EPAS ready: angle
    for _ in range(20):
      erc.update(_cs_frame(v_ego=10.0, eac_status=2), True, _actuators())
    assert not erc.torque_active and erc.angle_active
    erc.handback_request = new
    erc.update(_cs_frame(v_ego=10.0, eac_status=2), True, _actuators())
    assert erc.handback_mode == new and not erc.handback_both


def _handback_frame(old, new, switch_at, v_ego=2.0, angle=0.0, curvature=0.0, max_frames=400):
  """Hands off after a torque stint; the setting changes from old to new switch_at frames into the hands-off dwell
  (None = never). Returns the frame of the hand-back (None = none) and the controller."""
  erc = ExternalController(_get_cp(xnor_box=True))
  erc.handback_mode = old
  _enter_torque(erc, v_ego=v_ego, angle=angle, curvature=curvature)
  for frame in range(1, max_frames + 1):
    if switch_at is not None and frame == switch_at:
      erc.handback_request = new
    erc.update(_cs_frame(v_ego=v_ego, angle=angle, eac_status=1), True, _actuators(curvature=curvature))
    if not erc.torque_active:
      return frame, erc
  return None, erc


@pytest.mark.parametrize("old,new", [(HANDBACK_AP, HANDBACK_EVP), (HANDBACK_EVP, HANDBACK_AP)])
@pytest.mark.parametrize("switch_at", [1, 30, 60, 74, 76, 90, 99])
def test_change_during_a_hand_over_waits_for_both_rules(old, new, switch_at):
  # a change made while the driver's hands-off dwell runs: back to angle no sooner than EITHER rule alone would have
  # handed back from the same stint, and the new rule is in force once the stint is over
  f_old, _ = _handback_frame(old, old, None)
  f_new, _ = _handback_frame(new, new, None)
  f, erc = _handback_frame(old, new, switch_at)
  assert f is not None
  if switch_at < f_old:
    assert f >= max(f_old, f_new), (f, f_old, f_new)
    assert f == max(f_old, f_new)  # and no later than the slower rule: it is the same stint, nothing is restarted
    assert erc.handback_mode == new and not erc.handback_both  # the new rule alone from the end of the stint
  else:
    assert f == f_old  # handed back under the old rule before the change arrived


@pytest.mark.parametrize("old,new", [(HANDBACK_AP, HANDBACK_EVP), (HANDBACK_EVP, HANDBACK_AP)])
def test_change_during_a_hand_over_keeps_evpilots_envelope(old, new):
  # at 25 m/s, between EVPilot's lateral-accel limit and the 25 deg cap: AdventurePilot alone would hand back here,
  # EVPilot would not. A change in either direction during the stint: no hand-back in that stint
  v_ego = 25.0
  probe = ExternalController(_get_cp(xnor_box=True))
  iso_max = get_max_angle_vm(v_ego, probe.VM_safety, CCP)
  fw_max = float(np.interp(v_ego, EPAS_FW_MAX_ANGLE_BP, EPAS_FW_MAX_ANGLE_V)) * EPAS_FW_ANGLE_MARGIN
  angle = (iso_max + min(fw_max, HANDOFF_MAX_ANGLE_DEG)) / 2
  curvature = _curv_for_angle(probe, angle, v_ego)

  erc = ExternalController(_get_cp(xnor_box=True))
  erc.handback_mode = old
  for _ in range(20):
    erc.rate_budget.push(angle)
  _enter_torque(erc, v_ego=v_ego, angle=angle, curvature=curvature)
  erc.handback_request = new
  for _ in range(300):
    erc.update(_cs_frame(v_ego=v_ego, angle=angle, eac_status=1), True, _actuators(curvature=curvature))
    assert erc.torque_active
  assert erc.handback_both and erc.handback_mode == old


def test_hands_on_under_either_rule_after_a_change_mid_stint():
  # a steady 3.5 Nm hand: EVPilot's estimator sees hands, AdventurePilot's does not. Switching from AdventurePilot to
  # EVPilot during the stint counts the hand at once; switching the other way does not drop it
  for old, new in ((HANDBACK_AP, HANDBACK_EVP), (HANDBACK_EVP, HANDBACK_AP)):
    erc = ExternalController(_get_cp(xnor_box=True))
    erc.handback_mode = old
    _enter_torque(erc)
    erc.handback_request = new
    for _ in range(40):
      erc.update(_cs_frame(v_ego=2.0, torque=3.5, eac_status=1), True, _actuators())
    assert erc.hands_on and erc.evp_hands_on and not erc.ap_hands_on
    assert erc.torque_active and erc.hands_off_frames == 0


def test_both_estimators_run_on_their_own_state():
  # the rule in force sees exactly what it would see alone: AdventurePilot's numbers do not move with EVPilot's estimator
  # running beside it, and the other way round (the defaults-identical guarantee for an unchanged setting)
  seq = [_cs_frame(angle=60.0 * math.sin(i * 0.07), torque=(5.0 if 40 < i < 70 else 2.0 if 120 < i < 180 else 0.3),
                   pressed=40 < i < 70, v_ego=3.0, eac_status=2) for i in range(400)]
  a = ExternalController(_get_cp(xnor_box=True))
  e = ExternalController(_get_cp(xnor_box=True))
  e.handback_mode = HANDBACK_EVP
  for cs in seq:
    a._update_hands_on(cs)
    e._update_hands_on(cs)
    assert (a.hands_on, a.hands_off_frames) == (a.ap_hands_on, a.ap_hands_off_frames)
    assert (e.hands_on, e.hands_off_frames) == (e.evp_hands_on, e.evp_hands_off_frames)
    # the two controllers saw the same frames, so each one's "other" estimator equals the other's own
    assert (a.evp_hands_on, a.evp_hands_off_frames) == (e.evp_hands_on, e.evp_hands_off_frames)
    assert (e.ap_hands_on, e.ap_hands_off_frames) == (a.ap_hands_on, a.ap_hands_off_frames)


def test_an_unchanged_setting_polled_every_second_changes_nothing():
  # polling the same value as the start value: every frame identical to a controller that never polls
  def run(poll):
    erc = ExternalController(_get_cp(xnor_box=True))
    erc.handback_mode = HANDBACK_EVP
    out = []
    for i in range(600):
      if poll and i % 100 == 0:
        erc.handback_request = HANDBACK_EVP
      grab = 100 < i < 140
      cs = _cs_frame(angle=10.0 * math.sin(i * 0.05), torque=6.0 if grab else 0.2, pressed=grab, v_ego=4.0,
                     eac_status=1 if grab or erc.torque_active else 2)
      erc.update(cs, True, _actuators(curvature=0.002 * math.sin(i * 0.05), torque=0.3))
      out.append((erc.torque_active, erc.angle_active, erc.apply_angle_last, erc.torque_cmd, erc.hands_on))
    return out
  assert run(True) == run(False)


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
