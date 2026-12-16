"""FM Pilot: "Rivian: Always-Torque Below Speed" (RivianAngleSteerMinSpeed) can be changed while driving. carcontroller
re-reads it every 50 frames (0.5 s); a changed threshold goes through the same angle <-> torque hand-over as the speed
crossing it: torque ramps up under the still-held angle (make-before-break) on the way in, and the normal hand-back
rules (hands-off dwell, wheel settled near the commanded angle) on the way out. Never an instant mode flip."""
import sys
import types
from types import SimpleNamespace
from unittest import mock

from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.rivian.carcontroller import CarController
from opendbc.car.rivian.ext_controller import MIN_TORQUE_FRAMES, HANDS_OFF_EXIT_FRAMES
from opendbc.car.rivian.tests.test_harness_configs import _curv_for_angle, _get_cp
from opendbc.car.rivian.values import CarControllerParams as CCP

GearShifter = structs.CarState.GearShifter

V_EGO = 6.0  # m/s, ~13.4 mph
ANGLE = 20.0  # deg, a held low-speed curve (inside the 25 deg hand-back cap)


class _Params:
  def __init__(self, values):
    self.values = values

  def get(self, key, return_default=False):
    return self.values.get(key, {"RivianAngleSteerMinSpeed": 0, "FM_CurbGuardSlowDist": 1.6,
                                 "FM_CurbGuardHoldDist": 0.9, "FM_AngleHandBack": 0}.get(key))

  def get_bool(self, key):
    return bool(self.values.get(key, key == "RivianEnableAngleSteering"))

  def put(self, key, value):
    pass

  def put_bool(self, key, value):
    pass


def _controller(values):
  fake = types.ModuleType("openpilot.common.params")
  fake.Params = lambda: _Params(values)
  with mock.patch.dict(sys.modules, {"openpilot.common.params": fake}):
    return CarController({Bus.pt: "rivian_primary_actuator"}, _get_cp(xnor_box=True), structs.CarParamsSP())


def _step(controller, v_ego=V_EGO, angle=ANGLE, torque_req=0.4):
  erc = controller.erc
  cc = structs.CarControl()
  cc.latActive = cc.enabled = True
  cc.actuators.curvature = _curv_for_angle(erc, angle, v_ego)
  cc.actuators.torque = torque_req
  cc_sp = structs.CarControlSP()
  cc_sp.mads.available = True
  out = structs.CarState()
  out.gearShifter = GearShifter.drive
  out.vEgo = out.vEgoRaw = v_ego
  out.steeringAngleDeg = angle
  out.cruiseState.enabled = True
  cs = SimpleNamespace(
    out=out, acm_lka_hba_cmd={"ACM_hbaSysState": 0, "ACM_hbaLamp": 0, "ACM_hbaOnOffState": 0, "ACM_slifOnOffState": 0},
    sccm_wheel_touch={"SCCM_WheelTouch_Counter": 0, "SCCM_WheelTouch_HandsOn": 0, "SCCM_WheelTouch_CapacitiveValue": 0,
                      "SCCM_WheelTouch_Calibration": 100, "SCCM_WheelTouch_ResistiveValue": 0},
    vdm_adas_status=[], hands_on_level=1,
    # the EPAS holds the angle while openpilot commands it, and is ready for it otherwise
    eac_status=2 if erc.angle_active else 1, eac_error_code=0, acm_unknown1_fo=1, toi_active=True, toi_fault=False)
  controller.update(cc.as_reader(), cc_sp, cs, 0)
  return (erc.torque_active, erc.torque_prearm, erc.angle_active, erc.torque_cmd)


def _settle_on_angle(controller, frames=120):
  for _ in range(frames):
    _step(controller)
  assert controller.erc.angle_active and not controller.erc.torque_active


def test_raised_threshold_is_read_within_half_a_second_and_hands_over_make_before_break():
  values = {}
  controller = _controller(values)
  _settle_on_angle(controller)
  # mid-drive, on angle in a held curve: Always-Torque Below Speed raised from off to 20 mph (above our 13 mph)
  values["RivianAngleSteerMinSpeed"] = 20
  log = [_step(controller) for _ in range(300)]
  first_prearm = next(i for i, r in enumerate(log) if r[1])
  assert first_prearm <= 50  # polled every 50 frames
  assert controller._angle_min_speed_ms == 20 * CV.MPH_TO_MS
  # the same make-before-break as a speed crossing: torque ramps up while the angle servo still holds the wheel
  done = next(i for i, r in enumerate(log) if r[0])
  assert done > first_prearm + 5
  for torque_active, prearm, angle_active, _ in log[first_prearm:done]:
    assert prearm and angle_active and not torque_active
  # never a torque step beyond the rate limit
  torques = [0] + [r[3] for r in log]
  assert max(b - a for a, b in zip(torques, torques[1:], strict=False)) <= CCP.STEER_DELTA_UP
  # and then torque only
  assert all(r[0] and not r[2] for r in log[done:])
  assert controller.erc.prearm_last_outcome in ("reached", "backstop")


def test_lowered_threshold_hands_back_through_the_normal_hand_back():
  values = {"RivianAngleSteerMinSpeed": 20}
  controller = _controller(values)
  for _ in range(200):
    _step(controller)
  assert controller.erc.torque_active and controller._low_speed_torque
  # mid-drive: setting turned off. The latch releases, but the wheel goes back to angle only through the hand-back
  # rules (minimum torque time, hands-off dwell, wheel settled near the commanded angle), never on the same frame
  values["RivianAngleSteerMinSpeed"] = 0
  log, latch = [], []
  for _ in range(300):
    log.append(_step(controller))
    latch.append(controller._low_speed_torque)
  released = latch.index(False)
  assert released <= 50
  back = next(i for i, r in enumerate(log) if r[2])
  assert back >= released
  # handed back by the normal rule: hands long off, and the angle command starts from the wheel's own angle
  assert controller.erc.hands_off_frames >= HANDS_OFF_EXIT_FRAMES
  assert abs(controller.erc.apply_angle_last - ANGLE) < 1.0
  assert all(r[2] for r in log[back:])  # and it stays on angle
  # lowered below our speed but we are still inside the 3 mph band above it: torque holds, as with the speed itself
  controller2 = _controller({"RivianAngleSteerMinSpeed": 20})
  for _ in range(200):
    _step(controller2)
  controller2._params.values["RivianAngleSteerMinSpeed"] = 12  # 12 mph < 13.4 mph < 15 mph
  for _ in range(200):
    _step(controller2)
  assert controller2._low_speed_torque and controller2.erc.torque_active


def test_hand_back_after_turning_it_off_waits_for_min_torque_time():
  # turned off right after the forced hand-over completed: still no hand-back before MIN_TORQUE_FRAMES of torque
  values = {}
  controller = _controller(values)
  _settle_on_angle(controller)
  values["RivianAngleSteerMinSpeed"] = 20
  while not controller.erc.torque_active:
    _step(controller)
  values["RivianAngleSteerMinSpeed"] = 0
  frames_in_torque = 0
  while controller.erc.torque_active:
    _step(controller)
    frames_in_torque += 1
    assert frames_in_torque < 1000
  assert frames_in_torque >= MIN_TORQUE_FRAMES


def test_unchanged_threshold_identical_every_frame():
  # re-reading the same value: every frame identical to a controller whose value is never re-read
  def run(poll):
    values = {"RivianAngleSteerMinSpeed": 15}
    controller = _controller(values)
    if not poll:
      controller._params = None  # nothing polled (and nothing written)
      controller._angle_min_speed_ms = 15 * CV.MPH_TO_MS
    return [_step(controller, v_ego=4.0 + 4.0 * (i // 150 % 2)) for i in range(900)]
  assert run(True) == run(False)
