"""FM Pilot (fm-evp-lead): EVPilot's Rivian car code on FM's dual-intercept angle harness. Detection, and the same angle
and status frames copied to the front-object network (bus 4) for the red panda, which its safety mode passes."""
import math
import unittest
from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car.rivian.carcontroller import CarController
from opendbc.car.rivian.interface import CarInterface, angle_harness_present
from opendbc.car.rivian.values import CAR, RivianFlags, RivianSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py

GearShifter = structs.CarState.GearShifter
SafetyModel = structs.CarParams.SafetyModel


def _fp(front_object=True, park_assist_on_4=False, xnor_angle=False):
  fp = {i: {} for i in range(8)}
  fp[0][0x321] = 7
  if front_object:
    fp[4][0x7a0] = 64  # some front-object traffic
    fp[6][0x7a0] = 64
    fp[5][0x31a] = 8   # park-assist on the tap
  if park_assist_on_4:
    fp[4] = {0x31a: 8, 0x350: 8}
    fp[6] = {0x31a: 8, 0x350: 8}
    fp[5] = {0x7a0: 64}
  if xnor_angle:
    fp[1][0x1310] = 8
  return fp


def _cp(alpha_long=False, **kwargs):
  fp = _fp(**kwargs)
  cp = CarInterface.get_params(CAR.RIVIAN_R1, fp, [], alpha_long=alpha_long, is_release=False, docs=False)
  CarInterface.get_params_sp(cp, CAR.RIVIAN_R1, fp, [], alpha_long=alpha_long, is_release_sp=False, docs=False)
  return cp


class TestDetection(unittest.TestCase):
  def test_dual_intercept_harness(self):
    cp = _cp()
    self.assertTrue(cp.flags & RivianFlags.ANGLE_HARNESS)
    self.assertFalse(cp.dashcamOnly)
    self.assertEqual([c.safetyModel for c in cp.safetyConfigs], [SafetyModel.rivian, SafetyModel.rivian])
    self.assertEqual(cp.safetyConfigs[0].safetyParam, 0)  # EVPilot's internal panda config, unchanged
    self.assertEqual(cp.safetyConfigs[1].safetyParam, RivianSafetyFlags.SECONDARY_TX)

  def test_no_angle_hardware_is_dashcam(self):
    # as EVPilot: neither xnor's box nor the dual-intercept harness
    cp = _cp(front_object=False)
    self.assertTrue(cp.dashcamOnly)
    self.assertFalse(cp.flags & RivianFlags.ANGLE_HARNESS)
    self.assertEqual(len(cp.safetyConfigs), 1)

  def test_xnor_box_unchanged(self):
    cp = _cp(front_object=False, xnor_angle=True)
    self.assertFalse(cp.dashcamOnly)
    self.assertFalse(cp.flags & RivianFlags.ANGLE_HARNESS)
    self.assertEqual(len(cp.safetyConfigs), 1)

  def test_swapped_m2_is_not_the_harness(self):
    # park-assist on the cut pins: the comma can't replace front-object frames
    self.assertFalse(angle_harness_present(_fp(front_object=False, park_assist_on_4=True)))
    self.assertTrue(_cp(front_object=False, park_assist_on_4=True).dashcamOnly)

  def test_with_the_longitudinal_box(self):
    fp = _fp()
    fp[1][0x131a] = 8
    cp = CarInterface.get_params(CAR.RIVIAN_R1, fp, [], alpha_long=True, is_release=False, docs=False)
    CarInterface.get_params_sp(cp, CAR.RIVIAN_R1, fp, [], alpha_long=True, is_release_sp=False, docs=False)
    self.assertTrue(cp.openpilotLongitudinalControl)
    self.assertEqual(cp.safetyConfigs[0].safetyParam, RivianSafetyFlags.LONG_CONTROL)
    self.assertEqual(cp.safetyConfigs[1].safetyParam, RivianSafetyFlags.SECONDARY_TX)


def _cs(v=15.0, angle=0.0, gear=GearShifter.drive, eac_status=2, torque=0.0, unknown1_fo=1):
  out = structs.CarState()
  out.vEgoRaw = out.vEgo = v
  out.steeringAngleDeg = angle
  out.steeringTorque = torque
  out.steeringPressed = abs(torque) > 1.0
  out.gearShifter = gear
  return SimpleNamespace(
    out=out, eac_status=eac_status, eac_error_code=0, hands_on_level=1, acm_fault_supervisor_state=0,
    acm_lka_hba_cmd={"ACM_hbaSysState": 0, "ACM_hbaLamp": 0, "ACM_hbaOnOffState": 0, "ACM_slifOnOffState": 0},
    sccm_wheel_touch={"SCCM_WheelTouch_Counter": 0, "SCCM_WheelTouch_HandsOn": 0, "SCCM_WheelTouch_CapacitiveValue": 0,
                      "SCCM_WheelTouch_Calibration": 100, "SCCM_WheelTouch_ResistiveValue": 0},
    vdm_adas_status=[], acm_unknown1_fo=unknown1_fo,
  )


def _cc(lat_active=True, angle=0.0):
  cc = structs.CarControl()
  cc.latActive = lat_active
  cc.enabled = lat_active
  cc.actuators.steeringAngleDeg = angle
  return cc.as_reader()


def _run(cp, frames=400):
  """EVPilot's controller over a steer-in and out at 15 m/s, hands off. The EPAS is ready (EacStatus 1), steers on angle
  (2) once EacEnabled is sent, and follows the command a frame late."""
  cc_sp = structs.CarControlSP()
  ctrl = CarController({"pt": "rivian_primary_actuator"}, cp, structs.CarParamsSP())
  sends, wheel, eac_status = [], 0.0, 1
  for i in range(frames):
    lat = 20 <= i < 360
    target = 8.0 * math.sin(i / 60.0) if lat else 0.0
    _, can = ctrl.update(_cc(lat, target), cc_sp, _cs(angle=wheel, eac_status=eac_status, unknown1_fo=i % 2), 0)
    eac_status = 2 if ctrl.erc.angle_active else 1
    sends.append(can)
    wheel = ctrl.erc.apply_angle_last
  return sends


def _by(can, addr, bus):
  return [dat for a, dat, b in can if a == addr and b == bus]


class TestCopies(unittest.TestCase):
  def test_same_frames_on_both_networks(self):
    steered = 0
    for can in _run(_cp()):
      a0, a4 = _by(can, 0x110, 0), _by(can, 0x110, 4)
      self.assertEqual(len(a0), 1)
      self.assertEqual(a0, a4)  # byte-identical angle command
      s0, s4 = _by(can, 0x100, 0)[0], _by(can, 0x100, 4)[0]
      # ACM_Status differs only in ACM_Unkown1 (byte 2 bit 2) and so the checksum
      self.assertEqual(s0[1], s4[1])
      self.assertEqual(s0[2] & ~0x4 & 0xFF, s4[2] & ~0x4 & 0xFF)
      self.assertEqual(s0[3:], s4[3:])
      self.assertEqual(s0[2] & 0x4, 0)
      steered += bool(a0[0][1] & 0x10)  # ACM_EacEnabled
    self.assertGreater(steered, 100)

  def test_front_object_unknown1_follows_the_stock_copy(self):
    seen = {(_by(can, 0x100, 4)[0][2] >> 2) & 1 for can in _run(_cp(), 10)}
    self.assertEqual(seen, {0, 1})

  def test_no_harness_no_copies(self):
    for can in _run(_cp(front_object=False, xnor_angle=True), 100):
      self.assertFalse([b for _, _, b in can if b >= 4])

  def test_red_panda_passes_every_copy(self):
    safety = libsafety_py.libsafety
    safety.set_safety_hooks(SafetyModel.rivian, RivianSafetyFlags.SECONDARY_TX)
    safety.init_tests()
    n = 0
    for can in _run(_cp()):
      for addr, dat, bus in can:
        if bus == 4:
          msg = libsafety_py.make_CANPacket(addr, 0, dat)
          self.assertTrue(safety.safety_tx_hook(msg), hex(addr))
          n += 1
    self.assertEqual(n, 800)


if __name__ == "__main__":
  unittest.main()
