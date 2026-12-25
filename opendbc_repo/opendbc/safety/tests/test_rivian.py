#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.car.rivian.values import RivianSafetyFlags


class TestRivianSafetyBase(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest, common.LongitudinalAccelSafetyTest,
                           common.VehicleSpeedSafetyTest):

  MAX_ACCEL = 3.5
  DBC = "rivian_primary_actuator"
  SAFETY_MODEL = CarParams.SafetyModel.rivian

  TX_MSGS = [[0x120, 0], [0x321, 2], [0x162, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x120,), 2: (0x321, 0x162)}
  FWD_BLACKLISTED_ADDRS = {0: [0x321, 0x162], 2: [0x120]}

  MAX_TORQUE_LOOKUP = [9, 17], [350, 250]
  DYNAMIC_MAX_TORQUE = True
  MAX_RATE_UP = 3
  MAX_RATE_DOWN = 5

  MAX_RT_DELTA = 125

  DRIVER_TORQUE_ALLOWANCE = 100
  DRIVER_TORQUE_FACTOR = 2

  cnt_speed = 0
  cnt_speed_2 = 0
  cnt_torque = 0
  cnt_brake = 0
  cnt_pcm = 0

  def _torque_driver_msg(self, torque):
    values = {"EPAS_TorsionBarTorque": torque / 100.0, "EPAS_SystemStatus_Counter": self.cnt_torque % 15}
    self.__class__.cnt_torque += 1
    return self.packer.make_can_msg_safety("EPAS_SystemStatus", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"ACM_lkaStrToqReq": torque, "ACM_lkaActToi": steer_req}
    return self.packer.make_can_msg_safety("ACM_lkaHbaCmd", 0, values)

  def _speed_msg(self, speed, quality_flag=True):
    values = {"ESP_Vehicle_Speed": speed * 3.6, "ESP_Status_Counter": self.cnt_speed % 15,
              "ESP_Vehicle_Speed_Q": 1 if quality_flag else 0}
    self.__class__.cnt_speed += 1
    return self.packer.make_can_msg_safety("ESP_Status", 0, values)

  def _speed_msg_2(self, speed, quality_flag=True):
    # Rivian has a dynamic max torque limit based on speed, so it checks two sources
    return self._user_gas_msg(0, speed, quality_flag)

  def _user_brake_msg(self, brake, quality_flag=True):
    values = {"iBESP2_BrakePedalApplied": brake, "iBESP2_BrakePedalApplied_Q": 1 if quality_flag else 2,
              "iBESP2_AliveCounter": self.cnt_brake % 15}
    self.__class__.cnt_brake += 1
    return self.packer.make_can_msg_safety("iBESP2", 0, values)

  def _user_gas_msg(self, gas, speed=0, quality_flag=True):
    values = {"VDM_AcceleratorPedalPosition": gas, "VDM_VehicleSpeed": speed * 3.6,
              "VDM_PropStatus_Counter": self.cnt_speed_2 % 15, "VDM_VehicleSpeedQ": 1 if quality_flag else 0}
    self.__class__.cnt_speed_2 += 1
    return self.packer.make_can_msg_safety("VDM_PropStatus", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"ACM_FeatureStatus": enable, "ACM_Unkown1": 1, "ACM_Status_Counter": self.cnt_pcm % 15}
    self.__class__.cnt_pcm += 1
    return self.packer.make_can_msg_safety("ACM_Status", 2, values)

  def _accel_msg(self, accel: float):
    values = {"ACM_AccelerationRequest": accel}
    return self.packer.make_can_msg_safety("ACM_longitudinalRequest", 0, values)

  def test_wheel_touch(self):
    # For hiding hold wheel alert on engage
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      values = {
        "SCCM_WheelTouch_HandsOn": 1 if controls_allowed else 0,
        "SCCM_WheelTouch_CapacitiveValue": 100 if controls_allowed else 0,
        "SCCM_WheelTouch_Calibration": 100,
      }
      self.assertTrue(self._tx(self.packer.make_can_msg_safety("SCCM_WheelTouch", 2, values)))

  def test_rx_hook(self):
    # checksum, counter, and quality flag checks
    for quality_flag in (True, False):
      for msg_type in ("speed", "speed_2"):
        self.safety.set_controls_allowed(True)
        # send multiple times to verify counter checks
        for _ in range(10):
          if msg_type == "speed":
            msg = self._speed_msg(0, quality_flag=quality_flag)
          elif msg_type == "speed_2":
            msg = self._speed_msg_2(0, quality_flag=quality_flag)

          self.assertEqual(quality_flag, self._rx(msg))
          self.assertEqual(quality_flag, self.safety.get_controls_allowed())

        # Mess with checksum to make it fail
        msg[0].data[0] = 0xff
        self.assertFalse(self._rx(msg))
        self.assertFalse(self.safety.get_controls_allowed())

    # The DBC defines counters for the remaining monitored RX messages too.
    for make_msg in (self._torque_driver_msg, self._user_brake_msg, self._pcm_status_msg):
      self._reset_safety_hooks()
      self.safety.set_controls_allowed(True)
      for _ in range(10):
        self.assertTrue(self._rx(make_msg(0) if make_msg == self._torque_driver_msg else make_msg(False)))

      msg = make_msg(0) if make_msg == self._torque_driver_msg else make_msg(False)
      msg[0].data[0] ^= 0xff
      self.assertFalse(self._rx(msg))
      self.assertFalse(self.safety.get_controls_allowed())

      if make_msg == self._user_brake_msg:
        self._reset_safety_hooks()
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._rx(self._user_brake_msg(False, quality_flag=False)))
        self.assertFalse(self.safety.get_controls_allowed())

      # A single bad counter is tolerated, but repeated bad counters must disengage.
      self._reset_safety_hooks()
      self.safety.set_controls_allowed(True)
      for _ in range(7):
        msg = make_msg(0) if make_msg == self._torque_driver_msg else make_msg(False)
        msg[0].data[1] &= 0xf0
        valid = self._rx(msg)
      self.assertFalse(valid)
      self.assertFalse(self.safety.get_controls_allowed())


class TestRivianStockSafety(TestRivianSafetyBase):

  LONGITUDINAL = False

  def test_adas_status(self):
    # For canceling stock ACC
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for interface_status in range(4):
        values = {"VDM_AdasInterfaceStatus": interface_status}
        self.assertTrue(self._tx(self.packer.make_can_msg_safety("VDM_AdasSts", 2, values)))


class TestRivianLongitudinalSafety(TestRivianSafetyBase):

  SAFETY_PARAM = RivianSafetyFlags.LONG_CONTROL

  TX_MSGS = [[0x120, 0], [0x321, 2], [0x160, 0], [0x162, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x120, 0x160), 2: (0x321, 0x162)}
  FWD_BLACKLISTED_ADDRS = {0: [0x321, 0x162], 2: [0x120, 0x160]}


# FM Pilot: torque tunes, angle steering and the red panda's mirror config (dual-intercept angle harness)
TUNE_SHIFT = 6


class TestRivianHighAngleRelease(TestRivianStockSafety):
  """The 2-frame torque release past 90 deg of wheel (EPAS lockout) keeps the panda's torque memory; nothing longer or
  more frequent does."""
  def _run(self, valid, release):
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(200)
    for _ in range(valid):
      self.assertTrue(self._tx(self._torque_cmd_msg(200)))
    for _ in range(release):
      self.assertTrue(self._tx(self._torque_cmd_msg(0, steer_req=0)))
    return self._tx(self._torque_cmd_msg(200))

  def test_release(self):
    for valid, release, resumes in ((80, 2, True), (89, 1, True), (79, 2, False), (89, 3, False), (0, 2, False)):
      with self.subTest(valid=valid, release=release):
        self._reset_safety_hooks()
        self.assertEqual(resumes, self._run(valid, release))

  def test_release_never_carries_torque(self):
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(200)
    for _ in range(89):
      self._tx(self._torque_cmd_msg(200))
    self.assertFalse(self._tx(self._torque_cmd_msg(200, steer_req=0)))

  def test_no_memory_without_controls(self):
    self._run(89, 1)
    self.safety.set_controls_allowed(False)
    self._tx(self._torque_cmd_msg(0, steer_req=0))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._torque_cmd_msg(200)))


class TestRivianApTuneSafety(TestRivianStockSafety):
  SAFETY_PARAM = 1 << TUNE_SHIFT
  MAX_TORQUE_LOOKUP = [9, 25, 27], [385, 295, 275]


class TestRivianApExtendedTuneSafety(TestRivianStockSafety):
  SAFETY_PARAM = 2 << TUNE_SHIFT
  MAX_TORQUE_LOOKUP = [13, 25, 27], [440, 325, 305]
  MAX_RATE_UP = 4
  MAX_RATE_DOWN = 7


class TestRivianFmMaxTuneSafety(TestRivianStockSafety):
  # the common tests run below 12.5 m/s, where FM Max builds torque at 5 per frame
  SAFETY_PARAM = 3 << TUNE_SHIFT
  MAX_TORQUE_LOOKUP = [9, 25, 27], [580, 295, 275]
  MAX_RATE_UP = 5

  def test_normal_ramp_above_fast_ramp_speed(self):
    self.safety.set_controls_allowed(True)
    for _ in range(6):
      self._rx(self._speed_msg(20.))
      self._rx(self._speed_msg_2(20.))
    self._set_prev_torque(0)
    self.assertTrue(self._tx(self._torque_cmd_msg(3)))
    self.assertFalse(self._tx(self._torque_cmd_msg(3 + 5)))


class TestRivianAngleSafety(TestRivianStockSafety):
  SAFETY_PARAM = RivianSafetyFlags.ANGLE_CONTROL
  TX_MSGS = [[0x100, 0], [0x110, 0], [0x120, 0], [0x321, 2], [0x162, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x100, 0x110, 0x120), 2: (0x321, 0x162)}
  FWD_BLACKLISTED_ADDRS = {0: [0x321, 0x162], 2: [0x100, 0x110, 0x120]}
  cnt_angle = 0

  def _angle_meas_msg(self, angle):
    values = {"EPAS_InternalSas": angle, "EPAS_AdasStatus_Counter": self.cnt_angle % 15, "EPAS_EacStatus": 1}
    self.__class__.cnt_angle += 1
    return self.packer.make_can_msg_safety("EPAS_AdasStatus", 0, values)

  def _angle_cmd_msg(self, angle, enabled):
    return self.packer.make_can_msg_safety("ACM_SteeringControl", 0, {"ACM_SteeringAngleRequest": angle, "ACM_EacEnabled": int(enabled)})

  def _settle(self, speed, angle):
    for _ in range(6):
      self._rx(self._speed_msg(speed))
      self._rx(self._speed_msg_2(speed))
      self._rx(self._angle_meas_msg(angle))

  def test_inactive_angle_must_follow_the_wheel(self):
    for allowed in (True, False):
      self.safety.set_controls_allowed(allowed)
      self._settle(10., 12.3)
      self.assertTrue(self._tx(self._angle_cmd_msg(12.3, False)))
      self.assertFalse(self._tx(self._angle_cmd_msg(40., False)))

  def test_no_angle_without_controls(self):
    self.safety.set_controls_allowed(False)
    self._settle(10., 0.)
    self.assertFalse(self._tx(self._angle_cmd_msg(0., True)))

  def test_angle_rate_and_accel_limits(self):
    self.safety.set_controls_allowed(True)
    self._settle(25., 0.)
    self.assertTrue(self._tx(self._angle_cmd_msg(0., False)))
    self.assertTrue(self._tx(self._angle_cmd_msg(0.1, True)))
    self.assertFalse(self._tx(self._angle_cmd_msg(5., True)))  # a jump at 25 m/s
    self.safety.set_controls_allowed(True)
    self._settle(25., 30.)
    self.assertTrue(self._tx(self._angle_cmd_msg(30., False)))
    self.assertFalse(self._tx(self._angle_cmd_msg(30., True)))  # beyond the lateral accel limit at 25 m/s


class TestRivianSecondarySafety(unittest.TestCase):
  """The red panda (SECONDARY_TX) may send only 0x110/0x100 on its bus 0 (the front-object network), with the angle in
  range, whatever its own state: its stream must match the internal panda's (FM Pilot 5aa329397)."""

  def setUp(self):
    from opendbc.safety.tests.libsafety import libsafety_py
    self.packer = common.CANPackerSafety("rivian_primary_actuator")
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.rivian, RivianSafetyFlags.SECONDARY_TX)
    self.safety.init_tests()

  def _tx(self, msg):
    return self.safety.safety_tx_hook(msg)

  def _angle(self, angle, enabled, bus=0):
    return self.packer.make_can_msg_safety("ACM_SteeringControl", bus, {"ACM_SteeringAngleRequest": angle, "ACM_EacEnabled": int(enabled)})

  def test_only_the_copies(self):
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._angle(12.3, True)))
      self.assertTrue(self._tx(self._angle(-200.0, False)))
      self.assertTrue(self._tx(self.packer.make_can_msg_safety("ACM_Status", 0, {"ACM_FeatureStatus": 2})))
      self.assertFalse(self._tx(self._angle(0, True, bus=2)))
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("ACM_lkaHbaCmd", 0, {"ACM_lkaStrToqReq": 10, "ACM_lkaActToi": 1})))
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("SCCM_WheelTouch", 2, {})))
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("VDM_AdasSts", 2, {})))
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("ACM_longitudinalRequest", 0, {})))

  def test_angle_range(self):
    self.safety.set_controls_allowed(False)
    for angle in (0, 400, -400, 3, 499.9, -499.9):
      self.assertTrue(self._tx(self._angle(angle, True)), angle)
    self.assertFalse(self._tx(self._angle(500.1, True)))
    self.assertFalse(self._tx(self._angle(-500.1, False)))

  def test_other_flags_dont_widen_it(self):
    for extra in (RivianSafetyFlags.LONG_CONTROL, RivianSafetyFlags.ANGLE_CONTROL, 3 << TUNE_SHIFT):
      with self.subTest(extra=extra):
        self.safety.set_safety_hooks(CarParams.SafetyModel.rivian, RivianSafetyFlags.SECONDARY_TX | extra)
        self.safety.init_tests()
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._tx(self.packer.make_can_msg_safety("ACM_lkaHbaCmd", 0, {"ACM_lkaStrToqReq": 0, "ACM_lkaActToi": 0})))
        self.assertFalse(self._tx(self.packer.make_can_msg_safety("ACM_longitudinalRequest", 0, {})))
        self.assertTrue(self._tx(self._angle(100, True)))

  def test_stock_copies_not_forwarded(self):
    for addr in (0x110, 0x100):
      self.assertEqual(-1, self.safety.safety_fwd_hook(2, addr))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x7a0))

  def test_internal_panda_without_angle_flag_sends_no_angle(self):
    for tune in range(4):
      self.safety.set_safety_hooks(CarParams.SafetyModel.rivian, tune << TUNE_SHIFT)
      self.safety.init_tests()
      self.safety.set_controls_allowed(True)
      self.assertFalse(self._tx(self._angle(0, False)))
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("ACM_Status", 0, {"ACM_FeatureStatus": 1})))


class TestRivianIgnition(common.SafetyTestBase):
  DBC = "rivian_primary_actuator"
  SAFETY_MODEL = None

  TX_MSGS: list = []

  def _msg(self, counter, mode):
    return self.packer.make_can_msg_safety("VDM_OutputSignals", 0,
                                           {"VDM_OutputSigs_Counter": counter,
                                            "VDM_EpasPowerMode": mode})

  # VDM_EpasPowerMode_Drive_On=1
  def test_ignition_on(self):
    for i in range(15):
      self.safety.init_tests()
      self.safety.ignition_can_hook(self._msg(i, 1))
      self.assertFalse(self.safety.get_ignition_can())
      self.safety.ignition_can_hook(self._msg((i + 1) % 15, 1))
      self.assertTrue(self.safety.get_ignition_can())

  def test_ignition_off(self):
    self.safety.ignition_can_hook(self._msg(0, 1))
    self.safety.ignition_can_hook(self._msg(1, 1))
    self.assertTrue(self.safety.get_ignition_can())
    self.safety.ignition_can_hook(self._msg(2, 0))
    self.safety.ignition_can_hook(self._msg(3, 0))
    self.assertFalse(self.safety.get_ignition_can())


if __name__ == "__main__":
  unittest.main()
