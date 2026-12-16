#!/usr/bin/env python3
import unittest
import numpy as np

from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.rivian.carcontroller import get_safety_CP
from types import SimpleNamespace
from opendbc.car.rivian.ext_controller import ExternalController, TORQUE_PREARM_ABORT_LOCKOUT, TORQUE_PREARM_MAX_FRAMES
from opendbc.car.rivian.interface import CarInterface
from opendbc.car.rivian.values import CAR, CarControllerParams, RivianSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.rivian.values import RivianSafetyFlagsSP, max_torque_level
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common


class TestRivianSafetyBase(common.CarSafetyTest, common.VehicleSpeedSafetyTest, common.DriverTorqueSteeringSafetyTest,
                           common.SteerRequestCutSafetyTest, common.LongitudinalAccelSafetyTest):
  """Torque/long/rx/MADS/wheel-touch tiers: stock (param 0), longitudinal (LONG_CONTROL).
  The angle channel lives in TestRivianAngleSafetyBase.

  VehicleSpeedSafetyTest is listed explicitly: it used to reach every class through
  AngleSteeringSafetyTest, and splitting angle off would drop speed-measurement coverage
  on the torque tiers (July plan review defect 6). Both mixin holders end in 'Base' so
  SafetyTest.setUpClass skips them."""

  DBC = "rivian_primary_actuator"
  SAFETY_MODEL = CarParams.SafetyModel.rivian

  # dev's lists, byte for byte: no 0x100/0x110. A base truck must forward the stock ACM's
  # ACM_Status/ACM_SteeringControl from bus 2 to bus 0 (they are not relay-checked either)
  TX_MSGS = [[0x120, 0], [0x321, 2], [0x162, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x120,), 2: (0x321, 0x162)}
  FWD_BLACKLISTED_ADDRS = {0: [0x321, 0x162], 2: [0x120]}

  # Torque limits (cooperative override torque; matches dev's AP envelope + the software 385 tune)
  MAX_TORQUE_LOOKUP = [9, 25, 27], [385, 295, 275]
  DYNAMIC_MAX_TORQUE = True
  MAX_RATE_UP = 3
  MAX_RATE_DOWN = 5
  MAX_RT_DELTA = 125
  DRIVER_TORQUE_ALLOWANCE = 100
  DRIVER_TORQUE_FACTOR = 2
  MIN_VALID_STEERING_FRAMES = 89
  MAX_INVALID_STEERING_FRAMES = 2

  cnt_speed = 0
  cnt_speed_2 = 0
  cnt_adas = 0
  cnt_torque = 0
  cnt_brake = 0
  cnt_pcm = 0

  RX_QUALITY_FLAGS = {
    "ESP_Status": {"ESP_Vehicle_Speed_Q": (1,)},
    "VDM_PropStatus": {"VDM_VehicleSpeedQ": (1,)},
    "iBESP2": {"iBESP2_BrakePedalApplied_Q": (1,)},
  }

  def _torque_driver_msg(self, torque, counter=None):
    values = {"EPAS_TorsionBarTorque": torque / 100.0, "EPAS_SystemStatus_Counter": self.cnt_torque % 15 if counter is None else counter}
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

  def _speed_msg_2(self, speed):
    # Rivian has a dynamic max torque limit based on speed, so it checks two sources
    return self._user_gas_msg(0, speed)

  def _user_brake_msg(self, brake, quality_flag=True, counter=None):
    values = {"iBESP2_BrakePedalApplied": brake, "iBESP2_BrakePedalApplied_Q": 1 if quality_flag else 2,
              "iBESP2_AliveCounter": self.cnt_brake % 15 if counter is None else counter}
    self.__class__.cnt_brake += 1
    return self.packer.make_can_msg_safety("iBESP2", 0, values)

  def _user_gas_msg(self, gas, speed=0):
    values = {"VDM_AcceleratorPedalPosition": gas, "VDM_VehicleSpeed": speed * 3.6,
              "VDM_PropStatus_Counter": self.cnt_speed_2 % 15, "VDM_VehicleSpeedQ": 1}
    self.__class__.cnt_speed_2 += 1
    return self.packer.make_can_msg_safety("VDM_PropStatus", 0, values)

  def _pcm_status_msg(self, enable, counter=None):
    values = {"ACM_FeatureStatus": enable, "ACM_Unkown1": 1, "ACM_Status_Counter": self.cnt_pcm % 15 if counter is None else counter}
    self.__class__.cnt_pcm += 1
    return self.packer.make_can_msg_safety("ACM_Status", 2, values)

  # "Use enhanced Rivian MADS". Off, the panda has no MADS button, as in stock sunnypilot.
  ENHANCED_MADS = False
  # FM Pilot "Max Torque" (Torque Limit = FM Max Torque; 385 = stock AP: nothing sent)
  MAX_TORQUE_SETTING = 385
  # speeds (m/s) the real controller is run against the panda at; around every breakpoint of both curves
  FM_SPEEDS = (0.5, 4.0, 8.0, 9.0, 12.0, 13.0, 17.0, 21.0, 25.0, 27.0, 33.0)

  def _max_torque_param_sp(self):
    level = max_torque_level(self.MAX_TORQUE_SETTING)
    return (RivianSafetyFlagsSP.HIGH_TORQUE | (level << RivianSafetyFlagsSP.TORQUE_LEVEL_SHIFT)) if level >= 1 else 0

  def _param_sp(self):
    return (RivianSafetyFlagsSP.ENHANCED_MADS if self.ENHANCED_MADS else 0) | self._max_torque_param_sp()

  @property
  def _safety_param_sp(self):  # read by the base setUp() / _reset_safety_hooks() (upstream sunnypilot)
    return self._param_sp()

  def _set_safety_param_sp(self):
    self.safety.set_current_safety_param_sp(self._param_sp())

  def setUp(self):
    self.VM = VehicleModel(get_safety_CP())
    self.safety = libsafety_py.libsafety
    # Centralized setup initializes hooks, then init_tests clears the stored SP
    # parameter and advances the relay transition grace period. Set the parameter
    # before hooks latch it, then restore storage AFTER init_tests without resetting
    # hooks again (which would restart the relay grace period).
    self._set_safety_param_sp()
    super().setUp()
    self._set_safety_param_sp()

  def _reset_safety_hooks(self):
    self._set_safety_param_sp()
    super()._reset_safety_hooks()

  def _lkas_button_msg(self, enabled):
    if not self.ENHANCED_MADS:
      raise NotImplementedError
    # MADS toggle = Rivian stalk-up (VDM_AdasSts.VDM_UserAdasRequest UP_1=1), the signal
    # carstate_ext maps to ButtonType.lkas. The 0x162 rx_check validates checksum + counter.
    values = {"VDM_UserAdasRequest": 1 if enabled else 0, "VDM_AdasStatus_Counter": self.cnt_adas % 15}
    self.__class__.cnt_adas += 1
    return self.packer.make_can_msg_safety("VDM_AdasSts", 0, values)

  def _accel_msg(self, accel: float):
    values = {"ACM_AccelerationRequest": accel}
    return self.packer.make_can_msg_safety("ACM_longitudinalRequest", 0, values)

  cnt_stalk = 0

  def _stalk_msg(self, req, bus=0, counter=None):
    values = {"VDM_UserAdasRequest": req, "VDM_AdasStatus_Counter": self.cnt_stalk % 15 if counter is None else counter}
    self.__class__.cnt_stalk += 1
    return self.packer.make_can_msg_safety("VDM_AdasSts", bus, values)

  def test_mads_button_gated_on_cruise(self):
    """UP_1 counts as the MADS button only while stock ACC is NOT engaged: with ACC active
    python treats UP_1 as cancel-only, and counting it in the panda desyncs the two MADS
    state machines (root cause of the EPAS AngleControlCntr fault, route c17ea97d.../6 seg 3).
    With enhanced MADS off the stalk is never the MADS button."""
    self.safety.set_mads_button_press(-1)
    for cruise in (False, True):
      self._rx(self._pcm_status_msg(1 if cruise else 0))
      self._rx(self._stalk_msg(1))
      if self.ENHANCED_MADS:
        expected = 0 if cruise else 1  # MADS_BUTTON_NOT_PRESSED / MADS_BUTTON_PRESSED
      else:
        expected = -1  # MADS_BUTTON_UNAVAILABLE
      self.assertEqual(self.safety.get_mads_button_press(), expected, f"cruise={cruise}")
      self._rx(self._stalk_msg(0))

  def test_mads_parameter_reinitialization_and_bus(self):
    for reinitialize in (False, True):
      if reinitialize:
        self.safety.init_tests()
      self._reset_safety_hooks()
      # Enhanced MADS bit, plus FM Pilot Max Torque's bits when that is above 385
      self.assertEqual(self.safety.get_current_safety_param_sp(), self._param_sp())
      for cruise in (False, True):
        for bus in (2, 0):
          self._reset_safety_hooks()
          self.assertTrue(self._rx(self._pcm_status_msg(cruise)))
          self.safety.set_mads_button_press(-1)
          # Generate fresh frames with valid DBC checksum/counter on BOTH buses.
          # The bus-zero positive control proves rejection is not malformed data.
          for _ in range(10):
            msg = self._stalk_msg(1, bus)
            self.assertTrue(self._rx(msg))
          expected = (0 if cruise else 1) if self.ENHANCED_MADS and bus == 0 else -1
          self.assertEqual(self.safety.get_mads_button_press(), expected, (reinitialize, cruise, bus))

  def test_remaining_rx_checks(self):
    # The DBC defines counters for the remaining monitored RX messages too.
    for make_msg in (self._torque_driver_msg, self._user_brake_msg, self._pcm_status_msg, self._stalk_msg):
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

      # Pack fixed counters BEFORE CRC calculation. Mutating payload bytes after
      # packing would test checksum rejection instead of the counter threshold.
      self._reset_safety_hooks()
      value = True if make_msg == self._pcm_status_msg else 0
      for counter in (1, 2):
        self.assertTrue(self._rx(make_msg(value, counter=counter)))
      self.safety.set_controls_allowed(True)
      for _ in range(common.MAX_WRONG_COUNTERS - 1):
        self.assertTrue(self._rx(make_msg(value, counter=2)))
        self.assertTrue(self.safety.get_controls_allowed())
      self.assertFalse(self._rx(make_msg(value, counter=2)))
      self.assertFalse(self.safety.get_controls_allowed())

  def test_angle_meas_rx_check_only_with_angle_flag(self):
    # 0x390 (measured angle) only feeds the angle checks. A base truck must not monitor it, or a slow or missing
    # 0x390 would drop controls_allowed on a config that never uses it.
    cfg = libsafety_py.libsafety.safety_a.setup.current_safety_config
    addrs = {cfg.rx_checks[i].msg[0].addr for i in range(self.safety.get_rx_checks_len())}
    angle = bool(self.SAFETY_PARAM & RivianSafetyFlags.ANGLE_CONTROL)
    self.assertEqual(0x390 in addrs, angle)

  def test_toi_blip_freeze_resume(self):
    """The carcontroller freezes its rate-limiter memory through the 2-frame TOI blip and
    resumes at the pre-blip torque. The panda holds last torque through a tolerated
    steer_req cut, so the instant resume must pass rate checks."""
    self.safety.init_tests()
    self.safety.set_timer(self.MIN_VALID_STEERING_RT_INTERVAL)
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(self.MAX_TORQUE)
    for _ in range(self.MIN_VALID_STEERING_FRAMES):
      self.assertTrue(self._tx(self._torque_cmd_msg(self.MAX_TORQUE, steer_req=1)))

    # blip: torque and TOI drop for the tolerated frames
    for _ in range(self.MAX_INVALID_STEERING_FRAMES):
      self.assertTrue(self._tx(self._torque_cmd_msg(0, steer_req=0)))

    # instant resume at the pre-blip value
    self.assertTrue(self._tx(self._torque_cmd_msg(self.MAX_TORQUE, steer_req=1)))

  def _torque_loop_setup(self, angle=150.0, speed=11.4, timer_offset_frames=0):
    """the real cooperative-torque controller driving the panda model frame by frame (10 ms) at a high wheel
    angle, where the controller blips the TOI request about every 0.9 s"""
    # base harness CP: this is the torque path, config-independent (the angle flag only gates
    # the angle channel, which these tests never touch)
    fp = {i: {} for i in range(8)}
    fp[0][0x321] = 7
    cp = CarInterface.get_params(CAR.RIVIAN_R1, fp, [], alpha_long=False, is_release=False, docs=False)
    self.erc = ExternalController(cp)
    # FM Pilot "Max Torque": the car side of the same setting (carcontroller does this from CarParamsSP)
    if max_torque_level(self.MAX_TORQUE_SETTING) >= 1:
      self.erc.set_torque_limit(high_cap=self.MAX_TORQUE_SETTING)
    self.erc.torque_active = True
    self.cs = SimpleNamespace(out=SimpleNamespace(vEgoRaw=speed, steeringTorque=0.0, steeringAngleDeg=angle))
    self.safety.init_tests()
    self._reset_safety_hooks()
    self.safety.set_controls_allowed(True)
    # the panda's 250 ms real-time interval starts at its first torque message. Send one now and start the
    # controller timer_offset_frames later so the interval timer is out of step with the controller's blip cycle
    self.safety.set_timer(int(1e6))
    self.assertTrue(self._tx(self._torque_cmd_msg(0, steer_req=1)))
    self.frame = max(1, timer_offset_frames)
    self.rx_speed = speed
    for _ in range(10):
      self._torque_loop_rx()

  def _torque_loop_rx(self):
    self._rx(self._speed_msg(self.rx_speed))
    self._rx(self._speed_msg_2(self.rx_speed))
    self._rx(self._torque_driver_msg(0))

  def _torque_loop_frame(self, demand):
    """one 10 ms controller frame sent through the panda; returns whether the panda let it through"""
    self.safety.set_timer(int(1e6) + self.frame * 10000)
    self.frame += 1
    self.erc._update_torque(self.cs, SimpleNamespace(torque=demand))
    ok = self._tx(self._torque_cmd_msg(self.erc.torque_cmd, steer_req=int(self.erc.toi_act_cmd)))
    self._torque_loop_rx()
    return ok

  def test_torque_ramp_through_blip_is_never_blocked(self):
    """A full-rate torque ramp that straddles the TOI blip must never be refused. The panda's real-time check
    only refreshes its reference every 250 ms and a blip frame restarts that timer without refreshing the
    reference, so the reference can be about 0.5 s old. A ramp at the maximum rate (3 counts per frame) then
    climbs more than the allowed 125 counts from it, the panda refuses the frame and zeroes its torque memory,
    and every following frame is refused too (route 4440a486580ed7c6/00000112 seg 15, 5 s lockout)."""
    blocked = []
    for sign in (1.0, -1.0):
      for offset in range(0, 26, 2 if sign > 0 else 5):  # sweep the panda interval timer against the blip cycle ...
        for start in range(0, 100, 4 if sign > 0 else 8):  # ... and the start of the ramp across the cycle
          self._torque_loop_setup(timer_offset_frames=offset)
          for _ in range(start):
            self._torque_loop_frame(0.0)
          for i in range(200):
            if not self._torque_loop_frame(sign):
              blocked.append((sign, offset, start, i))
              break
    self.assertEqual(blocked, [], f"panda refused the controller's torque at (sign, timer offset, demand start, frame): {blocked[:6]}")

  def _fm_lookup(self):
    """the most the car code may send at each speed: AP's curve, or with Max Torque above 385 the larger of it and the
    high curve (CarControllerParams.steer_max_lookup_high)"""
    base = CarControllerParams.STEER_MAX_LOOKUP
    if max_torque_level(self.MAX_TORQUE_SETTING) < 1:
      return lambda v: round(float(np.interp(v, *base)))
    high = CarControllerParams.steer_max_lookup_high(self.MAX_TORQUE_SETTING)
    return lambda v: max(round(float(np.interp(v, *base))), round(float(np.interp(v, *high))))

  def _fm_peak(self, speed, demand, angle=30.0, frames=400):
    self._torque_loop_setup(angle=angle, speed=speed)
    peak = 0
    for i in range(frames):
      self.assertTrue(self._torque_loop_frame(demand), f"refused at {speed} m/s, demand {demand}, frame {i}")
      peak = max(peak, abs(self.erc.torque_cmd))
    return peak

  def test_fm_demand_past_cap_is_never_refused(self):
    """FM Pilot Max Torque: openpilot may ask past 1.0 (Headroom). Whatever it asks, the controller must stay inside the
    panda's limit at every speed and reach the cap: AP's curve at 385, the higher curve above it."""
    cap_at = self._fm_lookup()
    for speed in self.FM_SPEEDS:
      for sign in (1.0, -1.0):
        peak = self._fm_peak(speed, sign * 1.6)
        self.assertLessEqual(peak, cap_at(speed), f"{speed} m/s")
        self.assertGreaterEqual(peak, cap_at(speed) - 3, f"{speed} m/s: never reached the cap")

  def test_fm_unit_demand_unchanged(self):
    """FM Pilot Max Torque: a request of 1.0 sends the same torque whatever the setting (AP's curve)."""
    for speed in (4.0, 9.0, 17.0, 30.0):
      self._torque_loop_setup(angle=30.0, speed=speed)
      for _ in range(200):
        self._torque_loop_frame(1.0)
      self.assertEqual(abs(self.erc.torque_cmd), round(float(np.interp(speed, *CarControllerParams.STEER_MAX_LOOKUP))))

  def test_fm_high_angle_cap(self):
    """past 90 degrees: AP's 95% cap at 385; the full cap with Max Torque above 385"""
    cap = self._fm_lookup()(4.0)
    expected = cap if max_torque_level(self.MAX_TORQUE_SETTING) >= 1 else round(cap * 0.95)
    self.assertEqual(self._fm_peak(4.0, 1.6, angle=150.0), expected)

  def test_fm_car_code_ramp(self):
    """5 per frame below 25 mph with Max Torque above 385, else AP's 3; 3 above 25 mph"""
    def frames_to(speed, target):
      self._torque_loop_setup(angle=30.0, speed=speed)
      for i in range(400):
        self._torque_loop_frame(1.6)
        if abs(self.erc.torque_cmd) >= target:
          return i
      return 400
    low = frames_to(6.0, 300)
    if max_torque_level(self.MAX_TORQUE_SETTING) >= 1:
      self.assertLess(low, 300 / 3 - 15)  # clearly faster than 3 per frame
      self.assertGreaterEqual(low, 300 / 5 - 1)  # never faster than 5 per frame
    else:
      self.assertGreaterEqual(low, 300 / 3 - 1)
    self.assertGreaterEqual(frames_to(12.0, 250), 250 / 3 - 1)  # 27 mph: the normal ramp

  def test_fm_evpilot_curve_is_never_refused(self):
    """FM Pilot Torque Limit = EVPilot: EVPilot's curve inside the panda's envelope at every speed, never refused"""
    if self.MAX_TORQUE_SETTING != 385:
      self.skipTest("EVPilot's curve runs with the stock panda limits")
    for speed in self.FM_SPEEDS:
      self._torque_loop_setup(angle=30.0, speed=speed)
      self.erc.set_torque_limit(evp=True)
      peak = 0
      for i in range(400):
        self.assertTrue(self._torque_loop_frame(1.0), f"refused at {speed} m/s, frame {i}")
        peak = max(peak, abs(self.erc.torque_cmd))
      self.assertEqual(peak, round(float(np.interp(speed, *CarControllerParams.STEER_MAX_LOOKUP_EVP))), f"{speed} m/s")

  def test_torque_recovers_after_panda_refusal(self):
    """If the panda ever does refuse a frame it zeroes its torque memory. The controller, told the frame was
    refused, must restart from zero instead of repeating a request the panda will keep refusing."""
    self._torque_loop_setup()
    for _ in range(80):
      self.assertTrue(self._torque_loop_frame(0.8))
    # force a refusal: an out-of-range request makes the panda drop its torque memory
    self.safety.set_timer(int(1e6) + self.frame * 10000)
    self.assertFalse(self._tx(self._torque_cmd_msg(self.MAX_TORQUE + 50, steer_req=1)))
    self.erc.notify_torque_refused()
    results = [self._torque_loop_frame(0.8) for _ in range(30)]
    self.assertTrue(all(results), f"controller kept sending requests the panda refuses: {results}")

  def test_toi_fault_release_is_never_refused(self):
    """Releasing the TOI request to clear a latched EPAS ToiFlt (torque 0, request low) must pass the panda wherever it
    lands: mid-ramp, next to a TOI blip, at any phase of the panda's real-time interval. So must the resume, which
    starts from the frozen torque (route 2bba20cd6136cc27/0000007a--9d80d483b8: the latch lasted 59 s and 75 s)."""
    blocked = []
    no_release = []
    for sign in (1.0, -1.0):
      for offset in range(0, 26, 5):  # panda interval timer against the blip cycle
        for start in range(0, 100, 7):  # where in the ramp / blip cycle the latch lands
          self._torque_loop_setup(timer_offset_frames=offset)
          released_at = None
          for i in range(200):
            # like the EPAS: latched from start until a couple of frames after the first release
            self.cs.toi_fault = start <= i and (released_at is None or i < released_at + 2)
            if not self._torque_loop_frame(sign):
              blocked.append((sign, offset, start, i))
              break
            if released_at is None and self.erc.toi_clear_cooldown > 0:
              released_at = i
          if released_at is None:
            no_release.append((sign, offset, start))
    self.assertEqual(blocked, [], f"panda refused around a ToiFlt release at (sign, timer offset, latch start, frame): {blocked[:6]}")
    self.assertEqual(no_release, [], f"latch was never released: {no_release[:6]}")

  def test_toi_dropout_release_is_never_refused(self):
    """The same release, sent because the EPAS stopped taking torque with no ToiFlt (route
    2bba20cd6136cc27/000000ea--8e6d69adcc: ignored for 231 s), must pass the panda wherever it lands, and so must the resume."""
    blocked = []
    no_release = []
    for sign in (1.0, -1.0):
      for offset in range(0, 26, 5):  # panda interval timer against the blip cycle
        for start in range(0, 100, 7):  # where in the ramp / blip cycle the dropout lands
          self._torque_loop_setup(timer_offset_frames=offset)
          released_at = None
          for i in range(250):
            # like the EPAS: stops taking torque at start and only takes it again a couple of frames after a release
            self.cs.toi_active = i < start or (released_at is not None and i >= released_at + 2)
            if not self._torque_loop_frame(sign):
              blocked.append((sign, offset, start, i))
              break
            if released_at is None and i >= start and self.erc.toi_clear_cooldown > 0:
              released_at = i
          if released_at is None:
            no_release.append((sign, offset, start))
    self.assertEqual(blocked, [], f"panda refused around a dropout release at (sign, timer offset, dropout start, frame): {blocked[:6]}")
    self.assertEqual(no_release, [], f"dropout was never released: {no_release[:6]}")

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


class TestRivianAngleSafetyBase(TestRivianSafetyBase, common.AngleSteeringSafetyTest):
  """Angle-harness tiers only (ANGLE_CONTROL flag). Ends in 'Base' so it is skipped as a live class."""

  # dev's lists + the angle channel: 0x100/0x110 replace the stock ACM's copies, which the
  # harness cuts, so they are relay-checked and blacklisted from forwarding on the angle tiers
  TX_MSGS = [[0x100, 0], [0x110, 0], [0x120, 0], [0x321, 2], [0x162, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x100, 0x110, 0x120), 2: (0x321, 0x162)}
  FWD_BLACKLISTED_ADDRS = {0: [0x321, 0x162], 2: [0x100, 0x110, 0x120]}

  # Angle limits (VM-based, no simple breakpoint rates)
  STEER_ANGLE_MAX = 360
  DEG_TO_CAN = 10
  ANGLE_RATE_BP = None
  ANGLE_RATE_UP = None
  ANGLE_RATE_DOWN = None
  LATERAL_FREQUENCY = 100

  cnt_angle_cmd = 0

  def _get_steer_cmd_angle_max(self, speed):
    return get_max_angle_vm(max(speed, 1), self.VM, CarControllerParams)

  def _angle_cmd_msg(self, angle: float, enabled: bool, increment_timer: bool = True):
    values = {"ACM_SteeringAngleRequest": angle, "ACM_EacEnabled": enabled}
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    return self.packer.make_can_msg_safety("ACM_SteeringControl", 0, values)

  def _angle_meas_msg(self, angle: float):
    values = {"EPAS_InternalSas": angle}
    return self.packer.make_can_msg_safety("EPAS_AdasStatus", 0, values)

  def test_angle_cmd_when_enabled(self):
    # VM-based limits tested in test_lateral_accel_limit and test_lateral_jerk_limit
    pass

  def _can_to_deg(self, can_val):
    return can_val / self.DEG_TO_CAN

  @staticmethod
  def _round_speed(speed):
    """Round speed through CAN encoding to match what safety computes after fudge"""
    speed_kph_can = round((speed + 1) * 3.6 / 0.01) * 0.01
    stored = round(speed_kph_can / 3.6 * 1000)
    return max(stored / 1000.0 - 1.0, 1.0)

  def test_lateral_accel_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = max(self._round_speed(speed), 1)
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)

        # safety: max_angle_can = (max_angle_deg * DEG_TO_CAN) + 1
        max_angle_can = int(get_max_angle_vm(speed, self.VM, CarControllerParams) * self.DEG_TO_CAN) + 1
        max_angle_can = min(max_angle_can, self.STEER_ANGLE_MAX * self.DEG_TO_CAN)

        # at limit
        self.safety.set_desired_angle_last(max_angle_can * sign)
        self.assertTrue(self._tx(self._angle_cmd_msg(self._can_to_deg(max_angle_can) * sign, True)))

        # 1 unit above limit
        above_can = max_angle_can + 1
        above_deg = self._can_to_deg(above_can) * sign
        self._tx(self._angle_cmd_msg(above_deg, True))
        should_tx = above_can > self.STEER_ANGLE_MAX * self.DEG_TO_CAN
        self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(above_deg, True)))

  def test_lateral_jerk_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = max(self._round_speed(speed), 1)
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)
        self._tx(self._angle_cmd_msg(0, True))

        # safety: max_delta_can = (max_delta_deg * DEG_TO_CAN) + 1
        max_delta_can = int(get_max_angle_delta_vm(speed, self.VM, CarControllerParams) * self.DEG_TO_CAN) + 1

        # within limits
        self.assertTrue(self._tx(self._angle_cmd_msg(self._can_to_deg(max_delta_can) * sign, True)))
        self.assertTrue(self._tx(self._angle_cmd_msg(self._can_to_deg(max_delta_can) * sign, True)))
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

        # too high rate
        above_can = max_delta_can + 1
        self.assertFalse(self._tx(self._angle_cmd_msg(self._can_to_deg(above_can) * sign, True)))

        # recover
        self.safety.set_desired_angle_last(round(self._can_to_deg(above_can) * sign * self.DEG_TO_CAN))
        self.assertTrue(self._tx(self._angle_cmd_msg(self._can_to_deg(above_can) * sign, True)))
        self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

  def _mbb_setup(self, speed=10.0, angle=20.0):
    """settle the rx state and seed the angle command stream at the measured angle"""
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    for _ in range(10):
      self._rx(self._speed_msg(speed))
      self._rx(self._speed_msg_2(speed))
      self._rx(self._angle_meas_msg(angle))
      self._rx(self._torque_driver_msg(0))
    self.safety.set_desired_angle_last(round(angle * self.DEG_TO_CAN))

  def _mbb_rx(self, speed, angle):
    self._rx(self._speed_msg(speed))
    self._rx(self._speed_msg_2(speed))
    self._rx(self._angle_meas_msg(angle))
    self._rx(self._torque_driver_msg(0))

  def test_make_before_break_overlap(self):
    """The make-before-break handoff commands BOTH lateral channels at once: the angle command
    stays live (EacEnabled) while torque ramps up underneath it. 0x110 and 0x120 are validated
    independently with no cross-channel state, so the overlap must pass on both channels, and
    the release (angle inactive, tracking measured) must pass too."""
    speed, angle = 10.0, 20.0
    self._mbb_setup(speed, angle)
    torque = 0
    for frame in range(TORQUE_PREARM_MAX_FRAMES):
      self.assertTrue(self._tx(self._angle_cmd_msg(angle, True)), f"angle blocked during overlap, frame {frame}")
      torque = min(torque + CarControllerParams.STEER_DELTA_UP, self.MAX_TORQUE)
      self.assertTrue(self._tx(self._torque_cmd_msg(torque, steer_req=1)), f"torque {torque} blocked, frame {frame}")
      self._mbb_rx(speed, angle)

    # release: angle goes inactive tracking the measured angle while torque keeps carrying the curve
    for frame in range(50):
      self.assertTrue(self._tx(self._angle_cmd_msg(angle, False)), f"inactive angle blocked, frame {frame}")
      self.assertTrue(self._tx(self._torque_cmd_msg(torque, steer_req=1)), f"torque blocked after release, frame {frame}")
      self._mbb_rx(speed, angle)

  def test_make_before_break_overlap_rate_limited(self):
    """control for the test above: the torque limits stay live during the overlap"""
    speed, angle = 10.0, 20.0
    self._mbb_setup(speed, angle)
    torque = 0
    blocked = False
    for _ in range(20):
      self._tx(self._angle_cmd_msg(angle, True))
      torque += CarControllerParams.STEER_DELTA_UP * 4  # illegal ramp
      if not self._tx(self._torque_cmd_msg(torque, steer_req=1)):
        blocked = True
        break
      self._mbb_rx(speed, angle)
    self.assertTrue(blocked, "over-rate torque was allowed during the overlap")

  def test_make_before_break_abort(self):
    """A stalled ramp aborts back to angle: the torque channel drops to (0, steer_req=0) while the
    angle command keeps steering, then re-arms from 0 after the lockout. Panda holds its last
    torque through the cut, so the re-ramp must pass in either direction."""
    speed, angle = 10.0, 20.0
    self._mbb_setup(speed, angle)
    torque = 0
    for _ in range(60):
      self._tx(self._angle_cmd_msg(angle, True))
      torque = min(torque + CarControllerParams.STEER_DELTA_UP, 180)
      self.assertTrue(self._tx(self._torque_cmd_msg(torque, steer_req=1)))
      self._mbb_rx(speed, angle)

    # abort: torque channel released, angle keeps holding the wheel for the lockout
    for frame in range(TORQUE_PREARM_ABORT_LOCKOUT):
      self.assertTrue(self._tx(self._angle_cmd_msg(angle, True)), f"angle blocked during abort, frame {frame}")
      self.assertTrue(self._tx(self._torque_cmd_msg(0, steer_req=0)), f"torque release blocked, frame {frame}")
      self._mbb_rx(speed, angle)

    # re-attempt after the lockout, ramping from 0 in either direction
    for sign in (1, -1):
      torque = 0
      for frame in range(40):
        self.assertTrue(self._tx(self._angle_cmd_msg(angle, True)))
        torque = sign * min(abs(torque) + CarControllerParams.STEER_DELTA_UP, 120)
        self.assertTrue(self._tx(self._torque_cmd_msg(torque, steer_req=1)), f"re-ramp {torque} blocked, frame {frame}")
        self._mbb_rx(speed, angle)
      for _ in range(5):
        self._tx(self._torque_cmd_msg(0, steer_req=0))
        self._mbb_rx(speed, angle)


class TestRivianStockSafety(TestRivianSafetyBase):

  SAFETY_PARAM = 0
  LONGITUDINAL = False

  def test_stock_angle_msgs_forward_and_not_relay_checked(self):
    # Regression for the bricked base harness (device 59cf9188505e2ef3): the stock ACM
    # broadcasts ACM_Status (0x100) and ACM_SteeringControl (0x110) on bus 2. On a base
    # harness openpilot sends no replacement, so they must forward to bus 0 (not
    # blacklisted) and must not trip the relay-malfunction check.
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x100), 0)
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x110), 0)
    self._rx(self._pcm_status_msg(1))  # the stock ACM's own 0x100, bus 2
    self._rx(self.packer.make_can_msg_safety("ACM_SteeringControl", 2, {"ACM_SteeringAngleRequest": 0.0, "ACM_EacEnabled": False}))
    self.assertFalse(self.safety.get_relay_malfunction())

  def test_adas_status(self):
    # For canceling stock ACC
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for interface_status in range(4):
        values = {"VDM_AdasInterfaceStatus": interface_status}
        self.assertTrue(self._tx(self.packer.make_can_msg_safety("VDM_AdasSts", 2, values)))


class TestRivianLongitudinalSafety(TestRivianSafetyBase):

  SAFETY_PARAM = RivianSafetyFlags.LONG_CONTROL
  LONGITUDINAL = True

  TX_MSGS = [[0x120, 0], [0x321, 2], [0x160, 0], [0x162, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x120, 0x160), 2: (0x321, 0x162)}
  FWD_BLACKLISTED_ADDRS = {0: [0x321, 0x162], 2: [0x120, 0x160]}

  def test_adas_status(self):
    # VDM_AdasSts is forwarded to the ACM in long mode so openpilot can hide ACC engage requests it would refuse
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for user_request in range(5):
        values = {"VDM_UserAdasRequest": user_request}
        self.assertTrue(self._tx(self.packer.make_can_msg_safety("VDM_AdasSts", 2, values)))


class TestRivianAngleSafety(TestRivianAngleSafetyBase):

  SAFETY_PARAM = RivianSafetyFlags.ANGLE_CONTROL
  LONGITUDINAL = False

  def test_adas_status(self):
    # For canceling stock ACC
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for interface_status in range(4):
        values = {"VDM_AdasInterfaceStatus": interface_status}
        self.assertTrue(self._tx(self.packer.make_can_msg_safety("VDM_AdasSts", 2, values)))


class TestRivianAngleLongSafety(TestRivianAngleSafetyBase):

  SAFETY_PARAM = RivianSafetyFlags.ANGLE_CONTROL | RivianSafetyFlags.LONG_CONTROL
  LONGITUDINAL = True

  TX_MSGS = [[0x100, 0], [0x110, 0], [0x120, 0], [0x321, 2], [0x160, 0], [0x162, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x100, 0x110, 0x120, 0x160), 2: (0x321, 0x162)}
  FWD_BLACKLISTED_ADDRS = {0: [0x321, 0x162], 2: [0x100, 0x110, 0x120, 0x160]}

  def test_adas_status(self):
    # VDM_AdasSts is forwarded to the ACM in long mode so openpilot can hide ACC engage requests it would refuse
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for user_request in range(5):
        values = {"VDM_UserAdasRequest": user_request}
        self.assertTrue(self._tx(self.packer.make_can_msg_safety("VDM_AdasSts", 2, values)))


class TestRivianStockSafetyEnhancedMads(TestRivianStockSafety):
  ENHANCED_MADS = True


class TestRivianLongitudinalSafetyEnhancedMads(TestRivianLongitudinalSafety):
  ENHANCED_MADS = True


# FM Pilot "Max Torque" above 385: every inherited steering test runs against the higher envelope. Those tests run at
# standstill, where the panda allows the faster ramp (5 per frame).
class TestRivianStockSafetyMaxTorque400(TestRivianStockSafety):
  MAX_TORQUE_SETTING = 400
  MAX_TORQUE_LOOKUP = [9, 25, 27], [400, 295, 275]
  MAX_RATE_UP = 5


class TestRivianStockSafetyMaxTorque475(TestRivianStockSafety):
  MAX_TORQUE_SETTING = 475
  MAX_TORQUE_LOOKUP = [9, 25, 27], [475, 295, 275]
  MAX_RATE_UP = 5


class TestRivianStockSafetyMaxTorque580(TestRivianStockSafety):
  MAX_TORQUE_SETTING = 580
  MAX_TORQUE_LOOKUP = [9, 25, 27], [580, 295, 275]
  MAX_RATE_UP = 5
  FM_SPEEDS = tuple(sorted({float(x) for x in range(35)} | {0.5, 8.5, 9.5, 12.5, 16.5, 17.5, 24.5, 25.5}))

  def _rate_up_allowed(self, speed, step):
    for _ in range(6):
      self.assertTrue(self._rx(self._speed_msg(speed)))
      self.assertTrue(self._rx(self._speed_msg_2(speed)))
    self.safety.set_controls_allowed(True)
    self.safety.set_desired_torque_last(100)
    self.safety.set_rt_torque_last(100)
    self.safety.set_torque_meas(0, 0)
    return self._tx(self._torque_cmd_msg(100 + step))

  def test_fast_ramp_only_at_low_speed(self):
    self.assertTrue(self._rate_up_allowed(5.0, 5))
    self.assertFalse(self._rate_up_allowed(5.0, 6))
    self.assertTrue(self._rate_up_allowed(12.0, 5))
    # at and above 12.5 m/s the ramp is back to 3
    self.assertTrue(self._rate_up_allowed(13.0, 3))
    self.assertFalse(self._rate_up_allowed(13.0, 4))
    self.assertFalse(self._rate_up_allowed(20.0, 4))

  def test_fast_ramp_boundary(self):
    self.assertTrue(self._rate_up_allowed(12.45, 5))
    self.assertFalse(self._rate_up_allowed(12.5, 4))
    self.assertTrue(self._rate_up_allowed(12.5, 3))

  def test_fast_ramp_waits_for_the_highest_recent_speed(self):
    """braking from above the cutoff, the panda keeps the normal ramp until every recent speed sample is below it
    (vehicle_speed.max), so a fast-ramp frame is never allowed early"""
    self._rate_up_allowed(14.0, 3)  # fill the samples at 14 m/s
    self.assertTrue(self._rx(self._speed_msg(11.0)))
    self.assertTrue(self._rx(self._speed_msg_2(11.0)))
    self.safety.set_desired_torque_last(100)
    self.safety.set_rt_torque_last(100)
    self.assertFalse(self._tx(self._torque_cmd_msg(105)))  # still 14 m/s among the recent samples
    self.assertTrue(self._rate_up_allowed(11.0, 5))  # once they are all 11 m/s

  def test_fast_ramp_car_code_is_never_refused(self):
    """the real controller at 5 per frame from zero to the cap, through blips, stays inside the panda's checks"""
    for speed in (2.0, 6.0, 11.0):
      self._torque_loop_setup(angle=150.0, speed=speed)
      for i in range(300):
        self.assertTrue(self._torque_loop_frame(1.6), f"refused at {speed} m/s, frame {i}")

  def test_fm_every_max_torque_level_is_never_refused(self):
    """the real controller against the panda at every Max Torque step above 385: never refused, reaches the cap"""
    try:
      for value in range(400, 581, 15):
        self.MAX_TORQUE_SETTING = value
        self.MAX_TORQUE_LOOKUP = [9, 25, 27], [value, 295, 275]
        self.FM_SPEEDS = TestRivianSafetyBase.FM_SPEEDS
        with self.subTest(value=value):
          self.test_fm_demand_past_cap_is_never_refused()
    finally:
      del self.MAX_TORQUE_SETTING, self.MAX_TORQUE_LOOKUP, self.FM_SPEEDS


class TestRivianLongitudinalSafetyMaxTorque580(TestRivianLongitudinalSafety):
  MAX_TORQUE_SETTING = 580
  MAX_TORQUE_LOOKUP = [9, 25, 27], [580, 295, 275]
  MAX_RATE_UP = 5


class TestRivianStockSafetyEnhancedMadsMaxTorque580(TestRivianStockSafety):
  ENHANCED_MADS = True
  MAX_TORQUE_SETTING = 580
  MAX_TORQUE_LOOKUP = [9, 25, 27], [580, 295, 275]
  MAX_RATE_UP = 5


class TestRivianAngleSafetyMaxTorque580(TestRivianAngleSafety):
  MAX_TORQUE_SETTING = 580
  MAX_TORQUE_LOOKUP = [9, 25, 27], [580, 295, 275]
  MAX_RATE_UP = 5


class TestRivianMaxTorqueGate(unittest.TestCase):
  """FM Pilot: the panda's ceiling for each sunnypilot safety param. 385 unless the flag and a level 1-13 come
  together; each level is its own ceiling; the ramp stays AP's 3 at 385. From FM Pilot fm-dev-sync-a."""

  def _safety(self, param_sp, param=0):
    packer = CANPackerSafety("rivian_primary_actuator")
    safety = libsafety_py.libsafety
    safety.set_current_safety_param_sp(param_sp)
    safety.set_safety_hooks(CarParams.SafetyModel.rivian, param)
    safety.init_tests()
    safety.set_controls_allowed(True)
    return packer, safety

  def _allowed(self, safety, packer, torque, last=None):
    # previous torque just below the value, so only the absolute limit is tested (standstill: low-speed envelope)
    last = torque - 1 if last is None else last
    safety.set_desired_torque_last(last)
    safety.set_rt_torque_last(last)
    safety.set_torque_meas(0, 0)
    return safety.safety_tx_hook(packer.make_can_msg_safety("ACM_lkaHbaCmd", 0, {"ACM_lkaStrToqReq": torque, "ACM_lkaActToi": 1}))

  def _param(self, level, flag=True):
    return (RivianSafetyFlagsSP.HIGH_TORQUE if flag else 0) | (level << RivianSafetyFlagsSP.TORQUE_LEVEL_SHIFT)

  def test_stock_keeps_385(self):
    for param_sp in (0, self._param(0), self._param(5, flag=False), self._param(14), self._param(15),
                     RivianSafetyFlagsSP.ENHANCED_MADS):
      for param in (0, RivianSafetyFlags.ANGLE_CONTROL):
        packer, safety = self._safety(param_sp, param)
        self.assertTrue(self._allowed(safety, packer, 385), param_sp)
        self.assertFalse(self._allowed(safety, packer, 386), param_sp)
        self.assertFalse(self._allowed(safety, packer, -386), param_sp)
        self.assertTrue(self._allowed(safety, packer, 103, last=100), param_sp)
        self.assertFalse(self._allowed(safety, packer, 104, last=100), param_sp)  # AP's ramp

  def test_each_level_is_its_own_ceiling(self):
    for value in range(400, 581, 15):
      level = max_torque_level(value)
      for param in (0, RivianSafetyFlags.ANGLE_CONTROL):
        packer, safety = self._safety(self._param(level), param)
        self.assertTrue(self._allowed(safety, packer, value), value)
        self.assertTrue(self._allowed(safety, packer, -value), value)
        self.assertFalse(self._allowed(safety, packer, value + 1), value)
        self.assertFalse(self._allowed(safety, packer, -value - 1), value)
        self.assertTrue(self._allowed(safety, packer, 105, last=100), value)  # the faster ramp
        self.assertFalse(self._allowed(safety, packer, 106, last=100), value)

  def test_secondary_panda_never_sends_torque(self):
    # the red panda's config (SECONDARY_TX) has no 0x120 at all, whatever the shared param_sp says
    packer, safety = self._safety(self._param(13), RivianSafetyFlags.SECONDARY_TX)
    self.assertFalse(self._allowed(safety, packer, 0))
    self.assertFalse(self._allowed(safety, packer, 100))

  def _set_speed(self, safety, packer, speed):
    for _ in range(8):  # fill every recent speed sample
      self._cnt += 1
      self.assertTrue(safety.safety_rx_hook(packer.make_can_msg_safety("ESP_Status", 0, {
        "ESP_Vehicle_Speed": speed * 3.6, "ESP_Vehicle_Speed_Q": 1, "ESP_Status_Counter": self._cnt % 15})))
      self.assertTrue(safety.safety_rx_hook(packer.make_can_msg_safety("VDM_PropStatus", 0, {
        "VDM_VehicleSpeed": speed * 3.6, "VDM_VehicleSpeedQ": 1, "VDM_PropStatus_Counter": self._cnt % 15})))

  def test_every_level_envelope_across_speeds(self):
    """for 385 and every Max Torque level, at whole m/s from 0 to 40 (where the panda's float math is exact): the
    ceiling is the 3-point envelope [9, 25, 27] -> [cap, 295, 275] at the slowest recent speed minus 1, plus 1, and
    torque may rise 5 per frame only with a level set and every recent speed below 12.5 m/s"""
    self._cnt = 0
    for value in range(385, 581, 15):
      level = max_torque_level(value)
      packer, safety = self._safety(self._param(level) if level >= 1 else 0)
      for speed in range(41):
        self._set_speed(safety, packer, float(speed))
        ceiling = min(value, int(np.interp(speed - 1.0, [9, 25, 27], [value, 295, 275]) + 1.0))
        for sign in (1, -1):
          self.assertTrue(self._allowed(safety, packer, sign * ceiling), (value, speed, sign))
          self.assertFalse(self._allowed(safety, packer, sign * (ceiling + 1)), (value, speed, sign))
        rise = 5 if level >= 1 and speed < 12.5 else 3
        self.assertTrue(self._allowed(safety, packer, 100 + rise, last=100), (value, speed))
        self.assertFalse(self._allowed(safety, packer, 101 + rise, last=100), (value, speed))

  def test_levels_cover_the_slider(self):
    self.assertEqual([385 + 15 * max_torque_level(v) for v in range(385, 581, 15)], list(range(385, 581, 15)))


class TestRivianSecondarySafety(unittest.TestCase):
  """FM Pilot: the dual-intercept harness's red panda (SECONDARY_TX) may send only 0x110/0x100 on its bus 0 (the
  front-object network), with the angle in range, whatever its own state: its stream must match the internal panda's.
  Ported from FM Pilot c6f282951 (714707148)."""

  def setUp(self):
    self.packer = common.CANPackerSafety("rivian_primary_actuator")
    self.safety = libsafety_py.libsafety
    self.safety.set_current_safety_param_sp(0)
    self.safety.set_safety_hooks(CarParams.SafetyModel.rivian, RivianSafetyFlags.SECONDARY_TX)
    self.safety.init_tests()

  def _tx(self, msg):
    return self.safety.safety_tx_hook(msg)

  def _angle(self, angle, enabled, bus=0):
    return self.packer.make_can_msg_safety("ACM_SteeringControl", bus, {"ACM_SteeringAngleRequest": angle, "ACM_EacEnabled": enabled})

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

  def test_no_state_dependent_checks(self):
    # jumps the internal panda would refuse are passed: the copy follows the internal panda, not its own history
    self.safety.set_controls_allowed(False)
    for angle in (0, 400, -400, 3, 499.9, -499.9):
      self.assertTrue(self._tx(self._angle(angle, True)), angle)

  def test_angle_range(self):
    self.assertFalse(self._tx(self._angle(500.1, True)))
    self.assertFalse(self._tx(self._angle(-500.1, False)))
    self.assertFalse(self._tx(self._angle(1600, True)))

  def test_relay_malfunction(self):
    # the stock ACM's 0x110 on the vehicle side means the front-object network isn't cut (e.g. M2 miswired)
    self.safety.set_relay_malfunction(False)
    self.safety.safety_rx_hook(self._angle(0, False))
    self.assertTrue(self.safety.get_relay_malfunction())
    self.assertFalse(self._tx(self._angle(0, False)))

  def test_stock_copies_not_forwarded(self):
    # the stock ACM's 0x110/0x100 from the module side (bus 2) never reach the EPAS side: ours replace them
    for addr in (0x110, 0x100):
      self.assertEqual(-1, self.safety.safety_fwd_hook(2, addr))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x7a0))  # everything else passes through
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x110))

  def test_other_flags_dont_widen_it(self):
    # AP: the internal panda's angle and long flags don't add anything to the red panda's config
    for extra in (RivianSafetyFlags.LONG_CONTROL, RivianSafetyFlags.ANGLE_CONTROL,
                  RivianSafetyFlags.LONG_CONTROL | RivianSafetyFlags.ANGLE_CONTROL):
      with self.subTest(extra=extra):
        self.safety.set_safety_hooks(CarParams.SafetyModel.rivian, RivianSafetyFlags.SECONDARY_TX | extra)
        self.safety.init_tests()
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._tx(self.packer.make_can_msg_safety("ACM_longitudinalRequest", 0, {})))
        self.assertFalse(self._tx(self.packer.make_can_msg_safety("ACM_lkaHbaCmd", 0, {"ACM_lkaStrToqReq": 0, "ACM_lkaActToi": 0})))
        self.assertFalse(self._tx(self.packer.make_can_msg_safety("VDM_AdasSts", 2, {})))
        self.assertTrue(self._tx(self._angle(100, True)))
        self.assertFalse(self._tx(self._angle(500.1, True)))
        self.safety.set_controls_allowed(False)
        self.assertTrue(self._tx(self._angle(-300, True)))

  def test_internal_panda_unchanged(self):
    # without SECONDARY_TX the internal panda keeps AP's rules: with the angle flag a jump with controls off is refused,
    # and without it 0x110 isn't allowed at all
    for param in (RivianSafetyFlags.ANGLE_CONTROL, 0):
      with self.subTest(param=param):
        self.safety.set_safety_hooks(CarParams.SafetyModel.rivian, param)
        self.safety.init_tests()
        self.safety.set_controls_allowed(False)
        self.assertFalse(self._tx(self._angle(100, True)))
    self.safety.set_safety_hooks(CarParams.SafetyModel.rivian, 0)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._angle(0, False)))


class TestRivianIgnition(common.CanIgnitionSafetyTest):
  DBC = "rivian_primary_actuator"
  IGNITION_VALUES = range(4)
  IGNITION_ON_VALUES = {1}  # VDM_EpasPowerMode_Drive_On
  IGNITION_COUNTER_MOD = 15

  def _ignition_msg(self, value, counter=None, bus=0):
    return self.packer.make_can_msg_safety("VDM_OutputSignals", bus,
                                           {"VDM_OutputSigs_Counter": counter, "VDM_EpasPowerMode": value})


if __name__ == "__main__":
  unittest.main()
