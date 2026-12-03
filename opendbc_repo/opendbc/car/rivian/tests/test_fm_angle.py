"""FM Pilot angle steering (fm-dev-sync-a): detection of the dual-intercept harness, the "Enable angle steering" switch,
the copies on both networks, and the real car code against the real panda safety, frame by frame."""
import math
import unittest
from types import SimpleNamespace


from opendbc.car import Bus, structs
from opendbc.car.rivian.carcontroller import CarController, HWP_STATUS_HOLD_FRAMES
from opendbc.car.rivian.interface import CarInterface, angle_harness_present
from opendbc.car.rivian.values import CAR, RivianFlags, RivianSafetyFlags
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.interfaces import _initialize_rivian_angle_steering

GearShifter = structs.CarState.GearShifter
SafetyModel = structs.CarParams.SafetyModel


def _fp(front_object=True, park_assist_on_4=False, gen2=False):
  fp = {i: {} for i in range(8)}
  if not gen2:
    fp[0][0x321] = 7
  if front_object:
    fp[4][0x7a0] = 64  # some front-object traffic
    fp[6][0x7a0] = 64
    fp[5][0x31a] = 8   # park-assist on the tap
  if park_assist_on_4:
    fp[4] = {0x31a: 8, 0x350: 8}
    fp[6] = {0x31a: 8, 0x350: 8}
    fp[5] = {0x7a0: 64}
  return fp


def _cp(**kwargs):
  return CarInterface.get_params(CAR.RIVIAN_R1, _fp(**kwargs), [], alpha_long=False, is_release=False, docs=False)


class TestDetection(unittest.TestCase):
  def test_dual_intercept_harness(self):
    cp = _cp()
    self.assertTrue(cp.flags & RivianFlags.ANGLE_HARNESS)
    self.assertEqual(len(cp.safetyConfigs), 2)
    self.assertEqual(cp.safetyConfigs[0].safetyParam & RivianSafetyFlags.ANGLE_CONTROL, RivianSafetyFlags.ANGLE_CONTROL)
    self.assertEqual(cp.safetyConfigs[1].safetyParam, RivianSafetyFlags.SECONDARY_TX)
    self.assertEqual(cp.steerControlType, structs.CarParams.SteerControlType.torque)
    self.assertTrue(cp.steerAtStandstill)

  def test_no_red_panda_is_torque(self):
    cp = _cp(front_object=False)
    self.assertFalse(cp.flags & RivianFlags.ANGLE_HARNESS)
    self.assertEqual(len(cp.safetyConfigs), 1)
    self.assertEqual(cp.safetyConfigs[0].safetyParam, 0)
    self.assertFalse(cp.steerAtStandstill)

  def test_swapped_m2_is_torque(self):
    # park-assist on the cut pins: the comma can't replace front-object frames
    self.assertFalse(angle_harness_present(_fp(front_object=False, park_assist_on_4=True)))
    cp = _cp(front_object=False, park_assist_on_4=True)
    self.assertFalse(cp.flags & RivianFlags.ANGLE_HARNESS)
    self.assertEqual(len(cp.safetyConfigs), 1)

  def test_with_the_longitudinal_box(self):
    # xnor's long box (0x131a on bus 1) stays: openpilot long and angle steering together, and the switch keeps long
    fp = _fp()
    fp[1][0x131a] = 8
    cp = CarInterface.get_params(CAR.RIVIAN_R1, fp, [], alpha_long=True, is_release=False, docs=False)
    CarInterface.get_params_sp(cp, CAR.RIVIAN_R1, fp, [], alpha_long=True, is_release_sp=False, docs=False)
    self.assertTrue(cp.flags & RivianFlags.ANGLE_HARNESS)
    self.assertTrue(cp.openpilotLongitudinalControl)
    self.assertEqual(cp.safetyConfigs[0].safetyParam, RivianSafetyFlags.ANGLE_CONTROL | RivianSafetyFlags.LONG_CONTROL)
    self.assertEqual(cp.safetyConfigs[1].safetyParam, RivianSafetyFlags.SECONDARY_TX)
    _initialize_rivian_angle_steering(cp, {"RivianEnableAngleSteering": False})
    self.assertEqual(len(cp.safetyConfigs), 1)
    self.assertEqual(cp.safetyConfigs[0].safetyParam, RivianSafetyFlags.LONG_CONTROL)
    self.assertTrue(cp.openpilotLongitudinalControl)

  def test_switch_off_sets_the_harness_aside(self):
    for value, angle in ((True, True), ("1", True), (False, False), ("0", False)):
      cp = _cp()
      _initialize_rivian_angle_steering(cp, {"RivianEnableAngleSteering": value})
      self.assertEqual(bool(cp.flags & RivianFlags.ANGLE_HARNESS), angle, value)
      self.assertEqual(len(cp.safetyConfigs), 2 if angle else 1, value)
      self.assertEqual(bool(cp.safetyConfigs[0].safetyParam & RivianSafetyFlags.ANGLE_CONTROL), angle, value)
      self.assertEqual(cp.steerAtStandstill, angle, value)
    # missing: the default, on
    cp = _cp()
    _initialize_rivian_angle_steering(cp, {})
    self.assertTrue(cp.flags & RivianFlags.ANGLE_HARNESS)


def _cs(v=15.0, angle=0.0, gear=GearShifter.drive, eac_status=1, brake=False, torque=0.0):
  out = structs.CarState()
  out.vEgoRaw = out.vEgo = v
  out.steeringAngleDeg = angle
  out.steeringTorque = torque
  out.steeringPressed = abs(torque) > 1.0
  out.gearShifter = gear
  out.brakePressed = brake
  return SimpleNamespace(
    out=out, eac_status=eac_status, eac_error_code=0, hands_on_level=1, toi_active=True, toi_fault=False,
    acm_lka_hba_cmd={"ACM_hbaSysState": 0, "ACM_hbaLamp": 0, "ACM_hbaOnOffState": 0, "ACM_slifOnOffState": 0},
    sccm_wheel_touch={"SCCM_WheelTouch_Counter": 0, "SCCM_WheelTouch_HandsOn": 0, "SCCM_WheelTouch_CapacitiveValue": 0,
                      "SCCM_WheelTouch_Calibration": 100, "SCCM_WheelTouch_ResistiveValue": 0},
    vdm_adas_status=[], acm_status={"ACM_FeatureStatus": 1, "ACM_FaultStatus": 0, "ACM_FaultSupervisorState": 1, "ACM_Unkown1": 1},
  )


def _cc(lat_active=True, curvature=0.0, torque=0.0):
  cc = structs.CarControl()
  cc.latActive = lat_active
  cc.enabled = lat_active
  cc.actuators.curvature = curvature
  cc.actuators.torque = torque
  return cc.as_reader()


def _frames(can_sends, addr):
  return {bus: dat for a, dat, bus in can_sends if a == addr}


class TestCopies(unittest.TestCase):
  def test_identical_on_both_networks(self):
    cc = CarController({Bus.pt: "rivian_primary_actuator"}, _cp(), structs.CarParamsSP())
    eac_status, on_angle = 1, 0
    for i in range(300):
      lat = 20 <= i < 250
      _, sends = cc.update(_cc(lat, curvature=0.002 * math.sin(i / 30)), structs.CarControlSP(), _cs(eac_status=eac_status), 0)
      eac_status = 2 if (_frames(sends, 0x110)[0][1] >> 4) & 1 else 1
      on_angle += eac_status == 2
      for addr in (0x110, 0x100):
        f = _frames(sends, addr)
        self.assertEqual(set(f), {0, 4}, (i, hex(addr)))
        self.assertEqual(f[0], f[4], (i, hex(addr)))
    self.assertGreater(on_angle, 150)

  def test_front_object_status_keeps_its_own_fields(self):
    # the ACM's front-object ACM_Status has ACM_Unkown1 set where the primary one doesn't (route 0000010e--df3403a37f):
    # each network's copy carries its own stock fields; FeatureStatus and the angle command are the same on both
    cc = CarController({Bus.pt: "rivian_primary_actuator"}, _cp(), structs.CarParamsSP())
    eac_status = 1
    for i in range(60):
      cs = _cs(eac_status=eac_status)
      cs.acm_status = {"ACM_FeatureStatus": 1, "ACM_FaultStatus": 0, "ACM_FaultSupervisorState": 1, "ACM_Unkown1": 0}
      cs.acm_status_fo = {"ACM_FeatureStatus": 1, "ACM_FaultStatus": 0, "ACM_FaultSupervisorState": 1, "ACM_Unkown1": 1}
      _, sends = cc.update(_cc(i >= 10, curvature=0.001), structs.CarControlSP(), cs, 0)
      eac_status = 2 if (_frames(sends, 0x110)[0][1] >> 4) & 1 else 1
      st = _frames(sends, 0x100)
      self.assertEqual((st[0][2] >> 2) & 1, 0)
      self.assertEqual((st[4][2] >> 2) & 1, 1)
      self.assertEqual((st[0][2] >> 5) & 7, (st[4][2] >> 5) & 7)  # FeatureStatus
      self.assertEqual(st[0][1], st[4][1])  # counter
      self.assertEqual(_frames(sends, 0x110)[0], _frames(sends, 0x110)[4])
    self.assertEqual((st[4][2] >> 5) & 7, 2)  # steering on angle by the end

  def test_torque_only_sends_no_copies(self):
    for cp in (_cp(front_object=False), ):
      cc = CarController({Bus.pt: "rivian_primary_actuator"}, cp, structs.CarParamsSP())
      for _ in range(20):
        _, sends = cc.update(_cc(True, torque=0.2), structs.CarControlSP(), _cs(), 0)
        self.assertFalse(_frames(sends, 0x110) or _frames(sends, 0x100))
        self.assertIn(0x120, {a for a, _, _ in sends})

  def test_feature_status_handshake(self):
    # engage: FeatureStatus 2 with EacEnabled in the same frame; disengage: EacEnabled drops first, FeatureStatus a few
    # frames later (as the stock ACM does); otherwise the stock ACM's own value
    cc = CarController({Bus.pt: "rivian_primary_actuator"}, _cp(), structs.CarParamsSP())
    trace = []
    for i in range(80):
      lat = 10 <= i < 50
      _, sends = cc.update(_cc(lat), structs.CarControlSP(), _cs(eac_status=1), 0)
      st, steer = _frames(sends, 0x100)[0], _frames(sends, 0x110)[0]
      trace.append(((st[2] >> 5) & 7, (steer[1] >> 4) & 3, st[3], st[5]))
    feature = [t[0] for t in trace]
    eac = [t[1] for t in trace]
    on = eac.index(1)
    self.assertEqual(feature[on], 2)
    self.assertEqual(feature[on - 1], 1)
    off = on + eac[on:].index(0)
    self.assertEqual(feature[off:off + HWP_STATUS_HOLD_FRAMES], [2] * HWP_STATUS_HOLD_FRAMES)
    self.assertEqual(feature[off + HWP_STATUS_HOLD_FRAMES], 1)

  def test_stock_fault_fields_pass_through(self):
    cc = CarController({Bus.pt: "rivian_primary_actuator"}, _cp(), structs.CarParamsSP())
    cs = _cs()
    cs.acm_status = {"ACM_FeatureStatus": 0, "ACM_FaultStatus": 1, "ACM_FaultSupervisorState": 3, "ACM_Unkown1": 0}
    _, sends = cc.update(_cc(False), structs.CarControlSP(), cs, 0)
    packer = CANPackerSafety("rivian_primary_actuator")
    expect = packer.make_can_msg_safety("ACM_Status", 0, {"ACM_FeatureStatus": 0, "ACM_FaultStatus": 1, "ACM_FaultSupervisorState": 3,
                                                         "ACM_Unkown1": 0, "ACM_Status_Counter": 0})
    self.assertEqual(_frames(sends, 0x100)[0][2:], bytes(expect[0].data[2:8]))

  def test_lateral_only_in_drive(self):
    for gear in (GearShifter.reverse, GearShifter.park, GearShifter.neutral):
      cc = CarController({Bus.pt: "rivian_primary_actuator"}, _cp(), structs.CarParamsSP())
      for _ in range(30):
        _, sends = cc.update(_cc(True, curvature=0.01, torque=0.5), structs.CarControlSP(), _cs(v=1.0, gear=gear), 0)
        self.assertEqual((_frames(sends, 0x110)[0][1] >> 4) & 3, 0, gear)
        lka = [dat for a, dat, b in sends if a == 0x120][0]
        self.assertEqual((lka[3] >> 4) & 1, 0, gear)  # ACM_lkaActToi


class TestBrake(unittest.TestCase):
  def _eac_on_brake(self, alt_exp):
    cp = _cp()
    cp.alternativeExperience = alt_exp
    cc = CarController({Bus.pt: "rivian_primary_actuator"}, cp, structs.CarParamsSP())
    for i in range(30):  # the EPAS is ready at engage, then steers on angle
      _, sends = cc.update(_cc(True, curvature=0.002), structs.CarControlSP(), _cs(eac_status=1 if i == 0 else 2), 0)
    self.assertEqual((_frames(sends, 0x110)[0][1] >> 4) & 3, 1, "on angle before the brake")
    _, sends = cc.update(_cc(True, curvature=0.002), structs.CarControlSP(), _cs(eac_status=2, brake=True), 0)
    return (_frames(sends, 0x110)[0][1] >> 4) & 3

  def test_brake_frame_drops_angle_when_the_panda_would(self):
    from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
    # stock (no MADS) and MADS disengage/pause on brake: the panda revokes lateral on this frame, so do we
    for alt in (0, AE.ENABLE_MADS | AE.MADS_DISENGAGE_LATERAL_ON_BRAKE, AE.ENABLE_MADS | AE.MADS_PAUSE_LATERAL_ON_BRAKE):
      self.assertEqual(self._eac_on_brake(alt), 0, alt)
    # MADS "remain active": the panda keeps lateral, so does the angle channel
    self.assertEqual(self._eac_on_brake(AE.ENABLE_MADS), 1)


class TestCarState(unittest.TestCase):
  def test_hand_on_wheel_is_not_a_fault_on_angle(self):
    from opendbc.can import CANPacker
    from opendbc.car.rivian.carstate import CarState
    from opendbc.car.rivian.values import DBC
    for angle, expect_fault in ((True, False), (False, True)):
      cp = _cp(front_object=angle)
      cs = CarState(cp, structs.CarParamsSP())
      parsers = CarState.get_can_parsers(cp, structs.CarParamsSP())
      packer = CANPacker(DBC[cp.carFingerprint][Bus.pt])
      out = None
      for i in range(10):
        t = int((i + 1) * 1e7)
        msgs = [packer.make_can_msg("EPAS_SystemStatus", 0, {"EPAS_HandsOnLevel": 2, "EPAS_SystemStatus_Counter": i % 15}),
                packer.make_can_msg("EPAS_AdasStatus", 0, {"EPAS_EacStatus": 2})]
        for p in parsers.values():
          p.update([(t, msgs)])
        out, _ = cs.update(parsers)
      self.assertEqual(out.steerFaultTemporary, expect_fault, angle)


class TestFrontObjectStatus(unittest.TestCase):
  def _run(self, cp, frames):
    from opendbc.can import CANPacker
    from opendbc.car.rivian.carstate import CarState
    from opendbc.car.rivian.values import DBC
    cs = CarState(cp, structs.CarParamsSP())
    parsers = CarState.get_can_parsers(cp, structs.CarParamsSP())
    packer = CANPacker(DBC[cp.carFingerprint][Bus.pt])
    outs = []
    for i, with_fo in enumerate(frames):
      t = int((i + 1) * 1e7)
      msgs = [packer.make_can_msg("ACM_Status", 2, {"ACM_Unkown1": 0, "ACM_Status_Counter": i % 15})]
      if with_fo:
        msgs.append(packer.make_can_msg("ACM_Status", 6, {"ACM_Unkown1": 1, "ACM_Status_Counter": i % 15}))
      for p in parsers.values():
        p.update([(t, msgs)])
      cs.update(parsers)
      outs.append((cs.acm_status_fo, all(p.can_valid for p in parsers.values() if p.bus == 6)))
    return parsers, outs

  def test_read_when_fresh_never_invalid(self):
    parsers, outs = self._run(_cp(), [True] * 5 + [False] * 10)
    self.assertEqual(outs[4][0]["ACM_Unkown1"], 1)
    self.assertIsNone(outs[-1][0])  # stale after 50 ms without it
    self.assertTrue(all(valid for _, valid in outs))  # never makes CAN invalid
    self.assertTrue(any(p.bus == 6 for p in parsers.values()))

  def test_keeps_the_long_kit_parser(self):
    # with xnor's long box (0x131a) sunnypilot adds its park-assist parser under Bus.alt: both must be there
    from opendbc.car.rivian.carstate import CarState
    from opendbc.sunnypilot.car.rivian.values import RivianFlagsSP
    cp_sp = structs.CarParamsSP()
    cp_sp.flags |= RivianFlagsSP.LONGITUDINAL_HARNESS_UPGRADE.value
    parsers = CarState.get_can_parsers(_cp(), cp_sp)
    self.assertEqual(parsers[Bus.alt].bus, 1)
    self.assertEqual(sorted(p.bus for p in parsers.values() if p.bus in (1, 6)), [1, 1, 6])

  def test_not_parsed_without_the_harness(self):
    parsers, outs = self._run(_cp(front_object=False), [True] * 3)
    self.assertFalse(any(p.bus == 6 for p in parsers.values()))
    self.assertIsNone(outs[-1][0])


def epas_status(prev, sends):
  """The EPAS's EacStatus after these frames: on angle (2) the frame after EacEnabled, but it only enters angle from
  ready (1) with the TOI torque request low (route 00000123--3f6a43346e, Dec 3: 96 of 97 rises with TOI high refused,
  37 of 37 with it low accepted); once on angle it stays while EacEnabled is sent."""
  enabled = toi = False
  for addr, dat, bus in sends:
    if bus == 0 and addr == 0x110:
      enabled = bool((dat[1] >> 4) & 1)
    elif bus == 0 and addr == 0x120:
      toi = bool((dat[3] >> 4) & 1)
  if not enabled:
    return 1
  return 2 if prev == 2 or not toi else 1


class HandsFreeWheel:
  """the steering wheel on the torsion bar, hands off: what the bar reads when the servo moves the column (the same
  physics as the controller's observer, from EVPilot), so the controller sees what a real truck reports"""

  def __init__(self):
    self.wheel = None
    self.rate = 0.0
    self.col_last = 0.0

  def torque(self, column_deg):
    from opendbc.car.rivian import ext_controller as ec
    col = math.radians(column_deg)
    if self.wheel is None:
      self.wheel = self.col_last = col
    h = 0.01 / ec.OBS_SUBSTEPS
    for i in range(ec.OBS_SUBSTEPS):
      c = self.col_last + (col - self.col_last) * (i + 1) / ec.OBS_SUBSTEPS
      bar = ec.OBS_STIFFNESS * (self.wheel - c)
      acc = (-bar - ec.OBS_DAMPING * self.rate - ec.OBS_FRICTION * math.tanh(self.rate / 0.0066)) / ec.OBS_INERTIA
      self.rate += acc * h
      self.wheel += self.rate * h
    self.col_last = col
    return ec.OBS_STIFFNESS * (self.wheel - col)


class TestAgainstPandaSafety(unittest.TestCase):
  """The real controller, with the wheel following its command, through the internal panda's angle checks: no 0x110 is
  ever refused (a refused frame is a counter gap on the bus, which faults the EPAS), across speeds, curves, steps in the
  model's request, engage and disengage. Then the bus-4 copies through the red panda's mirror config."""

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.packer = CANPackerSafety("rivian_primary_actuator")

  def _rx_state(self, v, angle):
    for msg in (self.packer.make_can_msg_safety("ESP_Status", 0, {"ESP_Vehicle_Speed": v * 3.6, "ESP_Vehicle_Speed_Q": 1,
                                                                  "ESP_Status_Counter": self.cnt % 15}),
                self.packer.make_can_msg_safety("VDM_PropStatus", 0, {"VDM_VehicleSpeed": v * 3.6, "VDM_VehicleSpeedQ": 1,
                                                                      "VDM_PropStatus_Counter": self.cnt % 15}),
                self.packer.make_can_msg_safety("EPAS_AdasStatus", 0, {"EPAS_InternalSas": angle})):
      self.safety.safety_rx_hook(msg)
    self.cnt += 1

  def _run(self, v, curvature_at, frames=1500, engage=(50, 1300)):
    self.safety.set_safety_hooks(SafetyModel.rivian, RivianSafetyFlags.ANGLE_CONTROL)
    self.safety.init_tests()
    self.cnt = 0
    cc = CarController({Bus.pt: "rivian_primary_actuator"}, _cp(), structs.CarParamsSP())
    angle = 0.0
    copies = []
    refused = []
    on_angle = 0
    eac_status = 1  # EPAS model: ready, steering on angle (2) the frame after EacEnabled is sent
    bar = HandsFreeWheel()
    for i in range(frames):
      self.safety.set_timer(int(1e6) + i * 10000)
      lat = engage[0] <= i < engage[1]
      self.safety.set_controls_allowed(lat)
      self._rx_state(v, angle)
      cs = _cs(v=v, angle=angle, eac_status=eac_status)
      cs.out.steeringTorque = bar.torque(angle)
      _, sends = cc.update(_cc(lat, curvature=curvature_at(i)), structs.CarControlSP(), cs, 0)
      eac_status = epas_status(eac_status, sends)
      on_angle += eac_status == 2
      for addr, dat, bus in sends:
        if addr == 0x110 and bus == 0:
          if not self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)):
            refused.append(i)
        if addr in (0x110, 0x100) and bus == 4:
          copies.append((addr, dat))
      # the wheel follows the angle command with a lag, or is left where it is when not steering
      angle += (cc.erc.apply_angle_last - angle) * 0.3 if lat else 0.0
    self.assertEqual(refused, [], f"refused frames at {v} m/s")
    self.assertGreater(on_angle, (engage[1] - engage[0]) // 2, "mostly steered on angle")

    self.safety.set_safety_hooks(SafetyModel.rivian, RivianSafetyFlags.SECONDARY_TX)
    self.safety.init_tests()
    self.safety.set_controls_allowed(False)
    for addr, dat in copies:
      self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, 0, dat)))
    return cc

  def test_curves_and_steps(self):
    profiles = {
      "sweep": lambda i: 0.02 * math.sin(i / 120),
      "steps": lambda i: (0.03 if (i // 200) % 2 else -0.03),
      "zero": lambda i: 0.0,
      "tight": lambda i: 0.15 if i > 300 else 0.0,
    }
    for v in (1.0, 3.0, 8.0, 15.0, 25.0, 35.0):
      for name, prof in profiles.items():
        with self.subTest(v=v, profile=name):
          self._run(v, prof)

  def test_reengage(self):
    for v in (5.0, 20.0):
      with self.subTest(v=v):
        self._run(v, lambda i: 0.01, frames=900, engage=(100, 400))


if __name__ == "__main__":
  unittest.main()


class TestDriverOverride(unittest.TestCase):
  """FM Pilot: hand over at a firm push even when the touch sensor doesn't see the hands, and don't push back against
  the driver right after (route 00000110--776324fe5b: released only at 3.5-5 Nm, then torque ramped up against him)."""

  def _cs(self, torque, eac_status=2):
    out = structs.CarState()
    out.vEgoRaw = out.vEgo = 6.0
    out.steeringTorque = torque
    out.steeringPressed = abs(torque) > 1.0
    out.gearShifter = GearShifter.drive
    return SimpleNamespace(out=out, eac_status=eac_status, eac_error_code=0, hands_on_level=1, toi_active=True, toi_fault=False,
                           sccm_wheel_touch={"SCCM_WheelTouch_CapacitiveValue": 0, "SCCM_WheelTouch_Calibration": 100})

  def _erc(self):
    from opendbc.car.rivian.ext_controller import ExternalController
    erc = ExternalController(_cp())
    act = SimpleNamespace(curvature=0.0, torque=0.0)
    erc.update(self._cs(0.0, eac_status=1), True, act)  # engage: the EPAS is ready, then steers on angle
    for _ in range(20):
      erc.update(self._cs(0.0), True, act)
    self.assertTrue(erc.angle_active)
    return erc

  def test_firm_push_hands_over_without_touch(self):
    from opendbc.car.rivian.ext_controller import OVERRIDE_FRAMES
    erc = self._erc()
    act = SimpleNamespace(curvature=0.0, torque=0.0)
    for _ in range(OVERRIDE_FRAMES + 1):
      erc.update(self._cs(-2.2), True, act)
    self.assertTrue(erc.torque_active)
    self.assertFalse(erc.angle_active)

  def test_resting_hand_stays_on_angle(self):
    erc = self._erc()
    act = SimpleNamespace(curvature=0.0, torque=0.0)
    for _ in range(200):
      erc.update(self._cs(-0.9), True, act)
    self.assertTrue(erc.angle_active)

  def test_no_push_back_while_steering_then_ramps(self):
    from opendbc.car.rivian.ext_controller import YIELD_OPPOSE_MAX, YIELD_RAMP_FRAMES
    from opendbc.car.rivian.values import CarControllerParams as CCP
    erc = self._erc()
    pull_back = SimpleNamespace(curvature=0.0, torque=1.0)  # the controller wants full torque left; the driver pushes right
    sent = []
    for _ in range(60):
      erc.update(self._cs(-3.0), True, pull_back)
      sent.append(erc.torque_cmd)
    self.assertTrue(erc.torque_active)
    self.assertLessEqual(max(sent), YIELD_OPPOSE_MAX)
    for _ in range(YIELD_RAMP_FRAMES + 120):  # the driver lets go: assist comes back
      erc.update(self._cs(0.0), True, pull_back)
      sent.append(erc.torque_cmd)
    self.assertFalse(erc.yielding)
    self.assertGreater(sent[-1], 200)
    steps = [b - a for a, b in zip(sent, sent[1:], strict=False) if a and b]  # blips (0) aside
    self.assertLessEqual(max(steps), CCP.STEER_DELTA_UP)
    self.assertGreaterEqual(min(steps), -CCP.STEER_DELTA_DOWN)

  def test_assist_with_the_driver_is_not_limited(self):
    from opendbc.car.rivian.ext_controller import YIELD_OPPOSE_MAX
    erc = self._erc()
    with_driver = SimpleNamespace(curvature=0.0, torque=-1.0)  # same direction as the push
    for _ in range(80):
      erc.update(self._cs(-3.0), True, with_driver)
    self.assertLess(erc.torque_cmd, -YIELD_OPPOSE_MAX)


class TestObserverAndHandback(TestDriverOverride):
  """EVPilot's torsion-bar observer and handback guards (adbd5d2b, Lukas Lotkolben, MIT) on FM's angle controller."""

  def test_fast_servo_move_is_not_a_hand(self):
    import math
    from opendbc.car.rivian import ext_controller as ec
    erc = self._erc()
    act = SimpleNamespace(curvature=0.0, torque=0.0)
    # a hands-free wheel on the torsion bar, the column swung by the servo at ~300 deg/s: the bar reads the wheel's
    # inertia (the same model as the observer, simulated separately)
    wheel, rate, col_last, raw_peak = 0.0, 0.0, 0.0, 0.0
    for k in range(40):
      col = math.radians(min(k * 3.0, 60.0))
      h = 0.01 / ec.OBS_SUBSTEPS
      for i in range(ec.OBS_SUBSTEPS):
        c = col_last + (col - col_last) * (i + 1) / ec.OBS_SUBSTEPS
        bar = ec.OBS_STIFFNESS * (wheel - c)
        acc = (-bar - ec.OBS_DAMPING * rate - ec.OBS_FRICTION * math.tanh(rate / 0.0066)) / ec.OBS_INERTIA
        rate += acc * h
        wheel += rate * h
      col_last = col
      measured = ec.OBS_STIFFNESS * (wheel - col)
      raw_peak = max(raw_peak, abs(measured))
      cs = self._cs(measured)
      cs.out.steeringAngleDeg = math.degrees(col)
      cs.out.steeringPressed = False
      erc.update(cs, True, act)
      self.assertLess(abs(erc.driver_torque), 0.2)
    self.assertGreater(raw_peak, ec.OVERRIDE_TORQUE_NM)  # the raw bar torque alone would have looked like a push
    self.assertFalse(erc.firm_push)
    self.assertTrue(erc.angle_active)

  def _push_then_release(self, wheel_angle):
    import math
    erc = self._erc()
    # the target is where the wheel is, so only the hands-off and mid-turn rules decide
    curvature = -erc.VM_cmd.calc_curvature(math.radians(wheel_angle), 6.0, 0.0)
    act = SimpleNamespace(curvature=curvature, torque=0.0)
    for _ in range(20):
      erc.update(self._cs(-3.0), True, act)
    self.assertTrue(erc.torque_active)
    frames_to_angle = None
    for k in range(300):
      cs = self._cs(0.0, eac_status=1)
      cs.out.steeringAngleDeg = wheel_angle
      erc.update(cs, True, act)
      if not erc.torque_active and frames_to_angle is None:
        frames_to_angle = k
    return frames_to_angle

  def test_back_to_angle_only_after_hands_off(self):
    from opendbc.car.rivian.ext_controller import HANDS_OFF_EXIT_FRAMES
    k = self._push_then_release(0.0)
    self.assertIsNotNone(k)
    self.assertGreaterEqual(k, HANDS_OFF_EXIT_FRAMES - 1)

  def test_no_handback_mid_turn(self):
    self.assertIsNone(self._push_then_release(40.0))
    self.assertIsNotNone(self._push_then_release(20.0))


class TestGiveAndYank(TestDriverOverride):
  """FM Pilot: the angle command gives toward a push instead of holding rigidly; a quick yank hands over at once."""

  def test_wheel_follows_a_push_and_returns(self):
    from opendbc.car.rivian.ext_controller import GIVE_RETURN_RATE
    erc = self._erc()
    act = SimpleNamespace(curvature=0.0, torque=0.0)
    for _ in range(100):  # 1 s of a 1.5 Nm push left: under the override, over a resting hand
      erc.update(self._cs(1.5), True, act)
    self.assertTrue(erc.angle_active)
    self.assertGreater(erc.apply_angle_last, 10.0)  # the command went with the hand
    given = erc.apply_angle_last
    for _ in range(100):  # let go: back toward the path, gently
      erc.update(self._cs(0.0), True, act)
    self.assertTrue(erc.angle_active)
    self.assertAlmostEqual(given - erc.apply_angle_last, min(given, GIVE_RETURN_RATE), delta=1.0)

  def test_resting_hand_doesnt_move_it(self):
    erc = self._erc()
    act = SimpleNamespace(curvature=0.0, torque=0.0)
    for _ in range(200):
      erc.update(self._cs(0.6), True, act)
    self.assertAlmostEqual(erc.apply_angle_last, 0.0, delta=0.05)

  def test_quick_yank_hands_over_at_once(self):
    erc = self._erc()
    act = SimpleNamespace(curvature=0.0, torque=0.0)
    erc.update(self._cs(-3.5), True, act)
    erc.update(self._cs(-5.0), True, act)
    self.assertTrue(erc.torque_active)

  def test_yield_follows_the_push_direction(self):
    erc = self._erc()
    pull = SimpleNamespace(curvature=0.0, torque=1.0)
    for _ in range(10):
      erc.update(self._cs(-3.0), True, pull)  # take over pushing right: torque left is held back
    self.assertTrue(erc.torque_active)
    for _ in range(60):
      erc.update(self._cs(1.2), True, SimpleNamespace(curvature=0.0, torque=-1.0))  # now pushing left: torque right held back
    self.assertGreaterEqual(erc.torque_cmd, -30)
