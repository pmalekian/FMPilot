"""FM Pilot (Dec 2026): Smooth Return to Angle (FM_AngleSmoothReturn) and Push Into the Turn Stays on Angle
(FM_AnglePushIntoTurn) in the angle controller (ext_controller.py), both off by default.

The controller alone, then the real CarController through the internal panda's angle checks with a driver pushing and
letting go mid-turn: no 0x110 refused, the command bumpless and inside its rate limits."""
import math
import unittest
from types import SimpleNamespace

from opendbc.car import Bus, structs
from opendbc.car.rivian import ext_controller as ec
from opendbc.car.rivian.ext_controller import ExternalController
from opendbc.car.rivian.tests.test_fm_angle import HandsFreeWheel, _cc, _cp, _cs, CarController, libsafety_py, \
  CANPackerSafety, SafetyModel, RivianSafetyFlags, epas_status

GearShifter = structs.CarState.GearShifter


def cs(torque=0.0, angle=0.0, v=4.0, eac_status=2, left=False, right=False, rate=0.0):
  out = structs.CarState()
  out.vEgoRaw = out.vEgo = v
  out.steeringTorque = torque
  out.steeringPressed = abs(torque) > 1.0
  out.steeringAngleDeg = angle
  out.steeringRateDeg = rate
  out.leftBlinker, out.rightBlinker = left, right
  out.gearShifter = GearShifter.drive
  return SimpleNamespace(out=out, eac_status=eac_status, eac_error_code=0, hands_on_level=1, toi_active=True, toi_fault=False,
                         sccm_wheel_touch={"SCCM_WheelTouch_CapacitiveValue": 0, "SCCM_WheelTouch_Calibration": 100})


def curvature_for(erc, angle, v):
  """the request (right-positive curvature) whose angle is `angle` (left-positive) at speed v"""
  return -erc.VM_cmd.calc_curvature(math.radians(angle), v, 0.0)


def engaged(smooth=False, push=False, v=4.0):
  erc = ExternalController(_cp())
  erc.smooth_return, erc.push_into_turn = smooth, push
  act = SimpleNamespace(curvature=0.0, torque=0.0)
  erc.update(cs(eac_status=1, v=v), True, act)
  for _ in range(20):
    erc.update(cs(v=v), True, act)
  assert erc.angle_active
  return erc


class TestDefaults(unittest.TestCase):
  def test_off_by_default(self):
    import re
    from pathlib import Path
    erc = ExternalController(_cp())
    self.assertFalse(erc.smooth_return)
    self.assertFalse(erc.push_into_turn)
    keys = (Path(__file__).resolve().parents[5] / "openpilot" / "common" / "params_keys.h").read_text()
    self.assertFalse(erc.curb_guard)
    for k in ("FM_AngleSmoothReturn", "FM_AnglePushIntoTurn", "FM_AngleCurbGuard"):
      self.assertRegex(keys, rf'"{re.escape(k)}", {{PERSISTENT \| BACKUP, BOOL, "0"}}')


class TestSmoothReturn(unittest.TestCase):
  def _to_torque_mid_turn(self, erc, wheel, path, v=4.0):
    """the driver pushes the wheel to `wheel` deg while the path asks for `path` deg, then lets go"""
    act = SimpleNamespace(curvature=curvature_for(erc, path, v), torque=0.3 * math.copysign(1, path))
    for _ in range(20):
      erc.update(cs(torque=3.0 * math.copysign(1, wheel), angle=wheel, v=v), True, act)
    self.assertTrue(erc.torque_active)
    return act

  def test_mid_turn_handback_only_with_the_option(self):
    for smooth, expect in ((False, False), (True, True)):
      erc = engaged(smooth=smooth)
      act = self._to_torque_mid_turn(erc, 120.0, 100.0)
      back = False
      for _ in range(300):
        erc.update(cs(angle=120.0, eac_status=1), True, act)
        back = back or not erc.torque_active
      self.assertEqual(back, expect, f"smooth={smooth}")

  def test_not_after_hands_off_long_enough(self):
    erc = engaged(smooth=True)
    act = self._to_torque_mid_turn(erc, 120.0, 100.0)
    for k in range(ec.HANDS_OFF_EXIT_FRAMES - 2):
      erc.update(cs(angle=120.0, eac_status=1), True, act)
      self.assertTrue(erc.torque_active, k)

  def test_bumpless_and_gentle(self):
    """wheel at 150 deg, path at 90 deg: the command starts at the wheel and closes the 60 deg at RETURN_RATE"""
    erc = engaged(smooth=True)
    act = self._to_torque_mid_turn(erc, 150.0, 90.0)
    wheel, cmds = 150.0, []
    for _ in range(400):
      erc.update(cs(angle=wheel, eac_status=2 if erc.angle_active else 1), True, act)
      if erc.angle_active:
        cmds.append(erc.apply_angle_last)
        wheel = erc.apply_angle_last
    self.assertTrue(cmds, "back on angle")
    self.assertAlmostEqual(cmds[0], 150.0, delta=ec.RETURN_RATE * 0.01 + 0.05)  # from where the wheel was
    steps = [abs(b - a) for a, b in zip(cmds, cmds[1:], strict=False)]
    self.assertLessEqual(max(steps), ec.RETURN_RATE * 0.01 + 1e-6)
    self.assertAlmostEqual(cmds[-1], 90.0, delta=1.0)  # caught up with the path
    self.assertFalse(erc.returning)

  def test_follows_the_path_while_closing(self):
    """the path itself keeps turning in: the command moves with it plus the gentle close"""
    v = 4.0
    erc = engaged(smooth=True, v=v)
    act = self._to_torque_mid_turn(erc, 100.0, 60.0, v=v)
    path, cmds = 60.0, []
    for _ in range(300):
      path = min(path + 0.5, 200.0)  # 50 deg/s turn-in
      act.curvature = curvature_for(erc, path, v)
      erc.update(cs(angle=cmds[-1] if cmds else 100.0, eac_status=2 if erc.angle_active else 1, v=v), True, act)
      if erc.angle_active:
        cmds.append(erc.apply_angle_last)
    steps = [b - a for a, b in zip(cmds, cmds[1:], strict=False)]
    self.assertLessEqual(max(abs(x) for x in steps), 0.5 + ec.RETURN_RATE * 0.01 + 1e-6)
    self.assertAlmostEqual(cmds[-1], 200.0, delta=1.0)

  def _handback(self, erc, act, wheel=120.0):
    for _ in range(300):
      erc.update(cs(angle=wheel, eac_status=1), True, act)
      if not erc.torque_active:
        return True
    return False

  def test_torque_released_in_the_handback_frame(self):
    """the EPAS only enters angle with the TOI request low (Dec 3), so the return drops it in the same frame"""
    erc = engaged(smooth=True)
    act = self._to_torque_mid_turn(erc, 120.0, 100.0)
    self.assertTrue(self._handback(erc, act))
    self.assertTrue(erc.angle_active)
    self.assertFalse(erc.toi_act_cmd)
    self.assertEqual(erc.torque_cmd, 0)

  def test_refused_returns_back_off_then_stock_rule(self):
    """an EPAS that never takes angle: a retry only after RETURN_RETRY_FRAMES, and after RETURN_MAX_FAILS none mid-turn
    (on Dec 3 it retried every 0.65 s, 88 times in a minute)"""
    erc = engaged(smooth=True)
    act = self._to_torque_mid_turn(erc, 120.0, 100.0)
    tries, was_torque = 0, True
    for _ in range(2000):  # 20 s, wheel at 120 deg, EPAS stuck at ready
      erc.update(cs(angle=120.0, eac_status=1), True, act)
      tries += was_torque and not erc.torque_active
      was_torque = erc.torque_active
    self.assertEqual(tries, ec.RETURN_MAX_FAILS)
    self.assertTrue(erc.torque_active)

  def test_a_return_that_takes_clears_the_failures(self):
    erc = engaged(smooth=True)
    act = self._to_torque_mid_turn(erc, 120.0, 100.0)
    self.assertTrue(self._handback(erc, act))
    for _ in range(ec.EAC_RECOVER_FRAMES + 1):  # refused once
      erc.update(cs(angle=120.0, eac_status=1), True, act)
    self.assertTrue(erc.torque_active)
    self.assertEqual(erc.return_fails, 1)
    for _ in range(ec.RETURN_RETRY_FRAMES + 200):  # the next try takes
      erc.update(cs(angle=120.0, eac_status=2 if erc.angle_active else 1), True, act)
    self.assertTrue(erc.angle_active)
    self.assertEqual(erc.return_fails, 0)

  def test_big_gap_or_tight_for_the_speed_stays_on_torque(self):
    erc = engaged(smooth=True)
    act = self._to_torque_mid_turn(erc, 200.0, 100.0)  # 100 deg off the path
    for _ in range(300):
      erc.update(cs(angle=200.0, eac_status=1), True, act)
    self.assertTrue(erc.torque_active)
    erc = engaged(smooth=True, v=12.0)  # 27 mph: 120 deg is past the EPAS envelope there
    act = self._to_torque_mid_turn(erc, 100.0, 90.0, v=12.0)
    for _ in range(300):
      erc.update(cs(angle=100.0, eac_status=1, v=12.0), True, act)
    self.assertTrue(erc.torque_active)


class TestPushIntoTurn(unittest.TestCase):
  def test_push_with_the_blinker_stays_on_angle_and_moves_the_wheel(self):
    erc = engaged(push=True)
    act = SimpleNamespace(curvature=0.0, torque=0.0)  # openpilot still asking straight (the Dec 2 case)
    for _ in range(150):
      erc.update(cs(torque=2.5, left=True), True, act)
    self.assertTrue(erc.angle_active)
    self.assertFalse(erc.torque_active)
    self.assertGreater(erc.apply_angle_last, ec.GIVE_MAX_DEG + 20)  # further than a plain give

  def test_without_the_option_hands_over(self):
    erc = engaged(push=False)
    act = SimpleNamespace(curvature=0.0, torque=0.0)
    for _ in range(20):
      erc.update(cs(torque=2.5, left=True), True, act)
    self.assertTrue(erc.torque_active)

  def test_push_against_the_turn_hands_over(self):
    erc = engaged(push=True)
    act = SimpleNamespace(curvature=0.0, torque=0.0)
    for _ in range(20):
      erc.update(cs(torque=-2.5, left=True), True, act)
    self.assertTrue(erc.torque_active)

  def test_firm_push_or_yank_into_the_turn_hands_over(self):
    erc = engaged(push=True)
    act = SimpleNamespace(curvature=0.0, torque=0.0)
    for _ in range(ec.INTO_TURN_ESCAPE_FRAMES - 1):
      erc.update(cs(torque=3.6, left=True), True, act)
    self.assertFalse(erc.torque_active)
    erc.update(cs(torque=3.6, left=True), True, act)
    erc.update(cs(torque=3.6, left=True), True, act)
    self.assertTrue(erc.torque_active)
    erc = engaged(push=True)
    erc.update(cs(torque=5.5, left=True), True, act)
    erc.update(cs(torque=5.5, left=True), True, act)
    self.assertTrue(erc.torque_active)

  def test_no_blinker_and_no_turn_hands_over(self):
    erc = engaged(push=True)
    act = SimpleNamespace(curvature=0.0, torque=0.0)
    for _ in range(20):
      erc.update(cs(torque=2.5), True, act)
    self.assertTrue(erc.torque_active)

  def test_no_blinker_into_the_curve_it_is_taking(self):
    v = 4.0
    erc = engaged(push=True, v=v)
    act = SimpleNamespace(curvature=curvature_for(erc, -60.0, v), torque=0.0)  # turning right
    for _ in range(100):
      erc.update(cs(v=v), True, act)
    for _ in range(50):
      erc.update(cs(torque=-2.5, v=v), True, act)  # pushing right, further into it
    self.assertTrue(erc.angle_active)
    self.assertLess(erc.apply_angle_last, -70.0)

  def test_blinker_cancelled_the_wheel_still_turned(self):
    act = SimpleNamespace(curvature=0.0, torque=0.0)

    def turned():
      erc = engaged(push=True)
      for k in range(60):  # the wheel winds to 60 deg right over 0.6 s (no hands), then rests there
        erc.update(cs(angle=-float(k)), True, act)
      for _ in range(100):
        erc.update(cs(angle=-60.0), True, act)
      self.assertTrue(erc.angle_active)
      return erc

    erc = turned()
    for _ in range(50):
      erc.update(cs(torque=-2.5, angle=-60.0), True, act)  # pushing further right, no blinker
    self.assertTrue(erc.angle_active)
    erc = turned()
    for _ in range(50):
      erc.update(cs(torque=2.5, angle=-60.0), True, act)  # pushing back toward center: against the turn
    self.assertTrue(erc.torque_active)

  def test_wheel_stays_while_the_path_catches_up_then_follows_it(self):
    v = 4.0
    erc = engaged(push=True, v=v)
    act = SimpleNamespace(curvature=0.0, torque=0.0)
    for _ in range(100):
      erc.update(cs(torque=2.5, left=True, v=v), True, act)
    held = erc.apply_angle_last
    self.assertGreater(held, 60.0)
    # let go: the path starts turning in at 40 deg/s from 0
    path, cmds = 0.0, []
    for _ in range(int(held / 0.4) + 150):
      path += 0.4
      act.curvature = curvature_for(erc, path, v)
      erc.update(cs(left=True, v=v), True, act)
      cmds.append(erc.apply_angle_last)
    self.assertTrue(erc.angle_active)
    first = cmds[:int(held / 0.4) // 2]
    self.assertGreater(min(first), held - 15.0)  # barely eased back while the path was still below it
    self.assertAlmostEqual(cmds[-1], path, delta=1.0)  # then on the path, the added angle gone
    self.assertAlmostEqual(erc.give_offset, 0.0, delta=0.5)


class TestAgainstPandaSafetyWithPushes(unittest.TestCase):
  """The real CarController, both options on, through the internal panda's angle checks: a turn in which the driver
  pushes (into it, then against it to hand over), lets go mid-turn, and the controller comes back to angle. No 0x110
  refused, and the wheel command never jumps."""

  def _rx(self, v, angle):
    for msg in (self.packer.make_can_msg_safety("ESP_Status", 0, {"ESP_Vehicle_Speed": v * 3.6, "ESP_Vehicle_Speed_Q": 1,
                                                                  "ESP_Status_Counter": self.cnt % 15}),
                self.packer.make_can_msg_safety("VDM_PropStatus", 0, {"VDM_VehicleSpeed": v * 3.6, "VDM_VehicleSpeedQ": 1,
                                                                      "VDM_PropStatus_Counter": self.cnt % 15}),
                self.packer.make_can_msg_safety("EPAS_AdasStatus", 0, {"EPAS_InternalSas": angle})):
      self.safety.safety_rx_hook(msg)
    self.cnt += 1

  def _run(self, v, push_at, path_at, frames=1600, turn_in=False, smooth_steps=False, speed_at=None, accel_at=None):
    self.safety = libsafety_py.libsafety
    self.packer = CANPackerSafety("rivian_primary_actuator")
    self.safety.set_safety_hooks(SafetyModel.rivian, RivianSafetyFlags.ANGLE_CONTROL)
    self.safety.init_tests()
    self.cnt = 0
    cc = CarController({Bus.pt: "rivian_primary_actuator"}, _cp(), structs.CarParamsSP())
    cc._params = None  # no device params: the options are set directly
    cc.erc.smooth_return = cc.erc.push_into_turn = True
    cc.erc.smooth_turn_in = turn_in
    cc.erc.smooth_steps = smooth_steps
    angle, eac_status, bar = 0.0, 1, HandsFreeWheel()
    v0 = v
    refused, cmds, modes, racks = [], [], [], []
    for i in range(frames):
      v = speed_at(i) if speed_at is not None else v0
      self.safety.set_timer(int(1e6) + i * 10000)
      self.safety.set_controls_allowed(True)
      self._rx(v, angle)
      s = _cs(v=v, angle=angle, eac_status=eac_status)
      if accel_at is not None:
        s.out.aEgo = accel_at(i)
      push = push_at(i)
      s.out.steeringTorque = bar.torque(angle) + push
      s.out.steeringPressed = abs(push) > 1.0
      s.out.leftBlinker = 200 <= i < 1000
      curv = -cc.erc.VM_cmd.calc_curvature(math.radians(path_at(i)), v, 0.0)
      _, sends = cc.update(_cc(True, curvature=curv, torque=0.2 if path_at(i) > 0 else 0.0), structs.CarControlSP(), s, 0)
      eac_status = epas_status(eac_status, sends)
      racks.append(eac_status == 2)
      for addr, dat, bus in sends:
        if addr == 0x110 and bus == 0:
          if not self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)):
            refused.append(i)
      modes.append(cc.erc.angle_active)
      if cc.erc.angle_active:
        cmds.append((i, cc.erc.apply_angle_last))
        angle += (cc.erc.apply_angle_last - angle) * 0.3
      else:
        angle += push * 4.0 * 0.01 * 10  # the driver turns the wheel ~40 deg/s per Nm while on torque
    self.assertEqual(refused, [], f"refused frames at {v} m/s")
    return cmds, modes, racks

  def test_push_in_release_push_against_release(self):
    def push_at(i):
      if 250 <= i < 400:
        return 2.5   # into the turn (left, with the blinker): stays on angle
      if 700 <= i < 760:
        return -3.0  # against it: hands over
      return 0.0

    def path_at(i):
      return 0.0 if i < 350 else min((i - 350) * 0.6, 150.0) if i < 900 else max(150.0 - (i - 900) * 0.6, 0.0)

    for v in (2.0, 4.0, 6.0):
      with self.subTest(v=v):
        cmds, modes, racks = self._run(v, push_at, path_at)
        self.assertTrue(all(modes[260:400]), "a push into the turn stays on angle")
        self.assertFalse(all(modes[700:900]), "a push against hands over")
        self.assertTrue(any(modes[800:1100]), "comes back to angle mid-turn")
        self.assertGreater(sum(racks[800:1100]), 100, "and the EPAS takes it (it refuses angle under a TOI request)")
        steps = [abs(b - a) for (i0, a), (i1, b) in zip(cmds, cmds[1:], strict=False) if i1 == i0 + 1]
        self.assertLess(max(steps), 6.0)


class TestCurbGuard(unittest.TestCase):
  """FM_AngleCurbGuard (off by default): the inside front ultrasonics within 0.5 m in a slow turn stop the angle
  command from turning further in."""

  def test_parsed_from_the_park_assist_tap(self):
    """All 12 sensors from the park-assist tap (bus 5), Frankie's Dec 3 map: 0x639 FDS/FDC/FDM, 0x638 FPM/FPC/FPS,
    0x636 RDM/RDC/RDS, 0x637 RPS/RPC/RPM in bytes 2/4/6, 2 cm/step, 255 = nothing."""
    from opendbc.car.rivian.carstate import CarState, PARK_ASSIST_PARSER, PARK_ASSIST_TAP_BUS
    cp = _cp()
    state = CarState(cp, structs.CarParamsSP())
    parsers = CarState.get_can_parsers(cp, structs.CarParamsSP())
    self.assertEqual(parsers[PARK_ASSIST_PARSER].bus, PARK_ASSIST_TAP_BUS)
    frames = {0x639: bytes([0, 0, 17, 0, 61, 0, 255, 0]),   # FDS 0.34, FDC 1.22, FDM nothing
              0x638: bytes([0, 0, 255, 0, 61, 0, 25, 0]),   # FPM nothing, FPC 1.22, FPS 0.50
              0x636: bytes([0, 0, 50, 0, 40, 0, 30, 0]),    # RDM 1.00, RDC 0.80, RDS 0.60
              0x637: bytes([0, 0, 10, 0, 20, 0, 176, 0])}   # RPS 0.20, RPC 0.40, RPM 3.52
    outs = []
    for i in range(15):
      t = int((i + 1) * 2e7)
      msgs = [(a, d, PARK_ASSIST_TAP_BUS) for a, d in frames.items()] if i < 5 else []
      for p in parsers.values():
        p.update([(t, msgs)])
      state.update(parsers)
      outs.append(state.park_sensors)
      self.assertTrue(all(p.can_valid for p in parsers.values() if p.bus == PARK_ASSIST_TAP_BUS))
    want = {"PAM_FrontLeftSide": 0.34, "PAM_FrontLeftCorner": 1.22, "PAM_FrontLeftMiddle": 5.10,
            "PAM_FrontRightMiddle": 5.10, "PAM_FrontRightCorner": 1.22, "PAM_FrontRightSide": 0.50,
            "PAM_RearLeftMiddle": 1.00, "PAM_RearLeftCorner": 0.80, "PAM_RearLeftSide": 0.60,
            "PAM_RearRightSide": 0.20, "PAM_RearRightCorner": 0.40, "PAM_RearRightMiddle": 3.52}
    self.assertEqual(set(outs[4]), set(want))
    for k, v in want.items():
      self.assertAlmostEqual(outs[4][k], v, places=2, msg=k)
    self.assertIsNone(outs[-1])  # stale: no data, never a CAN error

  def test_the_guard_watches_the_inside_side_and_corner_not_the_middle(self):
    from opendbc.car.rivian.ext_controller import CURB_INSIDE
    self.assertEqual(CURB_INSIDE[1], ("PAM_FrontLeftSide", "PAM_FrontLeftCorner"))
    self.assertEqual(CURB_INSIDE[-1], ("PAM_FrontRightSide", "PAM_FrontRightCorner"))
    _, cmds = self._turn(near=lambda k: 5.1, middle=0.3)  # something close straight ahead (a car at a stop): no hold
    self.assertGreater(cmds[-1], 90.0)

  def test_not_parsed_without_the_harness(self):
    from opendbc.car.rivian.carstate import CarState, PARK_ASSIST_PARSER
    self.assertNotIn(PARK_ASSIST_PARSER, CarState.get_can_parsers(_cp(front_object=False), structs.CarParamsSP()))

  def _turn(self, guard=True, near=lambda k: 5.1, push=0.0, frames=200, v=3.0, middle=5.1, outside=lambda k: 5.1):
    """a left turn with the blinker, the path winding in at 50 deg/s; near(k) = the inside (left) side sensor"""
    erc = engaged(v=v)
    erc.curb_guard = guard
    erc.push_into_turn = push != 0.0
    cmds, wheel, bar = [], erc.apply_angle_last, HandsFreeWheel()
    for k in range(frames):
      act = SimpleNamespace(curvature=curvature_for(erc, min(k * 0.5, 300.0), v), torque=0.0)
      wheel += (erc.apply_angle_last - wheel) * 0.3  # the wheel follows the command with a lag
      c = cs(torque=bar.torque(wheel) + push, angle=wheel, v=v, left=True)
      c.park_sensors = {"PAM_FrontLeftSide": near(k), "PAM_FrontLeftCorner": 5.1, "PAM_FrontLeftMiddle": middle,
                        "PAM_FrontRightMiddle": middle, "PAM_FrontRightSide": outside(k), "PAM_FrontRightCorner": outside(k)}
      erc.update(c, True, act)
      cmds.append(erc.apply_angle_last)
    return erc, cmds

  def test_off_by_default_and_off_does_nothing(self):
    self.assertFalse(ExternalController(_cp()).curb_guard)
    _, off = self._turn(guard=False, near=lambda k: 0.3)
    self.assertGreater(off[-1], 90.0)

  def test_holds_the_wheel_when_something_is_close(self):
    _, cmds = self._turn(near=lambda k: 0.4 if k >= 60 else 5.1)
    at_trip = cmds[59]
    self.assertAlmostEqual(max(cmds[60:]), at_trip, delta=0.01)  # no further in
    self.assertGreaterEqual(min(cmds[60:]), at_trip - 0.01)       # and never unwound
    _, free = self._turn(near=lambda k: 0.4 if 60 <= k < 80 else 5.1)
    self.assertGreater(free[-1], at_trip + 30.0)  # clear again: the turn goes on

  def test_outside_objects_and_fast_turns_are_ignored(self):
    _, cmds = self._turn(near=lambda k: 5.1, outside=lambda k: 0.2)  # only the right (outside) sensors see something
    self.assertGreater(cmds[-1], 90.0)
    _, fast = self._turn(near=lambda k: 0.3, v=6.0)
    self.assertGreater(fast[-1], 50.0)

  def test_slows_the_turn_in_from_one_meter(self):
    """something 1.0 -> 0.6 m on the inside: the command keeps turning in, by a shrinking share of the path's step"""
    _, free = self._turn(near=lambda k: 5.1)
    _, slowed = self._turn(near=lambda k: 5.1 if k < 60 else max(1.0 - (k - 60) * 0.004, 0.6))
    self.assertAlmostEqual(slowed[59], free[59], delta=0.01)
    steps = [b - a for a, b in zip(slowed[60:], slowed[61:], strict=False)]
    self.assertTrue(all(x >= -1e-6 for x in steps))       # never unwinds
    self.assertLess(steps[-1], steps[5])                  # slower as it gets closer
    self.assertLess(slowed[-1], free[-1] - 20.0)
    self.assertGreater(slowed[-1], slowed[59] + 5.0)      # but it was still turning in

  def test_lefts_start_slowing_from_one_and_a_half_meters(self):
    """route 00000138 --70 (Dec 3 17:37): a left with the median nose at 1.16 m on the inside"""
    from opendbc.car.rivian.ext_controller import CURB_SLOW_LEFT_M
    self.assertEqual(CURB_SLOW_LEFT_M, 1.5)
    _, free = self._turn(near=lambda k: 5.1)  # _turn is a left turn
    _, slowed = self._turn(near=lambda k: 5.1 if k < 60 else 1.16)
    self.assertLess(slowed[-1], free[-1] - 10.0)
    self.assertGreater(slowed[-1], slowed[59] + 20.0)  # still turning in, about 2/3 as fast

  def test_rights_still_start_at_one_meter(self):
    erc = engaged(v=3.0)
    erc.curb_guard = True
    bar, wheel, cmds = HandsFreeWheel(), 0.0, []
    for k in range(200):
      act = SimpleNamespace(curvature=curvature_for(erc, -min(k * 0.5, 300.0), 3.0), torque=0.0)
      wheel += (erc.apply_angle_last - wheel) * 0.3
      c = cs(torque=bar.torque(wheel), angle=wheel, v=3.0, right=True)
      c.park_sensors = {"PAM_FrontRightSide": 1.16, "PAM_FrontRightCorner": 5.1}
      erc.update(c, True, act)
      cmds.append(erc.apply_angle_last)
    self.assertAlmostEqual(cmds[-1], -min(199 * 0.5, 300.0), delta=3.0)  # 1.16 m on a right: not slowed

  def test_eases_back_after_the_slow_zone(self):
    _, cmds = self._turn(near=lambda k: 0.75 if 40 <= k < 100 else 5.1, frames=260)
    steps = [abs(b - a) for a, b in zip(cmds[99:200], cmds[100:201], strict=False)]
    self.assertLessEqual(max(steps), 0.5 + ec.RETURN_RATE * 0.01 + 1e-6)  # the path's 0.5 deg/frame plus the close
    _, free = self._turn(near=lambda k: 5.1, frames=260)
    self.assertAlmostEqual(cmds[-1], free[-1], delta=1.0)  # back on the path

  def test_squeezed_between_two_things_it_lets_openpilot_steer(self):
    """route 00000129 --49 +29 s: a garage entrance, posts at ~0.6-0.8 m on both sides of a right turn"""
    _, free = self._turn(near=lambda k: 5.1)
    _, squeezed = self._turn(near=lambda k: 0.4 if k >= 60 else 5.1, outside=lambda k: 0.7 if k >= 60 else 5.1)
    self.assertAlmostEqual(squeezed[-1], free[-1], delta=0.5)

  def test_the_driver_can_still_turn_further(self):
    erc, cmds = self._turn(near=lambda k: 0.3, push=2.0)
    self.assertTrue(erc.angle_active)
    self.assertGreater(cmds[-1], 60.0)


def drive(erc, steps, path=lambda k: 0.0, push=lambda k: 0.0, v=lambda k: 3.0, left=lambda k: True, a_ego=0.0, state=None):
  """steps frames with a hands-free wheel lagging the command (the torsion bar read through it, plus the push)"""
  st = state if state is not None else {"wheel": erc.apply_angle_last, "bar": HandsFreeWheel(), "k": 0}
  out = []
  for _ in range(steps):
    k = st["k"]
    st["wheel"] += (erc.apply_angle_last - st["wheel"]) * 0.3
    c = cs(torque=st["bar"].torque(st["wheel"]) + push(k), angle=st["wheel"], v=v(k), left=left(k))
    c.out.aEgo = a_ego
    erc.update(c, True, SimpleNamespace(curvature=curvature_for(erc, path(k), v(k)), torque=0.0))
    out.append(erc.apply_angle_last)
    st["k"] += 1
  return out, st


class TestReviewFixes(unittest.TestCase):
  """From the independent review (Dec 3): each probe that found a problem, now a test."""

  def test_no_push_option_above_20_mph(self):
    """a lane-change nudge at 13 m/s toward the blinker hands over as before, the command stays near the path"""
    erc = engaged(push=True, v=13.0)
    act = SimpleNamespace(curvature=0.0, torque=0.0)
    peak = 0.0
    for _ in range(60):
      erc.update(cs(torque=2.8, left=True, v=13.0), True, act)
      peak = max(peak, erc.apply_angle_last)
    self.assertTrue(erc.torque_active)
    self.assertLess(peak, 5.0)

  def test_give_unwinds_with_the_path(self):
    """a 1 s push at the apex at 3 m/s, then the path unwinds to straight (blinker off): the give is gone with it"""
    erc = engaged(push=True, v=3.0)
    _, st = drive(erc, 200, path=lambda k: min(k * 0.5, 100.0))
    _, st = drive(erc, 100, path=lambda k: 100.0, push=lambda k: 2.5, state=st)
    self.assertTrue(erc.angle_active)
    self.assertGreater(erc.give_offset, 30.0)
    start = st["k"]
    cmds, st = drive(erc, 250, path=lambda k: max(100.0 - (k - start) * 0.5, 0.0), left=lambda k: False, state=st)
    self.assertLess(abs(cmds[-1]), 1.0)  # straight when the path is (it reached 0 at frame 200 of 250)
    self.assertAlmostEqual(erc.give_offset, 0.0, delta=0.5)
    self.assertFalse(erc.into_give)
    steps = [abs(b - a) for a, b in zip(cmds, cmds[1:], strict=False)]
    self.assertLess(max(steps), 2.6)

  def test_give_cap_never_snaps(self):
    """a 100+ deg give while the truck speeds up through the cap's speeds: eased down, never snapped"""
    erc = engaged(push=True, v=2.0)
    _, st = drive(erc, 200, push=lambda k: 2.5, v=lambda k: 2.0)
    self.assertTrue(erc.angle_active)
    self.assertGreater(erc.give_offset, 100.0)
    start = st["k"]
    cmds, st = drive(erc, 300, v=lambda k: min(2.0 + (k - start) * 0.03, 9.0), state=st)
    steps = [abs(b - a) for a, b in zip(cmds, cmds[1:], strict=False)]
    self.assertLessEqual(max(steps), (ec.INTO_GIVE_CAP_EASE + ec.INTO_GIVE_RETURN_RATE) * 0.01 + 1e-6)

  def test_curb_release_eases_and_the_hold_alerts(self):
    v = 3.0
    erc = engaged(v=v)
    erc.curb_guard = True
    bar, wheel, cmds, alerts = HandsFreeWheel(), 0.0, [], []
    for k in range(260):
      act = SimpleNamespace(curvature=curvature_for(erc, min(k * 1.0, 300.0), v), torque=0.0)
      wheel += (erc.apply_angle_last - wheel) * 0.3
      c = cs(torque=bar.torque(wheel), angle=wheel, v=v, left=True)
      c.park_sensors = {"PAM_FrontLeftSide": 0.4 if 30 <= k < 100 else 5.1, "PAM_FrontLeftCorner": 5.1}
      erc.update(c, True, act)
      cmds.append(erc.apply_angle_last)
      alerts.append(erc.angle_saturated)
    self.assertTrue(any(alerts[40:100]), "holding the wheel short of the path raises the take-control alert")
    self.assertFalse(any(alerts[200:]))
    release = [abs(b - a) for a, b in zip(cmds[140:220], cmds[141:221], strict=False)]
    self.assertLessEqual(max(release), 1.0 + ec.RETURN_RATE * 0.01 + 1e-6)  # path 1 deg/frame + the gentle close

  def test_zero_reading_is_not_a_curb(self):
    erc = engaged(v=3.0)
    erc.curb_guard = True
    act = SimpleNamespace(curvature=curvature_for(erc, 60.0, 3.0), torque=0.0)
    for _ in range(50):
      c = cs(v=3.0, left=True, angle=erc.apply_angle_last)
      c.park_sensors = {"PAM_FrontLeftSide": 0.0, "PAM_FrontLeftCorner": 5.1}
      erc.update(c, True, act)
    self.assertIsNone(erc.curb_limit)

  def test_no_mid_turn_return_the_limiter_would_unwind(self):
    """10 m/s, accelerating 1.5 m/s^2, wheel and path at 98 deg: past the look-ahead lateral-accel limit, stay on torque"""
    erc = engaged(smooth=True, v=10.0)
    act = SimpleNamespace(curvature=curvature_for(erc, 98.0, 10.0), torque=0.3)
    for _ in range(20):
      erc.update(cs(torque=3.0, angle=98.0, v=10.0), True, act)
    self.assertTrue(erc.torque_active)
    for _ in range(300):
      c = cs(angle=98.0, v=10.0, eac_status=1)
      c.out.aEgo = 1.5
      erc.update(c, True, act)
    self.assertTrue(erc.torque_active)


if __name__ == "__main__":
  unittest.main()


class TestFrontCamera(unittest.TestCase):
  """Rivian's windshield camera lane lines (front-object 0x2a3/0x2a4 on bus 4, rivian_front_object.dbc)."""

  def test_parsed_when_fresh_never_a_can_error(self):
    from opendbc.car.rivian.carstate import CarState, FRONT_CAMERA_PARSER, FRONT_CAMERA_BUS
    cp = _cp()
    state = CarState(cp, structs.CarParamsSP())
    parsers = CarState.get_can_parsers(cp, structs.CarParamsSP())
    self.assertEqual(parsers[FRONT_CAMERA_PARSER].bus, FRONT_CAMERA_BUS)
    lines = bytearray(64)

    def put(buf, start, n, value):  # MSB-first stream bit numbering, as the decoding notes
      for i in range(n):
        bit = (value >> (n - 1 - i)) & 1
        b, k = divmod(start + i, 8)
        buf[b] = (buf[b] & ~(1 << (7 - k))) | (bit << (7 - k))
    put(lines, 117, 3, 4)
    put(lines, 166, 2, 2)
    put(lines, 190, 2, 1)
    put(lines, 269, 3, 0)
    put(lines, 342, 2, 1)
    put(lines, 390, 2, 1)
    outs = []
    for i in range(12):
      t = int((i + 1) * 3e7)
      msgs = [(0x2a3, bytes(lines), FRONT_CAMERA_BUS)] if i < 4 else []
      for p in parsers.values():
        p.update([(t, msgs)])
      state.update(parsers)
      outs.append(dict(state.front_camera))
      self.assertTrue(all(p.can_valid for p in parsers.values() if p.bus == FRONT_CAMERA_BUS))
    near = outs[3]["FO_LaneLines"]
    self.assertEqual((near["FO_LaneLeftType"], near["FO_LaneLeftColor"], near["FO_LaneLeftDetected"]), (4, 2, 1))
    self.assertEqual((near["FO_LaneRightType"], near["FO_LaneRightColor"], near["FO_LaneRightDetected"]), (0, 1, 1))
    self.assertEqual(outs[-1], {})  # stale


class TestSmoothTurnIn(unittest.TestCase):
  """FM_AngleSmoothTurnIn: the command turns into a turn at TURNIN_RATE at most, speeding up and slowing down at
  TURNIN_ACCEL at most; straightening is never held back."""

  def test_off_by_default(self):
    from pathlib import Path
    self.assertFalse(ExternalController(_cp()).smooth_turn_in)
    keys = (Path(__file__).resolve().parents[5] / "openpilot" / "common" / "params_keys.h").read_text()
    self.assertRegex(keys, r'"FM_AngleSmoothTurnIn", {PERSISTENT \| BACKUP, BOOL, "0"}')

  def test_step(self):
    # toward center, or standing still: the target as is
    self.assertEqual(ec.smooth_turn_in_step(50.0, 200.0, 0.0), 50.0)
    self.assertEqual(ec.smooth_turn_in_step(-50.0, -200.0, -150.0), -50.0)
    self.assertEqual(ec.smooth_turn_in_step(100.0, 100.0, 0.0), 100.0)
    for target in (278.0, -278.0, 30.0):
      last, rate, cmds = 0.0, 0.0, []
      for _ in range(400):
        new = ec.smooth_turn_in_step(target, last, rate)
        rate, last = (new - last) / 0.01, new
        cmds.append(new)
      rates = [(b - a) / 0.01 for a, b in zip([0.0] + cmds, cmds, strict=False)]
      self.assertAlmostEqual(cmds[-1], target)
      self.assertLessEqual(max(abs(r) for r in rates), ec.TURNIN_RATE + 1e-6)
      accels = [abs(b - a) / 0.01 for a, b in zip(rates, rates[1:], strict=False)]
      # speeds up and brakes gently, landing on the target without a jolt (within a frame's rounding)
      self.assertLessEqual(max(accels), ec.TURNIN_ACCEL * 1.15)
      self.assertTrue(all(abs(c) <= abs(target) + 1e-9 for c in cmds), "never past the target")

  def test_reversal_starts_from_standing(self):
    """0000013b --4 +14.91 s: after a frame toward center, turning in again never first moves the wrong way."""
    for sign in (1.0, -1.0):
      last = sign * -56.0
      new = ec.smooth_turn_in_step(sign * -80.0, last, sign * 188.0)  # remembered 188 deg/s toward center
      self.assertGreater(sign * (last - new), 0.0)  # moves outward at once
      self.assertLessEqual(abs(new - last), ec.TURNIN_ACCEL * 0.01 * 0.01 + 1e-9)

  def test_jittery_request_never_unwinds(self):
    """a request turning in with a frame of jitter toward center now and then: the command never moves back more than
    the request itself did"""
    last, rate, target = 0.0, 0.0, 0.0
    for i in range(300):
      prev_target = target
      target = 0.3 * i - (2.0 if i % 37 == 0 else 0.0)
      new = ec.smooth_turn_in_step(target, last, rate)
      if new < last:
        self.assertGreaterEqual(new, min(target, prev_target) - 1e-9)
      rate, last = (new - last) / 0.01, new

  def _turn(self, on, v=3.0, target=250.0, frames=300, erc=None):
    """the path steps to `target` deg; the wheel follows the command with a lag, the bar reads its own motion"""
    if erc is None:
      erc = engaged(v=v)
      erc.bar, erc.wheel = HandsFreeWheel(), erc.apply_angle_last
    erc.smooth_turn_in = on
    act = SimpleNamespace(curvature=curvature_for(erc, target, v), torque=0.0)
    cmds = []
    for _ in range(frames):
      erc.update(cs(torque=erc.bar.torque(erc.wheel), angle=erc.wheel, v=v), True, act)
      erc.wheel += (erc.apply_angle_last - erc.wheel) * 0.3
      cmds.append(erc.apply_angle_last)
      self.assertTrue(erc.angle_active, "the wheel's own motion never reads as hands")
    return erc, cmds

  def test_controller_turns_in_smoothly_only_with_it(self):
    _, off = self._turn(False)
    _, on = self._turn(True)
    steps_off = [abs(b - a) for a, b in zip(off, off[1:], strict=False)]
    steps_on = [abs(b - a) for a, b in zip(on, on[1:], strict=False)]
    self.assertGreater(max(steps_off), ec.TURNIN_RATE * 0.01 * 1.1)
    self.assertLessEqual(max(steps_on), ec.TURNIN_RATE * 0.01 + 1e-6)
    self.assertAlmostEqual(on[-1], off[-1], delta=0.5)  # gets there all the same

  def test_straightening_and_speed_and_push_are_not_slowed(self):
    erc, _ = self._turn(True)
    _, back = self._turn(True, target=0.0, frames=60, erc=erc)
    steps = [a - b for a, b in zip(back, back[1:], strict=False)]
    self.assertGreater(max(steps), ec.TURNIN_RATE * 0.01 * 1.1)
    _, fast = self._turn(True, v=ec.TURNIN_MAX_SPEED + 0.5, target=60.0)
    _, fast_off = self._turn(False, v=ec.TURNIN_MAX_SPEED + 0.5, target=60.0)
    self.assertEqual(fast, fast_off)

  def test_through_panda_safety(self):
    def path_at(i):
      return 0.0 if i < 300 else min((i - 300) * 8.0, 250.0) if i < 700 else max(250.0 - (i - 700) * 3.0, 0.0)
    for v in (1.0, 3.0, 6.0):
      with self.subTest(v=v):
        cmds, modes, _ = TestAgainstPandaSafetyWithPushes._run(TestAgainstPandaSafetyWithPushes(), v, lambda i: 0.0,
                                                                path_at, frames=1100, turn_in=True)
        self.assertTrue(all(modes[50:]))
        steps = [b - a for (i0, a), (i1, b) in zip(cmds, cmds[1:], strict=False) if i1 == i0 + 1 and 300 <= i0 < 700]
        self.assertLessEqual(max(abs(x) for x in steps), ec.TURNIN_RATE * 0.01 + 1e-6)


class TestSmoothAngleSteps(unittest.TestCase):
  """FM_AngleSmoothSteps: the angle asked for is the average of the last SMOOTH_STEPS_FRAMES requests, so the model's
  20 Hz steps (spread over a few frames by clip_curvature) no longer move the wheel turn-stop-turn."""

  def test_off_by_default(self):
    from pathlib import Path
    self.assertFalse(ExternalController(_cp()).smooth_steps)
    keys = (Path(__file__).resolve().parents[5] / "openpilot" / "common" / "params_keys.h").read_text()
    self.assertRegex(keys, r'"FM_AngleSmoothSteps", {PERSISTENT \| BACKUP, BOOL, "0"}')

  @staticmethod
  def _staircase(i):
    """a turn-in as logged: every 5 frames (a model frame) the path jumps 6 deg, reached over 2 frames, then held"""
    frame, k = divmod(i, 5)
    return min(frame * 6.0 + min(k, 2) * 3.0, 240.0)

  def _cmds(self, on, v=4.0, frames=260):
    erc = engaged(v=v)
    erc.smooth_steps = on
    act = SimpleNamespace(curvature=0.0, torque=0.0)
    wheel, cmds = erc.apply_angle_last, []
    for i in range(frames):
      act.curvature = curvature_for(erc, self._staircase(i), v)
      erc.update(cs(angle=wheel, v=v), True, act)
      wheel += (erc.apply_angle_last - wheel) * 0.3
      cmds.append(erc.apply_angle_last)
    return cmds

  def test_no_turn_stop_turn(self):
    off, on = self._cmds(False), self._cmds(True)
    ramp_off = [b - a for a, b in zip(off[20:180], off[21:181], strict=False)]
    ramp_on = [b - a for a, b in zip(on[20:180], on[21:181], strict=False)]
    self.assertGreater(sum(x < 0.5 for x in ramp_off), 60)  # without it the command all but stops between model frames
    self.assertGreater(min(ramp_on), 0.5)  # with it, it keeps moving
    self.assertLess(max(ramp_on) - min(ramp_on), (max(ramp_off) - min(ramp_off)) * 0.3)
    self.assertAlmostEqual(on[-1], off[-1], delta=0.5)  # gets there all the same
    lag = next(i for i, x in enumerate(on) if x >= 120.0) - next(i for i, x in enumerate(off) if x >= 120.0)
    self.assertLessEqual(lag, 3)  # about 20 ms later

  def test_through_panda_safety(self):
    for v in (1.0, 3.0, 6.0):
      with self.subTest(v=v):
        cmds, modes, _ = TestAgainstPandaSafetyWithPushes._run(TestAgainstPandaSafetyWithPushes(), v, lambda i: 0.0,
                                                                lambda i: 0.0 if i < 300 else self._staircase(i - 300),
                                                                frames=900, smooth_steps=True)
        self.assertTrue(all(modes[50:]))


class TestAccelLookahead(unittest.TestCase):
  """The lateral-accel envelope looks ahead with the highest recent acceleration (easing down at ACCEL_HOLD_DECAY):
  accelerating out of a tight turn with a noisy aEgo the command no longer jerks, and it is never wider than before."""

  def _out_of_turn(self, noisy=True):
    def speed_at(i):
      return 3.0 + 2.0 * max(i - 300, 0) * 0.01  # 2 m/s^2 out of the turn from frame 300

    def accel_at(i):
      return 0.0 if i < 300 else 2.0 + (0.35 if (i % 3 == 0 and noisy) else -0.25 if noisy else 0.0)
    return TestAgainstPandaSafetyWithPushes._run(TestAgainstPandaSafetyWithPushes(), 3.0, lambda i: 0.0,
                                                 lambda i: min(i * 2.0, 270.0), frames=450, speed_at=speed_at,
                                                 accel_at=accel_at)

  def test_no_jerks_accelerating_out_of_a_turn(self):
    cmds, modes, _ = self._out_of_turn()
    self.assertTrue(all(modes[50:]))
    out = [c for i, c in cmds if i >= 300]
    steps = [b - a for a, b in zip(out, out[1:], strict=False)]
    self.assertTrue(all(x <= 0.05 for x in steps), f"only ever unwinds, never back and forth: {max(steps):.2f}")
    self.assertLess(max(-x for x in steps), 2.6)  # no 4-5 deg/frame jerks (Dec 3 19:20)

  def test_never_wider_than_raw_accel(self):
    erc = engaged(v=4.0)
    for a in (2.0, 0.5, 1.8, 0.0, 2.3):
      erc.update(_with_accel(cs(v=4.0), a), True,
                 SimpleNamespace(curvature=0.0, torque=0.0))
      self.assertGreaterEqual(erc.a_lookahead, a - 1e-6)


def _with_accel(c, a):
  c.out.aEgo = a
  return c
