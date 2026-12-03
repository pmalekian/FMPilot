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
  CANPackerSafety, SafetyModel, RivianSafetyFlags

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
    for k in ("FM_AngleSmoothReturn", "FM_AnglePushIntoTurn"):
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

  def test_torque_holds_until_the_rack_takes_angle(self):
    erc = engaged(smooth=True)
    act = self._to_torque_mid_turn(erc, 120.0, 100.0)
    for _ in range(300):
      erc.update(cs(angle=120.0, eac_status=1), True, act)
      if not erc.torque_active:
        break
    self.assertFalse(erc.torque_active)
    # the frame of the handback: angle requested, torque still sent (the rack hasn't reported angle yet)
    self.assertTrue(erc.angle_active)
    self.assertTrue(erc.toi_act_cmd)
    self.assertNotEqual(erc.torque_cmd, 0)
    erc.update(cs(angle=120.0, eac_status=1), True, act)
    self.assertTrue(erc.toi_act_cmd)
    erc.update(cs(angle=120.0, eac_status=2), True, act)  # the rack is on angle: torque lets go
    self.assertFalse(erc.toi_act_cmd)
    self.assertEqual(erc.torque_cmd, 0)

  def test_overlap_is_bounded(self):
    erc = engaged(smooth=True)
    act = self._to_torque_mid_turn(erc, 120.0, 100.0)
    for _ in range(300):
      erc.update(cs(angle=120.0, eac_status=1), True, act)
      if not erc.torque_active:
        break
    overlap = 1
    while erc.toi_act_cmd and not erc.torque_active and overlap < 100:
      erc.update(cs(angle=120.0, eac_status=1), True, act)
      overlap += 1
    self.assertLessEqual(overlap, ec.RETURN_OVERLAP_MAX_FRAMES + 2)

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

  def _run(self, v, push_at, path_at, frames=1600):
    self.safety = libsafety_py.libsafety
    self.packer = CANPackerSafety("rivian_primary_actuator")
    self.safety.set_safety_hooks(SafetyModel.rivian, RivianSafetyFlags.ANGLE_CONTROL)
    self.safety.init_tests()
    self.cnt = 0
    cc = CarController({Bus.pt: "rivian_primary_actuator"}, _cp(), structs.CarParamsSP())
    cc._params = None  # no device params: the options are set directly
    cc.erc.smooth_return = cc.erc.push_into_turn = True
    angle, eac_status, bar = 0.0, 1, HandsFreeWheel()
    refused, cmds, modes = [], [], []
    for i in range(frames):
      self.safety.set_timer(int(1e6) + i * 10000)
      self.safety.set_controls_allowed(True)
      self._rx(v, angle)
      s = _cs(v=v, angle=angle, eac_status=eac_status)
      push = push_at(i)
      s.out.steeringTorque = bar.torque(angle) + push
      s.out.steeringPressed = abs(push) > 1.0
      s.out.leftBlinker = 200 <= i < 1000
      curv = -cc.erc.VM_cmd.calc_curvature(math.radians(path_at(i)), v, 0.0)
      _, sends = cc.update(_cc(True, curvature=curv, torque=0.2 if path_at(i) > 0 else 0.0), structs.CarControlSP(), s, 0)
      for addr, dat, bus in sends:
        if addr == 0x110 and bus == 0:
          eac_status = 2 if (dat[1] >> 4) & 1 else 1
          if not self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)):
            refused.append(i)
      modes.append(cc.erc.angle_active)
      if cc.erc.angle_active:
        cmds.append((i, cc.erc.apply_angle_last))
        angle += (cc.erc.apply_angle_last - angle) * 0.3
      else:
        angle += push * 4.0 * 0.01 * 10  # the driver turns the wheel ~40 deg/s per Nm while on torque
    self.assertEqual(refused, [], f"refused frames at {v} m/s")
    return cmds, modes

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
        cmds, modes = self._run(v, push_at, path_at)
        self.assertTrue(all(modes[260:400]), "a push into the turn stays on angle")
        self.assertFalse(all(modes[700:900]), "a push against hands over")
        self.assertTrue(any(modes[800:1100]), "comes back to angle mid-turn")
        steps = [abs(b - a) for (i0, a), (i1, b) in zip(cmds, cmds[1:], strict=False) if i1 == i0 + 1]
        self.assertLess(max(steps), 6.0)


if __name__ == "__main__":
  unittest.main()
