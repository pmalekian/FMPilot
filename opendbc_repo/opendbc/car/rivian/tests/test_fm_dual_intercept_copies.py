"""FM Pilot: on the dual-intercept harness AP's angle and status frames also go to the front-object network (bus 4) for
the red panda, byte for byte except the stock ACM's ACM_Unkown1 there, and every copy passes the red panda's safety.
No other truck sends anything on bus 4. Ported from FM Pilot c6f282951 (5b9896ccc, test_fm_evp_harness.py)."""
import math
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.rivian.carcontroller import CarController
from opendbc.car.rivian.carstate import CarState, FRONT_OBJECT_ACM_BUS, FRONT_OBJECT_PARSER, FRONT_OBJECT_STALE_NS
from opendbc.car.rivian.tests.test_fm_dual_intercept_detection import _cp
from opendbc.car.rivian.tests.test_harness_configs import _mock_cs
from opendbc.car.rivian.values import RivianSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py

SafetyModel = structs.CarParams.SafetyModel


def _cc(lat_active=True, curvature=0.0):
  cc = structs.CarControl()
  cc.latActive = lat_active
  cc.enabled = lat_active
  cc.actuators.curvature = curvature
  return cc.as_reader()


class _FakeParams:
  """the angle-steering settings at their defaults (angle on), and no writes to this machine's params"""
  def __init__(self):
    self.store = {"RivianEnableAngleSteering": True}

  def get_bool(self, k):
    return bool(self.store.get(k, False))

  def put_bool(self, k, v):
    self.store[k] = v

  def get(self, k, return_default=False):
    return self.store.get(k, "0")

  def put(self, k, v):
    self.store[k] = v


def _run(cp, frames=400):
  """AP's controller over a steer-in and out at 15 m/s, hands off. The EPAS is ready (EacStatus 1) and steers on angle
  (2) once EacEnabled is sent."""
  cc_sp = structs.CarControlSP()
  cc_sp.mads.available = True
  ctrl = CarController({Bus.pt: "rivian_primary_actuator"}, cp, structs.CarParamsSP())
  ctrl._params = _FakeParams()
  ctrl._angle_master_on = True
  ctrl._angle_min_speed_ms = 0.0
  ctrl._angle_sat_last = None
  sends, eac_status = [], 1
  for i in range(frames):
    lat = 20 <= i < 360
    curvature = 0.004 * math.sin(i / 60.0) if lat else 0.0
    cs = _mock_cs(cp, v_ego=15.0, eac_status=eac_status)
    cs.acm_unknown1_fo = i % 2
    _, can = ctrl.update(_cc(lat, curvature), cc_sp, cs, 0)
    eac_status = 2 if ctrl.erc.angle_active else 1
    sends.append(can)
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
      s0, s4 = _by(can, 0x100, 0), _by(can, 0x100, 4)
      self.assertEqual((len(s0), len(s4)), (1, 1))
      s0, s4 = s0[0], s4[0]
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

  def test_no_copies_without_the_harness(self):
    for kwargs in (dict(front_object=False, xnor_angle=True), dict(front_object=False)):
      with self.subTest(**kwargs):
        for can in _run(_cp(**kwargs), 100):
          self.assertFalse([b for _, _, b in can if b >= 4])

  def test_red_panda_passes_every_copy(self):
    safety = libsafety_py.libsafety
    safety.set_current_safety_param_sp(0)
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


class TestFrontObjectParser(unittest.TestCase):
  def _parsers(self, cp):
    return CarState.get_can_parsers(cp, structs.CarParamsSP())

  def test_only_with_the_harness(self):
    self.assertIn(FRONT_OBJECT_PARSER, self._parsers(_cp()))
    self.assertNotIn(FRONT_OBJECT_PARSER, self._parsers(_cp(front_object=False, xnor_angle=True)))
    self.assertNotIn(FRONT_OBJECT_PARSER, self._parsers(_cp(front_object=False)))

  def test_never_makes_can_invalid(self):
    cp_fo = self._parsers(_cp())[FRONT_OBJECT_PARSER]
    for t in range(0, 2_000_000_000, 100_000_000):
      cp_fo.update([(t, [])])
      self.assertTrue(cp_fo.can_valid)
      self.assertFalse(cp_fo.bus_timeout)

  def test_reads_the_stock_unknown1_from_bus_6(self):
    cp_fo = self._parsers(_cp())[FRONT_OBJECT_PARSER]
    packer = CANPacker("rivian_primary_actuator")
    addr, dat, _ = packer.make_can_msg("ACM_Status", FRONT_OBJECT_ACM_BUS, {"ACM_Unkown1": 1, "ACM_Status_Counter": 3})
    t = 1_000_000_000
    cp_fo.update([(t, [(addr, dat, FRONT_OBJECT_ACM_BUS)])])
    seen = cp_fo.ts_nanos["ACM_Status"]["ACM_Unkown1"]
    self.assertGreater(seen, 0)
    self.assertEqual(cp_fo.vl["ACM_Status"]["ACM_Unkown1"], 1)
    self.assertLess(cp_fo._last_update_nanos - seen, FRONT_OBJECT_STALE_NS)


if __name__ == "__main__":
  unittest.main()
