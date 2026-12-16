"""FM Pilot Rivian sensor logging (fmCarState): the red panda's park-assist tap (bus 5) and front-camera (bus 4) parsers
exist only on the dual-intercept harness, never make CAN invalid, take no slot AP already uses, and read the ultrasonics.
New glue for the port onto AdventurePilot (FM Pilot c6f282951 had these under its own ANGLE_HARNESS flag)."""
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.rivian.carstate import (BRAKE_FEEDBACK_PARSER, CarState, FRONT_CAMERA_PARSER, FRONT_OBJECT_PARSER, PARK_ASSIST_PARSER,
                                         PARK_ASSIST_STALE_NS, PARK_ASSIST_TAP_BUS, PARK_SIGNALS, FrontCameraParser)
from opendbc.car.rivian.tests.test_fm_dual_intercept_detection import _cp

SENSOR_PARSERS = (PARK_ASSIST_PARSER, FRONT_CAMERA_PARSER)


def _parsers(cp):
  return CarState.get_can_parsers(cp, structs.CarParamsSP())


class TestSensorParsers(unittest.TestCase):
  def test_only_with_the_dual_intercept_harness(self):
    parsers = _parsers(_cp())
    for bus in SENSOR_PARSERS:
      self.assertIn(bus, parsers)
    self.assertIsInstance(parsers[FRONT_CAMERA_PARSER], FrontCameraParser)
    for cp in (_cp(front_object=False), _cp(front_object=False, xnor_angle=True), _cp(front_object=False, long_kit=True),
               _cp(park_assist_on_4=True, front_object=False)):
      parsers = _parsers(cp)
      for bus in SENSOR_PARSERS:
        self.assertNotIn(bus, parsers)

  def test_no_slot_clash(self):
    # AP's slots: pt, adas, cam, main (refused torque), alt (long kit park-assist), chassis (front-object ACM_Status)
    taken = {Bus.pt, Bus.adas, Bus.cam, Bus.main, Bus.alt, FRONT_OBJECT_PARSER}
    ours = (*SENSOR_PARSERS, BRAKE_FEEDBACK_PARSER)
    self.assertEqual(len(set(ours)), len(ours))
    self.assertFalse(set(ours) & taken)

  def test_never_makes_can_invalid(self):
    parsers = _parsers(_cp())
    for t in range(0, 2_000_000_000, 100_000_000):
      for bus in SENSOR_PARSERS:
        parsers[bus].update([(t, [])])
        self.assertTrue(parsers[bus].can_valid)
        self.assertFalse(parsers[bus].bus_timeout)

  def test_park_assist_tap_reads_the_ultrasonics(self):
    cp_pa = _parsers(_cp())[PARK_ASSIST_PARSER]
    packer = CANPacker("rivian_park_assist_can")
    t = 1_000_000_000
    frames = []
    for msg, sigs in PARK_SIGNALS.items():
      addr, dat, _ = packer.make_can_msg(msg, PARK_ASSIST_TAP_BUS, {sigs[0]: 0.84, sigs[1]: 5.1, sigs[2]: 0.0})
      frames.append((addr, dat, PARK_ASSIST_TAP_BUS))
    cp_pa.update([(t, frames)])
    for msg, sigs in PARK_SIGNALS.items():
      self.assertGreater(cp_pa.ts_nanos[msg][sigs[0]], 0)
      self.assertLess(cp_pa._last_update_nanos - cp_pa.ts_nanos[msg][sigs[0]], PARK_ASSIST_STALE_NS)
      self.assertAlmostEqual(cp_pa.vl[msg][sigs[0]], 0.84, places=6)
      self.assertAlmostEqual(cp_pa.vl[msg][sigs[1]], 5.1, places=6)
      self.assertEqual(cp_pa.vl[msg][sigs[2]], 0.0)

  def test_front_camera_objects_none_without_frames(self):
    cp_fc = _parsers(_cp())[FRONT_CAMERA_PARSER]
    cp_fc.update([(1_000_000_000, [])])
    self.assertIsNone(cp_fc.objects())


if __name__ == "__main__":
  unittest.main()
