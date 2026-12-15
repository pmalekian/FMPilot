"""FM Pilot: the dual-intercept angle harness (an external red panda carrying the front-object network on buses 4/6) is
detected from the fingerprint and gets exactly the xnor box's angle setup on the internal panda, plus the red panda's
own mirror-only safety config. Every other truck keeps AdventurePilot's configs. Ported from FM Pilot c6f282951
(5b9896ccc, test_fm_evp_harness.py)."""
import unittest

from opendbc.car import structs
from opendbc.car.rivian.interface import CarInterface, angle_harness_present
from opendbc.car.rivian.values import CAR, RivianFlags, RivianSafetyFlags

SafetyModel = structs.CarParams.SafetyModel


def _fp(front_object=True, park_assist_on_4=False, xnor_angle=False, gen2=False, long_kit=False):
  fp = {i: {} for i in range(8)}
  if not gen2:
    fp[0][0x321] = 7  # SCCM_WheelTouch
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
  if long_kit:
    fp[1][0x131a] = 8
  return fp


def _cp(alpha_long=False, **kwargs):
  fp = _fp(**kwargs)
  cp = CarInterface.get_params(CAR.RIVIAN_R1, fp, [], alpha_long=alpha_long, is_release=False, docs=False)
  CarInterface.get_params_sp(cp, CAR.RIVIAN_R1, fp, [], alpha_long=alpha_long, is_release_sp=False, docs=False)
  return cp


def _without_harness_fields(cp):
  d = cp.to_dict()
  d["flags"] &= ~RivianFlags.DUAL_INTERCEPT.value
  d["safetyConfigs"] = d["safetyConfigs"][:1]
  return d


class TestDetection(unittest.TestCase):
  def test_dual_intercept_harness(self):
    cp = _cp()
    self.assertTrue(cp.flags & RivianFlags.ANGLE_HARNESS)
    self.assertTrue(cp.flags & RivianFlags.DUAL_INTERCEPT)
    self.assertFalse(cp.dashcamOnly)
    self.assertEqual([c.safetyModel for c in cp.safetyConfigs], [SafetyModel.rivian, SafetyModel.rivian])
    self.assertEqual(cp.safetyConfigs[0].safetyParam, RivianSafetyFlags.ANGLE_CONTROL)  # as with the xnor box
    self.assertEqual(cp.safetyConfigs[1].safetyParam, RivianSafetyFlags.SECONDARY_TX)

  def test_same_angle_setup_as_the_xnor_box(self):
    # AP's angle setup is not changed for the harness: only its flag and the red panda's config differ
    for kwargs in (dict(), dict(gen2=True), dict(alpha_long=True)):
      with self.subTest(**kwargs):
        harness = _cp(**kwargs)
        xnor = _cp(front_object=False, xnor_angle=True, **kwargs)
        self.assertEqual(_without_harness_fields(harness), xnor.to_dict())

  def test_no_front_object_traffic_is_ap_unchanged(self):
    # no red panda: AP's base torque config, exactly
    for kwargs in (dict(), dict(gen2=True), dict(long_kit=True), dict(alpha_long=True)):
      with self.subTest(**kwargs):
        cp = _cp(front_object=False, **kwargs)
        self.assertFalse(cp.flags & (RivianFlags.ANGLE_HARNESS | RivianFlags.DUAL_INTERCEPT))
        self.assertEqual(len(cp.safetyConfigs), 1)
        self.assertFalse(cp.safetyConfigs[0].safetyParam & (RivianSafetyFlags.ANGLE_CONTROL | RivianSafetyFlags.SECONDARY_TX))

  def test_xnor_box_unchanged(self):
    cp = _cp(front_object=False, xnor_angle=True)
    self.assertTrue(cp.flags & RivianFlags.ANGLE_HARNESS)
    self.assertFalse(cp.flags & RivianFlags.DUAL_INTERCEPT)
    self.assertEqual(len(cp.safetyConfigs), 1)
    self.assertEqual(cp.safetyConfigs[0].safetyParam, RivianSafetyFlags.ANGLE_CONTROL)

  def test_swapped_m2_is_not_the_harness(self):
    # park-assist on the cut pins: the comma can't replace front-object frames
    self.assertFalse(angle_harness_present(_fp(front_object=False, park_assist_on_4=True)))
    cp = _cp(front_object=False, park_assist_on_4=True)
    self.assertFalse(cp.flags & RivianFlags.ANGLE_HARNESS)
    self.assertEqual(len(cp.safetyConfigs), 1)

  def test_missing_buses(self):
    self.assertFalse(angle_harness_present({0: {0x321: 7}, 1: {}}))

  def test_longitudinal_stays_on_the_internal_panda(self):
    for kwargs in (dict(alpha_long=True), dict(alpha_long=True, long_kit=True)):
      with self.subTest(**kwargs):
        cp = _cp(**kwargs)
        self.assertTrue(cp.openpilotLongitudinalControl)
        self.assertEqual(cp.safetyConfigs[0].safetyParam, RivianSafetyFlags.ANGLE_CONTROL | RivianSafetyFlags.LONG_CONTROL)
        self.assertEqual(cp.safetyConfigs[1].safetyParam, RivianSafetyFlags.SECONDARY_TX)


if __name__ == "__main__":
  unittest.main()
