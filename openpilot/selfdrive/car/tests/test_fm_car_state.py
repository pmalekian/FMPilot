"""FM Pilot: fmCarState from the Rivian camera lane lines, its object list and the ultrasonics (selfdrive/car/fm_car_state.py).
Ported from FM Pilot c6f282951."""
import math

from opendbc.can import CANParser
from opendbc.car.rivian.carstate import FRONT_CAMERA_BUS, FRONT_CAMERA_DBC, FRONT_CAMERA_MSGS
from opendbc.car.rivian.fm_front_objects import FrontObject
from openpilot.cereal import messaging
from openpilot.selfdrive.car.fm_car_state import PARK_ALL, PARK_NONE_M, SIDE_WINDOW_FRAMES, ParkSideWindow, fill_brake, fill_park, \
  fill_rivian_lanes, fill_rivian_objects

# a real 0x2a3 frame, both lines seen (route 0000014a --3, Dec 7, 2026)
FRAME = bytes.fromhex("004039de000002a3b153dce900396765e16b80ac027bbb0324000017000000003761903978834a00000001997100000003000f10000000000000000000000000")


def test_lanes_fill_from_parser():
  cp = CANParser(FRONT_CAMERA_DBC, [(m, math.nan) for m in FRONT_CAMERA_MSGS], FRONT_CAMERA_BUS)
  cp.update([(0, [(0x2a3, FRAME, FRONT_CAMERA_BUS)])])
  msg = messaging.new_message('fmCarState')
  fill_rivian_lanes(msg.fmCarState, {"FO_LaneLines": dict(cp.vl["FO_LaneLines"])})
  fm = msg.fmCarState
  assert fm.rivianLanesFresh and fm.rivianLeftSeen and fm.rivianRightSeen
  assert not fm.rivianOuterFresh
  assert fm.rivianLeftOffset < 0 < fm.rivianRightOffset  # left line left of us, right line right
  assert 2.5 < fm.rivianRightOffset - fm.rivianLeftOffset < 4.5  # a lane width
  assert abs(fm.rivianLeftCurvature) < 0.01 and abs(fm.rivianRightCurvature) < 0.01
  assert math.isclose(fm.rivianLeftCurvature, cp.vl["FO_LaneLines"]["FO_LaneLeftCurvature"], rel_tol=1e-6)
  assert fm.rivianLeftDetected == 3 and fm.rivianRightDetected == 3  # raw: 3 seen now (2 coasting, 0 none)
  assert math.isclose(fm.rivianLeftHeading, -0.021, abs_tol=1e-6) and math.isclose(fm.rivianRightHeading, -0.008, abs_tol=1e-6)


def test_lanes_coasting_line_keeps_seen():
  # FO_LaneLeftDetected 2 (a coasting, predicted line) is still "seen" for the other features; the raw value says which
  msg = messaging.new_message('fmCarState')
  near = {"FO_LaneLeftDetected": 2.0, "FO_LaneRightDetected": 0.0, "FO_LaneLeftType": 1.0, "FO_LaneLeftColor": 1.0,
          "FO_LaneRightType": 0.0, "FO_LaneRightColor": 0.0, "FO_LaneLeftOffset": -1.8, "FO_LaneRightOffset": 0.0,
          "FO_LaneLeftCurvature": 0.0, "FO_LaneRightCurvature": 0.0, "FO_LaneLeftRange": 16.0, "FO_LaneRightRange": 0.0,
          "FO_LaneLeftHeading": 0.004, "FO_LaneRightHeading": 0.0}
  fill_rivian_lanes(msg.fmCarState, {"FO_LaneLines": near})
  fm = msg.fmCarState
  assert fm.rivianLeftSeen and not fm.rivianRightSeen
  assert fm.rivianLeftDetected == 2 and fm.rivianRightDetected == 0


def test_nothing_fresh_leaves_zeros():
  msg = messaging.new_message('fmCarState')
  fill_rivian_lanes(msg.fmCarState, {})
  fill_park(msg.fmCarState, None)
  fm = msg.fmCarState
  assert not fm.rivianLanesFresh and not fm.parkFresh
  assert fm.rivianLeftCurvature == 0. and fm.parkFrontLeftSide == 0.


def test_park_corners_and_sides():
  sensors = {"PAM_FrontLeftSide": 1.2, "PAM_FrontLeftCorner": 0.8, "PAM_RearLeftSide": 0.0, "PAM_RearLeftCorner": 5.1,
             "PAM_FrontRightSide": 5.1, "PAM_FrontRightCorner": 5.1, "PAM_RearRightSide": 2.0, "PAM_RearRightCorner": 3.0}
  msg = messaging.new_message('fmCarState')
  fill_park(msg.fmCarState, sensors)
  fm = msg.fmCarState
  assert fm.parkFresh
  assert math.isclose(fm.parkFrontLeft, 0.8, abs_tol=1e-6) and math.isclose(fm.parkFrontLeftSide, 1.2, abs_tol=1e-6)
  assert math.isclose(fm.parkRearLeftSide, PARK_NONE_M, abs_tol=1e-6)  # a raw 0 is a blocked sensor, not a reading
  assert math.isclose(fm.parkRearRightSide, 2.0, abs_tol=1e-6)


def test_park_all_twelve_in_code_order():
  # FDS FDC FDM FPM FPC FPS RDS RDC RDM RPM RPC RPS; a missing or 0 reading is nothing (5.1)
  sensors = {"PAM_FrontLeftMiddle": 0.6, "PAM_FrontRightSide": 1.4, "PAM_RearRightMiddle": 0.3, "PAM_RearLeftSide": 0.0}
  msg = messaging.new_message('fmCarState')
  fill_park(msg.fmCarState, sensors)
  got = list(msg.fmCarState.parkSensors)
  assert len(got) == len(PARK_ALL) == 12
  want = [PARK_NONE_M] * 12
  want[2], want[5], want[9] = 0.6, 1.4, 0.3
  assert all(math.isclose(g, w, abs_tol=1e-6) for g, w in zip(got, want, strict=True))
  # Test Mode's raw list keeps the blocked RDS at 0
  raw = list(msg.fmCarState.parkSensorsRaw)
  want[6] = 0.0
  assert all(math.isclose(g, w, abs_tol=1e-6) for g, w in zip(raw, want, strict=True))


def test_park_all_empty_without_sensors():
  msg = messaging.new_message('fmCarState')
  fill_park(msg.fmCarState, None)
  assert len(msg.fmCarState.parkSensors) == 0 and len(msg.fmCarState.parkSensorsRaw) == 0


def test_side_window_keeps_a_short_echo():
  w = ParkSideWindow()
  echo = {"PAM_FrontLeftSide": 1.8}
  assert w.update(echo)["parkFrontLeftSide"] == 1.8
  for _ in range(SIDE_WINDOW_FRAMES - 1):  # the echo is gone, still the closest within the window
    assert w.update({"PAM_FrontLeftSide": 5.1})["parkFrontLeftSide"] == 1.8
  assert w.update({"PAM_FrontLeftSide": 5.1})["parkFrontLeftSide"] == PARK_NONE_M
  assert w.update(None)["parkRearRightSide"] == PARK_NONE_M


def test_rivian_objects_fill():
  msg = messaging.new_message('fmCarState')
  fill_rivian_objects(msg.fmCarState, (FrontObject(0, 12.0, 0.5, 1.5, 0.1), FrontObject(3, 45.0, -2.0, -10.0, 0.0)))
  fm = msg.fmCarState
  assert fm.rivianObjectsFresh and len(fm.rivianObjects) == 2
  o = fm.rivianObjects[1]
  assert (o.slot, o.distance, o.lateral, o.speed, o.lateralSpeed) == (3, 45.0, -2.0, -10.0, 0.0)


def test_rivian_objects_not_fresh_or_empty():
  msg = messaging.new_message('fmCarState')
  fill_rivian_objects(msg.fmCarState, None)
  assert not msg.fmCarState.rivianObjectsFresh and len(msg.fmCarState.rivianObjects) == 0
  fill_rivian_objects(msg.fmCarState, ())
  assert msg.fmCarState.rivianObjectsFresh and len(msg.fmCarState.rivianObjects) == 0


def test_brake_feedback_fill():
  # the VDM's standstill hold, route 0000014a --6 (decoded values, as carstate.brake_feedback gives them)
  fb = {"VDM_LfcRequestType": 2.0, "VDM_LfcActiveRequest": 1.0, "VDM_Lfc_BrakeTorqueRequest": -846.0,
        "VDM_BrakeLightRequest": 1.0, "VDM_EpbRequest": 0.0, "ESP_BrkTrq": -828.0, "ESP_Lfc_Active": 1.0,
        "ESP_Hhc_Active": 0.0, "ESP_BrakeLightActive": 1.0}
  msg = messaging.new_message('fmCarState')
  fill_brake(msg.fmCarState, fb)
  fm = msg.fmCarState
  assert fm.brakeFeedbackFresh and fm.vdmLfcRequestType == 2 and fm.vdmLfcActive and fm.espLfcActive
  assert fm.vdmBrakeTorqueRequest == -846.0 and fm.espBrakeTorque == -828.0
  assert fm.vdmBrakeLightRequest and fm.espBrakeLightActive and not fm.espHhcActive and fm.vdmEpbRequest == 0


def test_brake_feedback_not_fresh_leaves_zeros():
  msg = messaging.new_message('fmCarState')
  fill_brake(msg.fmCarState, None)
  fm = msg.fmCarState
  assert not fm.brakeFeedbackFresh and fm.vdmLfcRequestType == 0 and fm.espBrakeTorque == 0.0


def test_full_lane_geometry_from_real_can():
  # Decode raw MSB-first bits independently of the DBC. Include both signs and distinct cubic fields.
  from opendbc.car.rivian.tests.test_fm_front_object import LANES_0X2A3, research_bits

  for payload in LANES_0X2A3:
    data = bytes.fromhex(payload)
    cp = CANParser(FRONT_CAMERA_DBC, [("FO_LaneLines", math.nan)], FRONT_CAMERA_BUS)
    cp.update([(0, [(0x2a3, data, FRONT_CAMERA_BUS)])])
    fm = messaging.new_message('fmCarState').fmCarState
    fill_rivian_lanes(fm, {"FO_LaneLines": dict(cp.vl["FO_LaneLines"])})
    assert fm.rivianGeometryValid
    for line, start, cubic in [(fm.rivianLeftGeometry, 120, 168), (fm.rivianRightGeometry, 272, 344)]:
      assert line.offset == research_bits(data, start, 11, False)
      assert line.heading == research_bits(data, start + 14, 10, False)
      assert line.quadratic == research_bits(data, start + 24, 16, False)
      assert line.cubic == research_bits(data, cubic, 16, False)
