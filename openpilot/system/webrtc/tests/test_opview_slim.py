import json

from openpilot.cereal import log
from openpilot.system.webrtc import opview_slim
from openpilot.system.webrtc.webrtcd import incoming_services


def _reader(service, build):
  ev = log.Event.new_message()
  build(ev.init(service))
  return getattr(ev.as_reader(), service)


class TestOpviewSlim:
  def test_keeps_only_listed_fields_and_rounds(self):
    def build(cs):
      cs.vEgo = 17.123456789
      cs.leftBlinker = True
      cs.gearShifter = "drive"
      cs.cruiseState.enabled = True
      cs.cruiseState.speed = 30.
      cs.steeringPressed = True  # not read by opview
    out = opview_slim.slim("carState", _reader("carState", build))
    assert out["vEgo"] == 17.123
    assert out["leftBlinker"] is True
    assert out["gearShifter"] == "drive"
    assert out["cruiseState"] == {"enabled": True}
    assert "steeringPressed" not in out
    json.dumps(out)

  def test_union_keeps_the_active_member(self):
    def build(cs):
      cs.curvature = 0.001234567
      cs.lateralControlState.init("torqueState").saturated = True
    out = opview_slim.slim("controlsState", _reader("controlsState", build))
    assert out["lateralControlState"] == {"torqueState": {"saturated": True}}
    # curvature keeps six places: the angle-steering torque bar is drawn from it
    assert out["curvature"] == 0.001235

  def test_leads(self):
    def build(rs):
      rs.leadOne.present = True
      rs.leadOne.dRel = 30.4567
      rs.leadOne.radar = True
    out = opview_slim.slim("radarState", _reader("radarState", build))
    assert out["leadOne"]["present"] is True
    assert out["leadOne"]["dRel"] == 30.457
    assert out["leadOne"]["radar"] is True
    assert "aLeadTau" not in out["leadOne"]

  def test_list_of_structs(self):
    ev = log.Event.new_message()
    events = ev.init("onroadEvents", 1)
    events[0].overrideLongitudinal = True
    out = opview_slim.slim("onroadEvents", ev.as_reader().onroadEvents)
    assert out[0]["overrideLongitudinal"] is True

  def test_lane_centering_keeps_a_small_correction(self):
    def build(cc):
      lc = cc.laneCentering
      lc.active = True
      lc.correction = 0.000123456
      lc.offset = 0.123456
      lc.singleLine = True
      lc.lineSide = -1
      cc.init("params", 1)[0].key = "SomeParam"  # not read by opview
    out = opview_slim.slim("carControlSP", _reader("carControlSP", build))
    lc = out["laneCentering"]
    assert lc["correction"] == 0.000123
    assert lc["offset"] == 0.123
    assert lc["active"] is True and lc["singleLine"] is True and lc["lineSide"] == -1
    assert "params" not in out
    json.dumps(out)

  def test_lane_guard_state(self):
    # EVPilot's Lane Guard (FM Pilot port): sent beside laneCentering, its small curvature kept to six places
    def build(cc):
      lg = cc.laneGuard
      lg.enabled = lg.active = True
      lg.pausedReason = "laneChange"
      lg.curvature = -0.000234567
      lg.source = "roadEdge"
      lg.rightEdgeGuarded = lg.leftLineGuarded = True
      lg.leftGap, lg.rightGap = 0.4567, -0.0123
      lg.leftObjectGap = 0.3  # not read by opview
      lg.centeringCut = 0.0001  # not read by opview
    out = opview_slim.slim("carControlSP", _reader("carControlSP", build))
    lg = out["laneGuard"]
    assert lg["curvature"] == -0.000235
    assert lg["enabled"] is True and lg["active"] is True and lg["pausedReason"] == "laneChange" and lg["source"] == "roadEdge"
    assert lg["leftLineGuarded"] is True and lg["rightEdgeGuarded"] is True and lg["rightLineGuarded"] is False
    assert lg["leftGap"] == 0.457 and lg["rightGap"] == -0.012
    assert "leftObjectGap" not in lg and "centeringCut" not in lg
    assert "laneCentering" in out
    json.dumps(out)

  def test_unlisted_service_is_sent_whole_with_rounded_floats(self):
    out = opview_slim.slim("lateralDelay", _reader("lateralDelay", lambda d: setattr(d, "lateralDelay", 0.123456789)))
    assert out["lateralDelay"] == 0.123

  def test_rates(self):
    assert opview_slim.min_gap_s("modelV2") is None
    assert opview_slim.min_gap_s("longitudinalPlan") > opview_slim.min_gap_s("carState")
    assert opview_slim.min_gap_s("someNewService") == 0.9 / opview_slim.OPVIEW_DEFAULT_RATE_HZ


def test_opview_takes_nothing_in():
  assert incoming_services(["testJoystick"], opview=True) == []
  assert incoming_services(["testJoystick"], opview=False) == ["testJoystick"]


def test_longitudinal_plan_explicitly_empty():
  for source in ('e2e', 'cruise'):
    def build(plan, source=source):
      plan.allowThrottle = False
      plan.longitudinalPlanSource = source
      plan.speeds = [25.] * 33
      plan.accels = [0.1] * 33
      plan.jerks = [0.] * 33
    message = _reader('longitudinalPlan', build)
    assert len(message.speeds) == 33
    assert message.allowThrottle is False
    assert opview_slim.slim('longitudinalPlan', message) == {}
    assert json.dumps(opview_slim.slim('longitudinalPlan', message)) == '{}'


# EVPilot's opview extras (evpilotgo/openpilot test_opview_slim.py), on AP's opview core
EVP_SERVICES = ("vehicleParameters", "gpsLocationExternal", "gpsLocation", "navInstruction")


def test_every_listed_field_exists():
  # a typo or a schema change must fail here, not leave the app without a readout. pick() skips unknown fields and
  # AP's list names services and fields of other branches, so this is strict only for the services EVPilot's extras add
  for service in EVP_SERVICES:
    spec = opview_slim.OPVIEW_FIELDS[service]
    out = opview_slim.slim(service, getattr(log.Event.new_message(**{service: {}}).as_reader(), service))
    json.dumps(out)
    assert set(out) == set(spec), service


def test_torque_bar_roll_keeps_its_precision():
  out = opview_slim.slim("vehicleParameters", _reader("vehicleParameters", lambda vp: setattr(vp, "roll", 0.0261799)))
  assert out == {"roll": 0.02618}


def test_gps_keeps_position_to_the_centimetre():
  def build(g):
    g.latitude, g.longitude, g.bearingDeg, g.hasFix = 32.776664912, -96.796988334, 271.23456, True
    g.altitude = 150.0  # not read by opview
  for service in ("gpsLocationExternal", "gpsLocation"):
    out = opview_slim.slim(service, _reader(service, build))
    assert out["latitude"] == 32.7766649 and out["longitude"] == -96.7969883
    assert out["bearingDeg"] == 271.235 and out["hasFix"] is True and "altitude" not in out


def test_nav_route_is_thinned_and_keeps_its_ends():
  n = 5000
  def build(r):
    coords = r.init("coordinates", n)
    for i, c in enumerate(coords):
      c.latitude, c.longitude = 32.0 + i * 1e-4, -97.0 - i * 1e-4
  out = opview_slim.slim("navRoute", _reader("navRoute", build))
  pts = out["coordinates"]
  assert len(pts) == opview_slim.NAV_ROUTE_MAX_POINTS
  assert pts[0] == [32.0, -97.0] and pts[-1] == [round(32.0 + (n - 1) * 1e-4, 5), round(-97.0 - (n - 1) * 1e-4, 5)]
  assert len(json.dumps(out)) < 60_000
  assert opview_slim.slim("navRoute", _reader("navRoute", lambda r: r.init("coordinates", 3)))["coordinates"] == [[0.0, 0.0]] * 3
  assert opview_slim.slim("navRoute", _reader("navRoute", lambda r: None)) == {"coordinates": []}


def test_nav_instruction_and_lanes():
  def build(ni):
    ni.maneuverPrimaryText = "Main St"
    ni.maneuverDistance = 152.4567
    ni.maneuverType = "turn"
    ni.maneuverModifier = "left"
    m = ni.init("allManeuvers", 1)[0]
    m.distance, m.type, m.modifier = 152.4567, "turn", "left"
    lane = ni.init("lanes", 1)[0]
    lane.directions = ["straight", "slightRight"]
    lane.active, lane.activeDirection = True, "slightRight"
  out = opview_slim.slim("navInstruction", _reader("navInstruction", build))
  assert out["maneuverPrimaryText"] == "Main St" and out["maneuverDistance"] == 152.457
  assert out["allManeuvers"] == [{"distance": 152.457, "type": "turn", "modifier": "left"}]
  assert out["lanes"] == [{"directions": ["straight", "slightRight"], "active": True, "activeDirection": "slightRight"}]


def test_new_services_have_rates():
  assert opview_slim.min_gap_s("navRoute") == 0.9 / 5.
  assert opview_slim.min_gap_s("vehicleParameters") == 0.9 / 10.
  assert opview_slim.min_gap_s("navInstruction") == 0.9 / 2.


def test_opview_params_extras():
  from unittest import mock
  from opendbc.car.structs import car
  from openpilot.system.webrtc.device import opview
  values = {"NavigationEnabled": True, "NavDestination": {"latitude": 32.5, "longitude": -97.25}}
  cp = car.CarParams.new_message(brand="rivian", maxLateralAccel=2.3456)
  params = mock.MagicMock()
  params.get.side_effect = lambda key, **kw: cp.to_bytes() if key == "CarParamsPersistent" else values.get(key)
  params.get_bool.side_effect = lambda key: bool(values.get(key))
  proxy = opview.OpviewOutgoingMessageProxy.__new__(opview.OpviewOutgoingMessageProxy)
  proxy.params, proxy._car = params, None
  out = proxy._opview_params()
  assert out["CarBrand"] == "rivian" and out["CarMaxLateralAccel"] == 2.346
  assert out["NavigationEnabled"] is True and out["NavDestination"] == {"latitude": 32.5, "longitude": -97.25}
  assert out["LaneGuardEnabled"] is False  # EVPilot's Lane Guard (FM Pilot port), off unless set
  json.dumps(out)
  params.get.side_effect = lambda key, **kw: None  # no CarParamsPersistent yet: no torque bar scale, as on EVPilot
  proxy._car = None
  out = proxy._opview_params()
  assert out["CarBrand"] == "" and "CarMaxLateralAccel" not in out and out["NavDestination"] is None
