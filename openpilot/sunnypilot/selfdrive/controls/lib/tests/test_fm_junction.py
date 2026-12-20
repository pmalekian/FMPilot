"""FM Junction Geometry (fm_junction, FM_TurnJunction): the closed-form path, the heading-to-go law, the Mapbox step
reader, the OSM junction lookup and fm_turnd's log fill. Checks the math, not replays."""
import itertools
import math

import numpy as np

from openpilot.cereal import messaging
from openpilot.sunnypilot.selfdrive.controls.lib import fm_junction as FJ
from openpilot.sunnypilot.selfdrive.controls.lib.fm_osm_map import OsmGraph, edges_from_ways

LAT0, LON0 = 41.9, -88.2
M = 111320.0
MPH = 0.44704


def ll(north_m, east_m):
  return LAT0 + north_m / M, LON0 + east_m / (M * math.cos(math.radians(LAT0)))


def graph(ways):
  lat, lon, way_of, lanes, oneway, names, speed = [], [], [], [], [], [], []
  for i, (pts, ln, ow, nm, sp) in enumerate(ways):
    for n, e in pts:
      a, b = ll(n, e)
      lat.append(a)
      lon.append(b)
      way_of.append(i)
    lanes.append(ln)
    oneway.append(ow)
    names.append(nm)
    speed.append(sp)
  g = OsmGraph()
  g.add_area((0, 0), edges_from_ways(np.array(lat), np.array(lon), np.array(way_of), np.array(lanes), np.array(oneway),
                                     names, np.array(speed, dtype=np.float32)))
  return g


# ---- the path

def test_arterial_turns_match_his_turn_speeds():
  art = FJ.Road(2, 4, False, 0.0, 3.5)
  p = FJ.junction_path(90, art, 1, art, 1, 12.0)        # right, curb lane to curb lane
  assert p.valid and abs(p.radius - 13.75) < 0.05 and p.limit == "gate"
  assert abs(p.v_turn / MPH - 12.5) < 1.0                 # his right-turn median 12.5 mph
  divided = FJ.Road(2, 4, False, 4.0, 3.5)
  p = FJ.junction_path(-90, art, 0, divided, 0, 12.0)     # left onto a road with a 4 m median, nearest lane
  assert p.valid and abs(p.radius - 15.75) < 0.05
  assert abs(p.v_turn / MPH - 13.7) < 1.0                 # his left-turn median 13.7 mph
  assert p.sw_angle > 0 and FJ.junction_path(90, art, 1, art, 1, 12.0).sw_angle < 0   # + left, like carState


def test_residential_corners_are_tighter():
  res = FJ.Road(1, 2, False, 0.0, 3.3)
  r = FJ.junction_path(90, res, 0, res, 0, 7.5)
  left = FJ.junction_path(-90, res, 0, res, 0, 7.5)
  assert 8.0 < r.radius < 10.5 and 7.0 < left.radius < 9.0
  assert r.turn_in_x < r.arc_start_x < 0                  # steering starts before the arc, both before the node


def test_radius_grows_as_the_turn_gets_shallower():
  res = FJ.Road(1, 2, False, 0.0, 3.3)
  radii = [FJ.junction_path(a, res, 0, res, 0, 7.5).radius for a in (30, 45, 60, 90, 120)]
  assert all(x > y for x, y in itertools.pairwise(radii))
  assert not FJ.junction_path(10, res, 0, res, 0, 7.5).valid   # a bend, not a junction


def test_arc_is_tangent_to_both_lane_lines():
  art = FJ.Road(2, 4, False, 0.0, 3.5)
  for ang in (60, 90, -90, 120):
    p = FJ.junction_path(ang, art, 1 if ang > 0 else 0, art, 1 if ang > 0 else 0, 12.0)
    D = math.radians(ang)
    s = 1 if ang > 0 else -1
    # arc start on L1 at (arc_start_x, y_in), heading +x; centre on the turn side
    cx, cy = p.arc_start_x, p.y_in + s * p.radius
    # the arc's end point after turning D, then its distance to L2 must be 0 with heading along u2
    ex = cx + p.radius * math.sin(abs(D))
    ey = cy - s * p.radius * math.cos(abs(D))
    n2 = (-math.sin(D), math.cos(D))
    assert abs(ex * n2[0] + ey * n2[1] - p.y_out) < 1e-6


def test_wider_curb_return_allows_a_bigger_radius():
  res = FJ.Road(1, 2, False, 0.0, 3.3)
  assert FJ.junction_path(90, res, 0, res, 0, 12.0).radius > FJ.junction_path(90, res, 0, res, 0, 7.5).radius


def test_divided_road_shift_keeps_the_landing_line():
  rec = FJ.Road(2, 2, True, 0.0, 3.5)
  whole, shift = FJ.divided(rec, 15.0)
  assert whole.median > 0 and not whole.one_way and shift < 0
  # the landing lane line from the node: curb lane of our carriageway = +1.75 m right of our carriageway's centre
  assert abs(whole.lane_offset(1) + shift - 1.75) < 1e-6


# ---- heading to go

def test_kappa_to_go_is_exact_on_the_arc():
  R, side = 12.0, 1
  for psi in (80.0, 45.0, 20.0):
    y = R * (1 - math.cos(math.radians(psi)))
    assert abs(FJ.kappa_to_go(psi, y, side) - 1 / R) < 1e-9
    assert abs(FJ.kappa_to_go(-psi, y, -1) + 1 / R) < 1e-9   # left: negative curvature
  assert FJ.kappa_to_go(1.0, 5.0, 1) == 0.0                    # done turning
  assert FJ.kappa_to_go(40.0, -1.0, 1) == 0.0                  # already past the line


def test_tracker_reads_one_over_r_while_driving_the_arc():
  """drive the computed path (straight, arc, straight) with exact yaw rate; the tracker's kappa_geo should be 1/R on
  the arc and the turn should finish"""
  res = FJ.Road(1, 2, False, 0.0, 3.3)
  p = FJ.junction_path(90, res, 0, res, 0, 7.5)
  node = ll(0, 0)
  j = FJ.Junction(valid=True, distance=50.0, lat=node[0], lon=node[1], bearing_in=0.0, bearing_out=90.0,
                  turn_angle=90.0, side=1, path=p)
  t = FJ.TurnTrack()
  v, dt = 5.0, 0.05
  # junction frame = north (x) / east (y): start 50 m before the node in the approach lane
  x, y, h = -50.0, p.y_in, 0.0
  ks = []
  t.arm(j, 0.0)
  assert t.active
  for _ in range(2000):
    on_arc = x >= p.arc_start_x and h < 90.0 - 1e-9
    yaw = v / p.radius if on_arc else 0.0
    h_new = min(90.0, h + math.degrees(yaw * dt))
    hm = math.radians((h + h_new) / 2)
    x, y, h = x + v * dt * math.cos(hm), y + v * dt * math.sin(hm), h_new
    lat, lon = ll(x, y)
    psi, _, k = t.update(lat, lon, yaw, v, dt)
    if on_arc and 10.0 < psi < 80.0:
      ks.append(k)
    if not t.active:
      break
  assert len(ks) > 10 and abs(np.median(ks) * p.radius - 1.0) < 0.05
  assert not t.active and h > 85.0   # done within DONE_DEG of the new heading


# ---- Mapbox steps

def mapbox_steps():
  def step(lon, lat, bin_, bout, typ, mod, dist, inter=None, coords=None, banners=None):
    return {"maneuver": {"location": [lon, lat], "bearing_before": bin_, "bearing_after": bout, "type": typ,
                         "modifier": mod}, "distance": dist, "intersections": inter or [],
            "geometry": {"coordinates": coords or [[lon, lat]]}, "bannerInstructions": banners or []}
  a, b, c = ll(0, 0), ll(300, 0), ll(300, 200)
  lanes = [{"valid": False, "active": False, "indications": ["left"]},
           {"valid": False, "active": False, "indications": ["straight"]},
           {"valid": True, "active": False, "indications": ["straight", "right"]},
           {"valid": True, "active": True, "indications": ["right"]}]
  inter_b = {"location": [b[1], b[0]], "bearings": [0, 90, 180, 270], "entry": [True, True, False, True], "in": 2,
             "out": 1, "lanes": lanes, "traffic_signal": True, "mapbox_streets_v8": {"class": "street"}}
  inter_a_end = {"location": [b[1], b[0]], "mapbox_streets_v8": {"class": "primary"}}
  return [step(a[1], a[0], 0, 0, "depart", "", 300.0, [{"bearings": [0], "entry": [True]}, inter_a_end],
               [[a[1], a[0]], [b[1], b[0]]]),
          step(b[1], b[0], 0, 90, "turn", "right", 200.0, [inter_b], [[b[1], b[0]], [c[1], c[0]]]),
          step(c[1], c[0], 90, 90, "arrive", "", 0.0)]


def test_maneuvers_from_steps_and_next():
  d = FJ.maneuvers_from_steps(mapbox_steps())
  assert d["total"] == 500.0 and [m["at"] for m in d["m"]] == [0.0, 300.0, 500.0]
  m = d["m"][1]
  assert m["sig"] and m["rc"] == "street" and m["rc_in"] == "primary" and m["legs"] == 4
  assert [ln["valid"] for ln in m["lanes"]] == [False, False, True, True]
  assert FJ.next_maneuver(d, 450.0) == (1, 250.0)
  assert FJ.next_maneuver(d, 195.0) == (1, -5.0)    # just past the turn: still it (tracking)
  assert FJ.next_maneuver(d, 180.0)[0] == 2         # well past: the next one
  assert FJ.next_maneuver(d, 900.0) is None         # a different (newer) route


def test_approach_lane_picks_the_recommended_lane_nearest_the_turn():
  lanes = FJ.maneuvers_from_steps(mapbox_steps())["m"][1]["lanes"]
  assert FJ.approach_lane(1, lanes, 2) == (3, 4)
  dual_left = [{"valid": True, "active": True}, {"valid": True, "active": True}, {"valid": False}, {"valid": False}]
  assert FJ.approach_lane(-1, dual_left, 2) == (0, 4)
  assert FJ.approach_lane(1, None, 2) == (1, 2)      # no lane data: curb lane


def test_describe_nav_with_osm():
  # Main north (2 lanes each way, 45 mph) meets a two-way 2-lane street east/west at 300 m
  g = graph([([(0, 0), (150, 0), (300, 0), (450, 0)], 4, False, "Main", 20.1),
             ([(300, -200), (300, 0), (300, 200)], 2, False, "Elm", 13.4)])
  d = FJ.maneuvers_from_steps(mapbox_steps())
  m = d["m"][1]
  info = g.junction_info(m["lat"], m["lon"], m["bin"], m["bout"])
  assert info is not None and info["receiving"]["lanes_our"] == 1 and info["approach"]["lanes_our"] == 2
  j = FJ.describe_nav(d, 1, 250.0, info)
  assert j.valid and j.source == "navOsm" and j.side == 1 and abs(j.turn_angle - 90) < 2
  assert j.signal and j.lane_target == 3 and j.lanes_approach == 4 and j.landing_lane == 0
  assert j.lanes_valid == 0b1100 and j.lanes_active == 0b1000
  assert j.path.valid and j.curb_radius == 12.0 and 8.0 < j.path.radius < 25.0
  assert j.next_type == "arrive" and abs(j.next_distance - 200.0) < 1e-6


def test_divided_receiving_road_left_turn_uses_the_far_carriageway():
  # approach north; a divided road east/west at 300 m: eastbound carriageway at 300 m, westbound at 316 m
  g = graph([([(0, 0), (300, 0), (316, 0), (400, 0)], 2, False, "Main", 13.4),
             ([(300, -200), (300, 0), (300, 200)], 2, True, "Divided EB", 20.1),
             ([(316, 200), (316, 0), (316, -200)], 2, True, "Divided WB", 20.1)])
  near = ll(300, 0)
  info = g.junction_info(near[0], near[1], 0.0, 270.0)
  assert info is not None and info["far_node"] and abs(info["lat"] - ll(316, 0)[0]) < 1e-6
  assert info["divided_sep"] is not None and abs(info["divided_sep"] - 16.0) < 1.5
  rec, shift = FJ.divided(FJ.road_from(info["receiving"]), info["divided_sep"])
  assert rec.median > 5.0 and shift < 0


def test_describe_osm_from_the_blinker():
  g = graph([([(0, 0), (100, 0), (200, 0)], 0, False, "Main", 0.0),
             ([(100, 0), (100, 80)], 0, False, "East St", 0.0)])
  look = g.look_ahead(*ll(10, 0), heading=0.0)
  j = FJ.describe_osm(look, 1, g.junction_info)
  assert j.valid and j.source == "osm" and j.osm_matched and abs(j.distance - 90) < 1 and j.path.valid
  assert not FJ.describe_osm(look, -1, g.junction_info).valid   # nothing to the left


def test_fm_turnd_fills_the_log():
  from openpilot.sunnypilot.selfdrive.fm_turnd import JunctionLog

  class P:
    def get_bool(self, k):
      return True

    def get(self, k):
      return FJ.maneuvers_from_steps(mapbox_steps()) if k == "FM_NavManeuvers" else None

  class SM(dict):
    def __init__(self):
      super().__init__()
      import time
      nav = messaging.new_message('navInstruction')
      nav.navInstruction.distanceRemaining = 450.0
      dm = messaging.new_message('deviceMotion')
      dm.deviceMotion.angularVelocityDevice.valid = True
      self['navInstruction'], self['deviceMotion'] = nav.navInstruction, dm.deviceMotion
      fc = messaging.new_message('fmCarState').fmCarState
      fc.rivianLanesFresh, fc.rivianLeftDetected, fc.rivianRightDetected = True, 3, 3
      fc.rivianLeftOffset, fc.rivianRightOffset = -1.7, 1.6
      fc.rivianOuterFresh, fc.rivianOuterRightSeen, fc.rivianOuterRightColor = True, True, 1
      self['fmCarState'] = fc
      self.seen = {'navInstruction': True, 'deviceMotion': True, 'fmCarState': True}
      self.valid = {'navInstruction': True, 'deviceMotion': True, 'fmCarState': True}
      self.recv_time = {'navInstruction': time.monotonic()}

  g = graph([([(0, 0), (150, 0), (300, 0), (450, 0)], 4, False, "Main", 20.1),
             ([(300, -200), (300, 0), (300, 200)], 2, False, "Elm", 13.4)])
  jl = JunctionLog(P())
  jl.refresh()
  msg = messaging.new_message('fmTurnPlan')
  jl.update(SM(), g, None, 0, *ll(50, 0), 0.0, 10.0, 0.2, msg.fmTurnPlan)
  jo = msg.fmTurnPlan.junction
  assert jo.valid and jo.source == "navOsm" and jo.pathValid and jo.signal and jo.laneTarget == 3
  assert 200 < jo.distance < 260 and jo.turnInDistance < jo.distance and jo.lanesValid == 0b1100
  assert abs(jo.laneWidthMeasured - 3.3) < 1e-4 and jo.egoFromRight == 1 and jo.inTargetLane == 0  # move right first

  # the blinker wins (Dec 20, off the route): when Turn Plan made the blinker an OSM turn, the junction is OSM's road on
  # the blinker side, not the route's next turn; otherwise the route's, as before
  look = g.look_ahead(*ll(250, 0), heading=0.0)
  for blinker_osm, source in ((True, "osm"), (False, "navOsm")):
    msg = messaging.new_message('fmTurnPlan')
    jl.update(SM(), g, look, 1, *ll(250, 0), 0.0, 10.0, 0.2, msg.fmTurnPlan, blinker_osm=blinker_osm)
    jo = msg.fmTurnPlan.junction
    assert jo.valid and jo.source == source, (blinker_osm, jo.source)
    if blinker_osm:
      assert abs(jo.distance - 50) < 2 and jo.turnAngle > 0 and jo.pathValid


def test_rivian_lanes():
  fc = messaging.new_message('fmCarState').fmCarState
  assert FJ.rivian_lanes(fc).width == 0.0                    # not fresh: nothing
  fc.rivianLanesFresh, fc.rivianLeftDetected, fc.rivianRightDetected = True, 3, 2   # right line only coasting
  fc.rivianLeftOffset, fc.rivianRightOffset = -1.7, 1.6
  fc.rivianLeftSeen, fc.rivianLeftColor = True, 2            # yellow on the left
  fc.rivianOuterFresh, fc.rivianOuterRightSeen, fc.rivianOuterRightColor = True, True, 0   # road edge on the right
  rl = FJ.rivian_lanes(fc)
  assert rl.width == 0.0 and rl.from_left == 0 and rl.from_right == 0
  j = FJ.Junction(side=1, lane_target=1, lanes_approach=2)
  assert FJ.in_target_lane(j, rl) == 1
  j = FJ.Junction(side=1, lane_target=0, lanes_approach=2)  # a middle / non-curb target can't be told
  assert FJ.in_target_lane(j, rl) == -1


def test_mapbox_receiving_lanes_fill_an_untagged_road():
  steps = mapbox_steps()
  steps[1]["intersections"].append({"location": [0, 0], "lanes": [
    {"valid": True, "indications": ["left"]}, {"valid": True, "indications": ["straight"]},
    {"valid": True, "indications": ["straight"]}]})
  d = FJ.maneuvers_from_steps(steps)
  assert d["m"][1]["olanes"] == 2
  j = FJ.describe_nav(d, 1, 250.0, None)
  assert j.out_lanes == 2 and j.landing_lane == 1 and j.out_lanes_mapbox == 2   # right turn: curb lane


# ---- the FM OSM file (tools/fm/osm_extract.py): turn:lanes, per-direction lanes, points, restrictions

def test_osm_turn_lanes():
  ln = FJ.osm_turn_lanes("left|through|through;right", 1)
  assert [x["valid"] for x in ln] == [False, False, True] and ln[2]["ind"] == ["through", "right"]
  assert [x["valid"] for x in FJ.osm_turn_lanes("left;reverse|left|through|", -1)] == [True, True, False, False]
  assert [x["valid"] for x in FJ.osm_turn_lanes("left|through|", 1)] == [False, False, True]   # unmarked curb lane
  assert [x["valid"] for x in FJ.osm_turn_lanes("through|merge_to_right", 1)] == [False, False]
  assert FJ.osm_turn_lanes("", 1) == []


def write_full_area(tmp_path, ways, points=(), restrictions=()):
  """an FM OSM file for area (41.75, -88.25) like osm_extract writes. ways: (pts, lanes, oneway, name, speed,
  lanes_fwd, lanes_bwd, turn_fwd, turn_bwd, hwy, flags)"""
  from openpilot.sunnypilot.selfdrive.controls.lib import fm_osm_map as OM
  lat, lon, way_of, turns = [], [], [], [""]
  cols = {k: [] for k in ("lanes", "oneway", "name", "speed", "lanes_fwd", "lanes_bwd", "turn_fwd", "turn_bwd", "hwy",
                          "flags")}
  for i, (pts, ln, ow, nm, sp, lf, lb, tf, tb, hwy, fl) in enumerate(ways):
    for n, e in pts:
      a, b = ll(n, e)
      lat.append(a)
      lon.append(b)
      way_of.append(i)
    for k, v in zip(cols, (ln, ow, nm, sp, lf, lb, tf, tb, hwy, fl), strict=True):
      if k in ("turn_fwd", "turn_bwd"):
        if v not in turns:
          turns.append(v)
        v = turns.index(v)
      cols[k].append(v)
  d = OM.edges_from_ways(np.array(lat), np.array(lon), np.array(way_of), np.array(cols["lanes"]),
                         np.array(cols["oneway"], bool), cols["name"], np.array(cols["speed"], np.float32))
  w = d["name"]
  for k, dt in OM.FULL_EDGE.items():
    d[k] = np.array(cols[k], dt)[w] if k in cols else np.zeros(len(w), dt)
  d["pt_lat"] = np.array([ll(*p[:2])[0] for p in points], np.float64)
  d["pt_lon"] = np.array([ll(*p[:2])[1] for p in points], np.float64)
  d["pt_kind"] = np.array([p[2] for p in points], np.int8)
  d["pt_dir"] = np.zeros(len(points), np.int8)
  d["rs_from"] = np.array([r[0] for r in restrictions], np.int64)
  d["rs_via"] = np.array([int(OM._key(*ll(*r[1]))) for r in restrictions], np.int64)
  d["rs_to"] = np.array([r[2] for r in restrictions], np.int64)
  d["rs_type"] = np.array([r[3] for r in restrictions], np.int8)
  os_dir = tmp_path / "fm_osm"
  os_dir.mkdir(exist_ok=True)
  names = d.pop("names")
  np.savez_compressed(os_dir / "41.75_-88.25.npz", **d, names=np.array(names, dtype=str), turns=np.array(turns, dtype=str))
  m = OM.OsmMap(root=str(tmp_path), cache_dir=str(tmp_path / "cache"))
  m.ensure(*ll(0, 0))
  return m.graph, OM


def test_full_file_turn_lanes_signals_and_restrictions(tmp_path):
  # Main north: 3 lanes northbound at the junction (turn:lanes:forward), 2 southbound; Elm east/west residential
  OM_FLAGS = 8   # FLAG_PARK_RIGHT
  g, _ = write_full_area(tmp_path, [
    ([(0, 0), (300, 0)], 5, False, "Main", 0.0, 3, 2, "left|through|through;right", "", 3, 0),
    ([(300, 0), (450, 0)], 4, False, "Main N", 0.0, 2, 2, "", "", 3, 0),
    ([(300, -200), (300, 0), (300, 200)], 0, False, "Elm", 0.0, 0, 0, "", "", 7, OM_FLAGS)],
    points=[(301, 1, 1), (290, 0, 5), (300, 10, 5)],          # a signal at the node, crosswalks before / after
    restrictions=[(0, (300, 0), 2, 1)])                        # no turn from Main onto Elm (both ways of it)
  assert g.full_areas == 1
  node = ll(300, 0)
  info = g.junction_info(node[0], node[1], 0.0, 90.0)
  assert info["full"] and info["signal"] and info["restricted"]
  assert info["approach"]["lanes_our"] == 3 and info["approach"]["turn_lanes"] == "left|through|through;right"
  assert info["receiving"]["hwy"] == "residential" and info["receiving"]["flags"] == OM_FLAGS
  assert abs(info["crosswalk_in"] - 10) < 1 and abs(info["crosswalk_out"] - 10) < 1
  m = FJ.maneuvers_from_steps(mapbox_steps())
  for x in m["m"]:
    x["lanes"] = []                                            # Mapbox without lane data here
  j = FJ.describe_nav(m, 1, 250.0, info)
  assert j.lane_source == "osm" and j.lane_target == 2 and j.lanes_approach == 3 and j.lanes_valid == 0b100
  assert j.restricted and j.out_parking and j.osm_class_out == "residential" and j.osm_full
  # southbound on Main the backward direction has no turn:lanes and 2 lanes
  info_s = g.junction_info(node[0], node[1], 180.0, 90.0)
  assert info_s is None or info_s["approach"] is None or info_s["approach"]["turn_lanes"] == ""


def test_mapd_tile_areas_still_load_without_the_extra_tags():
  g = graph([([(0, 0), (100, 0), (200, 0)], 2, False, "Main", 0.0), ([(100, 0), (100, 80)], 0, False, "East", 0.0)])
  info = g.junction_info(*ll(100, 0), 0.0, 90.0)
  assert info is not None and not info["full"] and info["approach"]["turn_lanes"] == "" and not info["restricted"]


def test_fm_turnd_fills_a_divided_road_without_numpy_types():
  """Dec 18 drive: on divided roads fm_turnd raised at outDivided (a numpy bool) and lost the rest of the message."""
  from openpilot.sunnypilot.selfdrive.fm_turnd import JunctionLog

  class P:
    def get_bool(self, k):
      return True

    def get(self, k):
      return FJ.maneuvers_from_steps(mapbox_steps()) if k == "FM_NavManeuvers" else None

  import time

  class SM(dict):
    def __init__(self):
      super().__init__()
      nav = messaging.new_message('navInstruction')
      nav.navInstruction.distanceRemaining = 450.0
      dm = messaging.new_message('deviceMotion')
      self['navInstruction'], self['deviceMotion'] = nav.navInstruction, dm.deviceMotion
      self['fmCarState'] = None
      self.seen = {'navInstruction': True, 'deviceMotion': True, 'fmCarState': False}
      self.valid = {'navInstruction': True, 'deviceMotion': True, 'fmCarState': False}
      self.recv_time = {'navInstruction': time.monotonic()}

  # Main north meets a divided road at 300 m: eastbound carriageway (our right turn) at 300 m, westbound at 316 m
  g = graph([([(0, 0), (150, 0), (300, 0), (316, 0), (450, 0)], 4, False, "Main", 20.1),
             ([(300, -200), (300, 0), (300, 200)], 2, True, "Divided EB", 20.1),
             ([(316, 200), (316, 0), (316, -200)], 2, True, "Divided WB", 20.1)])
  jl = JunctionLog(P())
  jl.refresh()
  msg = messaging.new_message('fmTurnPlan')
  jl.update(SM(), g, None, 0, *ll(50, 0), 0.0, 10.0, 0.2, msg.fmTurnPlan)
  jo = msg.fmTurnPlan.junction
  assert jo.valid and jo.outDivided and jo.outMedian > 0 and jo.pathValid and jo.osmMatched
