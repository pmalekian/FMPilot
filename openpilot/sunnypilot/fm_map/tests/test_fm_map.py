"""FM Pilot map: the road file, junction picks with lanes going our way, one-way / divided roads, MapAssist."""
import math

import numpy as np
import pytest

from openpilot.sunnypilot.fm_map.core import MapAssist
from openpilot.sunnypilot.fm_map.roadfile import CLASSES, UNKNOWN, RoadFile, RoadMap, cell_keys, lanes_our_way

LAT0, LON0 = 41.9, -88.0
KX = math.cos(math.radians(LAT0)) * 6371000.0 * math.pi / 180
KY = 6371000.0 * math.pi / 180


def ll(x, y):
  return LAT0 + y / KY, LON0 + x / KX


def write_roads(path, roads):
  """roads: (points [(x, y) m], class, oneway, lanes, fwd, bwd, turn (lf, rf, lb, rb), name). Densified every 20 m."""
  lat, lon, start, attrs, names = [], [], [0], [], []
  for pts, cls, ow, lanes, fwd, bwd, turn, name in roads:
    dense = []
    for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:], strict=True):
      n = max(1, int(math.hypot(x1 - x0, y1 - y0) / 20))
      dense += [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n)]
    dense.append(pts[-1])
    la, lo = zip(*[ll(x, y) for x, y in dense], strict=True)
    lat += [round(v * 1e7) for v in la]
    lon += [round(v * 1e7) for v in lo]
    start.append(start[-1] + len(dense))
    if name not in names:
      names.append(name)
    attrs.append((CLASSES.index(cls), ow, lanes, fwd, bwd, *turn, names.index(name)))
  lat, lon = np.array(lat, dtype=np.int32), np.array(lon, dtype=np.int32)
  way_of = np.repeat(np.arange(len(attrs)), np.diff(start))
  pairs = np.unique(cell_keys(lat * 1e-7, lon * 1e-7) * 1_000_000 + way_of)
  keys, cw = pairs // 1_000_000, (pairs % 1_000_000).astype(np.int32)
  cells, cs = np.unique(keys, return_index=True)
  at = np.array(attrs)
  np.savez_compressed(path, lat=lat, lon=lon, start=np.array(start, dtype=np.int32), cells=cells,
                      cell_start=np.append(cs, len(cw)).astype(np.int32), cell_ways=cw, cls=at[:, 0].astype(np.uint8),
                      oneway=at[:, 1].astype(np.int8), lanes=at[:, 2].astype(np.uint8), lanes_fwd=at[:, 3].astype(np.uint8),
                      lanes_bwd=at[:, 4].astype(np.uint8), turn=at[:, 5:9].astype(np.uint8), name=at[:, 9].astype(np.int32),
                      names=np.array(names), meta=np.array("{}"))


NO_TURN = (UNKNOWN,) * 4


@pytest.fixture
def road_map(tmp_path):
  p = tmp_path / "fm-roads.npz"
  write_roads(p, [
    ([(0, -400), (0, 400)], "secondary", 0, 4, 2, 2, (2, 1, UNKNOWN, UNKNOWN), "North Ave"),  # drawn south -> north
    ([(-300, 0), (300, 0)], "residential", 0, 2, 0, 0, NO_TURN, "East St"),  # drawn west -> east, no per-direction tags
    ([(-300, 92), (300, 92)], "primary", 1, 3, 0, 0, NO_TURN, "Divided Rd"),  # eastbound half
    ([(300, 108), (-300, 108)], "primary", 1, 2, 0, 0, NO_TURN, "Divided Rd"),  # westbound half (drawn east -> west)
    ([(0, -250), (-120, -250)], "service", 0, 0, 0, 0, NO_TURN, ""),  # a lot entrance on the left
  ])
  return RoadMap(RoadFile(str(p)))


def picks(m, x, y, heading, side):
  la, lo = ll(x, y)
  m.update(la, lo)
  return m.pick(m.local(la, lo)[0], heading, side)


def test_lanes_our_way():
  assert lanes_our_way(1, 3, 0, 0, 1) == 3
  assert lanes_our_way(0, 4, 2, 2, -1) == 2
  assert lanes_our_way(0, 4, 0, 0, 1) == 2
  assert lanes_our_way(0, 3, 0, 0, 1) == 0  # odd: a center turn lane
  assert lanes_our_way(0, 0, 0, 0, 1) == 0


def test_current_road_and_its_lanes_both_ways(road_map):
  p = picks(road_map, 0, -60, 0.0, 1)
  assert p.name == "North Ave" and p.road_class == "secondary" and p.two_way and p.lanes_our_way == 2
  assert (p.turn_left, p.turn_right) == (2, 1)
  p = picks(road_map, 0, 60, 180.0, 1)
  assert p.name == "North Ave" and p.lanes_our_way == 2 and (p.turn_left, p.turn_right) == (UNKNOWN, UNKNOWN)


def test_junction_ahead_each_side(road_map):
  r = picks(road_map, 0, -50, 0.0, 1)
  assert r.streets and r.streets[0].name == "East St" and r.streets[0].distance == pytest.approx(50, abs=3)
  assert r.streets[0].angle == pytest.approx(90, abs=5) and r.streets[0].lanes_our_way == 1
  lft = picks(road_map, 0, -50, 0.0, -1)
  assert lft.streets[0].name == "East St" and lft.streets[0].angle == pytest.approx(-90, abs=5)


def test_divided_road_right_takes_the_near_half_left_the_far_half(road_map):
  r = picks(road_map, 0, 40, 0.0, 1)
  assert r.streets[0].name == "Divided Rd" and r.streets[0].distance == pytest.approx(52, abs=3)
  assert r.streets[0].lanes_our_way == 3 and not r.streets[0].two_way
  lft = picks(road_map, 0, 40, 0.0, -1)
  assert lft.streets[0].name == "Divided Rd" and lft.streets[0].distance == pytest.approx(68, abs=3)
  assert lft.streets[0].lanes_our_way == 2


def test_service_roads_apart(road_map):
  lft = picks(road_map, 0, -300, 0.0, -1)
  assert lft.services and lft.services[0].service and not any(s.name == "" for s in lft.streets)


def test_nothing_ahead_beyond_range(road_map):
  r = picks(road_map, 0, -200, 0.0, 1)
  assert not r.streets


def test_map_assist_status_and_picks(road_map):
  nav = MapAssist(None)
  assert nav.tick(0.0).status == "noMap"
  nav = MapAssist(road_map)
  assert nav.tick(0.0).status == "noFix"
  la, lo = ll(0, -60)
  nav.on_gps(1.0, lo, la, 1.0, 0.0, 2.0)  # too slow for a course
  assert nav.tick(1.0).status == "noHeading"
  nav.on_gps(1.1, lo, la, 8.0, 0.0, 2.0)
  nav.on_car(8.0)
  s = nav.tick(1.1)
  assert s.status == "ok" and s.right.streets[0].name == "East St" and s.left.name == "North Ave"
  assert nav.tick(10.0).status == "noFix"  # the fix is too old
  la, lo = ll(500, 500)
  nav.on_gps(11.0, lo, la, 8.0, 0.0, 2.0)
  assert nav.tick(11.0).status == "offRoad"


def test_heading_follows_yaw_between_fixes(road_map):
  nav = MapAssist(road_map)
  la, lo = ll(0, -60)
  nav.on_gps(1.0, lo, la, 8.0, 0.0, 2.0)
  for i in range(21):  # 90 deg right in 1 s
    nav.on_pose(1.0 + i * 0.05, math.radians(90.0))
  assert nav.heading == pytest.approx(90.0, abs=6.0)


def test_fm_map_message_fill(road_map):
  import openpilot.cereal.messaging as messaging
  from openpilot.sunnypilot.fm_map.mapd import fill_message
  nav = MapAssist(road_map)
  la, lo = ll(0, 40)
  nav.on_gps(1.0, lo, la, 8.0, 0.0, 2.0)
  s = nav.tick(1.0)
  msg = messaging.new_message("fmMap")
  fill_message(msg.fmMap, s, 1.5)
  m = msg.fmMap
  assert str(m.status) == "ok" and m.roadName == "North Ave" and m.twoWay and m.lanesOurWay == 2
  assert m.turnLanesLeft == 2 and m.turnLanesRight == 1
  assert m.right.valid and m.right.name == "Divided Rd" and m.right.lanesOurWay == 3 and not m.right.twoWay
  assert m.left.valid and m.left.lanesOurWay == 2 and m.left.distance > m.right.distance
