"""
FM Pilot map: the road file on the comma and the roads around the truck.

The file is built on a PC by tools/fm/fm_map_build.py from OpenStreetMap (map data (c) OpenStreetMap contributors,
ODbL 1.0): every drivable road within a radius, with its class, one-way, lanes (total / forward / backward), lanes
marked for left and right turns (per direction) and its name, plus a cell index. Here the roads near the truck are
turned into points every POINT_SPACING m in local metres (x east, y north) with the road's own direction at each
point, and two questions are answered: which road is the truck on (and how many lanes go its way), and which road leaves
it toward a side within RANGE m (and how many lanes would go the truck's way after turning onto it).

Junction finding is FM Pilot's Nav Assist (Nov 16-17, fm-dev-nav-settle, sunnypilot/fm_nav/roads.py) on this file:
roads now carry their direction, so a one-way road (either half of a divided road) only counts as a turn when the truck
may drive it that way.
"""
import math
from dataclasses import dataclass, field

import numpy as np

CLASSES = ("motorway", "trunk", "primary", "secondary", "tertiary", "unclassified", "residential", "service",
           "living_street", "road", "motorway_link", "trunk_link", "primary_link", "secondary_link", "tertiary_link")
SERVICE = {CLASSES.index("service")}
UNKNOWN = 255
CELL = (0.003, 0.004)  # deg lat, lon; must match the file's
POINT_SPACING = 2.0  # m between road points
RELOAD = 120.0  # m the truck may move before the nearby roads are gathered again
RANGE = 80.0  # m ahead a turn is looked for
BEHIND = 2.0  # m behind the truck a junction still counts (GPS lags a little)
NEAR = RANGE + 30.0  # m around the truck searched for other roads
TOUCH = 10.0  # m between two roads' points that makes a junction
JUNCTION_GAP = 25.0  # m along between two separate junctions with the same road
CORRIDOR = (8.0, 0.25)  # a junction lies within 8 m + 25% of its distance of the line straight ahead
LEG = (12.0, 28.0)  # m from the junction where the side road's direction is read
TURN_ANGLE = (35.0, 145.0)  # deg off the truck's heading that counts as a turn to that side
ON_ROAD = 15.0  # m from a road's center line to count as on it
ON_ROAD_ANGLE = 30.0  # deg between the truck's heading and the road's direction
R_EARTH = 6371000.0


def cell_keys(lat: np.ndarray, lon: np.ndarray) -> np.ndarray:
  cy = np.floor(np.asarray(lat) / CELL[0]).astype(np.int64) + 40000
  cx = np.floor(np.asarray(lon) / CELL[1]).astype(np.int64) + 60000
  return cy * 100000 + cx


def lanes_our_way(oneway: int, lanes: int, fwd: int, bwd: int, along: int) -> int:
  """Lanes going the truck's way on a road it drives along (+1) or against (-1) its drawn direction; 0 = not mapped."""
  if oneway != 0:
    return lanes
  n = fwd if along > 0 else bwd
  if n:
    return n
  return lanes // 2 if lanes and lanes % 2 == 0 else 0  # an odd count has a center turn lane: can't split it


@dataclass
class Junction:
  distance: float  # m from the truck to the junction, along its heading
  angle: float  # deg, + right, the side road's direction against the truck's heading
  name: str
  road_class: str
  service: bool
  two_way: bool
  lanes_our_way: int  # lanes going the truck's way after turning onto it; 0 = not mapped
  lanes_total: int
  way: int = -1


@dataclass
class Picks:
  way: int = -1  # the road the truck is on (-1 = none within ON_ROAD)
  name: str = ''
  road_class: str = ''
  service: bool = False
  two_way: bool = True
  lanes_our_way: int = 0
  lanes_total: int = 0
  turn_left: int = UNKNOWN  # lanes marked for a left turn the truck's way (turn:lanes); UNKNOWN = not mapped
  turn_right: int = UNKNOWN
  cross_track: float = 0.0
  streets: list[Junction] = field(default_factory=list)  # nearest first
  services: list[Junction] = field(default_factory=list)


class RoadFile:
  def __init__(self, path: str):
    z = np.load(path, allow_pickle=False)
    self.lat, self.lon = z["lat"], z["lon"]  # int32, 1e-7 deg
    self.start = z["start"]
    self.cls, self.oneway, self.lanes = z["cls"], z["oneway"], z["lanes"]
    self.lanes_fwd, self.lanes_bwd, self.turn = z["lanes_fwd"], z["lanes_bwd"], z["turn"]
    self.name_idx, self.names = z["name"], z["names"]
    self.cells, self.cell_start, self.cell_ways = z["cells"], z["cell_start"], z["cell_ways"]
    self.meta = str(z["meta"])
    self.path = path

  def ways_near(self, lat: float, lon: float) -> np.ndarray:
    keys = [int(cell_keys(lat + dy * CELL[0], lon + dx * CELL[1])) for dy in (-1, 0, 1) for dx in (-1, 0, 1)]
    out = []
    for k in keys:
      i = int(np.searchsorted(self.cells, k))
      if i < len(self.cells) and self.cells[i] == k:
        out.append(self.cell_ways[self.cell_start[i]:self.cell_start[i + 1]])
    return np.unique(np.concatenate(out)) if out else np.zeros(0, dtype=np.int32)

  def __len__(self) -> int:
    return len(self.cls)


class RoadMap:
  """The roads near the truck as dense points, and the two questions above."""
  def __init__(self, roads: RoadFile):
    self.file = roads
    self.origin = None  # (lat, lon) of the local frame
    self.loaded_at = None  # (lat, lon) the nearby roads were gathered at
    self.xy = np.empty((0, 2))
    self.bearing = np.empty(0)  # deg, 0-360, the road's own (drawn) direction
    self.way = np.empty(0, dtype=np.int32)

  def set_origin(self, lat: float, lon: float) -> None:
    self.origin = (lat, lon)
    self.kx = math.cos(math.radians(lat)) * R_EARTH * math.pi / 180
    self.ky = R_EARTH * math.pi / 180

  def local(self, lat, lon) -> np.ndarray:
    lat, lon = np.atleast_1d(np.asarray(lat, float)), np.atleast_1d(np.asarray(lon, float))
    return np.stack([(lon - self.origin[1]) * self.kx, (lat - self.origin[0]) * self.ky], 1)

  def update(self, lat: float, lon: float) -> bool:
    """Gather the roads around a position (when it moved RELOAD m). True when the nearby roads changed."""
    if self.origin is None or abs(lat - self.origin[0]) > 0.2 or abs(lon - self.origin[1]) > 0.3:
      self.set_origin(lat, lon)
      self.loaded_at = None
    if self.loaded_at is not None:
      d = self.local(lat, lon)[0] - self.local(*self.loaded_at)[0]
      if math.hypot(*d) < RELOAD:
        return False
    self.loaded_at = (lat, lon)
    f = self.file
    xy, bearing, way = [np.empty((0, 2))], [np.empty(0)], [np.empty(0, dtype=np.int32)]
    for w in f.ways_near(lat, lon):
      s, e = int(f.start[w]), int(f.start[w + 1])
      p = self.local(f.lat[s:e] * 1e-7, f.lon[s:e] * 1e-7)
      for a, b in zip(p[:-1], p[1:], strict=True):
        d = b - a
        length = float(np.hypot(*d))
        if length < 1e-3:
          continue
        t = np.linspace(0, 1, max(2, int(length / POINT_SPACING) + 1))
        xy.append(a + t[:, None] * d)
        bearing.append(np.full(len(t), math.degrees(math.atan2(d[0], d[1])) % 360))
        way.append(np.full(len(t), w, dtype=np.int32))
    self.xy, self.bearing, self.way = np.concatenate(xy), np.concatenate(bearing), np.concatenate(way)
    return True

  # *** questions ***
  def current_road(self, p: np.ndarray, heading: float) -> tuple[int, float, int] | None:
    """(way, distance, +1 along its drawn direction / -1 against) of the nearest road running the truck's way."""
    if not len(self.xy):
      return None
    d = np.hypot(self.xy[:, 0] - p[0], self.xy[:, 1] - p[1])
    diff = (self.bearing - heading + 180) % 360 - 180
    off = np.minimum(np.abs(diff), 180 - np.abs(diff))
    d = np.where(off < ON_ROAD_ANGLE, d, np.inf)
    i = int(np.argmin(d))
    if d[i] > ON_ROAD:
      return None
    return int(self.way[i]), float(d[i]), 1 if abs(diff[i]) < 90 else -1

  def _junction(self, w: int, along_road: float, angle: float, drawn: np.ndarray, travel: np.ndarray) -> Junction | None:
    """The side road w, driven along `travel` (deg) where it is drawn along `drawn` (deg): None when the truck may not
    drive it that way (one-way)."""
    f = self.file
    diff = np.abs((drawn - travel + 180) % 360 - 180)
    along = 1 if np.median(diff) < 90 else -1
    ow = int(f.oneway[w])
    if ow != 0 and along != ow:
      return None
    lanes = int(f.lanes[w])
    return Junction(along_road, angle, str(f.names[f.name_idx[w]]), CLASSES[int(f.cls[w])], int(f.cls[w]) in SERVICE,
                    ow == 0, lanes_our_way(ow, lanes, int(f.lanes_fwd[w]), int(f.lanes_bwd[w]), along), lanes, w)

  def pick(self, p: np.ndarray, heading: float, side: int) -> Picks:
    """The road the truck is on, and the roads leaving it toward side (+1 right, -1 left) within RANGE."""
    out = Picks()
    cur = self.current_road(p, heading)
    if cur is None:
      return out
    f = self.file
    c, dist, along = cur
    ow = int(f.oneway[c])
    out.way, out.cross_track = c, dist
    out.name, out.road_class = str(f.names[f.name_idx[c]]), CLASSES[int(f.cls[c])]
    out.service, out.two_way = int(f.cls[c]) in SERVICE, ow == 0
    out.lanes_total = int(f.lanes[c])
    out.lanes_our_way = lanes_our_way(ow, out.lanes_total, int(f.lanes_fwd[c]), int(f.lanes_bwd[c]), along)
    t = f.turn[c]
    out.turn_left, out.turn_right = (int(t[0]), int(t[1])) if along > 0 or ow != 0 else (int(t[2]), int(t[3]))

    h = math.radians(heading)
    fwd, right = np.array([math.sin(h), math.cos(h)]), np.array([math.cos(h), -math.sin(h)])
    rel = self.xy - p
    near = np.flatnonzero(np.hypot(rel[:, 0], rel[:, 1]) < NEAR)
    name_c = f.name_idx[c]
    same = (self.way[near] == c) | ((f.name_idx[self.way[near]] == name_c) & (str(f.names[name_c]) != ''))
    mine = near[same]
    mine = mine[rel[mine] @ fwd > -BEHIND - TOUCH]
    others = near[~same]
    if not len(mine) or not len(others):
      return out
    dd = np.hypot(self.xy[others, None, 0] - self.xy[None, mine, 0], self.xy[others, None, 1] - self.xy[None, mine, 1]).min(axis=1)
    close = dd <= TOUCH
    gap = JUNCTION_GAP / POINT_SPACING
    for w in np.unique(self.way[others[close]]):
      sel = np.flatnonzero(close & (self.way[others] == w))
      whole = np.flatnonzero(self.way == w)
      for group in np.split(sel, np.flatnonzero(np.diff(others[sel]) > gap) + 1):
        q = self.xy[others[group[np.argmin(dd[group])]]]
        a, x = float((q - p) @ fwd), float((q - p) @ right)
        if not -BEHIND < a < RANGE or abs(x) > CORRIDOR[0] + CORRIDOR[1] * a:
          continue
        leg = self.xy[whole] - q
        ld = np.hypot(leg[:, 0], leg[:, 1])
        in_leg = (ld > LEG[0]) & (ld < LEG[1])
        if not in_leg.any():
          continue
        bear = np.degrees(np.arctan2(leg[in_leg, 0], leg[in_leg, 1]))
        ang = (bear - heading + 180) % 360 - 180
        keep = (side * ang >= TURN_ANGLE[0]) & (side * ang <= TURN_ANGLE[1])
        if not keep.any():
          continue
        angle = float(np.median(ang[keep]))
        j = self._junction(int(w), a, angle, self.bearing[whole[in_leg][keep]], bear[keep] % 360)
        if j is not None:
          (out.services if j.service else out.streets).append(j)
    for turns in (out.streets, out.services):
      turns.sort(key=lambda j: j.distance)
      # the same road reached through two of its pieces is one junction
      turns[:] = [j for i, j in enumerate(turns) if not any(j.name and j.name == u.name and j.distance - u.distance < JUNCTION_GAP
                                                            for u in turns[:i])]
    return out
