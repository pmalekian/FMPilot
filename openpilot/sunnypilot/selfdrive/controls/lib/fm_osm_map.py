"""FM Pilot Turn Plan: the OSM road network around the truck, from the offline map tiles mapd already keeps on the comma.

sunnypilot's mapd_manager downloads pfeiferj's mapd offline tiles (Settings > OSM) into <mapd_root>/offline/<lat>/<lon>/,
one packed capnp file per 0.25 x 0.25 degree area (fm_osm_offline.capnp: ways with their node coordinates, lane count,
one-way flag and name; public roads only, motorway to residential). This module turns the areas around the truck into
a small road graph (ways that share a node coordinate meet at that node) and walks it ahead of the truck:

  look_ahead(lat, lon, heading) -> the road under the truck (lanes our way, one-way, name) and every road that leaves
  toward the left or right within max_dist, with its distance along the road and its angle.

The walk follows the road (at each junction it continues on the straightest branch; a T or dead end stops it), so a
road that bends, a T and a side road all show up. Offline test (Dec 11, Frankie's 432 non-driveway turns, Geofabrik
data): the same walk had the road he turned onto at the turn spot for 98 % of turns. Pure numpy; no network.
On AdventurePilot the tiles come from the same mapd (v1.12.0), downloaded per country / state or "Around Me"
(sunnypilot/mapd/tile_download.py unpacks into the same offline/<lat>/<lon>/ folders).

FM Pilot original (FM c6f282951: f9a8e9264d, 3e979d5201). mapd's offline schema: pfeiferj/openpilot-mapd (MIT).
"""
from __future__ import annotations

import glob
import math
import os
import time

import numpy as np

AREA_DEG = 0.25
TILE_DEG = 2
CELL = 1e-3            # spatial index cell, deg (~111 m x 83 m here)
SAMPLE_M = 40.0        # long segments are indexed every SAMPLE_M along their length
MATCH_RADIUS = 25.0    # m, how far the truck may be from a road and still be on it
MATCH_HEADING = 40.0   # deg, how far the road's direction may be from the truck's
STRAIGHT_DEG = 30.0    # a junction branch within this of straight ahead continues the road
SIDE_MIN, SIDE_MAX = 30.0, 150.0  # a branch this far left/right is a road leaving to that side
BRANCH_PROBE_M = 15.0  # a branch's direction is measured this far out (past shape nodes)
M_PER_DEG = 111320.0
MAX_AREAS = 6          # 0.25 deg areas kept loaded
RETRY_S = 120.0        # s before a missing / unreadable area is tried again
MAX_CACHE_FILES = 40   # .npz area caches kept (oldest deleted)
EDGE_KEYS = ("ku", "kv", "fwd", "rev", "lanes", "lanes_total", "oneway", "name", "maxspeed")
CACHE_VERSION = "v2"   # v2 adds maxspeed
# FM OSM file (tools/fm/osm_extract.py, built on the PC from a full OSM extract; <mapd_root>/fm_osm/<lat>_<lon>.npz):
# the tags mapd's tiles drop. Per edge (default when an area comes from mapd's tiles):
FULL_EDGE = {"lanes_fwd": np.int16, "lanes_bwd": np.int16,   # lanes:forward / :backward along the way (0 untagged)
             "turn_fwd": np.int32, "turn_bwd": np.int32,     # index into turns (turn:lanes per direction; 0 = none)
             "hwy": np.int8,                                 # HWY_CLASSES index (0 unknown)
             "width": np.float32,                            # m (0 untagged)
             "flags": np.uint16}                             # FLAG_*
# per area: points (signals, stops, crossings, calming, rail) and turn restrictions (from way, via node, to way)
POINT_KEYS = ("pt_lat", "pt_lon", "pt_kind", "pt_dir")
RESTRICT_KEYS = ("rs_from", "rs_via", "rs_to", "rs_type")
HWY_CLASSES = ("", "motorway", "trunk", "primary", "secondary", "tertiary", "unclassified", "residential",
               "living_street", "service")
FLAG_ROUNDABOUT, FLAG_LINK, FLAG_UNMARKED, FLAG_PARK_RIGHT, FLAG_PARK_LEFT, FLAG_UNPAVED = 1, 2, 4, 8, 16, 32
PT_SIGNAL, PT_STOP, PT_STOP_ALL, PT_GIVE_WAY, PT_CROSSING, PT_CALMING, PT_RAIL = 1, 2, 3, 4, 5, 6, 7
DIR_BOTH, DIR_FWD, DIR_BWD = 0, 1, 2   # direction= on stops / signals (relative to the way it sits on; 0 = any)
RS_NO, RS_ONLY = 1, 2
FM_OSM_DIR = "fm_osm"
SCHEMA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fm_osm_offline.capnp")


def _key(lat, lon):
  """int64 node identity from coordinates (mapd keeps OSM's 1e-7 deg values, so a shared node has identical ones)"""
  return (np.round(np.asarray(lat) * 1e7).astype(np.int64) + 900_000_000) * 4_000_000_000 + \
         (np.round(np.asarray(lon) * 1e7).astype(np.int64) + 1_800_000_000)


def _unkey(k):
  k = np.asarray(k, dtype=np.int64)
  return (k // 4_000_000_000 - 900_000_000) / 1e7, (k % 4_000_000_000 - 1_800_000_000) / 1e7


def area_origin(lat: float, lon: float) -> tuple[float, float]:
  return math.floor(lat / AREA_DEG) * AREA_DEG, math.floor(lon / AREA_DEG) * AREA_DEG


def area_path(root: str, lat0: float, lon0: float) -> str | None:
  t_lat, t_lon = int(math.floor(lat0 / TILE_DEG) * TILE_DEG), int(math.floor(lon0 / TILE_DEG) * TILE_DEG)
  name = f"{lat0:.6f}_{lon0:.6f}_{lat0 + AREA_DEG:.6f}_{lon0 + AREA_DEG:.6f}"
  p = os.path.join(root, "offline", str(t_lat), str(t_lon), name)
  if os.path.isfile(p):
    return p
  hits = glob.glob(os.path.join(root, "offline", str(t_lat), str(t_lon), f"{lat0:.6f}_{lon0:.6f}_*"))
  return hits[0] if hits else None


def lanes_our_way(lanes_total: int, one_way: bool) -> int:
  """lanes in the truck's direction; 0 = not tagged (most residential streets: one each way)"""
  if lanes_total <= 0:
    return 0
  return lanes_total if one_way else max(1, lanes_total // 2)


def read_area(path: str) -> dict:
  """one mapd area file -> edge arrays (node keys of both ends, which way they may be driven, lanes, name index)"""
  import capnp  # pycapnp, on the comma with cereal
  schema = capnp.load(SCHEMA)
  with open(path, "rb") as f:
    o = schema.Offline.from_bytes_packed(f.read(), traversal_limit_in_words=2 ** 62)
  lat, lon, way_of = [], [], []
  lanes, oneway, names, speed = [], [], [], []
  for wi, w in enumerate(o.ways):
    nodes = w.nodes
    for c in nodes:
      lat.append(c.latitude)
      lon.append(c.longitude)
    way_of.extend([wi] * len(nodes))
    lanes.append(w.lanes)
    oneway.append(w.oneWay)
    names.append(w.name)
    speed.append(w.maxSpeed)
  return edges_from_ways(np.array(lat), np.array(lon), np.array(way_of, dtype=np.int64),
                         np.array(lanes, dtype=np.int64), np.array(oneway, dtype=bool), names,
                         np.array(speed, dtype=np.float32))


def edges_from_ways(lat, lon, way_of, lanes, oneway, names, maxspeed=None) -> dict:
  """consecutive nodes of the same way -> one edge each"""
  same = way_of[1:] == way_of[:-1]
  i = np.flatnonzero(same)
  k = _key(lat, lon)
  w = way_of[i]
  if maxspeed is None:
    maxspeed = np.zeros(len(lanes), np.float32)
  return {"ku": k[i], "kv": k[i + 1], "fwd": np.ones(len(i), bool), "rev": ~oneway[w],
          "maxspeed": np.asarray(maxspeed, np.float32)[w],  # m/s, 0 = not tagged (FM Junction Geometry)
          "lanes": np.array([lanes_our_way(int(lanes[x]), bool(oneway[x])) for x in w], dtype=np.int16),
          "lanes_total": lanes[w].astype(np.int16), "oneway": oneway[w], "name": w, "names": list(names)}


class OsmGraph:
  """road graph over the loaded areas; rebuilt (vectorized) when an area is added"""

  def __init__(self):
    self.areas: dict[tuple[float, float], dict] = {}
    self.n = 0

  def add_area(self, origin: tuple[float, float], edges: dict) -> None:
    self.areas[origin] = edges
    self._build()

  def _build(self) -> None:
    parts = list(self.areas.values())
    names: list[str] = []
    turns: list[str] = [""]
    cat = {k: [] for k in EDGE_KEYS + tuple(FULL_EDGE)}
    pts = {k: [] for k in POINT_KEYS}
    rs = {k: [] for k in RESTRICT_KEYS}
    self.full_areas = 0
    for p in parts:
      n_e = len(p["ku"])
      if "maxspeed" not in p:
        p = {**p, "maxspeed": np.zeros(n_e, np.float32)}
      full = "hwy" in p
      self.full_areas += full
      for k in cat:
        if k in FULL_EDGE:
          v = np.asarray(p[k]) if full else np.zeros(n_e, FULL_EDGE[k])
          if k in ("turn_fwd", "turn_bwd") and full:
            v = np.where(v > 0, v + len(turns) - 1, 0)  # turn indexes shift past earlier areas' turns (0 stays none)
          cat[k].append(v)
        else:
          cat[k].append(p[k] + len(names) if k == "name" else p[k])  # name indexes shift past earlier areas' names
      if full:
        for k in POINT_KEYS:
          pts[k].append(np.asarray(p[k]))
        for k in RESTRICT_KEYS:
          v = np.asarray(p[k])
          rs[k].append(v + len(names) if k in ("rs_from", "rs_to") else v)
        turns.extend(list(p["turns"])[1:])
      names.extend(p["names"])
    self.turns = turns
    self.P = {k: (np.concatenate(v) if v else np.zeros(0)) for k, v in pts.items()}
    self.R = {k: (np.concatenate(v) if v else np.zeros(0, np.int64)) for k, v in rs.items()}
    if not parts or not sum(len(x) for x in cat["ku"]):
      self.n = 0
      return
    E = {k: np.concatenate(v) for k, v in cat.items()}
    keys, inv = np.unique(np.concatenate([E["ku"], E["kv"]]), return_inverse=True)
    m = len(E["ku"])
    u, v = inv[:m], inv[m:]
    # directed arcs both ways (degree counts every neighbor; ok says whether that direction may be driven)
    src = np.concatenate([u, v])
    dst = np.concatenate([v, u])
    ok = np.concatenate([E["fwd"], E["rev"]])
    eid = np.concatenate([np.arange(m), np.arange(m)])
    keep = src != dst
    src, dst, ok, eid = src[keep], dst[keep], ok[keep], eid[keep]
    # duplicates from area overlap: keep one arc per (src, dst), drivable if any copy is
    pair = src.astype(np.int64) * len(keys) + dst
    order = np.lexsort((~ok, pair))
    pair, src, dst, ok, eid = pair[order], src[order], dst[order], ok[order], eid[order]
    first = np.ones(len(pair), bool)
    first[1:] = pair[1:] != pair[:-1]
    src, dst, ok, eid = src[first], dst[first], ok[first], eid[first]
    order = np.argsort(src, kind="stable")
    self.src, self.dst, self.ok, self.eid = src[order], dst[order], ok[order], eid[order]
    self.ptr = np.searchsorted(self.src, np.arange(len(keys) + 1))
    self.lat, self.lon = _unkey(keys)
    self.E, self.names, self.n = E, names, len(keys)
    self.eu, self.ev = u, v
    self._index()

  def _index(self) -> None:
    la, lo = self.lat, self.lon
    u, v = self.eu, self.ev
    seg_len = np.hypot((la[v] - la[u]) * M_PER_DEG, (lo[v] - lo[u]) * M_PER_DEG * np.cos(np.radians(la[u])))
    ns = np.maximum(2, np.ceil(seg_len / SAMPLE_M).astype(np.int64) + 1)
    e = np.repeat(np.arange(len(u)), ns)
    starts = np.repeat(np.cumsum(ns) - ns, ns)
    f = (np.arange(len(e)) - starts) / np.repeat(ns - 1, ns)  # 0..1 along each segment, vectorized
    plat = la[u][e] + f * (la[v][e] - la[u][e])
    plon = lo[u][e] + f * (lo[v][e] - lo[u][e])
    cell = np.floor(plat / CELL).astype(np.int64) * 1_000_000 + np.floor(plon / CELL).astype(np.int64)
    _, idx = np.unique(cell * len(u) + e, return_index=True)
    cells, es = cell[idx], e[idx]
    order = np.argsort(cells, kind="stable")
    self.cells, self.cell_edges = cells[order], es[order]

  # ---- queries
  def _cell_edges(self, lat: float, lon: float) -> np.ndarray:
    ci, cj = math.floor(lat / CELL), math.floor(lon / CELL)
    out = []
    for di in (-1, 0, 1):
      for dj in (-1, 0, 1):
        c = (ci + di) * 1_000_000 + cj + dj
        a, b = np.searchsorted(self.cells, [c, c + 1])
        out.append(self.cell_edges[a:b])
    return np.unique(np.concatenate(out)) if out else np.zeros(0, np.int64)

  def dist_m(self, a: int, b: int) -> float:
    return math.hypot((self.lat[b] - self.lat[a]) * M_PER_DEG,
                      (self.lon[b] - self.lon[a]) * M_PER_DEG * math.cos(math.radians(self.lat[a])))

  def bearing(self, a: int, b: int) -> float:
    return math.degrees(math.atan2((self.lon[b] - self.lon[a]) * math.cos(math.radians(self.lat[a])),
                                   self.lat[b] - self.lat[a])) % 360

  def neighbors(self, a: int):
    s, e = self.ptr[a], self.ptr[a + 1]
    return self.dst[s:e], self.ok[s:e], self.eid[s:e]

  def match(self, lat: float, lon: float, heading: float):
    """(from_node, to_node, fraction along, metres off, edge) of the road the truck is on, driving toward to_node"""
    if not self.n:
      return None
    k = math.cos(math.radians(lat)) * M_PER_DEG
    best = None
    for e in self._cell_edges(lat, lon):
      a, b = int(self.eu[e]), int(self.ev[e])
      bx, by = (self.lon[b] - self.lon[a]) * k, (self.lat[b] - self.lat[a]) * M_PER_DEG
      px, py = (lon - self.lon[a]) * k, (lat - self.lat[a]) * M_PER_DEG
      L = bx * bx + by * by
      f = max(0.0, min(1.0, (px * bx + py * by) / L)) if L else 0.0
      d = math.hypot(px - f * bx, py - f * by)
      if d > MATCH_RADIUS:
        continue
      for x, y, ff, okd in ((a, b, f, bool(self.E["fwd"][e])), (b, a, 1 - f, bool(self.E["rev"][e]))):
        if not okd:
          continue
        dh = abs(_ang(self.bearing(x, y) - heading))
        if dh < MATCH_HEADING:
          score = d + 0.3 * dh
          if best is None or score < best[0]:
            best = (score, x, y, ff, d, int(e))
    return None if best is None else best[1:]

  def branch_heading(self, j: int, nb: int) -> float:
    prev, cur, d = j, nb, self.dist_m(j, nb)
    while d < BRANCH_PROBE_M:
      nbr = [int(x) for x in self.neighbors(cur)[0] if x != prev]
      if len(nbr) != 1:
        break
      prev, cur = cur, nbr[0]
      d += self.dist_m(prev, cur)
    return self.bearing(j, cur)

  def look_ahead(self, lat: float, lon: float, heading: float, max_dist: float = 200.0) -> dict | None:
    m = self.match(lat, lon, heading)
    if m is None:
      return None
    x, y, f, off, e = m
    E = self.E
    out = {"lanes": int(E["lanes"][e]), "lanes_total": int(E["lanes_total"][e]), "one_way": bool(E["oneway"][e]),
           "name": self.names[int(E["name"][e])] if int(E["name"][e]) < len(self.names) else "", "match_m": float(off),
           "left": [], "right": [], "end": None, "left_nodes": [], "right_nodes": []}
    dist = self.dist_m(x, y) * (1 - f)
    prev, node, head = x, y, self.bearing(x, y)
    for _ in range(400):
      if dist > max_dist:
        break
      nbr, ok, eids = self.neighbors(node)
      onward = [(int(n), bool(o), int(ei)) for n, o, ei in zip(nbr, ok, eids, strict=True) if n != prev]
      if not onward:
        out["end"] = float(dist)
        break
      if len(onward) == 1:  # a shape node: the road just curves here
        n, o, _ = onward[0]
        if not o:
          out["end"] = float(dist)
          break
        head = self.bearing(node, n)
        dist += self.dist_m(node, n)
        prev, node = node, n
        continue
      br = [(_ang(self.branch_heading(node, n) - head), n, ei) for n, o, ei in onward if o]
      if not br:
        out["end"] = float(dist)
        break
      straight = min(br, key=lambda t: abs(t[0]))
      for rel, n, ei in br:
        if (rel, n, ei) == straight and abs(rel) < STRAIGHT_DEG:
          continue
        item = (round(float(dist), 1), round(float(rel), 1), int(E["lanes"][ei]))
        where = (float(self.lat[node]), float(self.lon[node]), float(head))  # junction node + heading into it
        if SIDE_MIN <= rel <= SIDE_MAX:
          out["right"].append(item)
          out["right_nodes"].append(where)
        elif -SIDE_MAX <= rel <= -SIDE_MIN:
          out["left"].append(item)
          out["left_nodes"].append(where)
      if abs(straight[0]) >= STRAIGHT_DEG:   # a T or a fork with no straight way on: the road ends here
        out["end"] = float(dist)
        break
      head = self.bearing(node, straight[1])
      dist += self.dist_m(node, straight[1])
      prev, node = node, straight[1]
    return out


  # ---- FM Junction Geometry: the roads at one junction
  def _road(self, e: int, into_node: bool, node: int, nb: int) -> dict:
    """the road on edge e driven into node (approach) or out of it (receiving): lanes our way (lanes:forward /
    :backward when the FM OSM file has them), its turn:lanes for our direction, class, width, flags"""
    E = self.E
    one_way = bool(E["oneway"][e])
    total = int(E["lanes_total"][e])
    a, b = (nb, node) if into_node else (node, nb)
    fwd = int(self.eu[e]) == a and int(self.ev[e]) == b   # driving along the way's own direction
    ours = lanes_our_way(total, one_way)
    per_dir = int(E["lanes_fwd"][e] if fwd else E["lanes_bwd"][e])
    if per_dir > 0:
      ours = per_dir
    t = int(E["turn_fwd"][e] if fwd else E["turn_bwd"][e])
    hwy = int(E["hwy"][e])
    return {"lanes_total": total, "one_way": one_way, "lanes_our": ours, "lanes_tagged_dir": per_dir > 0,
            "max_speed": float(E["maxspeed"][e]), "turn_lanes": self.turns[t] if 0 < t < len(self.turns) else "",
            "hwy": HWY_CLASSES[hwy] if 0 <= hwy < len(HWY_CLASSES) else "", "width": float(E["width"][e]),
            "flags": int(E["flags"][e]), "way": int(E["name"][e]), "fwd": fwd}

  def points_near(self, lat: float, lon: float, radius: float) -> list[tuple[float, float, int, int]]:
    """(east m, north m, kind, direction) of the FM OSM file's points within radius"""
    if not len(self.P["pt_lat"]):
      return []
    k = math.cos(math.radians(lat)) * M_PER_DEG
    e = (self.P["pt_lon"] - lon) * k
    n = (self.P["pt_lat"] - lat) * M_PER_DEG
    m = np.flatnonzero(e * e + n * n <= radius * radius)
    return [(float(e[i]), float(n[i]), int(self.P["pt_kind"][i]), int(self.P["pt_dir"][i])) for i in m]

  def restriction(self, from_way: int, node: int, to_way: int) -> bool:
    """True when an OSM turn restriction forbids from_way -> to_way at node (no_*, or only_* to another way)"""
    if not len(self.R["rs_via"]):
      return False
    via = _key(self.lat[node], self.lon[node])
    m = np.flatnonzero((self.R["rs_via"] == via) & (self.R["rs_from"] == from_way))
    for i in m:
      if self.R["rs_type"][i] == RS_NO and self.R["rs_to"][i] == to_way:
        return True
      if self.R["rs_type"][i] == RS_ONLY and self.R["rs_to"][i] != to_way:
        return True
    return False

  def _nodes_near(self, lat: float, lon: float, radius: float, min_degree: int = 3) -> list[tuple[float, int]]:
    out = {}
    for e in self._cell_edges(lat, lon):
      for nd in (int(self.eu[e]), int(self.ev[e])):
        if nd in out or self.ptr[nd + 1] - self.ptr[nd] < min_degree:
          continue
        d = math.hypot((self.lat[nd] - lat) * M_PER_DEG, (self.lon[nd] - lon) * M_PER_DEG * math.cos(math.radians(lat)))
        if d <= radius:
          out[nd] = d
    return sorted((d, nd) for nd, d in out.items())

  def _legs(self, node: int) -> list[tuple[float, int, bool, int]]:
    nbr, ok, eids = self.neighbors(node)
    return [(self.branch_heading(node, int(n)), int(n), bool(o), int(ei)) for n, o, ei in zip(nbr, ok, eids, strict=True)]

  def _opposite_carriageway(self, node: int, bearing: float, side: int) -> float | None:
    """m to a one-way road near node running opposite to bearing on that side (-1 left): a divided road's other half"""
    best = None
    lat0, lon0 = float(self.lat[node]), float(self.lon[node])
    k = math.cos(math.radians(lat0)) * M_PER_DEG
    b = math.radians(bearing)
    for e in self._cell_edges(lat0, lon0):
      if not bool(self.E["oneway"][e]):
        continue
      a, c = int(self.eu[e]), int(self.ev[e])  # one-way edges run eu -> ev
      if abs(_ang(self.bearing(a, c) - (bearing + 180.0))) > 25.0:
        continue
      # the segment's point nearest the node
      ax, ay = (self.lon[a] - lon0) * k, (self.lat[a] - lat0) * M_PER_DEG
      cx, cy = (self.lon[c] - lon0) * k, (self.lat[c] - lat0) * M_PER_DEG
      L = (cx - ax) ** 2 + (cy - ay) ** 2
      f = max(0.0, min(1.0, -(ax * (cx - ax) + ay * (cy - ay)) / L)) if L else 0.0
      mx, my = ax + f * (cx - ax), ay + f * (cy - ay)
      along = mx * math.sin(b) + my * math.cos(b)
      across = mx * math.cos(b) - my * math.sin(b)   # + right of bearing
      if side * across < 4.0 or abs(across) > 40.0 or abs(along) > 60.0:
        continue
      if best is None or abs(across) < best:
        best = float(abs(across))
    return best

  def junction_info(self, lat: float, lon: float, bearing_in: float, bearing_out: float,
                    radius: float = 25.0) -> dict | None:
    """the junction node near (lat, lon) where a road leaves toward bearing_out, the road arriving on bearing_in and
    the one left on: lanes, one-way, maxspeed; and whether the receiving road is divided (median width estimate).
    A left turn onto a divided road crosses the near (opposite) carriageway first: then the node is the far one."""
    if not self.n:
      return None
    cands = self._nodes_near(lat, lon, radius)
    if not cands:
      return None
    node0 = cands[0][1]
    tried = [node0] + [nd for d, nd in self._nodes_near(lat, lon, radius + 40.0)
                       if nd != node0 and abs(_ang(self.bearing(node0, nd) - bearing_in)) < 35.0]
    for node in tried:
      legs = self._legs(node)
      outs = [(abs(_ang(h - bearing_out)), h, n, ei) for h, n, o, ei in legs if o and abs(_ang(h - bearing_out)) < 40.0]
      if not outs:
        continue
      _, h_out, n_out, e_out = min(outs)
      ins = [(abs(_ang(h - (bearing_in + 180.0))), n, ei) for h, n, o, ei in legs if abs(_ang(h - (bearing_in + 180.0))) < 45.0]
      rec = self._road(e_out, False, node, n_out)
      app = None
      if ins:
        _, n_in, e_in = min(ins)
        app = self._road(e_in, True, node, n_in)
      sep = self._opposite_carriageway(node, h_out, -1) if rec["one_way"] else None
      lat0, lon0 = float(self.lat[node]), float(self.lon[node])
      pts = self.points_near(lat0, lon0, 35.0)
      bi, bo = math.radians(bearing_in), math.radians(h_out)
      cw_in = cw_out = -1.0
      signal = stop = stop_all = False
      for pe, pn, kind, _ in pts:
        along_in = -(pe * math.sin(bi) + pn * math.cos(bi))     # m before the node along the approach
        off_in = abs(pe * math.cos(bi) - pn * math.sin(bi))
        along_out = pe * math.sin(bo) + pn * math.cos(bo)       # m after the node along the receiving road
        off_out = abs(pe * math.cos(bo) - pn * math.sin(bo))
        if kind == PT_SIGNAL and math.hypot(pe, pn) < 30.0:
          signal = True
        if kind in (PT_STOP, PT_STOP_ALL) and 0.0 <= along_in < 30.0 and off_in < 12.0:
          stop, stop_all = True, stop_all or kind == PT_STOP_ALL
        if kind == PT_CROSSING:
          if 2.0 < along_in < 30.0 and off_in < 8.0 and (cw_in < 0 or along_in < cw_in):
            cw_in = along_in
          if 2.0 < along_out < 30.0 and off_out < 8.0 and (cw_out < 0 or along_out < cw_out):
            cw_out = along_out
      restricted = app is not None and self.restriction(app["way"], node, rec["way"])
      return {"lat": lat0, "lon": lon0, "bearing_out": float(h_out),
              "legs": len(legs), "receiving": rec, "approach": app, "divided_sep": sep,
              "far_node": node != node0, "full": self.full_areas > 0, "signal": signal, "stop": stop,
              "stop_all": stop_all, "crosswalk_in": cw_in, "crosswalk_out": cw_out, "restricted": restricted}
    return None


def _ang(a: float) -> float:
  return (a + 180.0) % 360.0 - 180.0


class OsmMap:
  """loads the mapd areas around the truck as it drives; caches each area's edges as .npz so a restart is quick"""

  def __init__(self, root: str | None = None, cache_dir: str | None = None):
    if root is None:
      from openpilot.common.hardware.hw import Paths
      root = Paths.mapd_root()
    self.root = root
    self.cache_dir = cache_dir if cache_dir is not None else os.path.join(root, "fm_turnplan_cache")
    self.graph = OsmGraph()
    self.missing: dict[tuple[float, float], float] = {}  # area -> when it was found missing / unreadable

  def needed_areas(self, lat: float, lon: float, margin_deg: float = 0.004) -> list[tuple[float, float]]:
    out = []
    for dlat in (-margin_deg, 0.0, margin_deg):
      for dlon in (-margin_deg, 0.0, margin_deg):
        o = area_origin(lat + dlat, lon + dlon)
        if o not in out:
          out.append(o)
    return out

  def _skip(self, o: tuple[float, float]) -> bool:
    t = self.missing.get(o)
    return t is not None and time.monotonic() - t < RETRY_S  # no tile / a failed read: try again later, not at 5 Hz

  def pending(self, lat: float, lon: float) -> list[tuple[float, float]]:
    if not (math.isfinite(lat) and math.isfinite(lon)):
      return []
    return [o for o in self.needed_areas(lat, lon) if o not in self.graph.areas and not self._skip(o)]

  def ensure(self, lat: float, lon: float) -> bool:
    """load whatever areas within ~400 m of here aren't loaded yet; False if the truck's own area has no map.
    A new graph is built aside and swapped in whole, so another thread may keep calling look_ahead meanwhile."""
    todo = self.pending(lat, lon)
    if todo:
      areas = dict(self.graph.areas)
      for o in todo:
        try:
          edges = self._load(o)
        except Exception:
          edges = None  # e.g. a tile mapd is still writing; retried after RETRY_S
        if edges is None:
          self.missing[o] = time.monotonic()
        else:
          self.missing.pop(o, None)
          areas[o] = edges
      # keep the MAX_AREAS areas nearest the truck (the graph is rebuilt on each new area; fewer = cheaper)
      c = (lat - AREA_DEG / 2, lon - AREA_DEG / 2)
      keep = sorted(areas, key=lambda o: (o[0] - c[0]) ** 2 + (o[1] - c[1]) ** 2)[:MAX_AREAS]
      areas = {o: areas[o] for o in keep}
      g = OsmGraph()
      g.areas = areas
      g._build()
      self.graph = g
    return area_origin(lat, lon) in self.graph.areas

  def _load(self, o: tuple[float, float]) -> dict | None:
    full = os.path.join(self.root, FM_OSM_DIR, f"{o[0]:.2f}_{o[1]:.2f}.npz")
    if os.path.isfile(full):   # the FM OSM file (all the tags) beats mapd's tile for this area
      try:
        z = np.load(full, allow_pickle=False)
        d = {k: z[k] for k in EDGE_KEYS + tuple(FULL_EDGE) + POINT_KEYS + RESTRICT_KEYS}
        d["names"] = [str(x) for x in z["names"]]
        d["turns"] = [str(x) for x in z["turns"]]
        return d
      except Exception:
        pass
    path = area_path(self.root, *o)
    if path is None:
      return None
    cache = os.path.join(self.cache_dir, f"{o[0]:.2f}_{o[1]:.2f}_{int(os.path.getmtime(path))}_{CACHE_VERSION}.npz")
    if os.path.isfile(cache):
      try:
        z = np.load(cache, allow_pickle=False)
        d = {k: z[k] for k in EDGE_KEYS}
        d["names"] = [str(s) for s in z["names"]]
        return d
      except Exception:
        pass
    d = read_area(path)
    try:
      os.makedirs(self.cache_dir, exist_ok=True)
      tmp = cache + ".tmp.npz"
      np.savez_compressed(tmp, **{k: d[k] for k in EDGE_KEYS},
                          names=np.array(d["names"], dtype=str))
      os.replace(tmp, cache)
      old = sorted(glob.glob(os.path.join(self.cache_dir, "*.npz")), key=os.path.getmtime)
      for f in old[:-MAX_CACHE_FILES]:
        os.remove(f)
    except OSError:
      pass
    return d

  def look_ahead(self, lat: float, lon: float, heading: float, max_dist: float = 200.0) -> dict | None:
    return self.graph.look_ahead(lat, lon, heading, max_dist)
