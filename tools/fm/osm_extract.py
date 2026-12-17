#!/usr/bin/env python3
"""FM OSM file: build the comma's road map from a full OpenStreetMap extract, keeping the tags mapd's offline tiles drop.

mapd's tiles keep only name, lanes (total), one-way and maxspeed. This keeps, per road (motorway .. living_street and
their links; no service roads / driveways):
  lanes, lanes:forward / :backward, turn:lanes (+ :forward / :backward), highway class, width, junction=roundabout,
  lane_markings=no, street parking (parking:right / left / both, parking:lane:*), unpaved surface, maxspeed, oneway;
and per area the points (traffic signals, stop signs incl. all-way, give way, crossings, traffic calming, rail
crossings, with direction=) and turn restrictions (no_* / only_* from way -> via node -> to way).

Output: one .npz per 0.25 x 0.25 degree area (the same areas as mapd's tiles), named <lat0>_<lon0>.npz, in the edge
format fm_osm_map.OsmGraph reads (fm_osm_map.FULL_EDGE / POINT_KEYS / RESTRICT_KEYS). Copy the folder to the comma's
<mapd_root>/fm_osm/ (/data/media/0/osm/fm_osm/); where a file exists it replaces mapd's tile for that area.

Run on the PC (needs pyosmium + numpy; ~/fm-osm/venv):
  ~/fm-osm/venv/bin/python tools/fm/osm_extract.py ~/fm-valhalla/illinois-latest.osm.pbf ~/fm-osm/out/fm_osm
Data: (c) OpenStreetMap contributors, ODbL. FM Pilot original (Dec 17, 2026).
"""
import argparse
import importlib.util
import math
import os
import re
import sys
import time
from collections import defaultdict

import numpy as np
import osmium

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location(
  "fm_osm_map", os.path.join(HERE, "..", "..", "openpilot", "sunnypilot", "selfdrive", "controls", "lib", "fm_osm_map.py"))
OM = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(OM)

AREA = OM.AREA_DEG
HWY = {name: i for i, name in enumerate(OM.HWY_CLASSES) if name}
LINKS = {"motorway_link": "motorway", "trunk_link": "trunk", "primary_link": "primary", "secondary_link": "secondary",
         "tertiary_link": "tertiary"}
KEEP = set(HWY) - {"service"} | set(LINKS)
MPH = 0.44704


def to_int(v) -> int:
  try:
    return max(0, min(32, int(float(str(v).split(";")[0]))))
  except (TypeError, ValueError):
    return 0


def speed_ms(v) -> float:
  if not v:
    return 0.0
  m = re.match(r"\s*([\d.]+)", v)
  if not m:
    return 0.0
  x = float(m.group(1))
  return x * MPH if "mph" in v else x / 3.6   # OSM: a bare number is km/h


def width_m(v) -> float:
  if not v:
    return 0.0
  m = re.match(r"\s*([\d.]+)\s*(m|ft|')?", v)
  if not m:
    return 0.0
  x = float(m.group(1))
  return x * 0.3048 if m.group(2) in ("ft", "'") else x


def parked(tags, side: str) -> bool:
  for k in (f"parking:{side}", "parking:both", f"parking:lane:{side}", "parking:lane:both"):
    v = tags.get(k)
    if v and v not in ("no", "none", "separate", "no_parking", "no_stopping", "fire_lane"):
      return True
  return False


class Collect(osmium.SimpleHandler):
  def __init__(self):
    super().__init__()
    self.ways = []        # (osm id, [(lat, lon)], fields dict)
    self.points = []      # (lat, lon, kind, dir)
    self.restrictions = []  # (from way id, via node id, to way id, type)
    self.node_pos = {}    # via node id -> (lat, lon), filled for restriction vias only (second pass)

  def node(self, n):
    t = n.tags
    hw, kind = t.get("highway"), 0
    if hw == "traffic_signals":
      kind = OM.PT_SIGNAL
    elif hw == "stop":
      kind = OM.PT_STOP_ALL if t.get("stop") == "all" else OM.PT_STOP
    elif hw == "give_way":
      kind = OM.PT_GIVE_WAY
    elif hw == "crossing" or ("crossing" in t and hw is None and t.get("crossing") != "no"):
      kind = OM.PT_CROSSING
    elif "traffic_calming" in t and t.get("traffic_calming") not in ("no", "island"):
      kind = OM.PT_CALMING
    elif t.get("railway") == "level_crossing":
      kind = OM.PT_RAIL
    if kind and n.location.valid():
      d = t.get("direction") or t.get("traffic_signals:direction") or ""
      dirc = OM.DIR_FWD if d == "forward" else (OM.DIR_BWD if d == "backward" else OM.DIR_BOTH)
      self.points.append((n.location.lat, n.location.lon, kind, dirc))

  def way(self, w):
    t = w.tags
    hw = t.get("highway")
    if hw not in KEEP or t.get("area") == "yes":
      return
    try:
      pts = [(nd.location.lat, nd.location.lon) for nd in w.nodes]
    except osmium.InvalidLocationError:
      return
    if len(pts) < 2:
      return
    ow = t.get("oneway", "")
    junction = t.get("junction", "")
    one_way = ow in ("yes", "true", "1", "-1") or junction in ("roundabout", "circular") or (hw == "motorway" and ow != "no")
    lanes = to_int(t.get("lanes"))
    lf, lb = to_int(t.get("lanes:forward")), to_int(t.get("lanes:backward"))
    tf, tb = t.get("turn:lanes:forward") or "", t.get("turn:lanes:backward") or ""
    if ow == "-1":   # traffic runs against the way: flip it so the nodes follow traffic
      pts = pts[::-1]
      lf, tf = lb, tb
    if one_way:      # turn:lanes on a one-way road is in the direction of traffic
      lf, lb = lf or lanes, 0
      tf, tb = t.get("turn:lanes") or tf, ""
    flags = 0
    if junction in ("roundabout", "circular"):
      flags |= OM.FLAG_ROUNDABOUT
    if hw in LINKS:
      flags |= OM.FLAG_LINK
    if t.get("lane_markings") == "no":
      flags |= OM.FLAG_UNMARKED
    if parked(t, "right"):
      flags |= OM.FLAG_PARK_RIGHT
    if parked(t, "left"):
      flags |= OM.FLAG_PARK_LEFT
    if t.get("surface") in ("unpaved", "gravel", "dirt", "ground", "compacted", "fine_gravel", "sand"):
      flags |= OM.FLAG_UNPAVED
    self.ways.append((w.id, pts, {
      "lanes": lanes, "oneway": one_way, "name": t.get("name") or t.get("ref") or "",
      "maxspeed": speed_ms(t.get("maxspeed")), "lanes_fwd": lf, "lanes_bwd": lb, "turn_fwd": tf, "turn_bwd": tb,
      "hwy": HWY[LINKS.get(hw, hw)], "width": width_m(t.get("width")), "flags": flags}))

  def relation(self, r):
    t = r.tags
    if t.get("type") != "restriction":
      return
    rtype = t.get("restriction") or t.get("restriction:motorcar") or ""
    kind = OM.RS_NO if rtype.startswith("no_") else (OM.RS_ONLY if rtype.startswith("only_") else 0)
    if not kind:
      return
    fr = to = via = None
    for m in r.members:
      if m.role == "from" and m.type == "w":
        fr = m.ref
      elif m.role == "to" and m.type == "w":
        to = m.ref
      elif m.role == "via" and m.type == "n":
        via = m.ref
    if fr and to and via:
      self.restrictions.append((fr, via, to, kind))


class Vias(osmium.SimpleHandler):
  def __init__(self, ids):
    super().__init__()
    self.ids, self.pos = ids, {}

  def node(self, n):
    if n.id in self.ids:
      self.pos[n.id] = (n.location.lat, n.location.lon)


def area_of(lat, lon):
  return math.floor(lat / AREA) * AREA, math.floor(lon / AREA) * AREA


def main():
  ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
  ap.add_argument("pbf")
  ap.add_argument("out")
  args = ap.parse_args()
  t0 = time.monotonic()
  c = Collect()
  c.apply_file(args.pbf, locations=True, idx="flex_mem")
  print(f"read {len(c.ways)} roads, {len(c.points)} points, {len(c.restrictions)} restrictions in {time.monotonic() - t0:.0f} s")
  vias = Vias({v for _, v, _, _ in c.restrictions})
  vias.apply_file(args.pbf)

  by_area = defaultdict(list)
  for i, (_, pts, _) in enumerate(c.ways):
    for o in {area_of(la, lo) for la, lo in pts}:
      by_area[o].append(i)
  pts_by_area = defaultdict(list)
  for p in c.points:
    pts_by_area[area_of(p[0], p[1])].append(p)
  way_index = {wid: i for i, (wid, _, _) in enumerate(c.ways)}

  os.makedirs(args.out, exist_ok=True)
  stats = defaultdict(int)
  for o, idxs in sorted(by_area.items()):
    lat, lon, way_of = [], [], []
    names, turns, local = [], [""], {}
    turn_ix = {"": 0}
    cols = {k: [] for k in ("lanes", "oneway", "maxspeed", "lanes_fwd", "lanes_bwd", "turn_fwd", "turn_bwd", "hwy",
                            "width", "flags")}
    for j, i in enumerate(idxs):
      wid, pts, f = c.ways[i]
      local[wid] = j
      for la, lo in pts:
        lat.append(la)
        lon.append(lo)
        way_of.append(j)
      names.append(f["name"])
      for k in cols:
        v = f[k]
        if k in ("turn_fwd", "turn_bwd"):
          if v not in turn_ix:
            turn_ix[v] = len(turns)
            turns.append(v)
          v = turn_ix[v]
        cols[k].append(v)
    lanes, oneway = np.array(cols["lanes"], np.int64), np.array(cols["oneway"], bool)
    d = OM.edges_from_ways(np.array(lat), np.array(lon), np.array(way_of, np.int64), lanes, oneway, names,
                           np.array(cols["maxspeed"], np.float32))
    w = d["name"]   # the way of each edge (edges_from_ways' "name" is the way index)
    for k, dt in OM.FULL_EDGE.items():
      d[k] = np.array(cols[k], dt)[w]
    ap_ = pts_by_area.get(o, [])
    d["pt_lat"] = np.array([p[0] for p in ap_], np.float64)
    d["pt_lon"] = np.array([p[1] for p in ap_], np.float64)
    d["pt_kind"] = np.array([p[2] for p in ap_], np.int8)
    d["pt_dir"] = np.array([p[3] for p in ap_], np.int8)
    rs = [(local[f], v, local[t], k) for f, v, t, k in c.restrictions
          if f in local and t in local and v in vias.pos]
    d["rs_from"] = np.array([r[0] for r in rs], np.int64)
    d["rs_via"] = np.array([int(OM._key(*vias.pos[r[1]])) for r in rs], np.int64)
    d["rs_to"] = np.array([r[2] for r in rs], np.int64)
    d["rs_type"] = np.array([r[3] for r in rs], np.int8)
    path = os.path.join(args.out, f"{o[0]:.2f}_{o[1]:.2f}.npz")
    tmp = path + ".tmp.npz"
    np.savez_compressed(tmp, **{k: v for k, v in d.items() if k != "names"}, names=np.array(names, dtype=str),
                        turns=np.array(turns, dtype=str))
    os.replace(tmp, path)
    stats["areas"] += 1
    stats["edges"] += len(d["ku"])
    stats["turn_lanes_edges"] += int(((d["turn_fwd"] > 0) | (d["turn_bwd"] > 0)).sum())
    stats["lanes_edges"] += int((d["lanes_total"] > 0).sum())
    stats["dir_lanes_edges"] += int(((d["lanes_fwd"] > 0) | (d["lanes_bwd"] > 0)).sum())
  print(dict(stats), f"{len(way_index)} roads, done in {time.monotonic() - t0:.0f} s")


if __name__ == "__main__":
  sys.exit(main())
