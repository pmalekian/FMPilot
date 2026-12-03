#!/usr/bin/env python3
"""FM Pilot: build the road file Turn Lane Log and Keep Right read on the comma (fm_mapd), from OpenStreetMap.

Input: a Geofabrik .osm.pbf (e.g. https://download.geofabrik.de/north-america/us/illinois-latest.osm.pbf). Output: one
.npz with every drivable road within --radius-km of --center: node coordinates (1e-7 deg, densified so no piece is
longer than 50 m), road class, one-way, lanes (total / forward / backward), lanes marked for left and right turns
(turn:lanes, per direction) and the name. Copy it to the comma as /data/media/0/fmnav/fm-roads.npz.

Map data (c) OpenStreetMap contributors, ODbL 1.0 (https://www.openstreetmap.org/copyright).
Usage (from tools/fm): python -I fm_map_build.py <file.osm.pbf> <out.npz> --center LAT,LON [--radius-km 60]
"""
import argparse
import datetime
import json
import math
import os
import sys
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "map_research"))
from osm_roads import blobs, work

# keep in sync with openpilot/sunnypilot/fm_map/roadfile.py
CLASSES = ("motorway", "trunk", "primary", "secondary", "tertiary", "unclassified", "residential", "service",
           "living_street", "road", "motorway_link", "trunk_link", "primary_link", "secondary_link", "tertiary_link")
UNKNOWN = 255
MAX_PIECE = 50.0  # m
CELL = (0.003, 0.004)  # deg lat, lon (~330 x 330 m here); keep in sync with roadfile.py


def cell_keys(lat_e7: np.ndarray, lon_e7: np.ndarray) -> np.ndarray:
  cy = np.floor(lat_e7 * 1e-7 / CELL[0]).astype(np.int64) + 40000
  cx = np.floor(lon_e7 * 1e-7 / CELL[1]).astype(np.int64) + 60000
  return cy * 100000 + cx
R_EARTH = 6371000.0


def _int(v: str) -> int:
  return min(int(v), 15) if v and v.strip().isdigit() else 0


def oneway_of(tags: dict) -> int:
  ow = tags.get("oneway", "")
  if ow in ("yes", "1", "true", "reversible"):
    return 1
  if ow == "-1":
    return -1
  if ow == "no":
    return 0
  if tags.get("junction") in ("roundabout", "circular") or tags.get("highway") in ("motorway", "motorway_link"):
    return 1
  return 0


def turn_counts(value: str | None) -> tuple[int, int]:
  """(lanes that may turn left, lanes that may turn right) from a turn:lanes value; UNKNOWN when not tagged."""
  if not value:
    return UNKNOWN, UNKNOWN
  lanes = [set(x.split(";")) for x in value.split("|")]
  left = sum(1 for s in lanes if s & {"left", "sharp_left", "slight_left"})
  right = sum(1 for s in lanes if s & {"right", "sharp_right", "slight_right"})
  return left, right


def attributes(tags: dict) -> tuple:
  ow = oneway_of(tags)
  lanes, fwd, bwd = _int(tags.get("lanes", "")), _int(tags.get("lanes:forward", "")), _int(tags.get("lanes:backward", ""))
  if ow != 0:
    tf = turn_counts(tags.get("turn:lanes") or tags.get("turn:lanes:forward"))
    tb = (UNKNOWN, UNKNOWN)
  else:
    tf, tb = turn_counts(tags.get("turn:lanes:forward")), turn_counts(tags.get("turn:lanes:backward"))
  return CLASSES.index(tags["highway"]), ow, lanes, fwd, bwd, (*tf, *tb), tags.get("name") or tags.get("ref") or ""


def densify(lat: np.ndarray, lon: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  kx = math.cos(math.radians(float(lat[0]))) * R_EARTH * math.pi / 180
  ky = R_EARTH * math.pi / 180
  out_lat, out_lon = [lat[:1]], [lon[:1]]
  for i in range(1, len(lat)):
    d = math.hypot((lon[i] - lon[i - 1]) * kx, (lat[i] - lat[i - 1]) * ky)
    n = max(1, math.ceil(d / MAX_PIECE))
    t = np.arange(1, n + 1) / n
    out_lat.append(lat[i - 1] + t * (lat[i] - lat[i - 1]))
    out_lon.append(lon[i - 1] + t * (lon[i] - lon[i - 1]))
  return np.concatenate(out_lat), np.concatenate(out_lon)


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("pbf")
  ap.add_argument("out")
  ap.add_argument("--center", required=True, help="LAT,LON")
  ap.add_argument("--radius-km", type=float, default=60.0)
  a = ap.parse_args()
  lat0, lon0 = (float(x) for x in a.center.split(","))
  r = a.radius_km * 1000.0
  dlat, dlon = r / (R_EARTH * math.pi / 180), r / (R_EARTH * math.pi / 180 * math.cos(math.radians(lat0)))
  box = (lat0 - dlat, lon0 - dlon, lat0 + dlat, lon0 + dlon)

  bl = [b for b in blobs(a.pbf) if b[2] == "OSMData"]
  ids, lats, lons, ways = [], [], [], []
  with Pool(os.cpu_count()) as pool:
    for i, la, lo, wy in pool.imap(work, [(a.pbf, o, s, box) for o, s, _ in bl], chunksize=4):
      ids.append(i)
      lats.append(la)
      lons.append(lo)
      ways += wy
  ids, lats, lons = np.concatenate(ids), np.concatenate(lats), np.concatenate(lons)
  order = np.argsort(ids)
  ids, lats, lons = ids[order], lats[order], lons[order]
  kx, ky = math.cos(math.radians(lat0)) * R_EARTH * math.pi / 180, R_EARTH * math.pi / 180

  names, name_idx = [], {}
  out_lat, out_lon, start, attrs = [], [], [0], []
  for _wid, tags, refs in ways:
    j = np.clip(np.searchsorted(ids, refs), 0, len(ids) - 1)
    hit = ids[j] == refs
    if hit.sum() < 2 or not hit.all():  # partly outside the box: keep only whole roads
      continue
    la, lo = lats[j], lons[j]
    if np.min(np.hypot((lo - lon0) * kx, (la - lat0) * ky)) > r:
      continue
    la, lo = densify(la, lo)
    cls, ow, lanes, fwd, bwd, turn, name = attributes(tags)
    if name not in name_idx:
      name_idx[name] = len(names)
      names.append(name)
    out_lat.append(np.round(la * 1e7).astype(np.int32))
    out_lon.append(np.round(lo * 1e7).astype(np.int32))
    start.append(start[-1] + len(la))
    attrs.append((cls, ow, lanes, fwd, bwd, *turn, name_idx[name]))
  at = np.array(attrs, dtype=np.int64)
  all_lat, all_lon = np.concatenate(out_lat), np.concatenate(out_lon)
  way_of = np.repeat(np.arange(len(attrs), dtype=np.int64), np.diff(start))
  pairs = np.unique(cell_keys(all_lat, all_lon) * 1_000_000 + way_of)
  keys, cw = pairs // 1_000_000, (pairs % 1_000_000).astype(np.int32)
  cells, cell_start = np.unique(keys, return_index=True)
  meta = {"source": os.path.basename(a.pbf), "built": datetime.date.today().isoformat(), "radius_km": a.radius_km,
          "classes": CLASSES, "license": "Map data (c) OpenStreetMap contributors, ODbL 1.0", "version": 1, "cell": CELL}
  np.savez_compressed(a.out, lat=all_lat, lon=all_lon, cells=cells, cell_start=np.append(cell_start, len(cw)).astype(np.int32),
                      cell_ways=cw, start=np.array(start, dtype=np.int32),
                      cls=at[:, 0].astype(np.uint8), oneway=at[:, 1].astype(np.int8), lanes=at[:, 2].astype(np.uint8),
                      lanes_fwd=at[:, 3].astype(np.uint8), lanes_bwd=at[:, 4].astype(np.uint8),
                      turn=at[:, 5:9].astype(np.uint8), name=at[:, 9].astype(np.int32), names=np.array(names),
                      meta=np.array(json.dumps(meta)))
  print(f"{len(attrs)} roads, {start[-1]} points, {len(names)} names -> {a.out} ({os.path.getsize(a.out) / 1e6:.1f} MB)")


if __name__ == "__main__":
  main()
