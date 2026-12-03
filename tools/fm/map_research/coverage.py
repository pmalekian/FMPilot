"""OSM tag coverage on the roads actually driven, and where the truck sits on unmarked two-way roads.

Usage (from tools/fm): python -I map_research/coverage.py <roads.pkl> <drive.npz...>
"""
import glob
import os
import sys
from collections import defaultdict
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mapmatch import Matcher

ONEWAY_IMPLIED = {"motorway", "motorway_link"}


def two_way(tags):
  ow = tags.get("oneway", "")
  if ow in ("yes", "1", "true", "-1", "reversible") or tags.get("junction") in ("roundabout", "circular"):
    return False
  if not ow and tags.get("highway") in ONEWAY_IMPLIED:
    return False
  return True


def load(path):
  d = np.load(path)
  g = d["gps"]
  if len(g) < 10:
    return None
  ok = (g[:, 6] > 0) & (g[:, 5] < 5) & (g[:, 4] > 2.0)
  dt = np.clip(np.diff(g[:, 0], prepend=g[0, 0]), 0, 0.5)
  return d, g, ok, dt * g[:, 4]


def interp(t, tt, v):
  if len(tt) < 2:
    return np.full((len(t),) + v.shape[1:], np.nan)
  flat = v.reshape(len(tt), -1)
  out = np.stack([np.interp(t, tt, flat[:, k], left=np.nan, right=np.nan) for k in range(flat.shape[1])], 1)
  return out.reshape((len(t),) + v.shape[1:])


def main():
  m = Matcher(sys.argv[1])
  paths = sys.argv[2:]
  km = defaultdict(float)
  have = defaultdict(lambda: defaultdict(float))
  roads_seen = defaultdict(set)
  unmatched = 0.0
  pos = []  # (f, width, lat_active, class, osm_offset)
  for p in paths:
    r = load(p)
    if r is None:
      continue
    d, g, ok, ds = r
    road, along, off, dist = m.match(g[:, 1], g[:, 2], g[:, 3])
    unmatched += ds[ok & (road < 0)].sum()
    probs = interp(g[:, 0], d["mt"], d["probs"]) if len(d["mt"]) else None
    edges = interp(g[:, 0], d["mt"], d["edges"][:, :, 1]) if len(d["mt"]) else None
    estd = interp(g[:, 0], d["mt"], d["estd"]) if len(d["mt"]) else None
    lat = d["lat"]
    la = np.interp(g[:, 0], lat[:, 0], lat[:, 1]) > 0.5 if len(lat) else np.zeros(len(g), bool)
    for i in np.where(ok & (road >= 0))[0]:
      tags = m.roads[road[i]]["tags"]
      cls = tags["highway"]
      km[cls] += ds[i]
      roads_seen[cls].add(road[i])
      h = have[cls]
      h["oneway tag"] += ds[i] * ("oneway" in tags)
      h["two-way"] += ds[i] * two_way(tags)
      h["lanes"] += ds[i] * ("lanes" in tags)
      h["lanes:fwd/back"] += ds[i] * ("lanes:forward" in tags or "lanes:backward" in tags)
      h["turn:lanes"] += ds[i] * any(k.startswith("turn:lanes") for k in tags)
      h["lane_markings"] += ds[i] * ("lane_markings" in tags)
      h["parking:*"] += ds[i] * any(k.startswith("parking") for k in tags)
      h["width"] += ds[i] * ("width" in tags)
      h["divider/median"] += ds[i] * any(k in tags for k in ("divider", "dual_carriageway", "median"))
      if probs is not None and two_way(tags) and cls not in ("motorway", "trunk") and probs[i, 1] < 0.3 and probs[i, 2] < 0.3:
        yl, yr = edges[i]
        if np.isfinite(yl) and np.isfinite(yr) and yl < -0.5 and yr > 0.5 and (estd[i] < 0.6).all():
          pos.append((-yl / (yr - yl), yr - yl, la[i], cls, off[i], ds[i]))
  tot = sum(km.values())
  print(f"driven, GPS-matched: {tot / 1000:.1f} km; unmatched {unmatched / 1000:.1f} km\n")
  keys = ["oneway tag", "two-way", "lanes", "lanes:fwd/back", "turn:lanes", "lane_markings", "parking:*", "width",
          "divider/median"]
  print(f"{'class':<15}{'km':>6}{'roads':>6} " + "".join(f"{k:>15}" for k in keys))
  for cls in sorted(km, key=lambda c: -km[c]):
    print(f"{cls:<15}{km[cls] / 1000:6.1f}{len(roads_seen[cls]):6d} " +
          "".join(f"{100 * have[cls][k] / km[cls]:14.0f}%" for k in keys))
  if pos:
    a = np.array([(f, w, la, off, ds) for f, w, la, _, off, ds in pos])
    cl = [c for _, _, _, c, _, _ in pos]
    print(f"\nunmarked two-way (no near line at 30%, both edges sure): {a[:, 4].sum() / 1000:.1f} km")
    for name, k in (("openpilot steering", a[:, 2] > 0.5), ("Frankie steering", a[:, 2] < 0.5)):
      if k.sum() < 20:
        continue
      f, w = a[k, 0], a[k, 1]
      print(f"  {name}: {a[k, 4].sum() / 1000:.1f} km; position across the road (0 left edge, 0.5 middle, 1 right edge) "
            f"p10/50/90 {np.percentile(f, 10):.2f}/{np.median(f):.2f}/{np.percentile(f, 90):.2f}; "
            f"in right half {100 * (f > 0.5).mean():.0f}%; road width median {np.median(w):.1f} m; "
            f"GPS offset from OSM center median {np.nanmedian(a[k, 3]):+.1f} m")
    for c in sorted(set(cl)):
      k = np.array([x == c for x in cl])
      print(f"    {c}: {a[k, 4].sum() / 1000:.1f} km, position median {np.median(a[k, 0]):.2f}")


if __name__ == "__main__":
  if len(sys.argv) == 2:
    sys.argv += sorted(glob.glob(os.path.expanduser("~/fm-logs/*/drive.npz")))
  main()
