"""sunnypilot's map data (liveMapDataSP: OpenStreetMap speed limit, limit ahead, road name) per segment, cached
beside the rlog as map.npz, to test Rivian messages for map content.

Road class from the name: 2 = interstate ("I "), 1 = US/state route ("US ", "IL ", "Route", "Hwy"), 0 = other/none.
Usage (from tools/fm, repo on PYTHONPATH): python rivian_research/mapref.py <rlogs...>
"""
import os
import sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from openpilot.tools.lib.logreader import LogReader


def road_class(name):
  n = name.upper()
  if n.startswith(("I ", "I-")):
    return 2
  if n.startswith(("US ", "US-", "IL ", "IL-", "ROUTE", "HWY", "STATE")):
    return 1
  return 0


def one(log):
  out = os.path.join(os.path.dirname(log), "map.npz")
  if os.path.exists(out):
    return log, "cached"
  rows, names = [], []
  try:
    for m in LogReader(log):
      if m.which() != "liveMapDataSP":
        continue
      d = m.liveMapDataSP
      rows.append((m.logMonoTime / 1e9, d.speedLimit if d.speedLimitValid else np.nan,
                   d.speedLimitAhead if d.speedLimitAheadValid else np.nan, d.speedLimitAheadDistance,
                   road_class(d.roadName)))
      names.append(d.roadName)
  except Exception as e:  # a cut-off rlog: keep what was read
    print(f"{log}: {e}", file=sys.stderr)
  a = np.array(rows, dtype=float).reshape(-1, 5)
  np.savez_compressed(out, t=a[:, 0], limit=a[:, 1], ahead=a[:, 2], ahead_dist=a[:, 3], cls=a[:, 4], names=np.array(names))
  return log, f"{len(rows)} msgs, roads {sorted(set(names))[:5]}"


if __name__ == "__main__":
  with ProcessPoolExecutor(max_workers=os.cpu_count()) as pool:
    for log, note in pool.map(one, sys.argv[1:]):
      print(log, note)
