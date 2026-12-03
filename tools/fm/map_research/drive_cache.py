"""Per segment, what the map work needs, cached beside the rlog as drive.npz.

gps (u-blox gpsLocationExternal, else gpsLocation): t, lat, lon, bearing (deg), speed, horizontal accuracy, fix.
car (carState): t, vEgo, left/right blinker, steering angle. lat (carControl): t, latActive.
model (modelV2): t, laneLines 0-3 y and roadEdges 0-1 y at x = 0/6.75/18.75/36.75 m (y positive right),
line probs, edge stds.
Usage (from tools/fm, repo on PYTHONPATH): python map_research/drive_cache.py <rlogs...>
"""
import os
import sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from openpilot.tools.lib.logreader import LogReader

IDX = (0, 6, 10, 14)
WANT = {"gpsLocationExternal", "gpsLocation", "carState", "carControl", "modelV2"}


def one(log):
  out = os.path.join(os.path.dirname(log), "drive.npz")
  if os.path.exists(out):
    return log, "cached"
  gps = {"gpsLocationExternal": [], "gpsLocation": []}
  car, lat, mt, lines, probs, edges, estd = [], [], [], [], [], [], []
  try:
    for m in LogReader(log):
      w = m.which()
      if w not in WANT:
        continue
      t = m.logMonoTime / 1e9
      if w in gps:
        g = getattr(m, w)
        fix = bool(getattr(g, "hasFix", True)) and (g.flags % 2 == 1 if hasattr(g, "flags") and g.flags else True)
        gps[w].append((t, g.latitude, g.longitude, g.bearingDeg, g.speed, g.horizontalAccuracy, fix))
      elif w == "carState":
        c = m.carState
        car.append((t, c.vEgo, c.leftBlinker, c.rightBlinker, c.steeringAngleDeg))
      elif w == "carControl":
        lat.append((t, m.carControl.latActive))
      else:
        md = m.modelV2
        if len(md.laneLines) < 4 or len(md.roadEdges) < 2:
          continue
        mt.append(t)
        lines.append([[md.laneLines[k].y[i] for i in IDX] for k in range(4)])
        probs.append(list(md.laneLineProbs)[:4])
        edges.append([[md.roadEdges[k].y[i] for i in IDX] for k in range(2)])
        estd.append(list(md.roadEdgeStds)[:2])
  except Exception as e:  # a cut-off rlog: keep what was read
    print(f"{log}: {e}", file=sys.stderr)
  src = "gpsLocationExternal" if gps["gpsLocationExternal"] else "gpsLocation"
  np.savez_compressed(out, gps=np.array(gps[src], dtype=float).reshape(-1, 7), gps_src=src,
                      car=np.array(car, dtype=float).reshape(-1, 5), lat=np.array(lat, dtype=float).reshape(-1, 2),
                      mt=np.array(mt), lines=np.array(lines), probs=np.array(probs), edges=np.array(edges),
                      estd=np.array(estd))
  return log, f"{src} {len(gps[src])} fixes, {len(mt)} model frames"


if __name__ == "__main__":
  with ProcessPoolExecutor(max_workers=os.cpu_count()) as pool:
    for log, note in pool.map(one, sys.argv[1:]):
      print(log, note)
