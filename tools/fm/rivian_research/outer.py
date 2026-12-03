"""openpilot's outer lane lines and road edges per segment, cached beside the rlog as outer.npz (for lanes.py work).

Per modelV2 frame: laneLines 0-3 y at x = 0/6.75/18.75/36.75 m, their probs, roadEdges 0-1 y at the same x and stds.
Usage (from tools/fm, repo on PYTHONPATH): python rivian_research/outer.py <rlogs...>
"""
import os
import sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from openpilot.tools.lib.logreader import LogReader

IDX = (0, 6, 10, 14)


def one(log):
  out = os.path.join(os.path.dirname(log), "outer.npz")
  if os.path.exists(out):
    return log, "cached"
  t, lines, probs, edges, estd = [], [], [], [], []
  try:
    for m in LogReader(log):
      if m.which() != "modelV2":
        continue
      md = m.modelV2
      if len(md.laneLines) < 4 or len(md.roadEdges) < 2:
        continue
      t.append(m.logMonoTime / 1e9)
      lines.append([[md.laneLines[k].y[i] for i in IDX] for k in range(4)])
      probs.append(list(md.laneLineProbs)[:4])
      edges.append([[md.roadEdges[k].y[i] for i in IDX] for k in range(2)])
      estd.append(list(md.roadEdgeStds)[:2])
  except Exception as e:  # a cut-off rlog: keep what was read
    print(f"{log}: {e}", file=sys.stderr)
  np.savez_compressed(out, t=np.array(t), lines=np.array(lines), probs=np.array(probs), edges=np.array(edges),
                      estd=np.array(estd))
  return log, f"{len(t)} frames"


if __name__ == "__main__":
  with ProcessPoolExecutor(max_workers=os.cpu_count()) as pool:
    for log, note in pool.map(one, sys.argv[1:]):
      print(log, note)
