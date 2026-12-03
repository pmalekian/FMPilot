import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
from collections import defaultdict
logs = sorted(glob.glob(f'{LOGS}/0000011[4-9a-d]--*/rlog.zst'))
segs = canmap.load(logs)
routes = sorted({s.route for s in segs})
acc = defaultdict(lambda: {'x': [], 'y': [], 'act': [0, 0], 'vals': []})
for r in routes:
  grid, v = canmap.route_ref(segs, r, 'vEgo'); _, gear = canmap.route_ref(segs, r, 'gear')
  for a in (0x636, 0x637, 0x638, 0x639):
    fr = canmap.route_frames(segs, r, (5, a))
    if fr is None: continue
    t, mat = fr
    vv = np.interp(t, grid, np.nan_to_num(v)); gg = np.round(np.interp(t, grid, np.nan_to_num(gear)))
    vs = np.where(gg == 4, -vv, vv)                         # signed: + forward, - reverse
    for b in (2, 4, 6):
      key = f"{a:x}[{b}]"; x = mat[:, b].astype(float)
      active = x < 255
      acc[key]['act'][0] += active.sum(); acc[key]['act'][1] += len(x)
      acc[key]['vals'] += list(x[active & (vv < 0.1)][::50])
      # rate of change over ~0.2 s windows where active at both ends and moving slowly
      i0, i1 = np.arange(0, len(x) - 10), np.arange(10, len(x))
      ok = active[i0] & active[i1] & (np.abs(vs[i0]) > 0.2) & (np.abs(vs[i0]) < 3) & (np.abs(x[i1] - x[i0]) < 60)
      dt = t[i1] - t[i0]
      acc[key]['x'] += list(vs[i0][ok]); acc[key]['y'] += list(((x[i1] - x[i0]) / dt)[ok])
print("byte       active%  n_moving  slope(d/dt vs signed v, cm/s per m/s)  median parked value")
for key in sorted(acc):
  d = acc[key]; x, y = np.array(d['x']), np.array(d['y'])
  slope = np.polyfit(x, y, 1)[0] if len(x) > 50 else float('nan')
  med = np.median(d['vals']) if d['vals'] else float('nan')
  print(f"{key:<10} {100 * d['act'][0] / max(1, d['act'][1]):6.1f}  {len(x):8d}  {slope:+8.1f}   {med:6.0f}")
