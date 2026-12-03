import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
route, hms, span = sys.argv[1], sys.argv[2], float(sys.argv[3])
segs = canmap.load(sorted(glob.glob(f'{LOGS}/{route}--*/rlog.zst')))
seg, t = canmap.local_to_mono(segs, hms, -6)
grid, v = canmap.route_ref(segs, seg.route, 'vEgo'); _, gear = canmap.route_ref(segs, seg.route, 'gear')
cols = []
for a in (0x636, 0x637, 0x638, 0x639):
  cols.append(canmap.route_frames(segs, seg.route, (5, a)))
print(f"{route} {hms}   cols: 636[2,4,6] 637[2,4,6] 638[2,4,6] 639[2,4,6]")
for dt in np.arange(-span, span + 0.01, 1.0):
  tt = t + dt
  row = []
  for times, mat in cols:
    i = max(0, np.searchsorted(times, tt) - 1)
    row += [mat[i, 2], mat[i, 4], mat[i, 6]]
  vi = np.interp(tt, grid, np.nan_to_num(v)); gi = round(float(np.interp(tt, grid, np.nan_to_num(gear))))
  print(f"{dt:+5.0f}s v={vi:3.1f} {'RDPN'[[4,2,1,3].index(gi)] if gi in (4,2,1,3) else '?'} | " + " ".join(f"{x:3d}" for x in row))
