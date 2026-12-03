import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
segs = canmap.load(sorted(glob.glob(f'{LOGS}/0000011[ef]--*/rlog.zst') + glob.glob(f'{LOGS}/0000012[0-2]--*/rlog.zst')))
cols = [(0x636, 2), (0x636, 4), (0x636, 6), (0x637, 2), (0x637, 4), (0x637, 6), (0x638, 2), (0x638, 4), (0x638, 6), (0x639, 2), (0x639, 4), (0x639, 6)]
print("time       v   | " + " ".join(f"{a:x}[{b}]" for a, b in cols))
for hms in ("17:43:15", "17:44:14", "17:46:41", "17:49:39", "17:50:40"):
  seg, t = canmap.local_to_mono(segs, hms, -6)
  if seg is None:
    print(hms, "not found"); continue
  grid, v = canmap.route_ref(segs, seg.route, 'vEgo')
  vals = []
  for a, b in cols:
    tm, mat = canmap.route_frames(segs, seg.route, (5, a))
    sel = (tm > t - 2) & (tm < t + 2)
    x = mat[sel, b]; x = x[x < 255]
    vals.append(f"{np.median(x):7.0f}" if len(x) else "      -")
  print(f"{hms} {np.interp(t, grid, np.nan_to_num(v)):4.1f} | " + " ".join(vals))
