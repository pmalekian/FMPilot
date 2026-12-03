import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
segs = canmap.load(sorted(glob.glob(f'{LOGS}/00000114--*/rlog.zst')))
r = segs[0].route
tm, mat = canmap.route_frames(segs, r, (4, 0x2a3))
g, pl = canmap.route_ref(segs, r, 'laneLeftProb'); _, pr = canmap.route_ref(segs, r, 'laneRightProb'); _, v = canmap.route_ref(segs, r, 'vEgo')
def bf(row, start, width, signed=False):
  bits = np.unpackbits(row, bitorder='big')[start:start + width].astype(np.int64)
  x = int((bits * (1 << np.arange(width - 1, -1, -1))).sum())
  return x - 2 ** width if signed and x >= 2 ** (width - 1) else x
_, t0 = canmap.local_to_mono(segs, "09:21:30", -6)
print("time       v   | opL  opR | u4@191 u11@107 s13@391")
for t in np.arange(t0, t0 + 225, 5.0):
  i = max(0, np.searchsorted(tm, t) - 1); j = min(len(g) - 1, np.searchsorted(g, t)); row = mat[i]
  hms = f"09:{21 + int((t - t0 + 30) // 60):02d}:{int((t - t0 + 30) % 60):02d}"
  print(f"{hms} {v[j]:4.1f} | {pl[j]:.2f} {pr[j]:.2f} | {bf(row,191,4):5d} {bf(row,107,11):6d} {bf(row,391,13,True):7d}")
