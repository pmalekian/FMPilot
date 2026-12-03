import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
segs = canmap.load(sorted(glob.glob(f'{LOGS}/00000118--*/rlog.zst')))
def bf(mat, start, width, signed):
  bits = np.unpackbits(mat, axis=1, bitorder='big')[:, start:start + width].astype(np.int64)
  v = (bits * (1 << np.arange(width - 1, -1, -1))).sum(axis=1)
  return np.where(v >= 2 ** (width - 1), v - 2 ** width, v) if signed else v
r = segs[0].route
tm, mat = canmap.route_frames(segs, r, (4, 0x240))
g, lc = canmap.route_ref(segs, r, 'laneLeft'); _, rc = canmap.route_ref(segs, r, 'laneRight')
_, lb = canmap.route_ref(segs, r, 'leftBlinker'); _, rb = canmap.route_ref(segs, r, 'rightBlinker'); _, v = canmap.route_ref(segs, r, 'vEgo')
for a, b in (("12:17:40", "12:18:05"), ("12:19:55", "12:20:50")):
  _, t0 = canmap.local_to_mono(segs, a, -6); _, t1 = canmap.local_to_mono(segs, b, -6)
  print(f"\n{a}-{b}  t   v   blink | op L    op R   op center | 0x240 s16@146  s12@146 s8@146 | bits 140..163")
  for t in np.arange(t0, t1, 1.0):
    i = max(0, np.searchsorted(tm, t) - 1); j = np.searchsorted(g, t)
    row = mat[i:i + 1]
    bl = ('L' if lb[j] > 0.5 else '') + ('R' if rb[j] > 0.5 else '')
    bits = ''.join(map(str, np.unpackbits(row, axis=1, bitorder='big')[0, 140:164]))
    print(f"  {t - t0:4.0f} {v[j]:4.1f} {bl:<2} | {lc[j]:+5.2f} {rc[j]:+5.2f} {(lc[j] + rc[j]) / 2:+5.2f} | {bf(row,146,16,True)[0]:+7d} {bf(row,146,12,True)[0]:+6d} {bf(row,146,8,True)[0]:+4d} | {bits[:6]} {bits[6:14]} {bits[14:]}")
