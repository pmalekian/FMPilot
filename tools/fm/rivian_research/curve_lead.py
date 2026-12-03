import sys
import glob
import datetime
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
segs = canmap.load(sorted(glob.glob(f'{LOGS}/00000128--*/rlog.zst')))
r = segs[0].route; wall = next(s.wall for s in segs if np.isfinite(s.wall))
loc = lambda t: (datetime.datetime.fromtimestamp(t + wall, datetime.UTC) - datetime.timedelta(hours=6)).strftime("%H:%M:%S")
def bf(mat, start, width, signed=True):
  bits = np.unpackbits(mat, axis=1, bitorder='big')[:, start:start + width].astype(np.int64)
  v = (bits * (1 << np.arange(width - 1, -1, -1))).sum(axis=1)
  return np.where(v >= 2 ** (width - 1), v - 2 ** width, v) if signed else v
# 1) lead/lag of the curvature field vs the ACM request over 08:42:25-08:45:10
_, a = canmap.local_to_mono(segs, "08:42:25", -6); _, b = canmap.local_to_mono(segs, "08:45:10", -6)
grid = np.arange(a, b, 0.01)
t3, m3 = canmap.route_frames(segs, r, (4, 0x2a3)); curv = np.interp(grid, t3, bf(m3, 300, 12))
tq, mq = canmap.route_frames(segs, r, (2, 0x110)); req = np.interp(grid, tq, (((mq[:, 2].astype(int) << 8) | mq[:, 3]) >> 1) * 0.1 - 1638.4)
best = max((np.corrcoef(curv[max(0, -k):len(curv) - max(0, k)], req[max(0, k):len(req) - max(0, -k)])[0, 1] * -1, k) for k in range(-300, 301, 5))
print(f"curvature field vs ACM request: best r {best[0]:+.3f} when the request lags the field by {best[1] * 10} ms")
# 2) messages that change only a few times in the route, with a change 08:43:20-08:44:00
_, w0 = canmap.local_to_mono(segs, "08:43:20", -6); _, w1 = canmap.local_to_mono(segs, "08:44:00", -6)
hits = []
for key in sorted({k for s in segs for k in s.msgs}):
  fr = canmap.route_frames(segs, r, key)
  t, mat = fr
  if len(t) < 50: continue
  body = mat.copy(); body[:, :2] = 0   # drop checksum/counter bytes
  if body.shape[1] > 12: body[:, 2:12] = 0
  for b in range(body.shape[1]):
    for bit in range(8):
      x = (body[:, b] >> bit) & 1
      ch = np.nonzero(np.diff(x))[0]
      if 1 <= len(ch) <= 6 and any(w0 <= t[i + 1] <= w1 for i in ch):
        hits.append((key, b, bit, [loc(t[i + 1]) + ("^" if x[i + 1] else "v") for i in ch]))
print(f"\nbits that flip at most 6 times in the whole route, once between 08:43:20 and 08:44:00: {len(hits)}")
for (bus, addr), b, bit, chs in hits[:40]:
  print(f"  bus {bus} 0x{addr:x} byte {b} bit {bit}: {' '.join(chs)}")
