import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
segs = canmap.load(sorted(glob.glob(f'{LOGS}/00000128--*/rlog.zst')))
r = segs[0].route
def bf(mat, start, width, signed=True):
  bits = np.unpackbits(mat, axis=1, bitorder='big')[:, start:start + width].astype(np.int64)
  v = (bits * (1 << np.arange(width - 1, -1, -1))).sum(axis=1)
  return np.where(v >= 2 ** (width - 1), v - 2 ** width, v) if signed else v
_, t0 = canmap.local_to_mono(segs, "08:43:30", -6)
t3, m3 = canmap.route_frames(segs, r, (4, 0x2a3)); curv = bf(m3, 300, 12); flag = bf(m3, 191, 4, False)
tq, mq = canmap.route_frames(segs, r, (2, 0x110)); req = (((mq[:, 2].astype(int) << 8) | mq[:, 3]) >> 1) * 0.1 - 1638.4
g, st = canmap.route_ref(segs, r, 'steer'); _, v = canmap.route_ref(segs, r, 'vEgo'); _, lc37 = canmap.route_ref(segs, r, 'laneLeft37'); _, rc37 = canmap.route_ref(segs, r, 'laneRight37')
print("local      v(m/s) steer  ACMreq | 0x2a3 curv(bit300) flag | op lane center 37 m")
for dt in np.arange(0, 95, 2.5):
  t = t0 + dt
  i3 = max(0, np.searchsorted(t3, t) - 1); iq = max(0, np.searchsorted(tq, t) - 1); j = min(len(g) - 1, np.searchsorted(g, t))
  print(f"08:{43 + int((30 + dt) // 60):02d}:{(30 + dt) % 60:04.1f} {v[j]:5.1f} {st[j]:+6.1f} {req[iq]:+6.1f} | {curv[i3]:+6d} {flag[i3]:3d} | {(lc37[j] + rc37[j]) / 2:+5.2f}")
