import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
segs = canmap.load(sorted(glob.glob(f'{LOGS}/0000011[4-9a-d]--*/rlog.zst')))
xs, yaws, curvs = [], [], []
for s in segs:
  if (4, 0x240) not in s.msgs: continue
  m, ok = canmap.sampled(s, (4, 0x240))
  bits = np.unpackbits(m, axis=1, bitorder='big')[:, 146:162].astype(np.int64)
  v = (bits * (1 << np.arange(15, -1, -1))).sum(axis=1); v = np.where(v >= 32768, v - 65536, v).astype(float)
  v[~ok] = np.nan
  curv = -np.tan(np.radians(s.ref['steer'] / 15.2)) / 3.08          # 1/m, positive right
  xs.append(v); curvs.append(curv); yaws.append(curv * s.ref['vEgo'])  # rad/s, positive right
x, yaw, curv = np.concatenate(xs), np.concatenate(yaws), np.concatenate(curvs)
for name, y in (("yaw rate (v * curvature)", yaw), ("curvature", curv)):
  m = np.isfinite(x) & np.isfinite(y)
  k, c = np.polyfit(x[m], y[m], 1)
  print(f"{name:<26} r={np.corrcoef(x[m], y[m])[0, 1]:+.3f}  {name.split()[0]} = {k:.3e} * raw {c:+.4f}")
