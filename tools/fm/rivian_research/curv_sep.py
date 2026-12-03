import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
X = np.array([0.0, 6.75, 18.75, 36.75])
A = np.vstack([np.ones_like(X), X, X ** 2]).T; P = np.linalg.pinv(A)   # y = c0 + c1 x + c2 x^2
def bf(mat, start, width):
  bits = np.unpackbits(mat, axis=1, bitorder='big')[:, start:start + width].astype(np.int64)
  v = (bits * (1 << np.arange(width - 1, -1, -1))).sum(axis=1)
  return np.where(v >= 2 ** (width - 1), v - 2 ** width, v).astype(float)
rows = {k: [] for k in ("field", "road", "ego", "blink", "v", "flag", "route")}
logs = sorted(glob.glob(f'{LOGS}/0000011[4-9a-d]--*/rlog.zst')) + sorted(glob.glob(f'{LOGS}/0000012[58]--*/rlog.zst'))
for s in canmap.load(logs):
  if (4, 0x2a3) not in s.msgs: continue
  m, ok = canmap.sampled(s, (4, 0x2a3))
  f = bf(m, 300, 12); f[~ok] = np.nan
  flag = bf(m, 191, 4) % 16
  center = np.vstack([(s.ref[f"laneLeft{d}"] + s.ref[f"laneRight{d}"]) / 2 for d in ("", "7", "19", "37")]) if "laneLeft7" in s.ref else None
  if center is None: continue
  c = P @ center                                  # 3 x N
  rows["field"].append(f); rows["road"].append(-2 * c[2])          # road curvature, positive right (op y is left-negative? sign checked by fit)
  rows["ego"].append(-np.tan(np.radians(s.ref["steer"] / 15.2)) / 3.08)
  rows["route"].append(np.full(len(f), int(s.route[:8], 16))); rows["blink"].append((s.ref["leftBlinker"] > 0.5) | (s.ref["rightBlinker"] > 0.5)); rows["v"].append(s.ref["vEgo"]); rows["flag"].append(flag)
R = {k: np.concatenate(v) for k, v in rows.items()}
base = np.isfinite(R["field"]) & np.isfinite(R["road"]) & np.isfinite(R["ego"]) & (R["v"] > 8) & (R["flag"] >= 8)
for name, m in (("all, > 8 m/s, line flagged", base), ("blinker off", base & ~R["blink"]), ("blinker on (lane changes)", base & R["blink"])):
  if m.sum() < 100: print(name, "too few"); continue
  rr = np.corrcoef(R["field"][m], R["road"][m])[0, 1]; re = np.corrcoef(R["field"][m], R["ego"][m])[0, 1]
  print(f"{name:<30} n={m.sum():6d}  field vs road curvature r={rr:+.3f}   field vs ego curvature r={re:+.3f}")
m = base & ~R["blink"]
k, c0 = np.polyfit(R["field"][m], R["road"][m], 1); k2, _ = np.polyfit(R["field"][m], R["ego"][m], 1)
print(f"scale: road curvature = {k:.3e} * raw {c0:+.2e} 1/m;  ego curvature = {k2:.3e} * raw")

print()
for rt in sorted(set(R["route"].tolist())):
  m = base & (R["route"] == rt)
  if m.sum() < 300: continue
  print(f"route {rt:08x}: n={m.sum():6d} field vs road r={np.corrcoef(R['field'][m], R['road'][m])[0,1]:+.3f}  vs ego r={np.corrcoef(R['field'][m], R['ego'][m])[0,1]:+.3f}  field median {np.median(R['field'][m]):+.0f} p5/p95 {np.percentile(R['field'][m],5):+.0f}/{np.percentile(R['field'][m],95):+.0f}")
hw = base & np.isin(R["route"], [0x125, 0x128]) & (np.abs(R["field"]) < 1500)
k, c0 = np.polyfit(R["field"][hw], -R["road"][hw], 1)
print(f"\nhighway scale: lane curvature (1/m, positive right) = {k:.3e} * raw {c0:+.1e}   (n={hw.sum()}, r={np.corrcoef(R['field'][hw], -R['road'][hw])[0,1]:+.3f})")
print(f"  so raw 1000 = {k*1000:.4f} 1/m = radius {1/abs(k*1000):.0f} m; field range seen on highway {np.percentile(R['field'][hw],1):+.0f}..{np.percentile(R['field'][hw],99):+.0f}")
v = np.abs(R["field"][base]); print(f"  share of all flagged samples beyond |1500|: {np.mean(v > 1500)*100:.1f}%")
