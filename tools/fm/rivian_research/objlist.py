import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
def field(mat, idx, n, signed=False):
  bits = np.unpackbits(mat, axis=1, bitorder='big')[:, idx:idx + n].astype(np.int64)
  v = (bits * (1 << np.arange(n - 1, -1, -1))).sum(axis=1)
  return np.where(v >= 2 ** (n - 1), v - 2 ** n, v) if signed else v
segs = canmap.load(sorted(glob.glob(f'{LOGS}/0000012[58]--*/rlog.zst')))
refs_all = {k: [] for k in ("ntracks", "nearD", "nearY", "nearV", "pathD", "pathV", "leftD", "rightD")}
use = []
for s in segs:
  if (1, 0x500) not in s.msgs: continue
  D, Y, V, ok = [], [], [], []
  for a in range(0x500, 0x520):
    if (1, a) not in s.msgs:
      continue
    m, okk = canmap.sampled(s, (1, a))
    st, mode = field(m, 24, 3), field(m, 48, 2)
    az = np.radians(field(m, 27, 10, True) * 0.1); dist = field(m, 37, 11) * 0.1; vr = field(m, 50, 14, True) * 0.01
    valid = okk & np.isin(st, [1, 2, 3, 4, 7]) & np.isin(mode, [2, 3])
    D.append(np.where(valid, np.cos(az) * dist, np.nan)); Y.append(np.where(valid, -np.sin(az) * dist, np.nan)); V.append(np.where(valid, vr, np.nan))
  D, Y, V = np.array(D), np.array(Y), np.array(V)
  n = np.isfinite(D).sum(axis=0)
  def pick(mask):
    dd = np.where(mask, D, np.inf); i = np.argmin(dd, axis=0); got = np.isfinite(dd.min(axis=0))
    cols = np.arange(D.shape[1])
    return np.where(got, D[i, cols], np.nan), np.where(got, Y[i, cols], np.nan), np.where(got, V[i, cols], np.nan)
  nd, ny, nv = pick(np.isfinite(D)); pd, _, pv = pick(np.isfinite(D) & (np.abs(Y) < 1.8))
  ld, _, _ = pick(np.isfinite(D) & (Y > 1.8) & (Y < 5.5)); rd, _, _ = pick(np.isfinite(D) & (Y < -1.8) & (Y > -5.5))
  for k, v in zip(refs_all, (n.astype(float), nd, ny, nv, pd, pv, ld, rd), strict=True):
    refs_all[k].append(v)
  use.append(s)
R = {k: np.concatenate(v) for k, v in refs_all.items()}
print(f"{len(use)} segments; radar tracks per moment median {np.median(R['ntracks']):.0f}, in-path object present {np.mean(np.isfinite(R['pathD']))*100:.0f}%")
targets = [(4, a) for a in (0x225, 0x220, 0x221, 0x226, 0x227, 0x2d0, 0x2d2, 0x2d3, 0x2d4, 0x2a2, 0x210, 0x211)]
for key in targets:
  have = [s for s in use if key in s.msgs]
  if len(have) != len(use): continue
  width = max(s.msgs[key][1].shape[1] for s in have)
  mats, oks = [], []
  for s in have:
    m, ok = canmap.sampled(s, key); mats.append(np.pad(m, ((0, 0), (0, width - m.shape[1])))); oks.append(ok)
  _, found = canmap.bitsearch_one((key, np.vstack(mats), np.concatenate(oks), R, 3))
  best = {}
  for a, r, name, order, sign, start, w, nn in found:
    best.setdefault(name, (r, order, sign, start, w))
  top = sorted(best.items(), key=lambda kv: -abs(kv[1][0]))[:4]
  print(f"bus 4 0x{key[1]:x}: " + "  ".join(f"{k} r={v[0]:+.2f} {v[2]}{v[4]} {v[1][:3]}@{v[3]}" for k, v in top))
