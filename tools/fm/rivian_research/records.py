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
segs = [s for s in canmap.load(sorted(glob.glob(f'{LOGS}/0000012[58]--*/rlog.zst'))) if (1, 0x500) in s.msgs]
recs, tD, tY, tV, slot_id = [], [], [], [], []
for s in segs:
  D, Y, V = [], [], []
  for a in range(0x500, 0x520):
    if (1, a) not in s.msgs: continue
    m, ok = canmap.sampled(s, (1, a))
    valid = ok & np.isin(field(m, 24, 3), [1, 2, 3, 4, 7]) & np.isin(field(m, 48, 2), [2, 3])
    az = np.radians(field(m, 27, 10, True) * 0.1); dist = field(m, 37, 11) * 0.1
    D.append(np.where(valid, np.cos(az) * dist, np.nan)); Y.append(np.where(valid, -np.sin(az) * dist, np.nan)); V.append(np.where(valid, field(m, 50, 14, True) * 0.01, np.nan))
  D, Y, V = np.array(D), np.array(Y), np.array(V)
  for a in range(0x225, 0x22c):
    if (4, a) not in s.msgs: continue
    m, ok = canmap.sampled(s, (4, a))
    for k, off in enumerate((12, 38)):
      r = m[:, off:off + 26]
      dist_raw = field(r, 7, 9).astype(float)              # candidate distance: 9 bits from record bit 7
      keep = ok & (np.abs(r[:, 1:].astype(int)).sum(axis=1) > 0) & (dist_raw > 0)
      # pair with the radar track closest in distance (scale guess from 0x225: ~0.36 m/step at 9 bits)
      est = dist_raw * 0.36
      diff = np.abs(D - est[None, :]); diff[~np.isfinite(diff)] = np.inf
      j = np.argmin(diff, axis=0); good = keep & (diff[j, np.arange(D.shape[1])] < 2.0) & ((diff < 6.0).sum(axis=0) == 1)
      cols = np.nonzero(good)[0]
      recs.append(r[cols]); tD.append(D[j[cols], cols]); tY.append(Y[j[cols], cols]); tV.append(V[j[cols], cols]); slot_id.append(np.full(len(cols), (a - 0x225) * 2 + k))
R = np.vstack(recs); refs = {"trackD": np.concatenate(tD), "trackY": np.concatenate(tY), "trackV": np.concatenate(tV)}
sl = np.concatenate(slot_id)
print(f"{len(R)} records paired with a radar track; per slot: {np.bincount(sl).tolist()}")
_, found = canmap.bitsearch_one(((4, 0), np.pad(R, ((0, 0), (0, 0))), np.ones(len(R), bool), refs, 3))
best = {}
for a, r, name, order, sign, start, w, n in found:
  best.setdefault(name, []).append((round(r, 3), sign + str(w), order[:3], start))
for k, v in best.items():
  print(k, v[:3])
