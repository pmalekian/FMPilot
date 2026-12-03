import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
segs = canmap.load(sorted(glob.glob(f'{LOGS}/00000128--*/rlog.zst')))
def acm(s):
  t, mat, _ = s.msgs[(2, 0x110)]
  req = (((mat[:, 2].astype(int) << 8) | mat[:, 3]) >> 1) * 0.1 - 1638.4
  en = (mat[:, 1] >> 4) & 3
  r = np.interp(s.grid, t, req); e = np.interp(s.grid, t, en)
  r[e < 0.5] = np.nan
  return r
targets = [(4, a) for a in (0x2a2, 0x2a3, 0x2a4, 0x240, 0x225, 0x226, 0x220, 0x221, 0x210, 0x211, 0x212, 0x213, 0x214, 0x215, 0x216, 0x217)]
for key in targets:
  have = [s for s in segs if key in s.msgs]
  if not have: continue
  mats, oks, ys, cs, ls = [], [], [], [], []
  width = max(s.msgs[key][1].shape[1] for s in have)
  for s in have:
    m, ok = canmap.sampled(s, key); mats.append(np.pad(m, ((0, 0), (0, width - m.shape[1])))); oks.append(ok)
    ys.append(acm(s)); cs.append(canmap._derived(s.ref)["laneCenter37"]); ls.append(s.ref["steer"])
  refs = {"acmRequest": np.concatenate(ys), "opLaneCenter37": np.concatenate(cs), "steer": np.concatenate(ls)}
  _, found = canmap.bitsearch_one((key, np.vstack(mats), np.concatenate(oks), refs, 3))
  best = {}
  for a, r, name, order, sign, start, w, n in found:
    best.setdefault(name, (r, order, sign, start, w, n))
  print(f"bus 4 0x{key[1]:x}: " + "  ".join(f"{k} r={v[0]:+.2f} {v[2]}{v[4]} {v[1][:3]}@{v[3]}" for k, v in best.items()))
