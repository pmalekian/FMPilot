"""Look for map content in Rivian CAN: fields that follow sunnypilot's OpenStreetMap speed limit / road class, or
that know the road's curvature seconds before the truck gets there (front-object 0x2a3 lane curvature at t + T).

References per 20 Hz sample: limit (m/s), road class (2 interstate, 1 US/state route, 0 other), vEgo, curvature now
and 3/6/10 s ahead. A map-fed field should follow the curvature ahead better than the curvature now.
Usage (from tools/fm): python -I rivian_research/mapsearch.py [--all] [bus:addr ...]   (default: HS 0x266-0x26f;
--all = every HS message except the radar tracks). Needs map.npz (mapref.py) and canmap caches.
"""
import sys
import glob
import os
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parent))
LOGS = os.path.expanduser('~/fm-logs')
import numpy as np
import canmap
from objrec import field

AHEAD = (3, 6, 10)


def refs(s):
  z = np.load(os.path.join(os.path.dirname(s.log), "map.npz"))
  out = {}
  if len(z["t"]):
    i = np.clip(np.searchsorted(z["t"], s.grid) - 1, 0, None)
    fresh = np.abs(s.grid - z["t"][i]) < 2.0
    out["limit"] = np.where(fresh, z["limit"][i], np.nan)
    out["roadClass"] = np.where(fresh, z["cls"][i], np.nan)
  else:
    out["limit"] = out["roadClass"] = np.full(len(s.grid), np.nan)
  out["vEgo"] = s.ref["vEgo"]
  if (4, 0x2a3) in s.msgs:
    m, ok = canmap.sampled(s, (4, 0x2a3))
    B = np.unpackbits(m, axis=1, bitorder="big")
    good = ok & (B[:, 191] == 1) & (B[:, 391] == 1)
    c = np.where(good, (field(m, 145, 15, True) + field(m, 297, 15, True)) / 2 * 2.2e-6, np.nan)
  else:
    c = np.full(len(s.grid), np.nan)
  out["curvNow"] = c
  for T in AHEAD:
    k = int(T * 20)
    out[f"curv+{T}s"] = np.r_[c[k:], np.full(min(k, len(c)), np.nan)]
  out["absCurv+6s"] = np.abs(out["curv+6s"])
  return out


def main():
  args = sys.argv[1:]
  segs = canmap.load(sorted(glob.glob(f"{LOGS}/0000011[4-9a-d]--*/rlog.zst") + glob.glob(f"{LOGS}/0000012[3-9]--*/rlog.zst")))
  segs = [s for s in segs if os.path.exists(os.path.join(os.path.dirname(s.log), "map.npz"))]
  if "--all" in args:
    keys = sorted({k for s in segs for k in s.msgs if k[0] == 1 and not 0x500 <= k[1] < 0x520})
  elif args:
    keys = [(int(a.split(":")[0]), int(a.split(":")[1], 16)) for a in args]
  else:
    keys = [(1, a) for a in range(0x266, 0x270)]
  R = {}
  per = [(s, refs(s)) for s in segs]
  for key in keys:
    mats, oks, rr = [], [], {}
    for s, r in per:
      if key not in s.msgs:
        continue
      m, ok = canmap.sampled(s, key)
      mats.append(m); oks.append(ok)
      for k, v in r.items():
        rr.setdefault(k, []).append(v)
    if not mats or sum(o.sum() for o in oks) < 1000:
      continue
    w = max(m.shape[1] for m in mats)
    M = np.vstack([np.pad(m, ((0, 0), (0, w - m.shape[1]))) for m in mats])
    ok = np.concatenate(oks)
    rr = {k: np.concatenate(v) for k, v in rr.items()}
    _, found = canmap.bitsearch_one((key, M, ok, rr, 3))
    best = {}
    for a, r, name, order, sign, start, wd, n in found:
      if name not in best or a > best[name][0]:
        best[name] = (a, r, f"{sign}{wd} {order[:3]}@{start}")
    R[key] = best
    line = " ".join(f"{k} {v[1]:+.2f} ({v[2]})" for k, v in best.items() if v[0] > 0.5)
    if line:
      print(f"bus {key[0]} {key[1]:#x}: {line}")


if __name__ == "__main__":
  main()
