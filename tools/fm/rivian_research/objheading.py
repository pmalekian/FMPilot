"""Is there an object heading (yaw) field in the front-object camera records (0x225-0x22b)?

For continuous runs of one object in one slot (distance and lateral step < 1 m / 0.3 m per 50 ms, object moving
> 2 m/s over ground, 2+ s long), each candidate field is (1) fitted against the bearing atan2(y, d) and (2) its
residual correlated with the object's lateral velocity (record lateral, smoothed over 1 s) at lags -1..+2 s. A heading
field's residual should follow lateral velocity, leading it (positive lag = the field moves first).
Usage (from tools/fm): python -I rivian_research/objheading.py [route globs ...]
"""
import sys
import glob
import os
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parent))
LOGS = os.path.expanduser('~/fm-logs')
import numpy as np
import canmap
from objrec import field, records, decode

CANDIDATES = {"s12@88": (88, 12, True), "s12@102": (102, 12, True), "s12@166": (166, 12, True), "s9@59": (59, 9, True),
              "s9@73": (73, 9, True), "u6@120": (120, 6, False), "u7@154": (154, 7, False), "u6@194": (194, 6, False),
              "s12@22": (22, 12, True), "u7@39": (39, 7, False)}
LAGS = (-1.0, -0.5, 0.0, 0.5, 1.0, 1.5, 2.0)
DT = 0.05


def runs(seg):
  for slot, r, ok in records(seg):
    d, y, sp = decode(r)
    good = ok & (d > 2) & (d < 60) & (sp > 2)
    jump = np.r_[True, (np.abs(np.diff(d)) > 1.0) | (np.abs(np.diff(y)) > 0.3)]
    rid = np.cumsum(jump | ~good)
    for k in np.unique(rid[good]):
      idx = np.nonzero((rid == k) & good)[0]
      if len(idx) >= 40:
        yield r[idx], d[idx], y[idx]


def main():
  pats = sys.argv[1:] or ["0000011[4-9a-d]", "0000012[3-9]"]
  segs = canmap.load(sorted(sum((glob.glob(f"{LOGS}/{p}--*/rlog.zst") for p in pats), [])))
  k = np.ones(20) / 20
  rows = {name: {lag: ([], []) for lag in LAGS} for name in CANDIDATES}
  bearing_fit = {name: ([], []) for name in CANDIDATES}
  nruns = 0
  for s in segs:
    if (4, 0x225) not in s.msgs:
      continue
    for r, d, y in runs(s):
      nruns += 1
      ys = np.convolve(y, k, "same")
      vy = np.gradient(ys) / DT
      valid = np.zeros(len(y), bool); valid[10:-10] = True
      bear = np.degrees(np.arctan2(y, d))
      for name, (st, w, sg) in CANDIDATES.items():
        f = field(r, st, w, sg).astype(float)
        bearing_fit[name][0].append(f[valid]); bearing_fit[name][1].append(np.c_[bear, 1 / d, np.ones(len(d))][valid])
        for lag in LAGS:
          n = int(lag / DT)
          a, b = (f[valid], np.roll(vy, -n)[valid])
          m = np.ones(len(a), bool)
          if n > 0:
            m[-n:] = False
          elif n < 0:
            m[:-n] = False
          rows[name][lag][0].append(a[m]); rows[name][lag][1].append(b[m])
  print(f"{nruns} object runs")
  for name in CANDIDATES:
    f = np.concatenate(bearing_fit[name][0]); X = np.vstack(bearing_fit[name][1])
    coef, *_ = np.linalg.lstsq(X, f, rcond=None)
    res_all = f - X @ coef
    r_bear = np.corrcoef(f, X[:, 0])[0, 1]
    out = []
    for lag in LAGS:
      a = np.concatenate(rows[name][lag][0]); b = np.concatenate(rows[name][lag][1])
      out.append(f"{lag:+.1f}s {np.corrcoef(a, b)[0, 1]:+.2f}")
    print(f"{name:8s} r vs bearing {r_bear:+.2f}, bearing+1/d explains {1 - res_all.var() / f.var():4.0%} | r vs lateral velocity at lag: {'  '.join(out)}")


if __name__ == "__main__":
  main()
