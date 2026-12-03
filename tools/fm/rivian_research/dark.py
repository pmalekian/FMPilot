"""Lane-line confidence in the dark vs daylight: openpilot's model vs Rivian's camera (front-object 0x2a3).

Dark: Dec 1 17:41-18:55 (routes 0000010e-00000113, after sunset ~16:20). Day: Dec 2 before 16:00 and Dec 3 drives.
Calm samples only (> 5 m/s, no blinker, |steer| < 30 deg), split by speed band. Per side: openpilot's line prob
(mean, share > 0.7), Rivian's detected flag, who sees the line when the other doesn't, and where both see both
lines, how far the two lane centers and widths drift apart (after removing the fixed day offset).
Usage (from tools/fm): python -I rivian_research/dark.py
"""
import sys
import glob
import os
import datetime
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parent))
LOGS = os.path.expanduser('~/fm-logs')
import numpy as np
import canmap
from objrec import field

BANDS = ((5, 12), (12, 20), (20, 40))


def collect(pats, keep_hour=None):
  segs = canmap.load(sorted(sum((glob.glob(f"{LOGS}/{p}--*/rlog.zst") for p in pats), [])))
  cols = {k: [] for k in ("v", "pL", "pR", "fL", "fR", "rc", "rw", "oc", "ow", "qL", "qR")}
  for s in segs:
    if (4, 0x2a3) not in s.msgs or not np.isfinite(s.wall):
      continue
    hour = (datetime.datetime.fromtimestamp(s.grid[0] + s.wall, datetime.UTC) - datetime.timedelta(hours=6)).hour
    if keep_hour and not keep_hour(hour):
      continue
    m, ok = canmap.sampled(s, (4, 0x2a3))
    B = np.unpackbits(m, axis=1, bitorder="big")
    v = np.nan_to_num(s.ref["vEgo"])
    calm = ok & (v > 5) & (np.abs(np.nan_to_num(s.ref["steer"])) < 30) & (np.nan_to_num(s.ref["leftBlinker"]) == 0) & \
      (np.nan_to_num(s.ref["rightBlinker"]) == 0) & np.isfinite(s.ref["laneLeftProb"])
    L, R = field(m, 121, 10, True) * 0.01, field(m, 273, 10, True) * 0.01
    add = lambda k, x: cols[k].append(x[calm])
    add("v", v); add("pL", s.ref["laneLeftProb"]); add("pR", s.ref["laneRightProb"])
    add("fL", B[:, 191] == 1); add("fR", B[:, 391] == 1)
    add("rc", (L + R) / 2); add("rw", R - L)
    add("oc", (s.ref["laneLeft"] + s.ref["laneRight"]) / 2); add("ow", s.ref["laneRight"] - s.ref["laneLeft"])
    add("qL", field(m, 194, 6)); add("qR", field(m, 403, 5))
  return {k: np.concatenate(x) for k, x in cols.items()}


def report(name, d, gap0=None):
  print(f"\n{name}: {len(d['v']) / 20 / 60:.0f} min calm")
  for lo, hi in BANDS:
    b = (d["v"] >= lo * 0.44704 / 0.44704 * 1.0) & (d["v"] >= lo) & (d["v"] < hi)
    if b.sum() < 600:
      continue
    row = f"  {lo * 2.237:3.0f}-{hi * 2.237:3.0f} mph {b.sum() / 1200:5.1f} min |"
    for s in "LR":
      p, f = d[f"p{s}"][b], d[f"f{s}"][b]
      op = p > 0.7
      row += (f" {s}: op p {p.mean():.2f} (>0.7 {op.mean():4.0%}) Rivian {f.mean():4.0%}; only op {(op & ~f).mean():4.0%}"
              f" only Rivian {(~op & f).mean():4.0%} |")
    both = b & d["fL"] & d["fR"] & (d["pL"] > 0.7) & (d["pR"] > 0.7)
    if both.sum() > 200:
      gap = d["rc"][both] - d["oc"][both]
      g0 = np.median(gap) if gap0 is None else gap0
      row += (f" both: center gap {np.median(gap):+.2f} m, |gap - day| p90 {np.percentile(np.abs(gap - g0), 90):.2f} m,"
              f" width Rivian {np.median(d['rw'][both]):.2f} op {np.median(d['ow'][both]):.2f}")
    print(row)
  print(f"  Rivian quality fields (median when flagged): left {np.median(d['qL'][d['fL']]):.0f}, right {np.median(d['qR'][d['fR']]):.0f}")


def main():
  day = collect(["0000011[4-9a-c]", "0000012[3-9]"], keep_hour=lambda h: 7 <= h < 16)
  dark = collect(["0000010[ef]", "0000011[0-3]"])
  both_day = day["fL"] & day["fR"] & (day["pL"] > 0.7) & (day["pR"] > 0.7)
  gap0 = float(np.median(day["rc"][both_day] - day["oc"][both_day]))
  report("DAY (Dec 2 before 16:00, Dec 3 morning)", day, gap0)
  report("DARK (Dec 1 17:41-18:55)", dark, gap0)


if __name__ == "__main__":
  main()
