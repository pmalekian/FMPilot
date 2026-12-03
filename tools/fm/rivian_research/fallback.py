"""Does Rivian's camera (front-object 0x2a3) still see a lane line where openpilot's model is unsure of it?

For each side, samples above MIN_V with no blinker and a modest steering angle are split by openpilot's line
probability: confident (> 0.7), unsure (0.3-0.7) and lost (< 0.3). Per group: how often Rivian flags the line,
whether Rivian's lane width is plausible (2.8-4.2 m at 0.01 m/step), how often its offset jumps > 0.3 m between
20 Hz samples, and, where openpilot is sure of the other line, how far Rivian's other line sits from it (Rivian's
frame mapped to openpilot's by a per-side linear fit on confident samples). Also the reverse: openpilot confident,
Rivian not.
Usage (from tools/fm): python -I rivian_research/fallback.py [route globs ...]   (default: Dec 2 + Dec 3 drives)
"""
import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parent))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
from objrec import field

MIN_V = 5.0
MAX_STEER = 30.0   # deg: leave out turns at intersections


def load(pats):
  segs = canmap.load(sorted(sum((glob.glob(f"{LOGS}/{p}--*/rlog.zst") for p in pats), [])))
  cols = {k: [] for k in ("rL", "rR", "fL", "fR", "oL", "oR", "pL", "pR", "v", "route", "ok")}
  for s in segs:
    if (4, 0x2a3) not in s.msgs:
      continue
    m, ok = canmap.sampled(s, (4, 0x2a3))
    B = np.unpackbits(m, axis=1, bitorder='big')
    v = np.nan_to_num(s.ref["vEgo"])
    calm = (v > MIN_V) & (np.abs(np.nan_to_num(s.ref["steer"])) < MAX_STEER) & \
      (np.nan_to_num(s.ref["leftBlinker"]) == 0) & (np.nan_to_num(s.ref["rightBlinker"]) == 0)
    cols["rL"].append(field(m, 121, 10, True) * 0.01); cols["rR"].append(field(m, 273, 10, True) * 0.01)
    cols["fL"].append(B[:, 191] == 1); cols["fR"].append(B[:, 391] == 1)
    cols["oL"].append(s.ref["laneLeft"]); cols["oR"].append(s.ref["laneRight"])
    cols["pL"].append(s.ref["laneLeftProb"]); cols["pR"].append(s.ref["laneRightProb"])
    cols["v"].append(v); cols["route"].append(np.full(len(v), s.route)); cols["ok"].append(ok & calm & np.isfinite(s.ref["laneLeftProb"]))
  return {k: np.concatenate(x) for k, x in cols.items()}


def main():
  d = load(sys.argv[1:] or ["0000011[4-9a-d]", "0000012[3-9]"])
  ok = d["ok"]
  jump = {s: np.r_[False, np.abs(np.diff(d[f"r{s}"])) > 0.3] for s in "LR"}
  width = d["rR"] - d["rL"]
  plaus = (width > 2.8) & (width < 4.2)
  # Rivian -> openpilot frame, per side, on samples where both are confident
  conf_both = ok & d["fL"] & d["fR"] & (d["pL"] > 0.7) & (d["pR"] > 0.7)
  maps = {}
  for s in "LR":
    A = np.vstack([d[f"r{s}"][conf_both], np.ones(conf_both.sum())]).T
    maps[s], *_ = np.linalg.lstsq(A, d[f"o{s}"][conf_both], rcond=None)
  print(f"{ok.sum()} calm samples (> {MIN_V} m/s, no blinker, |steer| < {MAX_STEER} deg) = {ok.sum() / 20 / 60:.0f} min")
  print(f"map Rivian -> openpilot: L = {maps['L'][0]:.3f} x + {maps['L'][1]:+.2f}, R = {maps['R'][0]:.3f} x + {maps['R'][1]:+.2f}")
  for s, o in (("L", "R"), ("R", "L")):
    print(f"\n{s} line ({'left' if s == 'L' else 'right'}):")
    p = d[f"p{s}"]
    for name, grp in (("openpilot confident (>0.7)", p > 0.7), ("openpilot unsure (0.3-0.7)", (p >= 0.3) & (p <= 0.7)),
                      ("openpilot lost (<0.3)", p < 0.3)):
      g = ok & grp
      if not g.any():
        continue
      seen = g & d[f"f{s}"]
      both = seen & d[f"f{o}"]
      other_sure = seen & d[f"f{o}"] & (d[f"p{o}"] > 0.7)
      err = np.abs(maps[o][0] * d[f"r{o}"] + maps[o][1] - d[f"o{o}"])[other_sure]
      print(f"  {name:27s} {g.sum() / 20 / 60:5.1f} min | Rivian sees it {seen.sum() / g.sum():5.1%} | "
            f"width plausible {plaus[both].mean() if both.any() else np.nan:5.1%} | jumps {jump[s][seen].mean() if seen.any() else np.nan:5.2%}/sample"
            f" | other line vs openpilot median {np.median(err) if len(err) else np.nan:.2f} m (n {len(err)})")
  # where openpilot lost a line but Rivian has it: by speed band, and the drives it happens on
  for s in "LR":
    lost = ok & (d[f"p{s}"] < 0.3)
    rescue = lost & d[f"f{s}"]
    print(f"\n{s}: openpilot lost the line {lost.sum() / 20:.0f} s; Rivian had it {rescue.sum() / 20:.0f} s. By speed:", end="")
    for lo, hi in ((5, 12), (12, 20), (20, 40)):
      b = (d["v"] >= lo) & (d["v"] < hi)
      print(f"  {lo}-{hi} m/s {rescue[b].sum() / max(lost[b].sum(), 1):.0%} of {lost[b].sum() / 20:.0f} s", end="")
    print()
  rev = {s: (ok & (d[f"p{s}"] > 0.7) & ~d[f"f{s}"]).sum() / max((ok & (d[f"p{s}"] > 0.7)).sum(), 1) for s in "LR"}
  print(f"\nReverse: openpilot confident but Rivian not flagging: L {rev['L']:.1%}, R {rev['R']:.1%}")


if __name__ == "__main__":
  main()
