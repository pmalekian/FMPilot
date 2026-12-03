"""Same road, day vs night: Rivian's camera (0x2a3) vs openpilot's model on I-290.

Day = Dec 3 morning on I-290 (routes 00000124-00000126, 00000128); night = Dec 3 17:07-17:24 on I-290 (route 00000138,
segments 41-57, after sunset). Calm samples (> 5 m/s, no blinker, |steer| < 30 deg), by speed band. Besides
detection rates (dark.py), stability: how often each line flickers in or out (per minute, Rivian flag / openpilot
prob crossing 0.5), lane-width jitter (the truck's own motion cancels: measurement noise), and jitter of each line's offset (std of its 0.5 s change, lines held both ends, swaps > 1 m left out).
Usage (from tools/fm): python -I rivian_research/night_vs_day.py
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

BANDS = ((12, 20), (20, 25), (25, 40))   # m/s
DAY = ["00000124", "00000125", "00000126", "00000128"]
NIGHT = ["00000138"]
NIGHT_SEGS = range(41, 58)


def collect(routes, segs_ok=None):
  logs = sorted(sum((glob.glob(f"{LOGS}/{r}--*/rlog.zst") for r in routes), []))
  if segs_ok is not None:
    logs = [p for p in logs if int(os.path.basename(os.path.dirname(p)).split("--")[-1]) in segs_ok]
  segs = canmap.load(logs)
  out = {k: [] for k in ("v", "pL", "pR", "fL", "fR", "rL", "rR", "oL", "oR", "calm")}
  for s in segs:
    if (4, 0x2a3) not in s.msgs:
      continue
    m, ok = canmap.sampled(s, (4, 0x2a3))
    B = np.unpackbits(m, axis=1, bitorder="big")
    v = np.nan_to_num(s.ref["vEgo"])
    calm = ok & (v > 5) & (np.abs(np.nan_to_num(s.ref["steer"])) < 30) & (np.nan_to_num(s.ref["leftBlinker"]) == 0) & \
      (np.nan_to_num(s.ref["rightBlinker"]) == 0) & np.isfinite(s.ref["laneLeftProb"])
    for k, x in (("v", v), ("pL", s.ref["laneLeftProb"]), ("pR", s.ref["laneRightProb"]), ("fL", B[:, 191] == 1),
                 ("fR", B[:, 391] == 1), ("rL", field(m, 121, 10, True) * 0.01), ("rR", field(m, 273, 10, True) * 0.01),
                 ("oL", s.ref["laneLeft"]), ("oR", s.ref["laneRight"]), ("calm", calm)):
      out[k].append(np.asarray(x))
    for k in out:   # segment break: a NaN row so diffs don't cross segments
      out[k].append(np.array([np.nan if k not in ("fL", "fR", "calm") else False]))
  return {k: np.concatenate([np.asarray(a, dtype=float) for a in x]) for k, x in out.items()}


def report(name, d):
  calm = d["calm"] > 0.5
  print(f"\n{name}: {calm.sum() / 1200:.1f} min calm")
  lag = 10   # 0.5 s
  for lo, hi in BANDS:
    b = calm & (d["v"] >= lo) & (d["v"] < hi)
    if b.sum() < 600:
      continue
    mins = b.sum() / 1200
    row = f"  {lo * 2.237:3.0f}-{hi * 2.237:3.0f} mph {mins:4.1f} min |"
    for s in "LR":
      p, f = d[f"p{s}"], d[f"f{s}"] > 0.5
      op = p > 0.7
      flick_r = ((f[1:] != f[:-1]) & b[1:] & b[:-1]).sum() / mins
      flick_o = (((p[1:] > 0.5) != (p[:-1] > 0.5)) & b[1:] & b[:-1]).sum() / mins
      both_end = b[lag:] & b[:-lag]
      jr = d[f"r{s}"][lag:] - d[f"r{s}"][:-lag]
      jo = d[f"o{s}"][lag:] - d[f"o{s}"][:-lag]
      mr = both_end & f[lag:] & f[:-lag] & np.isfinite(jr) & (np.abs(jr) < 1.0)   # > 1 m: a line swap
      mo = both_end & (p[lag:] > 0.7) & (p[:-lag] > 0.7) & np.isfinite(jo) & (np.abs(jo) < 1.0)
      row += (f" {s}: op>0.7 {op[b].mean():4.0%} Rivian {f[b].mean():4.0%}; flicker/min op {flick_o:4.1f} Riv {flick_r:4.1f};"
              f" jitter op {np.nanstd(jo[mo]) * 100 if mo.any() else np.nan:4.1f} cm Riv {np.nanstd(jr[mr]) * 100 if mr.any() else np.nan:4.1f} cm |")
    # lane width jitter: the truck's own sideways motion cancels, so this is measurement noise
    fL, fR = d["fL"] > 0.5, d["fR"] > 0.5
    wr = d["rR"] - d["rL"]; wo = d["oR"] - d["oL"]
    jwr = wr[lag:] - wr[:-lag]; jwo = wo[lag:] - wo[:-lag]
    both_end = b[lag:] & b[:-lag]
    mr = both_end & fL[lag:] & fL[:-lag] & fR[lag:] & fR[:-lag] & np.isfinite(jwr) & (np.abs(jwr) < 1.0)
    mo = both_end & (d["pL"][lag:] > 0.7) & (d["pR"][lag:] > 0.7) & (d["pL"][:-lag] > 0.7) & (d["pR"][:-lag] > 0.7) & \
      np.isfinite(jwo) & (np.abs(jwo) < 1.0)
    row += f" WIDTH jitter op {np.nanstd(jwo[mo]) * 100:4.1f} cm Riv {np.nanstd(jwr[mr]) * 100:4.1f} cm"
    print(row)


def main():
  report("DAY (Dec 3 morning, I-290)", collect(DAY))
  report("NIGHT (Dec 3 17:07-17:24, I-290)", collect(NIGHT, NIGHT_SEGS))


if __name__ == "__main__":
  main()
