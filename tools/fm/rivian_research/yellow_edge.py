"""Would Rivian's line color/type tell openpilot about a road edge it doesn't already see?

openpilot's side: sunnypilot's Road Edge Lane Change detector (relc.py) replayed on the logged model: edge prob
(1 - edge std) > 0.35, outer lane line prob < 0.2, edge clearance (|edge y| - 1.08) < 3.7 m, held 1.0 s, cleared
after 0.3 s, from 20 mph. Rivian's side (front-object 0x2a3/0x2a4): left near line yellow (any type); right near line
solid white with a Rivian road edge (color 0) as the next boundary out within 1.5-4.5 m. Also: how often the right
near line reads yellow, and how often relc blocks a side where Rivian sees a dashed white line with a lane beyond.
Needs outer.npz (rivian_research/outer.py). Usage (from tools/fm): python -I rivian_research/yellow_edge.py [globs]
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

MIN_SPEED = 20 * 0.44704
DT = 0.05


def relc(edge_std, outer_prob, edge_y):
  """relc.py's detector on a 20 Hz series: True where it would block a lane change toward that side."""
  cond = (np.clip(1 - edge_std, 0, 1) > 0.35) & (outer_prob < 0.2) & (np.abs(edge_y) - 1.08 < 3.7)
  out = np.zeros(len(cond), bool)
  on_t = clear_t = 0.0
  det = False
  for i, c in enumerate(cond):
    if c:
      on_t = min(on_t + DT, 1.3)
      clear_t = 0.0
      det = det or on_t > 1.0
    else:
      clear_t += DT
      if clear_t > 0.3:
        on_t, det = 0.0, False
    out[i] = det
  return out


def main():
  pats = sys.argv[1:] or ["0000011[4-9a-d]", "0000012[3-9]"]
  segs = canmap.load(sorted(sum((glob.glob(f"{LOGS}/{p}--*/rlog.zst") for p in pats), [])))
  acc = {k: [] for k in ("v", "relcL", "relcR", "yelL", "yelR", "solidWhiteR", "edgeBeyondR", "dashedWhiteL",
                         "dashedWhiteR", "laneBeyondL", "laneBeyondR", "seenL", "seenR", "typeL", "route")}
  for s in segs:
    if (4, 0x2a3) not in s.msgs or (4, 0x2a4) not in s.msgs:
      continue
    z = np.load(os.path.join(os.path.dirname(s.log), "outer.npz"))
    if not len(z["t"]):
      continue
    idx = np.clip(np.searchsorted(z["t"], s.grid) - 1, 0, None)
    fresh = np.abs(s.grid - z["t"][idx]) < 0.2
    m3, ok3 = canmap.sampled(s, (4, 0x2a3))
    m4, ok4 = canmap.sampled(s, (4, 0x2a4))
    B3 = np.unpackbits(m3, axis=1, bitorder="big")
    B4 = np.unpackbits(m4, axis=1, bitorder="big")
    v = np.nan_to_num(s.ref["vEgo"])
    ok = ok3 & ok4 & fresh & (v > MIN_SPEED)
    seenL, seenR = B3[:, 191] == 1, B3[:, 391] == 1
    tL, cL = field(m3, 117, 3), field(m3, 166, 2)
    tR, cR = field(m3, 269, 3), field(m3, 342, 2)
    farR_seen, farR_c, farR_y = B4[:, 391] == 1, field(m4, 342, 2), field(m4, 273, 10) * 0.01
    farL_seen, farL_c = B4[:, 191] == 1, field(m4, 166, 2)
    acc["v"].append(v[ok])
    acc["relcL"].append(relc(z["estd"][idx, 0], z["probs"][idx, 0], z["edges"][idx, 0, 0])[ok])
    acc["relcR"].append(relc(z["estd"][idx, 1], z["probs"][idx, 3], z["edges"][idx, 1, 0])[ok])
    acc["seenL"].append(seenL[ok]); acc["seenR"].append(seenR[ok]); acc["typeL"].append(tL[ok])
    acc["yelL"].append((seenL & (cL == 2))[ok])
    acc["yelR"].append((seenR & (cR == 2))[ok])
    acc["solidWhiteR"].append((seenR & (tR == 1) & (cR == 1))[ok])
    acc["edgeBeyondR"].append((farR_seen & (farR_c == 0) & (farR_y > 1.5) & (farR_y < 4.5))[ok])
    acc["dashedWhiteL"].append((seenL & (tL == 0) & (cL == 1))[ok])
    acc["dashedWhiteR"].append((seenR & (tR == 0) & (cR == 1))[ok])
    acc["laneBeyondL"].append((farL_seen & (farL_c != 0))[ok])
    acc["laneBeyondR"].append((farR_seen & (farR_c != 0))[ok])
    acc["route"].append(np.full(ok.sum(), s.route[:8]))
  d = {k: np.concatenate(v) for k, v in acc.items()}
  n = len(d["v"])
  mins = lambda m: m.sum() * DT / 60
  print(f"{mins(np.ones(n, bool)):.0f} min above 20 mph; relc blocks left {d['relcL'].mean():.0%}, right {d['relcR'].mean():.0%} of it")
  yl = d["yelL"]
  print(f"\nLEFT near line yellow: {mins(yl):.1f} min ({yl.mean():.0%} of driving)")
  for t, name in ((1, "solid"), (4, "double"), (0, "dashed")):
    m = yl & (d["typeL"] == t)
    if m.any():
      print(f"  {name:6s} yellow {mins(m):5.1f} min: relc already blocks left {d['relcL'][m].mean():.0%} -> Rivian would add {mins(m & ~d['relcL']):.1f} min")
  print(f"  speed when Rivian adds it: median {np.median(d['v'][yl & ~d['relcL']]) * 2.237:.0f} mph")
  rr = d["solidWhiteR"] & d["edgeBeyondR"]
  print(f"\nRIGHT near line solid white with a Rivian road edge 1.5-4.5 m out: {mins(rr):.1f} min; relc already blocks right "
        f"{d['relcR'][rr].mean():.0%} -> Rivian would add {mins(rr & ~d['relcR']):.1f} min")
  print(f"RIGHT near line yellow: {mins(d['yelR']):.1f} min ({d['yelR'].mean():.1%} of driving); routes: "
        f"{dict(zip(*np.unique(d['route'][d['yelR']], return_counts=True)))}")
  for side in "LR":
    fb = d[f"relc{side}"] & d[f"dashedWhite{side}"] & d[f"laneBeyond{side}"]
    print(f"relc blocks {side} where Rivian sees dashed white with a lane beyond (possible false block): {mins(fb):.1f} min "
          f"of {mins(d[f'relc{side}']):.1f} min blocked")


if __name__ == "__main__":
  main()
