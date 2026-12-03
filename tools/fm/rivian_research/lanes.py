"""Front-object lane-line messages 0x2a2-0x2a4 vs openpilot's lane lines.

References: openpilot's near left/right lane lines fitted with a cubic through the model's points at x = 0, 6.75,
18.75 and 36.75 m (y positive right): c0 offset (m), c1 heading (rad), c2 (1/m, half the curvature), c3; plus lane
center and width. Only samples where the model is confident in both lines (prob > 0.5) and the truck moves > 5 m/s.
Decoded in 0x2a3 (Motorola bits in the 64-byte frame; left / right line): detected 191 / 391, offset s10 from 121 / 273
(~0.01 m, positive right), heading s7 from 137 / 289 (~1e-3 rad), curvature s15 from 145 / 297 (~2.2e-6 1/m,
positive right), view range? u7 from 217 / 409. See FM_PILOT_HANDOFF.md.
Usage (from tools/fm): python -I rivian_research/lanes.py [--addr 0x2a3] [route glob ...]
"""
import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap

XS = np.array([0.0, 6.75, 18.75, 36.75])


def line_coeffs(seg, side):
  """c0..c3 of openpilot's near line on this side, per grid sample."""
  ys = np.stack([seg.ref[f"lane{side}"], seg.ref[f"lane{side}7"], seg.ref[f"lane{side}19"], seg.ref[f"lane{side}37"]])
  V = np.vander(XS, 4, increasing=True)            # 4 x 4: exact cubic through the 4 points
  coef = np.linalg.solve(V, np.nan_to_num(ys))     # 4 x N
  coef[:, ~np.all(np.isfinite(ys), axis=0)] = np.nan
  return coef


def refs(seg):
  L, R = line_coeffs(seg, "Left"), line_coeffs(seg, "Right")
  out = {}
  for name, c in (("L", L), ("R", R)):
    for k in range(4):
      out[f"{name}c{k}"] = c[k]
  out["center"] = (L[0] + R[0]) / 2
  out["width"] = R[0] - L[0]
  out["centerHead"] = (L[1] + R[1]) / 2
  out["centerC2"] = (L[2] + R[2]) / 2
  ok = (seg.ref["laneLeftProb"] > 0.5) & (seg.ref["laneRightProb"] > 0.5) & (np.nan_to_num(seg.ref["vEgo"]) > 5)
  return {k: np.where(ok, v, np.nan) for k, v in out.items()}


def collect(segs, addr):
  mats, oks, rs = [], [], {}
  for s in segs:
    if (4, addr) not in s.msgs:
      continue
    m, ok = canmap.sampled(s, (4, addr))
    mats.append(m); oks.append(ok)
    for k, v in refs(s).items():
      rs.setdefault(k, []).append(v)
  return np.vstack(mats), np.concatenate(oks), {k: np.concatenate(v) for k, v in rs.items()}


def main():
  args = sys.argv[1:]
  addr = 0x2a3
  if args[:1] == ["--addr"]:
    addr, args = int(args[1], 16), args[2:]
  pats = args or ["0000011[4-9a-d]", "0000012[3-9]"]
  segs = canmap.load(sorted(sum((glob.glob(f"{LOGS}/{p}--*/rlog.zst") for p in pats), [])))
  M, ok, R = collect(segs, addr)
  print(f"{hex(addr)}: {ok.sum()} samples, {np.isfinite(R['Lc0']).sum()} with both lines confident")
  _, found = canmap.bitsearch_one(((4, addr), M, ok, R, 3))
  best = {}
  for a, r, name, order, sign, start, w, n in found:
    best.setdefault(name, []).append((round(r, 3), f"{sign}{w}", order[:3], start))
  for k in R:
    v = sorted(best.get(k, []), key=lambda x: -abs(x[0]))
    print(f"{k:10s}", v[:5])


if __name__ == "__main__":
  main()
