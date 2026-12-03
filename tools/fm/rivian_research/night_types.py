"""Same road (I-290), day vs night: how steady Rivian's line type/color calls are, and how steady its tracked cars are.

Line labels (0x2a3 near lines, 0x2a4 next lines out): while a line is held (flag on, offset step < 0.5 m per 50 ms),
flips per minute of type and of color, share of time 'undecided' (type 7), and yellow read on a right-hand line
(shouldn't happen in the US: crack sealer and seams read that way, Dec 3 08:18:19). Objects (0x225-0x22b): per held
track (distance step < 1 m, lateral < 0.3 m, moving > 2 m/s), track length, and jitter of lateral position and
distance about a 1 s moving average. Day/night sets as in night_vs_day.py, calm driving above 5 m/s, no blinker.
Usage (from tools/fm): python -I rivian_research/night_types.py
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
from night_vs_day import DAY, NIGHT, NIGHT_SEGS

LINES = {"near L": (0x2a3, 191, 117, 166, 121), "near R": (0x2a3, 391, 269, 342, 273),
         "next L": (0x2a4, 191, 117, 166, 121), "next R": (0x2a4, 391, 269, 342, 273)}


def segs_for(routes, segs_ok=None):
  logs = sorted(sum((glob.glob(f"{LOGS}/{r}--*/rlog.zst") for r in routes), []))
  if segs_ok is not None:
    logs = [p for p in logs if int(os.path.basename(os.path.dirname(p)).split("--")[-1]) in segs_ok]
  return canmap.load(logs)


def calm(s):
  v = np.nan_to_num(s.ref["vEgo"])
  return (v > 5) & (np.abs(np.nan_to_num(s.ref["steer"])) < 30) & (np.nan_to_num(s.ref["leftBlinker"]) == 0) & \
    (np.nan_to_num(s.ref["rightBlinker"]) == 0)


def lines(segs):
  out = {}
  for name, (addr, fl, ts, cs, off) in LINES.items():
    held_n = 0; tflip = cflip = undec = yel = 0
    for s in segs:
      if (4, addr) not in s.msgs:
        continue
      m, ok = canmap.sampled(s, (4, addr))
      B = np.unpackbits(m, axis=1, bitorder="big")
      t, c, y = field(m, ts, 3), field(m, cs, 2), field(m, off, 10, True) * 0.01
      held = ok & calm(s) & (B[:, fl] == 1)
      cont = held[1:] & held[:-1] & (np.abs(np.diff(y)) < 0.5) & (m[1:] != m[:-1]).any(1)   # fresh frames only
      held_n += held.sum()
      tflip += ((t[1:] != t[:-1]) & cont).sum()
      cflip += ((c[1:] != c[:-1]) & cont & (c[1:] != 0) & (c[:-1] != 0)).sum()
      undec += (held & (t == 7)).sum()
      if name.endswith("R"):
        yel += (held & (c == 2)).sum()
    mins = held_n / 1200
    out[name] = (mins, tflip / max(mins, 1e-9), cflip / max(mins, 1e-9), undec / max(held_n, 1), yel / max(held_n, 1))
  return out


def objects(segs):
  k = np.ones(20) / 20
  lens, jy, jd = [], [], []
  for s in segs:
    if (4, 0x225) not in s.msgs:
      continue
    c = calm(s)
    for slot, r, ok in records(s):
      d, y, sp = decode(r)
      fresh = np.r_[True, (r[1:] != r[:-1]).any(1)]
      good = ok & c & (d > 2) & (d < 80) & (sp > 2)
      brk = np.r_[True, (np.abs(np.diff(d)) > 1.0) | (np.abs(np.diff(y)) > 0.3)]
      rid = np.cumsum(brk | ~good)
      for kk in np.unique(rid[good]):
        idx = np.nonzero((rid == kk) & good)[0]
        if len(idx) < 40:
          continue
        lens.append(len(idx) / 20)
        f = idx[fresh[idx]]
        ys, ds = np.convolve(y[idx], k, "same"), np.convolve(d[idx], k, "same")
        inner = np.isin(idx, f) & (np.arange(len(idx)) >= 10) & (np.arange(len(idx)) < len(idx) - 10)
        jy.append((y[idx] - ys)[inner]); jd.append(((d[idx] - ds) / np.maximum(d[idx], 1))[inner])
  jy, jd = np.concatenate(jy), np.concatenate(jd)
  return len(lens), np.median(lens), np.std(jy) * 100, np.std(jd) * 100


def main():
  for name, segs in (("DAY (Dec 3 morning, I-290)", segs_for(DAY)), ("NIGHT (Dec 3 17:07-17:24, I-290)", segs_for(NIGHT, NIGHT_SEGS))):
    print(f"\n{name}")
    for ln, (mins, tf, cf, und, yel) in lines(segs).items():
      extra = f", read yellow {yel:5.1%}" if ln.endswith("R") else ""
      print(f"  {ln}: held {mins:4.1f} min | type flips {tf:5.1f}/min, color flips {cf:5.1f}/min, undecided {und:5.1%}{extra}")
    n, med, sy, sd = objects(segs)
    print(f"  cars: {n} held tracks, median {med:.1f} s long | jitter: lateral {sy:.1f} cm, distance {sd:.2f}% of range")


if __name__ == "__main__":
  main()
