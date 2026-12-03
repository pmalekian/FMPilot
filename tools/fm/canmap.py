#!/usr/bin/env python3
"""Map unknown CAN messages on the red panda's buses (front-object 4/6, park-assist 5) to what the truck was doing.

usage:
  canmap.py extract <logs...> [--jobs N]          cache each segment's CAN on --buses and the reference signals
  canmap.py survey <logs...>                      per message: rate, length, which bytes change, counters
  canmap.py correlate <logs...> [--top N]         byte fields ranked by |correlation| with each reference signal
  canmap.py window <logs...> --at HH:MM:SS --addr BUS:0xID [--span S]   a message's changing bytes around a local time
  canmap.py bitsearch <logs...> --only BUS:0xID,... [--top N]   every bit field (start, width 4-16, Intel and
                                                  Motorola order, signed and unsigned) against the references

The cache (canmap.npz beside each rlog) holds, per (bus, address), the logged time and payload of every frame, and the
reference series at 20 Hz: speed, acceleration, steering angle, blinkers, gear, blind spot, openpilot's lane lines and
road edges, the model's and the radar's lead, and distance to the next stop. Times are logMonoTime seconds; `wall` in
the cache maps them to the comma's UTC clock (the `clocks` message); --utc-offset (hours, default -6 for CST) gives
local time for --at and the printouts.

Fields tried per message: every byte (u8, s8), every byte pair (u16/s16, big- and little-endian), and every 12-bit
field on a nibble boundary (big-endian). CAN frames carry no time of their own: pandad stamps each batch it reads, so
times are good to about 10 ms.
"""
import argparse
import datetime
import os
import sys
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor

import fmlog
import numpy as np
from fmlog import expand, read, route_segment

KEEP = {"can", "carState", "modelV2", "radarState", "clocks"}
DEFAULT_BUSES = (4, 5, 6)
REF_HZ = 20.0
MAX_AGE_S = 0.5
STOP_V = 0.05          # m/s: standing still
APPROACH_V = 3.0       # m/s: distance-to-stop is only defined below this
REFS = ("vEgo", "aEgo", "steer", "steerRate", "leftBlinker", "rightBlinker", "gear", "leftBlindspot", "rightBlindspot",
        "laneLeft", "laneRight", "laneLeftProb", "laneRightProb", "edgeLeft", "edgeRight",
        "modelLeadX", "modelLeadY", "modelLeadProb", "radarLeadD", "radarLeadY", "radarLeadV",
        "distToStopFwd", "distToStopRev",
        "laneLeft7", "laneRight7", "laneLeft19", "laneRight19", "laneLeft37", "laneRight37")
# openpilot's lane-line points at these indices of its X grid: about 7, 19 and 37 m ahead
FAR_IDX = {"7": 6, "19": 10, "37": 14}
# references that only mean something some of the time: correlated only where they're finite
MASKED = {"radarLeadD", "radarLeadY", "radarLeadV", "distToStopFwd", "distToStopRev", "modelLeadX", "modelLeadY"}


def cache_path(log):
  return os.path.join(os.path.dirname(log), "canmap.npz")


# -- extract -------------------------------------------------------------------------------------------------------

def _refs(evs):
  cs = [e for e in evs if e.which() == "carState"]
  if not cs:
    return None
  t0, t1 = cs[0].logMonoTime / 1e9, cs[-1].logMonoTime / 1e9
  grid = np.arange(t0, t1, 1.0 / REF_HZ)
  out = {k: np.full(len(grid), np.nan) for k in REFS}

  def fill(times, values, key):
    if not times:
      return
    times, values = np.asarray(times), np.asarray(values, dtype=float)
    idx = np.searchsorted(times, grid, side="right") - 1
    ok = (idx >= 0) & (grid - times[np.clip(idx, 0, None)] <= MAX_AGE_S)
    out[key][ok] = values[idx[ok]]

  t = [e.logMonoTime / 1e9 for e in cs]
  c = [e.carState for e in cs]
  for key, get in (("vEgo", lambda s: s.vEgo), ("aEgo", lambda s: s.aEgo), ("steer", lambda s: s.steeringAngleDeg),
                   ("steerRate", lambda s: s.steeringRateDeg), ("leftBlinker", lambda s: s.leftBlinker),
                   ("rightBlinker", lambda s: s.rightBlinker), ("gear", lambda s: int(s.gearShifter.raw)),
                   ("leftBlindspot", lambda s: s.leftBlindspot), ("rightBlindspot", lambda s: s.rightBlindspot)):
    fill(t, [get(s) for s in c], key)

  md = [e for e in evs if e.which() == "modelV2"]
  if md:
    t = [e.logMonoTime / 1e9 for e in md]
    rows = []
    for e in md:
      m = e.modelV2
      ll, re_, ld = m.laneLines, m.roadEdges, m.leadsV3
      probs = list(m.laneLineProbs)
      rows.append((ll[1].y[0] if len(ll) > 2 else np.nan, ll[2].y[0] if len(ll) > 2 else np.nan,
                   probs[1] if len(probs) > 2 else np.nan, probs[2] if len(probs) > 2 else np.nan,
                   re_[0].y[0] if len(re_) > 1 else np.nan, re_[1].y[0] if len(re_) > 1 else np.nan,
                   ld[0].x[0] if len(ld) and ld[0].prob > 0.5 else np.nan,
                   ld[0].y[0] if len(ld) and ld[0].prob > 0.5 else np.nan, ld[0].prob if len(ld) else np.nan))
    rows = np.array(rows, dtype=float)
    far = []
    for e in md:
      ll = e.modelV2.laneLines
      far.append([ll[k].y[i] if len(ll) > 2 and len(ll[k].y) > i else np.nan for i in FAR_IDX.values() for k in (1, 2)])
    far = np.array(far, dtype=float)
    for j, name in enumerate(f"{side}{d}" for d in FAR_IDX for side in ("laneLeft", "laneRight")):
      fill(t, far[:, j], name)
    for i, key in enumerate(("laneLeft", "laneRight", "laneLeftProb", "laneRightProb", "edgeLeft", "edgeRight",
                             "modelLeadX", "modelLeadY", "modelLeadProb")):
      fill(t, rows[:, i], key)

  rd = [e for e in evs if e.which() == "radarState"]
  if rd:
    t = [e.logMonoTime / 1e9 for e in rd]
    l1 = [e.radarState.leadOne for e in rd]
    def present(x):
      try:
        return x.present
      except AttributeError:   # schemas before radarState's rename
        return x.status
    for key, get in (("radarLeadD", lambda x: x.dRel), ("radarLeadY", lambda x: x.yRel), ("radarLeadV", lambda x: x.vRel)):
      fill(t, [get(x) if present(x) else np.nan for x in l1], key)

  # distance still to travel before the next stop, while creeping in (below APPROACH_V): forward and reverse apart
  v, gear = out["vEgo"], out["gear"]
  dist = np.full(len(grid), np.nan)
  remaining, stopped = np.nan, False
  for i in range(len(grid) - 1, -1, -1):
    if not np.isfinite(v[i]):
      remaining = np.nan
      continue
    if v[i] < STOP_V:
      remaining, stopped = 0.0, True
    elif v[i] < APPROACH_V and stopped:
      remaining += v[i] / REF_HZ
      dist[i] = remaining
    else:
      stopped, remaining = False, np.nan
  reverse = gear == 4  # GearShifter.reverse
  out["distToStopFwd"] = np.where(~reverse, dist, np.nan)
  out["distToStopRev"] = np.where(reverse, dist, np.nan)

  walls = [(e.clocks.wallTimeNanos - e.logMonoTime) / 1e9 for e in evs if e.which() == "clocks" and e.clocks.wallTimeNanos > 0]
  return grid, out, (float(np.median(walls)) if walls else np.nan)


def extract_one(args):
  log, buses = args
  fmlog.SLIM.pop("modelV2", None)   # the lane lines, road edges and leads are needed whole here
  evs = read(log, keep=KEEP)
  refs = _refs(evs)
  if refs is None:
    return log, "no carState"
  grid, ref, wall = refs
  times, frames = defaultdict(list), defaultdict(list)
  for e in evs:
    if e.which() != "can":
      continue
    t = e.logMonoTime / 1e9
    for c in e.can:
      if c.src in buses:
        key = (c.src, c.address)
        times[key].append(t)
        frames[key].append(bytes(c.dat))
  arrays = {"grid": grid, "wall": np.array(wall)}
  arrays.update({f"ref_{k}": v for k, v in ref.items()})
  for (bus, addr), dats in frames.items():
    width = max(len(d) for d in dats)
    mat = np.zeros((len(dats), width), dtype=np.uint8)
    lens = np.zeros(len(dats), dtype=np.uint8)
    for i, d in enumerate(dats):
      mat[i, :len(d)] = np.frombuffer(d, dtype=np.uint8)
      lens[i] = len(d)
    arrays[f"t_{bus}_{addr}"] = np.asarray(times[(bus, addr)])
    arrays[f"d_{bus}_{addr}"] = mat
    arrays[f"l_{bus}_{addr}"] = lens
  np.savez_compressed(cache_path(log), **arrays)
  return log, f"{len(frames)} messages"


def extract(logs, buses, jobs):
  todo = [(log, tuple(buses)) for log in logs if not os.path.exists(cache_path(log))]
  with ProcessPoolExecutor(max_workers=jobs) as pool:
    for log, note in pool.map(extract_one, todo):
      print(f"{log}: {note}", file=sys.stderr)


# -- loading -------------------------------------------------------------------------------------------------------

class Seg:
  def __init__(self, log):
    self.log = log
    self.route, self.n = route_segment(log)
    z = np.load(cache_path(log))
    self.grid = z["grid"]
    self.wall = float(z["wall"])
    # a cache made before a reference was added reads it as missing (NaN), not an error
    self.ref = {k: z[f"ref_{k}"] if f"ref_{k}" in z.files else np.full(len(self.grid), np.nan) for k in REFS}
    self.msgs = {}
    for name in z.files:
      if name.startswith("t_"):
        bus, addr = map(int, name[2:].split("_"))
        self.msgs[(bus, addr)] = (z[name], z[f"d_{bus}_{addr}"], z[f"l_{bus}_{addr}"])


def load(logs):
  segs = []
  for log in logs:
    if not os.path.exists(cache_path(log)):
      print(f"no cache for {log}: run extract first", file=sys.stderr)
      continue
    segs.append(Seg(log))
  return segs


# -- survey --------------------------------------------------------------------------------------------------------

def counter_nibble(mat):
  """(byte, 'hi'|'lo') of a 4-bit field that steps by one (mod 15 or 16) on most frames, else None."""
  for b in range(min(mat.shape[1], 8)):
    for half, vals in (("lo", mat[:, b] & 0xF), ("hi", mat[:, b] >> 4)):
      if len(vals) < 20:
        continue
      step = (np.diff(vals.astype(int)) % 16)
      if np.mean((step == 1) | ((vals[:-1] == 14) & (vals[1:] == 0))) > 0.9:
        return b, half
  return None


def survey(segs):
  dur = sum(s.grid[-1] - s.grid[0] for s in segs if len(s.grid))
  agg = defaultdict(lambda: [0, set(), [], 0])
  for s in segs:
    for key, (_t, mat, lens) in s.msgs.items():
      a = agg[key]
      a[0] += len(lens)
      a[1].update(np.unique(lens).tolist())
      a[2].append(mat)
  print(f"{len(segs)} segments, {dur / 60:.1f} min")
  print("bus addr    Hz    len     distinct changing bytes (count of values)                counter")
  for (bus, addr) in sorted(agg):
    n, lens, mats, _ = agg[(bus, addr)]
    width = max(m.shape[1] for m in mats)
    mat = np.vstack([np.pad(m, ((0, 0), (0, width - m.shape[1]))) for m in mats])
    distinct = len({r.tobytes() for r in mat[:: max(1, len(mat) // 20000)]})
    changing = [(b, len(np.unique(mat[:, b]))) for b in range(width) if len(np.unique(mat[:, b])) > 1]
    shown = " ".join(f"{b}({k})" for b, k in changing[:12]) + (" ..." if len(changing) > 12 else "")
    cnt = counter_nibble(mat)
    print(f"{bus:>3} 0x{addr:<5x}{n / dur:6.1f}  {','.join(map(str, sorted(lens))):<7} {distinct:>7}  {shown:<56} "
          f"{f'b{cnt[0]}.{cnt[1]}' if cnt else ''}")


# -- correlate -----------------------------------------------------------------------------------------------------

def fields(width):
  """(name, fn(mat) -> float array) for every candidate field of a payload this wide."""
  out = []
  for b in range(width):
    out.append((f"u8[{b}]", lambda m, b=b: m[:, b].astype(float)))
    out.append((f"s8[{b}]", lambda m, b=b: m[:, b].astype(np.int8).astype(float)))
  for b in range(width - 1):
    out.append((f"u16be[{b}]", lambda m, b=b: (m[:, b].astype(int) << 8 | m[:, b + 1]).astype(float)))
    out.append((f"s16be[{b}]", lambda m, b=b: (m[:, b].astype(int) << 8 | m[:, b + 1]).astype(np.int16).astype(float)))
    out.append((f"u16le[{b}]", lambda m, b=b: (m[:, b + 1].astype(int) << 8 | m[:, b]).astype(float)))
    out.append((f"s16le[{b}]", lambda m, b=b: (m[:, b + 1].astype(int) << 8 | m[:, b]).astype(np.int16).astype(float)))
  for nib in range(2 * width - 2):   # 12-bit big-endian fields starting at each nibble
    b, hi = divmod(nib, 2)

    def f12(m, b=b, hi=hi):
      v = m[:, b].astype(int) << 16 | m[:, b + 1].astype(int) << 8 | (m[:, b + 2].astype(int) if b + 2 < m.shape[1] else 0)
      return ((v >> (12 - 4 * hi)) & 0xFFF).astype(float) if hi == 0 else ((v >> 8) & 0xFFF).astype(float)
    out.append((f"u12be[n{nib}]", f12))
  return out


def sampled(seg, key):
  """The message's payload at each grid time (latest frame within MAX_AGE_S), and which grid times have one."""
  t, mat, _ = seg.msgs[key]
  idx = np.searchsorted(t, seg.grid, side="right") - 1
  ok = (idx >= 0) & (seg.grid - t[np.clip(idx, 0, None)] <= MAX_AGE_S)
  return mat[np.clip(idx, 0, None)], ok


def corr(x, y):
  m = np.isfinite(x) & np.isfinite(y)
  if m.sum() < 50:
    return np.nan, int(m.sum())
  x, y = x[m], y[m]
  if x.std() == 0 or y.std() == 0:
    return np.nan, int(m.sum())
  return float(np.corrcoef(x, y)[0, 1]), int(m.sum())


def correlate(segs, top, only=None):
  keys = sorted({k for s in segs for k in s.msgs})
  best = defaultdict(list)  # ref -> [(|r|, r, n, key, field)]
  for key in keys:
    if only and key not in only:
      continue
    have = [s for s in segs if key in s.msgs]
    width = max(s.msgs[key][1].shape[1] for s in have)
    mats, oks = [], []
    for s in have:
      m, ok = sampled(s, key)
      mats.append(np.pad(m, ((0, 0), (0, width - m.shape[1]))))
      oks.append(ok)
    mat, ok = np.vstack(mats), np.concatenate(oks)
    refs = {r: np.concatenate([s.ref[r] for s in have]) for r in REFS}
    for name, fn in fields(width):
      x = fn(mat)
      x[~ok] = np.nan
      if np.nanstd(x) == 0:
        continue
      for r in REFS:
        c, n = corr(x, refs[r])
        if np.isfinite(c):
          best[r].append((abs(c), c, n, key, name))
  for r in REFS:
    rows = sorted(best[r], reverse=True)
    seen, shown = set(), 0
    print(f"\n{r}")
    for _a, c, n, (bus, addr), name in rows:
      if (bus, addr) in seen:   # the best field per message only
        continue
      seen.add((bus, addr))
      print(f"  r={c:+.3f}  n={n:<6} bus {bus} 0x{addr:x} {name}")
      shown += 1
      if shown >= top:
        break


# -- bitsearch -----------------------------------------------------------------------------------------------------

DERIVED = ("laneCenter", "laneWidth", "laneCenter7", "laneCenter19", "laneCenter37")
WIDTHS = range(4, 17)


def _derived(refs):
  refs = dict(refs)
  refs["laneCenter"] = (refs["laneLeft"] + refs["laneRight"]) / 2
  refs["laneWidth"] = refs["laneRight"] - refs["laneLeft"]
  for d in FAR_IDX:   # lane-center offset and its bend ahead (heading and curvature show up here)
    refs[f"laneCenter{d}"] = (refs[f"laneLeft{d}"] + refs[f"laneRight{d}"]) / 2
  return refs


def bitsearch_one(args):
  """The best fields of one message: [(|r|, r, ref, order, sign, start, width, n)]."""
  key, mat, ok, refs, top = args
  nbits = mat.shape[1] * 8
  lsb = np.unpackbits(mat, axis=1, bitorder="little").astype(np.float32)   # Intel: bit i = byte i//8, bit i%8
  msb = np.unpackbits(mat, axis=1, bitorder="big").astype(np.float32)      # Motorola: one MSB-first stream
  found = []
  for order, bits in (("intel", lsb), ("motorola", msb)):
    for w in WIDTHS:
      starts = nbits - w + 1
      if starts <= 0:
        continue
      W = np.zeros((nbits, starts), dtype=np.float32)
      for k in range(w):
        weight = 2.0 ** k if order == "intel" else 2.0 ** (w - 1 - k)
        W[np.arange(starts) + k, np.arange(starts)] = weight
      vals = bits @ W                                       # N x starts, unsigned
      for sign in ("u", "s"):
        v = vals if sign == "u" else np.where(vals >= 2 ** (w - 1), vals - 2 ** w, vals)
        v = v.astype(np.float64)
        v[~ok] = np.nan
        for name, y in refs.items():
          m = ok & np.isfinite(y)
          if m.sum() < 200:
            continue
          vv, yy = v[m], y[m]
          vs = vv.std(axis=0)
          good = vs > 0
          if not good.any():
            continue
          r = np.full(starts, np.nan)
          r[good] = ((vv[:, good] - vv[:, good].mean(axis=0)) * (yy - yy.mean())[:, None]).mean(axis=0) / (vs[good] * yy.std())
          best = np.argsort(-np.nan_to_num(np.abs(r)))[:3]
          found += [(abs(r[i]), r[i], name, order, sign, int(i), w, int(m.sum())) for i in best if np.isfinite(r[i])]
  # equally good wider fields are the same field plus bits that never change: prefer the narrowest
  found.sort(key=lambda f: (round(f[0], 6), -f[6]), reverse=True)
  return key, found


def bitsearch(segs, only, top, refs_wanted, jobs, stride=2):
  jobs_in = []
  for key in sorted(only):
    have = [s for s in segs if key in s.msgs]
    if not have:
      print(f"bus {key[0]} 0x{key[1]:x}: not in these logs")
      continue
    width = max(s.msgs[key][1].shape[1] for s in have)
    mats, oks = [], []
    for s in have:
      m, ok = sampled(s, key)
      mats.append(np.pad(m, ((0, 0), (0, width - m.shape[1])))[::stride])
      oks.append(ok[::stride])
    refs = _derived({r: np.concatenate([s.ref[r][::stride] for s in have]) for r in REFS})
    refs = {k: v for k, v in refs.items() if k in refs_wanted}
    jobs_in.append((key, np.vstack(mats), np.concatenate(oks), refs, top))
  best_by_ref = defaultdict(list)
  with ProcessPoolExecutor(max_workers=jobs) as pool:
    for (bus, addr), found in pool.map(bitsearch_one, jobs_in):
      print(f"\nbus {bus} 0x{addr:x}")
      seen = set()
      for a, r, name, order, sign, start, w, n in found:
        if name in seen:
          continue
        seen.add(name)
        best_by_ref[name].append((a, r, bus, addr, order, sign, start, w, n))
        if len(seen) <= top:
          print(f"  {name:<14} r={r:+.3f}  {sign}{w} {order} start {start}  n={n}")
  print("\n== best per reference")
  for name in sorted(best_by_ref):
    print(name)
    for _a, r, bus, addr, order, sign, start, w, n in sorted(best_by_ref[name], reverse=True)[:top]:
      print(f"  r={r:+.3f}  bus {bus} 0x{addr:x} {sign}{w} {order} start {start}  n={n}")


# -- window --------------------------------------------------------------------------------------------------------

def local_to_mono(segs, hms, utc_offset):
  """The segment and logMonoTime (s) of a local HH:MM:SS on the drive's day."""
  h, m, sec = map(int, hms.split(":"))
  shift = datetime.timedelta(hours=utc_offset)
  for s in segs:
    if not np.isfinite(s.wall) or not len(s.grid):
      continue
    start = datetime.datetime.fromtimestamp(s.grid[0] + s.wall, datetime.UTC) + shift
    at = start.replace(hour=h, minute=m, second=sec, microsecond=0)
    epoch = (at - shift).timestamp()
    if s.grid[0] + s.wall <= epoch <= s.grid[-1] + s.wall:
      return s, epoch - s.wall
  return None, None


def route_frames(segs, route, key):
  """A message's frames over every loaded segment of one drive, in time order."""
  parts = [s.msgs[key] for s in sorted(segs, key=lambda s: s.n or 0) if s.route == route and key in s.msgs]
  if not parts:
    return None
  width = max(p[1].shape[1] for p in parts)
  return (np.concatenate([p[0] for p in parts]),
          np.vstack([np.pad(p[1], ((0, 0), (0, width - p[1].shape[1]))) for p in parts]))


def route_ref(segs, route, name):
  parts = [s for s in sorted(segs, key=lambda s: s.n or 0) if s.route == route]
  return np.concatenate([s.grid for s in parts]), np.concatenate([s.ref[name] for s in parts])


def window(segs, hms, addr, span, utc_offset):
  bus, a = addr.split(":")
  key = (int(bus), int(a, 16))
  seg, t = local_to_mono(segs, hms, utc_offset)
  if seg is None:
    sys.exit(f"{hms} is in none of these segments")
  frames = route_frames(segs, seg.route, key)
  if frames is None:
    sys.exit(f"bus {key[0]} 0x{key[1]:x} not in {seg.route}")
  times, mat = frames
  sel = (times >= t - span) & (times <= t + span)
  if not sel.any():
    sys.exit("no frames in that window")
  sub = mat[sel]
  changing = [b for b in range(sub.shape[1]) if len(np.unique(sub[:, b])) > 1]
  grid, v = route_ref(segs, seg.route, "vEgo")
  _, gear = route_ref(segs, seg.route, "gear")
  vv = np.interp(times[sel], grid, np.nan_to_num(v))
  gg = np.interp(times[sel], grid, np.nan_to_num(gear))
  print(f"{seg.route}  bus {key[0]} 0x{key[1]:x}  around {hms}  changing bytes {changing}")
  step = max(1, sel.sum() // 60)
  for tt, row, v1, g1 in list(zip(times[sel], sub, vv, gg, strict=True))[::step]:
    print(f"  {tt - t:+6.2f}s  v={v1:4.1f} {'R' if round(g1) == 4 else 'D' if round(g1) == 2 else 'P' if round(g1) == 1 else '?'}  "
          + " ".join(f"{row[b]:3d}" for b in changing))


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("cmd", choices=("extract", "survey", "correlate", "window", "bitsearch"))
  ap.add_argument("logs", nargs="+")
  ap.add_argument("--buses", default=",".join(map(str, DEFAULT_BUSES)))
  ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 2))
  ap.add_argument("--top", type=int, default=8)
  ap.add_argument("--only", help="comma-separated BUS:0xID to correlate")
  ap.add_argument("--at", help="local HH:MM:SS (window)")
  ap.add_argument("--addr", help="BUS:0xID (window)")
  ap.add_argument("--span", type=float, default=8.0)
  ap.add_argument("--utc-offset", type=float, default=-6.0)
  ap.add_argument("--refs", help="comma-separated references (bitsearch); default: all")
  args = ap.parse_args()
  logs = [p for p in expand(args.logs) if os.path.basename(p).startswith("rlog")]
  if args.cmd == "extract":
    extract(logs, [int(b) for b in args.buses.split(",")], args.jobs)
    return
  segs = load(logs)
  if args.cmd == "survey":
    survey(segs)
  elif args.cmd == "bitsearch":
    only = {(int(b), int(a, 16)) for b, a in (x.split(":") for x in args.only.split(","))}
    wanted = set(args.refs.split(",")) if args.refs else set(REFS) | set(DERIVED)
    bitsearch(segs, only, args.top, wanted, args.jobs)
  elif args.cmd == "correlate":
    only = {(int(b), int(a, 16)) for b, a in (x.split(":") for x in args.only.split(","))} if args.only else None
    correlate(segs, args.top, only)
  else:
    window(segs, args.at, args.addr, args.span, args.utc_offset)


if __name__ == "__main__":
  main()
