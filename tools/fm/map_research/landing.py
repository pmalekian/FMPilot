"""Turns at intersections: the road turned onto (OSM: one-way / divided, lanes our way, turn lanes) and the lane the
truck landed in (from openpilot's road edges after the turn), with who was steering.

Lane from the right edge: k = floor(right edge y / 3.4 m), 0 = rightmost. Correct per Frankie (Dec 3): right turn ->
k 0; left turn -> the leftmost lane going our way (k = lanes - 1).
Usage (from tools/fm): python -I map_research/landing.py <roads.pkl> [route ...]
"""
import glob
import os
import re
import sys
from collections import defaultdict
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mapmatch import Matcher
from coverage import two_way, interp
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "rivian_research"))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import datetime
import canmap
from objrec import field

TYPE = {0: "d", 1: "s", 4: "2", 5: "?", 7: "u"}
COLOR = {0: "e", 1: "W", 2: "Y"}  # e = no color (road edge in 0x2a4)
SLOTS = ((191, 117, 166), (391, 269, 342))  # left, right: detected bit, type u3, color u2
_SEGS = {}


def rivian_lines(route, t0, t1):
  """Most common near-line type+color on each side over [t0, t1] (mono s), and the CST clock at t0."""
  if route not in _SEGS:
    logs = glob.glob(os.path.expanduser(f"~/fm-logs/{route}--*/rlog.zst"))
    _SEGS[route] = [sg for sg in canmap.load([lg for lg in logs if os.path.exists(canmap.cache_path(lg))]) if len(sg.grid)]
  segs = _SEGS[route]
  clock = "?"
  for sg in segs:
    if np.isfinite(sg.wall) and sg.grid[0] - 60 <= t0 <= sg.grid[-1] + 60:
      clock = (datetime.datetime.fromtimestamp(t0 + sg.wall, datetime.UTC) + datetime.timedelta(hours=-6)).strftime("%m-%d %H:%M:%S")
  fr = canmap.route_frames(segs, route, (4, 0x2a3)) if segs else None
  out = []
  for flag, ts, cs in SLOTS:
    if fr is None:
      out.append("?")
      continue
    t, m = fr
    k = (t >= t0) & (t <= t1)
    if k.sum() < 5:
      out.append("?")
      continue
    mm = m[k]
    B = np.unpackbits(mm, axis=1, bitorder="big")
    seen = B[:, flag] == 1
    if seen.mean() < 0.3:
      out.append("-")
      continue
    tc = [TYPE.get(int(a), "?") + COLOR.get(int(b), "?") for a, b in zip(field(mm[seen], ts, 3), field(mm[seen], cs, 2))]
    vals, cnt = np.unique(tc, return_counts=True)
    out.append(str(vals[np.argmax(cnt)]))
  return clock, out

LANE_W = 3.4
CST = -6 * 3600


def routes(only):
  by = defaultdict(list)
  for p in glob.glob(os.path.expanduser("~/fm-logs/*/drive.npz")):
    m = re.match(r"(.+)--(\d+)$", os.path.basename(os.path.dirname(p)))
    if m and (not only or m.group(1).split("--")[0] in only):
      by[m.group(1)].append((int(m.group(2)), p))
  return {r: [p for _, p in sorted(v)] for r, v in sorted(by.items())}


def cat(paths):
  ds = [np.load(p) for p in paths]
  out = {}
  for k in ("gps", "car", "lat", "mt", "probs", "edges", "estd", "lines"):
    xs = [d[k] for d in ds if len(d[k])]
    out[k] = np.concatenate(xs) if xs else np.zeros((0,))
  return out


def lanes_our_way(tags, along):
  if not two_way(tags):
    return int(tags["lanes"]) if tags.get("lanes", "").isdigit() else None
  key = "lanes:forward" if along > 0 else "lanes:backward"
  if tags.get(key, "").isdigit():
    return int(tags[key])
  if tags.get("lanes", "").isdigit():
    n = int(tags["lanes"])
    return n // 2 if n % 2 == 0 else None  # odd: a center turn lane, can't split
  return None




def main():
  m = Matcher(sys.argv[1])
  only = set(sys.argv[2:])
  rows = []
  for route, paths in routes(only).items():
    d = cat(paths)
    g = d["gps"]
    if g.ndim < 2 or len(g) < 50:
      continue
    ok = (g[:, 6] > 0) & (g[:, 5] < 6)
    g = g[ok]
    s = np.concatenate([[0], np.cumsum(np.clip(np.diff(g[:, 0]), 0, 0.5) * g[1:, 4])])
    mv = g[:, 4] > 1.5
    if mv.sum() < 50:
      continue
    sm, bm = s[mv], np.unwrap(np.radians(g[mv, 3]))
    grid = np.arange(sm[0], sm[-1], 2.0)
    if len(grid) < 40:
      continue
    _, ui = np.unique(sm, return_index=True)
    b = np.interp(grid, sm[ui], bm[ui])
    dh = np.degrees(b[20:] - b[:-20])  # heading change over 40 m
    cand = np.where(np.abs(dh) > 60)[0] + 10
    turns = []
    for c in cand:
      if turns and grid[c] - turns[-1][0] < 40:
        if abs(dh[c - 10]) > abs(turns[-1][1]):
          turns[-1] = (grid[c], dh[c - 10])
        continue
      turns.append((grid[c], dh[c - 10]))
    la = d["lat"]
    car = d["car"]
    starts = [t[0] for t in turns]
    for ti, (s0, ang) in enumerate(turns):
      if ti + 1 < len(starts) and starts[ti + 1] - s0 < 75:
        continue  # another turn inside the landing window: the road after it isn't this turn's
      i_in = np.searchsorted(s, s0 - 30)
      i_mid = np.searchsorted(s, s0)
      i_out = np.searchsorted(s, s0 + 45)
      i_end = np.searchsorted(s, s0 + 75)
      if i_end >= len(g) or i_in == 0:
        continue
      t_mid = g[i_mid, 0]
      r_in, a_in, _, _ = m.match(g[i_in:i_in + 1, 1], g[i_in:i_in + 1, 2], g[i_in:i_in + 1, 3])
      idx = np.arange(i_out, i_end)
      r_out, a_out, off_out, _ = m.match(g[idx, 1], g[idx, 2], g[idx, 3])
      good = r_out >= 0
      if not good.any():
        continue
      vals, cnt = np.unique(r_out[good], return_counts=True)
      ro = vals[np.argmax(cnt)]
      ao = np.median(a_out[r_out == ro])
      tags = m.roads[ro]["tags"]
      n = lanes_our_way(tags, ao)
      # landing: model right edge (x 6.75 m) over the stretch 45-75 m past the turn's middle
      tt = g[idx, 0]
      e = interp(tt, d["mt"], d["edges"][:, :, 1]) if len(d["mt"]) else np.full((len(tt), 2), np.nan)
      es = interp(tt, d["mt"], d["estd"]) if len(d["mt"]) else np.full((len(tt), 2), np.nan)
      yr = e[:, 1][es[:, 1] < 0.6]
      yl = e[:, 0][es[:, 0] < 0.6]
      k = int(np.floor(np.median(yr) / LANE_W)) if len(yr) >= 3 else None
      kl = int(np.floor(-np.median(yl) / LANE_W)) if len(yl) >= 3 else None
      lat_on = np.interp(t_mid, la[:, 0], la[:, 1]) > 0.5 if la.ndim == 2 and len(la) else False
      blk = ""
      if car.ndim == 2 and len(car):
        j = np.searchsorted(car[:, 0], t_mid - 3)
        w = car[j:np.searchsorted(car[:, 0], t_mid)]
        blk = ("L" if w[:, 2].any() else "") + ("R" if w[:, 3].any() else "")
      v_mid = g[i_mid, 4] * 2.237
      side = "R" if ang > 0 else "L"
      want = None if n is None else (0 if side == "R" else n - 1)
      clock, (rl, rr) = rivian_lines(route, tt[0], tt[-1])
      rows.append((clock, rl, rr, route, t_mid, side, ang, v_mid, lat_on, blk, tags.get("name", "?"), tags["highway"],
                   "2way" if two_way(tags) else "1way", n, tags.get("turn:lanes", ""), k, kl, want,
                   np.median(yr) if len(yr) else np.nan, np.median(yl) if len(yl) else np.nan))
  print(f"{'CST':<15}{'Rl':>3}{'Rr':>3} {'route':<22}{'mono t':>8} side ang  mph  op blk  {'onto':<28}{'class':<12}{'dir':<5}{'lanes':>5}"
        f"{'R edge':>7}{'L edge':>7}{'k(R)':>5}{'k(L)':>5}{'want':>5}")
  for r in rows:
    clock, rl, rr, route, t, side, ang, v, op, blk, name, cls, dr, n, tl, k, kl, want, yr, yl = r
    print(f"{clock:<15}{rl:>3}{rr:>3} {route:<22}{t:8.0f}  {side}  {ang:+4.0f} {v:4.0f}  {'Y' if op else '-'}  {blk:<3} {name[:27]:<28}{cls:<12}{dr:<5}"
          f"{n if n else '?':>5}{yr:7.1f}{yl:7.1f}{k if k is not None else '?':>5}{kl if kl is not None else '?':>5}"
          f"{want if want is not None else '?':>5}")


if __name__ == "__main__":
  main()
