"""Match GPS fixes to OSM roads (from osm_roads.py) by distance and heading.

Per fix: road index (-1 none), travelling along the way's direction or against it, signed offset from the road's
center line (m, positive = the line is to the truck's left, i.e. truck right of the line, in its own direction).
"""
import math
import pickle
import numpy as np

R_EARTH = 6378137.0
CELL = 60.0


class Matcher:
  def __init__(self, pkl):
    with open(pkl, "rb") as f:
      d = pickle.load(f)
    self.roads = d["roads"]
    s, w, n, e = d["box"]
    self.lat0, self.lon0 = (s + n) / 2, (w + e) / 2
    segs, rid = [], []
    for i, r in enumerate(self.roads):
      x, y = self.xy(r["lat"], r["lon"])
      segs.append(np.stack([x[:-1], y[:-1], x[1:], y[1:]], 1))
      rid.append(np.full(len(x) - 1, i))
    self.segs, self.rid = np.concatenate(segs), np.concatenate(rid)
    a = self.segs
    self.sbear = np.degrees(np.arctan2(a[:, 2] - a[:, 0], a[:, 3] - a[:, 1])) % 360  # east of north
    grid = {}
    for k, (x0, y0, x1, y1) in enumerate(a):
      for cx in range(int(math.floor(min(x0, x1) / CELL)), int(math.floor(max(x0, x1) / CELL)) + 1):
        for cy in range(int(math.floor(min(y0, y1) / CELL)), int(math.floor(max(y0, y1) / CELL)) + 1):
          grid.setdefault((cx, cy), []).append(k)
    self.grid = grid

  def xy(self, lat, lon):
    lat, lon = np.asarray(lat, float), np.asarray(lon, float)
    x = np.radians(lon - self.lon0) * R_EARTH * math.cos(math.radians(self.lat0))
    y = np.radians(lat - self.lat0) * R_EARTH
    return x, y

  def match(self, lat, lon, bearing, max_dist=15.0, max_ang=35.0):
    """Returns road index, along (+1 with the way, -1 against), offset (m, + = truck right of center), dist."""
    X, Y = self.xy(lat, lon)
    n = len(X)
    road, along, off, dist = np.full(n, -1), np.zeros(n), np.full(n, np.nan), np.full(n, np.nan)
    for i in range(n):
      cx, cy = int(math.floor(X[i] / CELL)), int(math.floor(Y[i] / CELL))
      cand = [k for dx in (-1, 0, 1) for dy in (-1, 0, 1) for k in self.grid.get((cx + dx, cy + dy), ())]
      if not cand:
        continue
      c = np.array(cand)
      a = self.segs[c]
      vx, vy = a[:, 2] - a[:, 0], a[:, 3] - a[:, 1]
      L2 = np.maximum(vx * vx + vy * vy, 1e-6)
      t = np.clip(((X[i] - a[:, 0]) * vx + (Y[i] - a[:, 1]) * vy) / L2, 0, 1)
      px, py = a[:, 0] + t * vx, a[:, 1] + t * vy
      d = np.hypot(X[i] - px, Y[i] - py)
      dang = (bearing[i] - self.sbear[c] + 180) % 360 - 180
      fwd = np.abs(dang) <= max_ang
      back = np.abs(np.abs(dang) - 180) <= max_ang
      ok = (d <= max_dist) & (fwd | back)
      if not ok.any():
        continue
      cost = d + 0.15 * np.minimum(np.abs(dang), 180 - np.abs(dang))
      cost[~ok] = np.inf
      j = int(np.argmin(cost))
      k = c[j]
      road[i], dist[i] = self.rid[k], d[j]
      along[i] = 1 if fwd[j] else -1
      cross = vx[j] * (Y[i] - a[j, 1]) - vy[j] * (X[i] - a[j, 0])  # + = point left of the segment direction
      off[i] = -math.copysign(d[j], cross) * along[i]
    return road, along, off, dist
