"""FM Pilot: make navd's route follow a route planned elsewhere (the truck's Rivian navigation).

The FM Pilot app sends Rivian's planned route with the destination (NavDestination "route": a Google encoded polyline,
precision 5). navd still asks Mapbox for the route, so turn-by-turn steps, banners and lanes stay as before, but passes
up to MAX_VIAS points sampled from Rivian's route as silent waypoints (Mapbox `waypoints=0;N`), each snapped to the road
with the direction of travel (`bearings`, `radiuses`), so Mapbox takes the same roads. A via is placed in the middle of
a stretch between turns, never on an intersection, where it could snap to the cross street. Vias are picked on the
next WINDOW_M of the route from where the truck is, and navd asks again every REFRESH_M, so city streets get dense vias
and a long trip stays matched. Off Rivian's route (over OFF_ROUTE_M away) none are used until a new route arrives.

FM Pilot original (FM fm-sync/evp-rivian-route-tt 822a337cf), ported onto AdventurePilot unchanged.
"""
import itertools

import numpy as np

from openpilot.selfdrive.navigation.route import cumulative_distance, local_meters, nearest_segment

MAX_VIAS = 23          # Mapbox: 25 coordinates per request, minus the start and the destination
MIN_EDGE_M = 120.0     # stretches shorter than this get no via (too close to the turns at both ends)
AHEAD_M = 150.0        # vias closer than this ahead of the truck are dropped (they could snap behind it)
END_M = 150.0          # nor this close to the destination
OFF_ROUTE_M = 300.0    # farther than this from Rivian's route: plain routing
WINDOW_M = 25_000.0    # vias are picked on this much of the route ahead
REFRESH_M = 10_000.0   # navd re-requests the route after this much progress along it
VIA_RADIUS_M = 30      # how far Mapbox may snap a via
BEARING_TOL = 45       # degrees either side of the direction of travel at a via


def decode_polyline(text: str, precision: int = 5) -> np.ndarray:
  """Google encoded polyline -> (n, 2) array of (longitude, latitude)."""
  coords, lat, lon, i = [], 0, 0, 0
  factor = 10.0 ** precision
  while i < len(text):
    vals = []
    for _ in range(2):
      shift = result = 0
      while True:
        if i >= len(text):
          raise ValueError("truncated polyline")
        b = ord(text[i]) - 63
        i += 1
        result |= (b & 0x1f) << shift
        shift += 5
        if b < 0x20:
          break
      vals.append(~(result >> 1) if result & 1 else result >> 1)
    lat += vals[0]
    lon += vals[1]
    coords.append((lon / factor, lat / factor))
  return np.array(coords, dtype=np.float64).reshape((-1, 2))


def _simplify(xy: np.ndarray, tol: float) -> list[int]:
  """Ramer-Douglas-Peucker indices kept (iterative), in meters."""
  keep = {0, len(xy) - 1}
  stack = [(0, len(xy) - 1)]
  while stack:
    a, b = stack.pop()
    if b <= a + 1:
      continue
    seg = xy[b] - xy[a]
    n = np.hypot(*seg)
    pts = xy[a + 1:b] - xy[a]
    d = np.abs(seg[0] * pts[:, 1] - seg[1] * pts[:, 0]) / n if n > 1e-9 else np.hypot(pts[:, 0], pts[:, 1])
    k = int(d.argmax())
    if d[k] > tol:
      keep.add(a + 1 + k)
      stack += [(a, a + 1 + k), (a + 1 + k, b)]
  return sorted(keep)


class RivianRoute:
  """Rivian's route and the vias picked on it."""

  def __init__(self, polyline: str):
    self.path = decode_polyline(polyline)
    if len(self.path) < 2:
      raise ValueError("route has fewer than 2 points")
    self.xy = local_meters(self.path, self.path[0])
    self.dist = cumulative_distance(self.path)
    self.length = float(self.dist[-1])

  def vias_from(self, s_from: float) -> list[tuple[float, float, float, float]]:
    """[(meters along, longitude, latitude, bearing)] for the window of the route starting at s_from."""
    lo = int(np.searchsorted(self.dist, s_from + AHEAD_M))
    hi = int(np.searchsorted(self.dist, s_from + WINDOW_M, side='right'))
    if hi - lo < 2:
      return []
    sub = self.xy[lo:hi]
    # Turns: simplify until the stretches between them fit the via budget, then one via mid-stretch for each long one
    tol = 10.0
    while True:
      idx = [lo + i for i in _simplify(sub, tol)]
      edges = [(a, b) for a, b in itertools.pairwise(idx) if self.dist[b] - self.dist[a] >= MIN_EDGE_M]
      if len(edges) <= MAX_VIAS or tol > 5000:
        break
      tol *= 1.5
    vias = []
    for a, b in edges[:MAX_VIAS]:
      s = (self.dist[a] + self.dist[b]) / 2
      if s > self.dist[-1] - END_M:
        continue
      lon, lat, bearing = self.pose(s)
      vias.append((float(s), lon, lat, bearing))
    return vias

  def pose(self, s: float) -> tuple[float, float, float]:
    """(longitude, latitude, bearing) at s meters along the route."""
    lon = float(np.interp(s, self.dist, self.path[:, 0]))
    lat = float(np.interp(s, self.dist, self.path[:, 1]))
    s0, s1 = max(s - 20.0, 0.0), min(s + 20.0, self.dist[-1])
    x = np.interp([s0, s1], self.dist, self.xy[:, 0])
    y = np.interp([s0, s1], self.dist, self.xy[:, 1])
    bearing = float(np.degrees(np.arctan2(x[1] - x[0], y[1] - y[0])) % 360)
    return lon, lat, bearing

  def progress(self, position) -> tuple[float, float]:
    """(meters along the route, meters off it) of a (longitude, latitude)."""
    p = local_meters(position, self.path[0])
    i, t, off = nearest_segment(self.xy[:-1], self.xy[1:], p)
    return float(self.dist[i] + t * (self.dist[i + 1] - self.dist[i])), off

  def vias_ahead(self, position) -> tuple[list[tuple[float, float, float, float]], float]:
    """(the vias for the route ahead of the truck, its progress along the route); no vias when it's off the route."""
    s, off = self.progress(position)
    if off > OFF_ROUTE_M:
      return [], s
    return self.vias_from(s), s


DETOUR_M = 100.0       # Mapbox's route this far off Rivian's: it has left it
DETOUR_PAD_M = 500.0   # vias this close (along Rivian's route) to where it left / came back are dropped
DETOUR_TRIES = 3       # requests per route at most


def detour_vias(route: "RivianRoute", steps: list, vias: list) -> list:
  """The vias to keep after Mapbox's answer: a via snapped to a parallel road (an expressway's express / local lanes,
  a frontage road) makes Mapbox leave Rivian's route to reach it and come back (Dec 18, the Kennedy: an exit at
  Belmont, 77 km vs Rivian's 63). Where Mapbox's route is over DETOUR_M off Rivian's, the vias from DETOUR_PAD_M
  before it leaves to DETOUR_PAD_M after it is back are dropped. Returns vias unchanged when it never leaves."""
  if not vias:
    return vias
  last_s = vias[-1][0] + 200.0
  coords = [c for st in steps for c in (st.get('geometry') or {}).get('coordinates') or []]
  runs, start, prev_good = [], None, None
  for lon, lat in coords[::2]:
    s, off = route.progress((lon, lat))
    if s > last_s:
      break
    if off > DETOUR_M:
      if start is None:
        start = prev_good if prev_good is not None else s
    else:
      if start is not None:
        runs.append((start, s))
        start = None
      prev_good = s
  if start is not None:
    runs.append((start, last_s))
  if not runs:
    return vias
  return [v for v in vias if not any(a - DETOUR_PAD_M <= v[0] <= b + DETOUR_PAD_M for a, b in runs)]


def mapbox_query(start, start_bearing, vias, destination) -> tuple[str, dict]:
  """Coordinates path and the extra query parameters for a Mapbox request through silent vias."""
  coords = [start] + [(lon, lat) for _, lon, lat, _ in vias] + [destination]
  path = ';'.join(f'{lon:.6f},{lat:.6f}' for lon, lat in coords)
  bearings = [f"{(start_bearing + 360) % 360:.0f},90" if start_bearing is not None else '']
  bearings += [f"{b:.0f},{BEARING_TOL}" for *_, b in vias] + ['']
  extra = {'bearings': ';'.join(bearings)}
  if vias:
    extra['waypoints'] = f"0;{len(coords) - 1}"
    extra['radiuses'] = ';'.join(['unlimited'] + [str(VIA_RADIUS_M)] * len(vias) + ['unlimited'])
  return path, extra
