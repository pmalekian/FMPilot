"""FM Pilot: read the truck's Rivian navigation (Parallax topic navigation.navigation_service.trip_info).

Layout from walthowd/rivian-gen2-key-poc (trip.py) and checked on a 2022 R1S (Dec 15, 2026): 3 = route { 1: metres,
2: seconds, 3: stop { 1: { 1: {1 lat, 2 lng}, 2: entrance {1 lat, 2 lng}, 4: name, 5: place id, 9: {1: ETA} } },
4: sections, 10: whole-route Google encoded polyline }. Empty = not navigating. Charging stops (3.3.2) are skipped.
Same logic as the FM Pilot app's RivianTrip.java.
FM Pilot original (FM fm-sync/evp-rivian-route-tt bac58a7a6), ported onto AdventurePilot unchanged.
"""
import math
import struct
from dataclasses import dataclass

from openpilot.selfdrive.navigation.route_vias import decode_polyline


@dataclass(frozen=True)
class Stop:
  name: str
  place_id: str
  lat: float
  lon: float

  def same(self, other: "Stop | None") -> bool:
    if other is None:
      return False
    if self.place_id and self.place_id == other.place_id:
      return True
    return abs(self.lat - other.lat) < 0.0005 and abs(self.lon - other.lon) < 0.0005


def parse(data: bytes) -> dict[int, list[tuple[int, object]]]:
  """Tiny protobuf reader: {field: [(wire type, value)]}."""
  out: dict[int, list[tuple[int, object]]] = {}
  i = 0

  def varint() -> int:
    nonlocal i
    v = shift = 0
    while True:
      if i >= len(data):
        raise ValueError("truncated")
      b = data[i]
      i += 1
      v |= (b & 0x7f) << shift
      if not b & 0x80:
        return v
      shift += 7
      if shift > 63:
        raise ValueError("varint overflow")

  while i < len(data):
    tag = varint()
    f, w = tag >> 3, tag & 7
    if f == 0:
      raise ValueError("field 0")
    val: object
    if w == 0:
      val = varint()
    elif w in (1, 5):
      n = 8 if w == 1 else 4
      val, i = data[i:i + n], i + n
    elif w == 2:
      n = varint()
      val, i = data[i:i + n], i + n
    else:
      raise ValueError(f"wire type {w}")
    if i > len(data):
      raise ValueError("truncated")
    out.setdefault(f, []).append((w, val))
  return out


def _bytes(m, f) -> list[bytes]:
  return [v for w, v in m.get(f, []) if w == 2]


def _point(d, f) -> tuple[float, float] | None:
  for p in _bytes(d, f):
    c = parse(p)
    lat = next((struct.unpack('<d', v)[0] for w, v in c.get(1, []) if w == 1), None)
    lon = next((struct.unpack('<d', v)[0] for w, v in c.get(2, []) if w == 1), None)
    if lat is not None and lon is not None and abs(lat) <= 90 and abs(lon) <= 180 and (lat or lon):
      return lat, lon
  return None


def stops(trip: bytes) -> list[Stop]:
  """The named stops in order; [] = not navigating. Coordinates: the entrance when given, else the pin."""
  out: list[Stop] = []
  for route in _bytes(parse(trip), 3) if trip else []:
    for wrap in _bytes(parse(route), 3):
      for dest in _bytes(parse(wrap), 1):
        d = parse(dest)
        names = _bytes(d, 4)
        at = _point(d, 2) or _point(d, 1)
        if not names or at is None:
          continue
        pid = _bytes(d, 5)
        s = Stop(names[0].decode(errors='replace'), pid[0].decode(errors='replace') if pid else '', at[0], at[1])
        if not out or out[-1].name != s.name:
          out.append(s)
  return out


def encode_polyline(points) -> str:
  """[(lat, lon)] -> Google encoded polyline, precision 5."""
  out, plat, plon = [], 0, 0
  for lat, lon in points:
    ilat, ilon = round(lat * 1e5), round(lon * 1e5)
    for v in (ilat - plat, ilon - plon):
      v = ~(v << 1) if v < 0 else v << 1
      while v >= 0x20:
        out.append(chr((0x20 | (v & 0x1f)) + 63))
        v >>= 5
      out.append(chr(v + 63))
    plat, plon = ilat, ilon
  return ''.join(out)


def meters(lat1, lon1, lat2, lon2) -> float:
  k = 111195.0
  return math.hypot((lon2 - lon1) * k * math.cos(math.radians((lat1 + lat2) / 2)), (lat2 - lat1) * k)


def route_to_first_stop(trip: bytes, first: Stop) -> str:
  """Rivian's route (3.10) cut where it first reaches the stop, re-encoded; '' when there's none."""
  for route in _bytes(parse(trip), 3) if trip else []:
    for poly in _bytes(parse(route), 10):
      pts = [(lat, lon) for lon, lat in decode_polyline(poly.decode(errors='replace'))]
      if len(pts) < 2:
        continue
      best, best_d, close = 0, math.inf, False
      for i, (lat, lon) in enumerate(pts):
        d = meters(lat, lon, first.lat, first.lon)
        if d < best_d:
          best, best_d = i, d
        if d < 80:
          close = True
        elif close:
          break  # left the stop's surroundings after the first pass
      return encode_polyline(pts[:best + 1])
  return ''


def _segment_m(p, a, b) -> float:
  k, c = 111195.0, math.cos(math.radians(p[0]))
  ax, ay = (a[1] - p[1]) * k * c, (a[0] - p[0]) * k
  bx, by = (b[1] - p[1]) * k * c, (b[0] - p[0]) * k
  dx, dy = bx - ax, by - ay
  l2 = dx * dx + dy * dy
  t = 0.0 if l2 < 1e-9 else max(0.0, min(1.0, -(ax * dx + ay * dy) / l2))
  return math.hypot(ax + t * dx, ay + t * dy)


def route_changed(old: str, new: str, tol_m: float = 150.0) -> bool:
  """True when the new route leaves the old one by more than tol_m (a different way, not just progress)."""
  if not old:
    return bool(new)
  if not new:
    return True
  a = [(lat, lon) for lon, lat in decode_polyline(old)]
  b = [(lat, lon) for lon, lat in decode_polyline(new)]
  if len(a) < 2:
    return True
  for p in b[::max(1, len(b) // 200)]:
    if min(_segment_m(p, a[j], a[j + 1]) for j in range(len(a) - 1)) > tol_m:
      return True
  return False
