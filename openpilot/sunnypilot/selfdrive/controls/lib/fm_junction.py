"""FM Pilot Junction Geometry (FM_TurnJunction, off by default; logging only): what the next junction looks like and the
path a turn through it should take, worked out from the navigation route (Mapbox steps) and the offline OSM map.

Nothing here steers or brakes. fm_turnd fills fmTurnPlan.junction at 5 Hz so drives record, per junction:
  - the route's maneuver (type, modifier, fork / ramp), the road headings in and out, the turn angle and the next maneuver;
  - the approach lanes Mapbox has for the maneuver and the one to be in before the turn (nearest the turn side among the
    lanes Mapbox marks for it);
  - the receiving road from OSM: lanes our way, one-way, divided, estimated lane width;
  - the landing lane (Frankie's rules, Dec 3: right turn -> curb lane; left turn -> nearest lane going the new way);
  - the geometric path: radius R, where steering should start, turn speed and peak steering wheel angle;
  - during the turn, the heading-to-go curvature kappa = (1 - cos psi_e) / y_e next to the measured curvature.

The geometry (junction frame: x along the approach heading, y to the right, origin at the junction node):
  approach lane centre line L1: y = y_in;  landing lane centre line L2: through y_out * n2, along u2 = (cos D, sin D)
  (D = turn angle, + right; n2 = (-sin D, cos D) is L2's right normal). An arc of radius R tangent to both starts
  T = R tan(|D|/2) before their crossing P. R is the largest radius that
    (a) starts no earlier than the entry gate: the receiving road's near edge, minus the curb return Rc tan(|D|/2) on a
        right turn (the path follows the corner) or GATE_LEFT (the crosswalk) on a left turn: R <= (x_P - x_gate) / tan(|D|/2);
    (b) keeps CLEARANCE from the inside corner (curb lines = lane lines moved inward by d, rounded by Rc):
        R (sec - 1) <= d sec + Rc (sec - 1) - CLEARANCE, sec = 1 / cos(|D|/2)  ->  R <= Rc + (d sec - CLEARANCE) / (sec - 1);
  clipped to [R_MIN, R_MAX]. Turn speed v = sqrt(A_LAT * R). Clothoid entry: steering at STEER_RATE (wheel) at speed v
  gives dkappa/ds = rate / (SR L v), length Lc = kappa / (dkappa/ds); steering starts Lc / 2 before the arc.
  Peak steering wheel angle = SR atan(L / R) (kinematic; understeer is a few % at turn speeds).
Check against Frankie's measured turns (Dec 11, 454 turns): right onto a 4-lane arterial -> R 13.8 m, 12.8 mph (his median
12.5); left onto a 4-lane road with a median -> R 15.8 m, 13.8 mph (his median 13.7); residential corners come out at
9-10 mph.

Heading to go: an arc that turns the remaining heading psi_e and ends on L2 moves y_e = R (1 - cos psi_e) across L2, so
kappa_geo = (1 - cos psi_e) / y_e. psi_e comes from the heading latched on the approach plus integrated yaw rate (not GPS
course, which lags in a turn); y_e from GPS. It is logged next to the measured curvature (yaw rate / speed) so the
law can be checked on real turns before anything uses it.

FM Pilot original (Dec 17, 2026). Map data: Mapbox Directions steps (navd) and pfeiferj's mapd offline OSM tiles.
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field

M_PER_DEG = 111320.0

# geometry constants (physical or defaults; the logged R vs measured R calibrates A_LAT and the gates)
A_LAT = 2.4                 # m/s^2 lateral accel at turn speed (his 12.5 / 13.7 mph medians at the computed R)
STEER_RATE = math.radians(250.0)  # rad/s steering-wheel rate through turn-in
R_MIN = 5.5                 # m, R1S rear-axle path at full lock (12.3 m curb-to-curb circle)
R_MAX = 150.0
CLEARANCE = 1.35            # m, half the truck's width + 0.3 m from the inside curb
GATE_LEFT = 3.0             # m before the receiving road's edge a left turn may start rotating (crosswalk / stop bar)
DEFAULT_WHEELBASE = 3.08    # R1S
DEFAULT_STEER_RATIO = 15.2
SLIGHT_DEG = 20.0           # below this the "turn" is a bend: no junction path

# junction-frame helpers -------------------------------------------------------------------------------------------

def wrap180(a: float) -> float:
  return (a + 180.0) % 360.0 - 180.0


def local_en(lat0: float, lon0: float, lat: float, lon: float) -> tuple[float, float]:
  """metres east, north of (lat0, lon0)"""
  return (lon - lon0) * M_PER_DEG * math.cos(math.radians(lat0)), (lat - lat0) * M_PER_DEG


def bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  e, n = local_en(lat1, lon1, lat2, lon2)
  return math.degrees(math.atan2(e, n)) % 360.0


def lane_width(max_speed: float) -> float:
  """m, from the posted speed (m/s; 0 = not tagged). US practice: 10 ft local, 11 ft collector, 11.5-12 ft arterial."""
  if max_speed <= 0:
    return 3.3
  mph = max_speed / 0.44704
  if mph <= 25.5:
    return 3.05
  if mph <= 35.5:
    return 3.3
  if mph <= 45.5:
    return 3.5
  return 3.65


def curb_radius(max_speed: float, lanes_total: int = 0) -> float:
  """m, typical curb-return radius for the faster of the two roads (local 7.5 m, collector 9 m, arterial 12 m);
  without a speed tag the bigger road's lane count stands in (4+ lanes arterial, 3 collector)"""
  if max_speed <= 0:
    return 12.0 if lanes_total >= 4 else (9.0 if lanes_total == 3 else 7.5)
  mph = max_speed / 0.44704
  if mph <= 30.5:
    return 7.5
  if mph <= 40.5:
    return 9.0
  return 12.0


@dataclass
class Road:
  """one road at the junction: lanes in our direction, lanes total, one-way, divided (median width)"""
  lanes_our: int = 1
  lanes_total: int = 2
  one_way: bool = False
  median: float = 0.0       # m, 0 = undivided
  width_lane: float = 3.3
  max_speed: float = 0.0

  @property
  def width(self) -> float:
    if self.one_way:
      return self.lanes_our * self.width_lane
    return self.lanes_total * self.width_lane + self.median

  def lane_offset(self, idx: int) -> float:
    """m from the road's centre line (+ right of our direction) to the centre of our lane idx (0 = leftmost of ours)"""
    idx = max(0, min(self.lanes_our - 1, idx))
    if self.one_way:
      return -self.lanes_our * self.width_lane / 2 + (idx + 0.5) * self.width_lane
    return self.median / 2 + (idx + 0.5) * self.width_lane


def landing_lane(side: int, road: Road) -> int:
  """Frankie's landing rule: right turn -> curb lane; left turn -> nearest lane going the new way (leftmost of ours)"""
  return road.lanes_our - 1 if side > 0 else 0


def approach_lane(side: int, lanes: list[dict] | None, n_osm: int) -> tuple[int, int]:
  """(lane index from the left, lane count) to be in before the turn: among the lanes Mapbox marks for the maneuver
  (active first, else valid), the one nearest the turn side. Without lane data: the outermost lane on that side."""
  if lanes:
    n = len(lanes)
    pick = [i for i, ln in enumerate(lanes) if ln.get("active")] or [i for i, ln in enumerate(lanes) if ln.get("valid")]
    if pick:
      return (max(pick) if side > 0 else min(pick)), n
    return (n - 1 if side > 0 else 0), n
  n = max(1, n_osm)
  return (n - 1 if side > 0 else 0), n


@dataclass
class Path:
  valid: bool = False
  radius: float = 0.0           # m
  turn_in_x: float = 0.0        # m, junction frame x where steering starts (negative = before the node)
  arc_start_x: float = 0.0      # m, x where the arc (full curvature) starts
  tangent: float = 0.0          # m, T = R tan(|D|/2)
  v_turn: float = 0.0           # m/s
  sw_angle: float = 0.0         # deg, peak steering wheel angle (+ left, carState convention)
  clothoid: float = 0.0         # m
  limit: str = ""               # "gate", "corner", "min", "max": which bound set R
  y_in: float = 0.0
  y_out: float = 0.0
  x_gate: float = 0.0
  p_x: float = 0.0
  p_y: float = 0.0


def junction_path(turn_deg: float, approach: Road, k_in: int, receiving: Road, j_out: int, rc: float,
                  wheelbase: float = DEFAULT_WHEELBASE, steer_ratio: float = DEFAULT_STEER_RATIO,
                  a_lat: float = A_LAT, n_approach: int | None = None, c_shift: float = 0.0) -> Path:
  """the arc through the junction (see the module docstring). turn_deg + right. k_in / j_out: approach / landing lane
  index from the left of our direction. n_approach: lanes at the stop bar when Mapbox has more than OSM (turn lanes).
  c_shift: m from the node to the receiving road's centre line along n2 (a divided road's node sits on one carriageway)."""
  out = Path()
  D = math.radians(turn_deg)
  aD = abs(D)
  if abs(turn_deg) < SLIGHT_DEG or abs(turn_deg) > 175.0:
    return out
  s = 1 if turn_deg > 0 else -1
  app = approach
  if n_approach is not None and n_approach > app.lanes_our:
    # turn lanes widen the approach on the turn side (a left-turn bay sits left of the through lanes, a right bay right)
    extra = n_approach - app.lanes_our
    app = Road(n_approach, app.lanes_total + extra, app.one_way, app.median, app.width_lane, app.max_speed)
  y_in = app.lane_offset(k_in)
  y_out = receiving.lane_offset(j_out) + c_shift  # from the node now
  sinD, cosD = math.sin(D), math.cos(D)
  # P: (t, y_in) = y_out * n2 + r * u2, n2 = (-sinD, cosD), u2 = (cosD, sinD)
  #   t = -y_out sinD + r cosD ; y_in = y_out cosD + r sinD -> r = (y_in - y_out cosD) / sinD
  r = (y_in - y_out * cosD) / sinD
  t_p = -y_out * sinD + r * cosD
  # receiving road band: centre line c_shift * n2 + r u2; (x, y_in) is inside when |-x sinD + y_in cosD - c| <= W/2
  half = receiving.width / 2
  x_edges = [(y_in * cosD - c_shift + half) / sinD, (y_in * cosD - c_shift - half) / sinD]
  x_edge = min(x_edges)
  tan_h = math.tan(aD / 2)
  x_gate = x_edge - (rc * tan_h if s > 0 else GATE_LEFT)
  r_gate = (t_p - x_gate) / tan_h
  # inside corner: lane centre lines moved inward by d (to the curb on the turn side), rounded by rc
  y_out_c = y_out - c_shift  # from the receiving centre line
  if s > 0:
    d_in = app.width / 2 - y_in
    d_out = receiving.width / 2 - y_out_c
  else:  # a left turn's inside corner is the far-left curb of both roads
    d_in = y_in + app.width / 2
    d_out = y_out_c + receiving.width / 2
  d = max(0.0, min(d_in, d_out))
  sec = 1.0 / math.cos(aD / 2)
  r_corner = rc + (d * sec - CLEARANCE) / (sec - 1.0)
  radius, limit = (r_gate, "gate") if r_gate <= r_corner else (r_corner, "corner")
  if radius < R_MIN:
    radius, limit = R_MIN, "min"
  elif radius > R_MAX:
    radius, limit = R_MAX, "max"
  T = radius * tan_h
  v = math.sqrt(a_lat * radius)
  kappa = 1.0 / radius
  dk_ds = STEER_RATE / (steer_ratio * wheelbase * max(v, 1.0))
  lc = kappa / dk_ds
  out.valid = True
  out.radius = radius
  out.tangent = T
  out.arc_start_x = t_p - T
  out.turn_in_x = t_p - T - lc / 2
  out.clothoid = lc
  out.v_turn = v
  out.sw_angle = -s * math.degrees(steer_ratio * math.atan(wheelbase / radius))  # + left (carState)
  out.limit = limit
  out.y_in, out.y_out, out.x_gate, out.p_x, out.p_y = y_in, y_out, x_gate, t_p, y_in
  return out


def kappa_to_go(psi_e_deg: float, y_e: float, side: int) -> float:
  """curvature (1/m, + right) of the arc that turns the remaining heading psi_e (deg, + right) and ends on the landing
  lane's centre line y_e metres away (measured across that line, + = still to cover). 0 when not meaningful."""
  if side == 0 or y_e < 0.3 or side * psi_e_deg < 3.0:
    return 0.0
  return side * (1.0 - math.cos(math.radians(abs(psi_e_deg)))) / y_e


def offset_to_line(lat: float, lon: float, line_lat: float, line_lon: float, bearing: float) -> float:
  """signed metres from (lat, lon) to the line through (line_lat, line_lon) along bearing: + = right of the line"""
  e, n = local_en(line_lat, line_lon, lat, lon)
  b = math.radians(bearing)
  return e * math.cos(b) - n * math.sin(b)  # right normal of (sin b, cos b) is (cos b, -sin b)


def move(lat: float, lon: float, bearing: float, dist: float) -> tuple[float, float]:
  b = math.radians(bearing)
  return (lat + dist * math.cos(b) / M_PER_DEG,
          lon + dist * math.sin(b) / (M_PER_DEG * math.cos(math.radians(lat))))


# navigation route (navd side) -----------------------------------------------------------------------------------

RAMP_TYPES = {"on ramp", "off ramp", "fork", "merge"}
SHAPE_M = 100.0     # m of the road after each maneuver kept for its shape
SHAPE_PTS = 12


def _geom_head(coords: list, max_m: float) -> list[list[float]]:
  """the first max_m metres of a [lon, lat] polyline, at most SHAPE_PTS points, as [lat, lon]"""
  if not coords:
    return []
  pts = [[coords[0][1], coords[0][0]]]
  dist = 0.0
  for a, b in itertools.pairwise(coords):
    e, n = local_en(a[1], a[0], b[1], b[0])
    dist += math.hypot(e, n)
    pts.append([b[1], b[0]])
    if dist >= max_m:
      break
  if len(pts) > SHAPE_PTS:
    step = (len(pts) - 1) / (SHAPE_PTS - 1)
    pts = [pts[round(i * step)] for i in range(SHAPE_PTS)]
  return [[round(p[0], 7), round(p[1], 7)] for p in pts]


def _lanes_at(steps: list, i: int) -> list[dict]:
  """the approach lanes for step i's maneuver: its first intersection's lanes, else the previous step's last
  intersection's, else the lanes in the previous step's banner"""
  def conv(lanes):
    return [{"valid": bool(ln.get("valid", False)), "active": bool(ln.get("active", False)),
             "ind": list(ln.get("indications") or [])} for ln in lanes]
  inter = steps[i].get("intersections") or []
  if inter and inter[0].get("lanes"):
    return conv(inter[0]["lanes"])
  if i > 0:
    prev = steps[i - 1].get("intersections") or []
    if prev and prev[-1].get("lanes"):
      return conv(prev[-1]["lanes"])
    for b in reversed(steps[i - 1].get("bannerInstructions") or []):
      comps = [c for c in ((b.get("sub") or {}).get("components") or []) if c.get("type") == "lane"]
      if comps:
        return [{"valid": bool(c.get("active", False)), "active": bool(c.get("active", False)),
                 "ind": list(c.get("directions") or [])} for c in comps]
  return []


def _out_lanes(inter: list) -> int:
  """lanes going straight on at the first junction after the maneuver that has lane data (Mapbox gives lanes only
  for junctions with turn lanes): a partial count of the receiving road's lanes our way; 0 = unknown"""
  for it in inter[1:]:
    lanes = it.get("lanes") or []
    if lanes:
      return sum(1 for ln in lanes if "straight" in (ln.get("indications") or []))
  return 0


def _prev_gap(steps: list, i: int) -> float:
  """m along the approach from the previous junction (Mapbox intersection) to this maneuver; -1 = none on the step"""
  if i <= 0:
    return -1.0
  st = steps[i - 1]
  coords = (st.get("geometry") or {}).get("coordinates") or []
  inter = st.get("intersections") or []
  if len(coords) < 2 or len(inter) < 2:
    return -1.0
  gi = inter[-1].get("geometry_index")
  if gi is None:
    return -1.0
  gi = max(0, min(len(coords) - 1, int(gi)))
  d = 0.0
  for a, b in itertools.pairwise(coords[gi:]):
    d += math.hypot(*local_en(a[1], a[0], b[1], b[0]))
  return round(d, 1)


def _last_inter(steps: list, i: int) -> dict:
  """the previous step's last intersection: the road the truck arrives on"""
  if i <= 0:
    return {}
  inter = steps[i - 1].get("intersections") or []
  return inter[-1] if inter else {}


# Mapbox road classes -> a posted-speed stand-in (m/s) for lane width / curb radius when OSM has no maxspeed
CLASS_SPEED = {"motorway": 29.0, "motorway_link": 20.0, "trunk": 24.6, "trunk_link": 17.9, "primary": 20.1,
               "primary_link": 15.6, "secondary": 17.9, "secondary_link": 13.4, "tertiary": 15.6,
               "tertiary_link": 13.4, "street": 11.2, "street_limited": 8.9, "service": 6.7}


def maneuvers_from_steps(steps: list) -> dict:
  """compact per-maneuver data from Mapbox steps (navd writes it to FM_NavManeuvers when a route is set):
  at = route metres from the route start to the maneuver, loc, headings in / out, type, modifier, approach lanes,
  number of roads at the junction, Mapbox classes after it, and the first SHAPE_M m of the road after it."""
  out, at = [], 0.0
  for i, st in enumerate(steps):
    m = st.get("maneuver") or {}
    loc = m.get("location") or [0.0, 0.0]
    inter = st.get("intersections") or []
    first = inter[0] if inter else {}
    out.append({
      "at": round(at, 1),
      "lat": round(float(loc[1]), 7), "lon": round(float(loc[0]), 7),
      "bin": float(m.get("bearing_before", 0.0)), "bout": float(m.get("bearing_after", 0.0)),
      "type": str(m.get("type", "")), "mod": str(m.get("modifier", "")),
      "lanes": _lanes_at(steps, i),
      "legs": len(first.get("bearings") or []),
      "brg": [int(b) for b in (first.get("bearings") or [])],     # every road at the junction, deg
      "entry": [bool(e) for e in (first.get("entry") or [])],     # which of them may be driven onto
      "in": first.get("in", -1) if first.get("in") is not None else -1,
      "out": first.get("out", -1) if first.get("out") is not None else -1,
      "cls": list(first.get("classes") or []),
      "rc": str(((first.get("mapbox_streets_v8") or {}).get("class")) or ""),  # road class after the junction
      "rc_in": str(((_last_inter(steps, i).get("mapbox_streets_v8") or {}).get("class")) or ""),
      "sig": bool(first.get("traffic_signal", False)), "stop": bool(first.get("stop_sign", False)),
      "yield": bool(first.get("yield_sign", False)), "urban": bool(first.get("is_urban", False)),
      "tdur": float(first.get("turn_duration", 0.0) or 0.0),
      "olanes": _out_lanes(inter),                                # receiving road: through lanes at its next junction
      "prev": _prev_gap(steps, i),                                # m from the last junction before this one
      "shape": _geom_head(((st.get("geometry") or {}).get("coordinates") or []), SHAPE_M),
    })
    at += float(st.get("distance", 0.0))
  return {"v": 1, "total": round(at, 1), "m": out}


def next_maneuver(data: dict | None, distance_remaining: float) -> tuple[int, float] | None:
  """(index, metres ahead) of the next maneuver from navInstruction.distanceRemaining; None when the route data
  doesn't fit (a new route not written yet)"""
  if not data or not data.get("m"):
    return None
  total = float(data.get("total", 0.0))
  if distance_remaining > total + 50.0 or distance_remaining < 0:
    return None
  travelled = total - distance_remaining
  for i, m in enumerate(data["m"]):
    if i == 0:
      continue
    if m["at"] > travelled - 15.0:
      return i, m["at"] - travelled
  return None


def shape_stats(shape: list) -> tuple[float, float]:
  """(heading change over the shape in deg + right, largest curvature 1/m) of the road after a maneuver"""
  if len(shape) < 3:
    return 0.0, 0.0
  kmax = 0.0
  heads = []
  for a, b in itertools.pairwise(shape):
    if a == b:
      continue
    heads.append(bearing_deg(a[0], a[1], b[0], b[1]))
  for a, b, c in zip(shape, shape[1:], shape[2:], strict=False):
    ab = math.hypot(*local_en(a[0], a[1], b[0], b[1]))
    bc = math.hypot(*local_en(b[0], b[1], c[0], c[1]))
    ac = math.hypot(*local_en(a[0], a[1], c[0], c[1]))
    if min(ab, bc) < 3.0:
      continue
    turn = wrap180(bearing_deg(b[0], b[1], c[0], c[1]) - bearing_deg(a[0], a[1], b[0], b[1]))
    kmax = max(kmax, 2.0 * math.sin(math.radians(abs(turn))) / max(ac, 1e-3))  # circumscribed circle
  return (wrap180(heads[-1] - heads[0]) if len(heads) >= 2 else 0.0), kmax


def side_of(turn_deg: float) -> int:
  return 0 if abs(turn_deg) < SLIGHT_DEG else (1 if turn_deg > 0 else -1)


# junction descriptor -------------------------------------------------------------------------------------------

@dataclass
class Junction:
  valid: bool = False
  source: str = ""              # "nav", "navOsm", "osm"
  distance: float = -1.0        # m along the road to the junction node
  lat: float = 0.0
  lon: float = 0.0
  bearing_in: float = 0.0
  bearing_out: float = 0.0
  turn_angle: float = 0.0       # deg + right
  side: int = 0
  mtype: str = ""
  modifier: str = ""
  ramp: bool = False
  fork: bool = False
  legs: int = 0
  lanes_approach: int = 0       # lanes at the stop bar (Mapbox, else OSM)
  lane_target: int = -1         # approach lane to be in (from the left), -1 unknown
  lanes_valid: int = 0          # bit i = Mapbox lane i (from the left) may be used for the maneuver
  lanes_active: int = 0         # bit i = Mapbox recommends lane i (accounts for the next maneuver)
  out_lanes: int = 0            # receiving road, lanes our way (0 untagged)
  out_one_way: bool = False
  out_divided: bool = False
  out_median: float = 0.0
  lane_width: float = 0.0
  landing_lane: int = -1        # from the left of the new direction
  cross_width: float = 0.0      # m, receiving road width (footprint across our path)
  curb_radius: float = 0.0
  path: Path = field(default_factory=Path)
  next_distance: float = -1.0   # m from this maneuver to the next one
  next_angle: float = 0.0
  next_type: str = ""
  next_modifier: str = ""
  out_heading_change: float = 0.0   # deg over the first 100 m after the maneuver (ramp / bend after the junction)
  out_curvature: float = 0.0        # 1/m, largest along it
  out_v_curve: float = 0.0          # m/s for that curve at A_LAT_RAMP (0: no curve)
  signal: bool = False              # Mapbox: traffic signal / stop sign / yield at the junction
  stop: bool = False
  yield_sign: bool = False
  urban: bool = False
  road_class_in: str = ""           # Mapbox road classes (street, primary, motorway_link...)
  road_class_out: str = ""
  out_lanes_mapbox: int = 0         # Mapbox through lanes on the receiving road at its next junction (0 unknown)
  prev_gap: float = -1.0            # m from the previous junction to this one (Mapbox)
  lane_width_measured: float = 0.0  # m, Rivian camera (0: not used)
  lane_source: str = ""             # where the approach lanes came from: "mapbox", "osm" (turn:lanes) or ""
  lane_arrows: str = ""             # those lanes' arrows, leftmost first, OSM style ("left|through|through;right")
  osm_full: bool = False            # the FM OSM file (all tags) was loaded here, not only mapd's tiles
  stop_all: bool = False            # OSM all-way stop
  crosswalk_in: float = -1.0        # m before the node of the approach's crosswalk (OSM; -1 none)
  crosswalk_out: float = -1.0       # m after the node on the receiving road
  restricted: bool = False          # an OSM turn restriction forbids this turn
  out_unmarked: bool = False        # receiving road: lane_markings=no
  out_parking: bool = False         # receiving road: street parking
  osm_class_in: str = ""            # OSM highway class of the approach / receiving road
  osm_class_out: str = ""
  osm_matched: bool = False
  maneuver_idx: int = -1


def _bits(lanes: list[dict], key: str) -> int:
  v = 0
  for i, ln in enumerate(lanes[:32]):
    if ln.get(key):
      v |= 1 << i
  return v


def build(turn_deg: float, lanes: list[dict] | None, approach: Road, receiving: Road, rc: float,
          wheelbase: float, steer_ratio: float, c_shift: float = 0.0) -> tuple[Path, int, int, int]:
  """path + (approach lane, approach lane count, landing lane) for a junction"""
  side = 1 if turn_deg > 0 else -1
  k_in, n_app = approach_lane(side, lanes, approach.lanes_our)
  j_out = landing_lane(side, receiving)
  # the approach lane index is counted over the stop-bar lanes; map it onto the road model with the same count
  path = junction_path(turn_deg, approach, k_in, receiving, j_out, rc, wheelbase, steer_ratio,
                       n_approach=n_app if n_app != approach.lanes_our else None, c_shift=c_shift)
  return path, k_in, n_app, j_out


# in-turn tracker ------------------------------------------------------------------------------------------------

ARM_M = 60.0        # m before the node the turn tracker latches the junction
LATCH_HEADING_M = 35.0
DONE_DEG = 5.0
GIVE_UP_M = 80.0    # m driven past arming without finishing: not this turn


@dataclass
class TurnTrack:
  """heading-to-go during a turn: latched junction + integrated heading"""
  active: bool = False
  lat: float = 0.0              # landing-lane line point
  lon: float = 0.0
  bearing_out: float = 0.0
  side: int = 0
  heading: float | None = None  # deg, approach heading + integrated yaw
  driven: float = 0.0
  key: tuple = ()

  def arm(self, j: Junction, heading_now: float | None) -> None:
    if not j.valid or not j.path.valid or j.side == 0:
      return
    key = (round(j.lat, 5), round(j.lon, 5), round(j.bearing_out))
    if self.active and key == self.key:
      return
    if j.distance > ARM_M or heading_now is None:
      return
    # the landing lane's centre line: from the node, y_out to the right of the new direction
    lat, lon = move(j.lat, j.lon, (j.bearing_out + 90.0) % 360.0, j.path.y_out)
    self.active, self.lat, self.lon, self.bearing_out, self.side = True, lat, lon, j.bearing_out, j.side
    self.heading, self.driven, self.key = heading_now, 0.0, key

  def update(self, lat: float, lon: float, yaw_rate: float | None, v: float, dt: float) -> tuple[float, float, float]:
    """(psi_e deg + right, y_e m, kappa_geo 1/m + right); zeros when not tracking. yaw_rate rad/s + right."""
    if not self.active or self.heading is None:
      return 0.0, 0.0, 0.0
    if yaw_rate is not None and math.isfinite(yaw_rate):
      self.heading = (self.heading + math.degrees(yaw_rate) * dt) % 360.0
    self.driven += max(v, 0.0) * dt
    psi_e = wrap180(self.bearing_out - self.heading)
    y_e = self.side * offset_to_line(lat, lon, self.lat, self.lon, self.bearing_out)
    k = kappa_to_go(psi_e, y_e, self.side)
    if (self.side * psi_e < DONE_DEG and self.driven > 5.0) or self.driven > GIVE_UP_M:
      self.active = False
    return psi_e, y_e, k


# assembling the descriptor ---------------------------------------------------------------------------------------

A_LAT_RAMP = 2.0    # m/s^2 for the curve after a ramp / fork maneuver
NO_PATH_TYPES = RAMP_TYPES | {"roundabout", "rotary", "exit roundabout", "exit rotary", "roundabout turn", "arrive",
                              "depart", "continue", "new name", "notification"}


# OSM highway classes -> the same posted-speed stand-in (m/s)
OSM_CLASS_SPEED = {"motorway": 29.0, "trunk": 24.6, "primary": 20.1, "secondary": 17.9, "tertiary": 15.6,
                   "unclassified": 11.2, "residential": 11.2, "living_street": 6.7, "service": 6.7}


def osm_turn_lanes(text: str, side: int) -> list[dict]:
  """OSM turn:lanes ("left|through|through;right", leftmost lane first) -> lanes in navd's format: valid = the lane's
  arrows include the turn side (merge_to_* doesn't count). With no arrow that way, an unmarked outermost lane on the
  turn side ("none" / empty) takes the turn. active = valid (OSM has no recommendation)."""
  if not text or side == 0:
    return []
  key = "right" if side > 0 else "left"
  lanes = []
  for lane in text.split("|"):
    ind = [x.strip() for x in lane.split(";") if x.strip()] or ["none"]
    ok = any(key in x and not x.startswith("merge_to") for x in ind)
    lanes.append({"valid": ok, "active": ok, "ind": ind})
  if lanes and not any(ln["valid"] for ln in lanes):
    edge = lanes[-1] if side > 0 else lanes[0]
    if edge["ind"] == ["none"]:
      edge["valid"] = edge["active"] = True
  return lanes


def road_from(info: dict | None, class_speed: float = 0.0) -> Road:
  """a Road from fm_osm_map junction_info's road dict (untagged lanes: one each way)"""
  if not info:
    w = lane_width(class_speed)
    return Road(1, 2, False, 0.0, w, class_speed)
  one_way = bool(info["one_way"])
  ours = max(1, int(info["lanes_our"]))
  total = int(info["lanes_total"]) if info["lanes_total"] > 0 else (ours if one_way else 2 * ours)
  total = max(total, ours if one_way else 2 * ours) if info.get("lanes_tagged_dir") else total
  speed = float(info.get("max_speed", 0.0)) or OSM_CLASS_SPEED.get(info.get("hwy", ""), 0.0) or class_speed
  return Road(ours, max(total, ours), one_way, 0.0, lane_width(speed), speed)


def divided(receiving: Road, sep: float | None) -> tuple[Road, float]:
  """a one-way carriageway with an opposite one sep metres to its left -> the whole road (two-way with a median) and
  the shift from the node (on our carriageway) to the road's centre line"""
  if sep is None or not receiving.one_way:
    return receiving, 0.0
  n, w = receiving.lanes_our, receiving.width_lane
  median = float(min(20.0, max(0.5, sep - n * w)))   # centre-to-centre sep minus half of each carriageway (same lanes)
  whole = Road(n, 2 * n, False, median, w, receiving.max_speed)
  return whole, float(-(median / 2 + n * w / 2))


def finish(j: Junction, lanes: list[dict] | None, info: dict | None, class_in: float, class_out: float,
           wheelbase: float, steer_ratio: float, out_lanes_mb: int = 0, lane_w_meas: float = 0.0) -> Junction:
  """roads, lanes, landing lane and path from the junction's headings + the OSM junction info.
  out_lanes_mb: Mapbox's through-lane count on the receiving road (used when OSM has no lane tag);
  lane_w_meas: the current lane's width from Rivian's camera (used for the approach road)."""
  approach = road_from(info["approach"] if info else None, class_in)
  receiving = road_from(info["receiving"] if info else None, class_out)
  untagged = not info or int(info["receiving"]["lanes_total"]) <= 0
  if untagged and out_lanes_mb > 0:
    n = out_lanes_mb
    receiving = Road(n, n if receiving.one_way else 2 * n, receiving.one_way, 0.0, receiving.width_lane,
                     receiving.max_speed)
  if LANE_W_MIN <= lane_w_meas <= LANE_W_MAX:
    approach.width_lane = lane_w_meas
    j.lane_width_measured = lane_w_meas
  receiving, c_shift = divided(receiving, info.get("divided_sep") if info else None)
  j.out_lanes = receiving.lanes_our
  j.out_one_way = receiving.one_way
  j.out_divided = receiving.median > 0
  j.out_median = receiving.median
  j.lane_width = receiving.width_lane
  j.cross_width = receiving.width
  j.curb_radius = curb_radius(max(approach.max_speed, receiving.max_speed), max(approach.lanes_total, receiving.lanes_total))
  j.side = side_of(j.turn_angle)
  if info:
    app_i, rec_i = info.get("approach") or {}, info.get("receiving") or {}
    j.osm_full = bool(info.get("full"))
    j.signal = j.signal or bool(info.get("signal"))
    j.stop = j.stop or bool(info.get("stop"))
    j.stop_all = bool(info.get("stop_all"))
    j.crosswalk_in, j.crosswalk_out = float(info.get("crosswalk_in", -1.0)), float(info.get("crosswalk_out", -1.0))
    j.restricted = bool(info.get("restricted"))
    j.out_unmarked = bool(rec_i.get("flags", 0) & 4)        # fm_osm_map.FLAG_UNMARKED
    j.out_parking = bool(rec_i.get("flags", 0) & (8 | 16))  # FLAG_PARK_RIGHT | FLAG_PARK_LEFT
    j.osm_class_in, j.osm_class_out = app_i.get("hwy", ""), rec_i.get("hwy", "")
  if lanes:
    j.lane_source = "mapbox"
    j.lane_arrows = "|".join(";".join(ln.get("ind") or ["none"]) for ln in lanes)
  elif info and (info.get("approach") or {}).get("turn_lanes") and j.side != 0:
    lanes = osm_turn_lanes(info["approach"]["turn_lanes"], j.side)
    j.lane_source = "osm"
    j.lane_arrows = info["approach"]["turn_lanes"]
  if lanes:
    j.lanes_valid, j.lanes_active = _bits(lanes, "valid"), _bits(lanes, "active")
  if j.side == 0:
    j.lanes_approach = len(lanes) if lanes else approach.lanes_our
    return j
  path, k_in, n_app, j_out = build(j.turn_angle, lanes, approach, receiving, j.curb_radius, wheelbase, steer_ratio,
                                   c_shift)
  j.lane_target, j.lanes_approach, j.landing_lane = k_in, n_app, j_out
  if j.mtype not in NO_PATH_TYPES and not j.ramp and not j.fork:
    j.path = path
  return j


def describe_nav(data: dict, idx: int, dist: float, info: dict | None, wheelbase: float = DEFAULT_WHEELBASE,
                 steer_ratio: float = DEFAULT_STEER_RATIO, lane_w_meas: float = 0.0) -> Junction:
  """the route's maneuver idx, dist metres ahead; info = OsmGraph.junction_info() near it (None: Mapbox only)"""
  m = data["m"][idx]
  j = Junction(valid=True, source="navOsm" if info else "nav", distance=dist, lat=m["lat"], lon=m["lon"],
               bearing_in=m["bin"] % 360.0, bearing_out=m["bout"] % 360.0, mtype=m["type"], modifier=m["mod"],
               legs=m.get("legs", 0), maneuver_idx=idx)
  j.ramp = m["type"] in ("on ramp", "off ramp") or m.get("rc", "").endswith("_link")
  j.fork = m["type"] == "fork"
  j.signal, j.stop, j.yield_sign, j.urban = m.get("sig", False), m.get("stop", False), m.get("yield", False), m.get("urban", False)
  j.road_class_in, j.road_class_out = m.get("rc_in", ""), m.get("rc", "")
  if info:
    j.osm_matched = True
    # the OSM node (the receiving road's own node, past the near carriageway of a divided road) and its road heading
    e, n = local_en(m["lat"], m["lon"], info["lat"], info["lon"])
    b = math.radians(j.bearing_in)
    j.distance = dist + e * math.sin(b) + n * math.cos(b)
    j.lat, j.lon = info["lat"], info["lon"]
    j.bearing_out = info["bearing_out"]
    j.legs = max(j.legs, info["legs"])
  j.turn_angle = wrap180(j.bearing_out - j.bearing_in)
  nxt = data["m"][idx + 1] if idx + 1 < len(data["m"]) else None
  if nxt is not None:
    j.next_distance = nxt["at"] - m["at"]
    j.next_angle = wrap180(nxt["bout"] - nxt["bin"])
    j.next_type, j.next_modifier = nxt["type"], nxt["mod"]
  j.out_heading_change, j.out_curvature = shape_stats(m.get("shape") or [])
  if j.out_curvature > 1e-3:
    j.out_v_curve = math.sqrt(A_LAT_RAMP / j.out_curvature)
  j.out_lanes_mapbox = int(m.get("olanes", 0))
  j.prev_gap = float(m.get("prev", -1.0))
  return finish(j, m.get("lanes"), info, CLASS_SPEED.get(j.road_class_in, 0.0), CLASS_SPEED.get(j.road_class_out, 0.0),
                wheelbase, steer_ratio, j.out_lanes_mapbox, lane_w_meas)


def describe_osm(look: dict, side: int, info_fn, wheelbase: float = DEFAULT_WHEELBASE,
                 steer_ratio: float = DEFAULT_STEER_RATIO, lane_w_meas: float = 0.0) -> Junction:
  """no route: the nearest road leaving on the blinker side (look_ahead), info_fn(lat, lon, b_in, b_out) -> info"""
  key = "right" if side > 0 else "left"
  roads, nodes = look.get(key) or [], look.get(key + "_nodes") or []
  if not roads or len(nodes) != len(roads):
    return Junction()
  (dist, rel, _), (lat, lon, head) = roads[0], nodes[0]
  b_out = (head + rel) % 360.0
  j = Junction(valid=True, source="osm", distance=dist, lat=lat, lon=lon, bearing_in=head % 360.0, bearing_out=b_out)
  info = info_fn(lat, lon, j.bearing_in, b_out)
  if info:
    j.osm_matched = True
    j.bearing_out = info["bearing_out"]
    j.legs = info["legs"]
  j.turn_angle = wrap180(j.bearing_out - j.bearing_in)
  return finish(j, None, info, 0.0, 0.0, wheelbase, steer_ratio, 0, lane_w_meas)


# Rivian's camera lanes (fmCarState) -------------------------------------------------------------------------------

LANE_W_MIN, LANE_W_MAX = 2.5, 4.5
YELLOW, ROAD_EDGE, WHITE = 2, 0, 1


@dataclass
class RivianLanes:
  width: float = 0.0          # m, current lane (0: not measured)
  from_left: int = -1         # 0: leftmost lane of our direction (yellow line or road edge on the left), 1: a lane to
  from_right: int = -1        # the left (white outer line); -1 unknown. Same on the right (0 = curb lane).


def rivian_lanes(fc) -> RivianLanes:
  """the current lane from Rivian's windshield camera (fmCarState); see custom.capnp FmCarState for the fields"""
  out = RivianLanes()
  if fc is None or not fc.rivianLanesFresh:
    return out
  if fc.rivianLeftDetected == 3 and fc.rivianRightDetected == 3:
    w = float(fc.rivianRightOffset - fc.rivianLeftOffset)
    if LANE_W_MIN <= w <= LANE_W_MAX:
      out.width = w
  if fc.rivianLeftSeen and fc.rivianLeftColor == YELLOW:
    out.from_left = 0
  if fc.rivianOuterFresh:
    if fc.rivianOuterLeftSeen and out.from_left != 0:
      out.from_left = 0 if fc.rivianOuterLeftColor == ROAD_EDGE else 1
    if fc.rivianOuterRightSeen:
      out.from_right = 0 if fc.rivianOuterRightColor == ROAD_EDGE else 1
  return out


def in_target_lane(j: Junction, rl: RivianLanes) -> int:
  """1 in the approach lane to be in, 0 not (a lane change toward the turn is due), -1 can't tell. Only the outermost
  lanes can be told apart from Rivian's lines (curb lane / leftmost lane)."""
  if j.side == 0 or j.lane_target < 0 or j.lanes_approach <= 0:
    return -1
  if j.side > 0 and j.lanes_approach - 1 - j.lane_target == 0 and rl.from_right >= 0:
    return 1 if rl.from_right == 0 else 0
  if j.side < 0 and j.lane_target == 0 and rl.from_left >= 0:
    return 1 if rl.from_left == 0 else 0
  return -1
