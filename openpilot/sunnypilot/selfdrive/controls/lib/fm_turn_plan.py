"""FM Pilot Turn Plan: blinker + navigation + OSM -> is this blinker a turn, where is the turn, and how fast to take it.

The driver still decides with the blinker. The plan only says what that blinker means and when the turn comes:

- decide(): with the blinker on, a turn if the navigation's next maneuver is a turn that way within 200 m, or, without
  a route (or a route that disagrees: the blinker wins), if OSM has a road leaving that way ahead and the road under the
  truck has one lane our way (or isn't tagged). A road with 2+ lanes our way and no route keeps today's meaning (lane
  change). Offline (Dec 11, Frankie's drives): 88 % of turns start on a 1-lane road vs 8 % of lane changes, and OSM has
  the road turned onto at the turn spot for 98 % of turns.
- DesireGate (FM_TurnPlanDesire, off by default): above the 20 mph turn-desire cut-off, a planned turn suppresses the lane
  change and sends the turn desire once the intersection is within max(35 m, 5.5 s) (the model remembers a desire for
  ~6.6 s), held until the blinker goes off. OSM alone acts only up to 35 mph; with the route agreeing, up to 45 mph. A
  wheel nudge toward the blinker before the turn desire starts cancels the plan for that blinker (you meant a lane change).
- TurnSlow (FM_TurnPlanSlow, off by default): caps acceleration so the truck reaches turn speed at the intersection
  (12.5 mph for a right, 13.7 mph for a left: Frankie's own medians at the turn on 454 turns, Dec 11; 18 mph for a slight
  turn), held through the junction. Always for the navigation route's next turn within 300 m. At most -1.5 m/s^2 (a
  blinker at 50-100 m with the old -1.0 reached the corner 3-5 mph fast and the model braked hard in the turn),
  rate-limited in and out. Up to 45 mph. A lane change (into the turn lane) pauses it. Two modes (FM_TurnPlanSlowBlinker,
  Frankie Dec 16: "split it up"):
  - Require the Blinker (on, the default; dc10a1de3a's trigger): only with the blinker on AND the route's next turn that
    way (Dec 14: route-only before the blinker came too early for him). The gas pedal PAUSES it: the cap ramps off while
    the pedal is down and comes back through the normal onset toward the same turn speed once it is up (in the junction
    hold the gas ends it for that turn). Turning the blinker off releases it; signalling again for the same turn re-arms
    it (the blinker is the driver's explicit intent).
  - Navigation only (off; bb4f3d01f3's trigger): the route's next turn on its own, no blinker needed. A blinker the
    other way pauses it. The gas pedal while it is slowing CANCELS it for that turn; the route's next different turn
    re-arms.

FM Pilot original (FM c6f282951: f9a8e9264d, 3e979d5201, bb4f3d01f3, dc10a1de3a), ported onto AdventurePilot; the two
modes and the gas pause are FM Pilot originals on AdventurePilot (Dec 16).
Credits: the nav maneuver -> turn mapping follows lukasloetkolben's rivian-nav-intent nav_intent.py (openpilot fork,
MIT); the map is pfeiferj's mapd offline tiles (fm_osm_map.py).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from openpilot.common.constants import CV

LOOK_MAX = 150.0                 # m: a road leaving this far ahead or nearer counts
NAV_MAX_DIST = 200.0             # m: the navigation's next turn this close counts
NAV_OSM_MATCH = 30.0             # m: an OSM road this close to the nav's turn point is that turn
DESIRE_LEAD_S = 5.5              # s before the intersection the turn desire starts
DESIRE_LEAD_MIN = 35.0           # m, never later than this
OSM_ONLY_MAX_SPEED = 35 * CV.MPH_TO_MS
NAV_MAX_SPEED = 45 * CV.MPH_TO_MS
MAX_LATCH_S = 25.0               # a held turn desire ends after this even with the blinker still on
SPEED_MARGIN = 5 * CV.MPH_TO_MS  # above the trusted speed by this, the plan lets go for that blinker
PASSED_M = 15.0                  # m past the turn point without turning: not that turn

V_TURN_RIGHT = 5.6               # m/s (12.5 mph) for a turn of 60 deg or more: Frankie's median at the turn (Dec 11)
V_TURN_LEFT = 6.1                # m/s (13.7 mph), his median for lefts
V_TURN_SLIGHT = 8.0              # m/s (~18 mph) for 30-60 deg
SLOW_MAX_DIST = 150.0            # m: blinker-planned turns
NAV_SLOW_MAX_DIST = 300.0        # m: with the blinker on, the route's next turn that way this close counts
NAV_NEW_TURN_JUMP = 30.0         # m: the turn distance jumping up by this means a different turn (route moved on)
SLOW_AIM_BEFORE = 6.0            # m: reach turn speed this far before the junction node
SLOW_START_DECEL = -0.25         # m/s^2: the cap starts once the needed decel is at least this (blinker turn)
NAV_SLOW_START_DECEL = -0.5      # m/s^2: same for a blinker + route turn (an early blinker at 30 mph: ~155 m out)
SLOW_A_MIN = -1.5                # m/s^2: only a late start needs this much (was -1.0: arrived 3-5 mph fast, Dec 14)
SLOW_JERK = 1.0                  # m/s^3, how fast the cap may tighten
SLOW_RELEASE_JERK = 1.5          # m/s^3, how fast it lets go
SLOW_RELEASE_DONE = 0.5          # m/s^2: released once the cap is this high
SLOW_HOLD_S = 10.0               # s at most holding turn speed at the junction

NONE, TURN, LANE_CHANGE, UNKNOWN = "none", "turn", "laneChange", "unknown"
_LEFT = {"left", "sharp left", "slight left"}
_RIGHT = {"right", "sharp right", "slight right"}
_TURN_TYPES = {"turn", "end of road", "fork", "continue", "new name"}
_SLIGHT_FOLLOW = {"continue", "new name", "fork"}  # a slight bend along these is just the road


@dataclass
class Plan:
  kind: str = NONE
  side: str = ""             # "left" / "right" / "" (no single blinker)
  distance: float = -1.0     # m to the turn (-1: none)
  angle: float = 0.0         # deg, + right
  source: str = ""           # "nav", "navOsm", "osm" or ""
  lanes: int = 0             # lanes our way on the road under the truck (0: not tagged)
  one_way: bool = False
  name: str = ""
  left: list = field(default_factory=list)    # OSM roads leaving left ahead: (distance m, angle deg, lanes)
  right: list = field(default_factory=list)
  map_ok: bool = False
  nav_side: str = ""
  nav_distance: float = -1.0
  nav_angle: float = 0.0     # deg of the OSM road at the route's next turn (0: not matched)
  nav_slight: bool = False   # the route calls the turn slight


def nav_turn_side(mtype: str, modifier: str) -> str:
  if mtype not in _TURN_TYPES:
    return ""
  if modifier in _LEFT and not (mtype in _SLIGHT_FOLLOW and modifier == "slight left"):
    return "left"
  if modifier in _RIGHT and not (mtype in _SLIGHT_FOLLOW and modifier == "slight right"):
    return "right"
  return ""


def blinker_side(left: bool, right: bool) -> str:
  return "left" if left and not right else ("right" if right and not left else "")


def decide(osm: dict | None, nav: dict | None, side: str) -> Plan:
  """osm: OsmGraph.look_ahead() result or None; nav: {"distance", "type", "modifier"} or None; side: blinker side"""
  p = Plan(side=side, map_ok=osm is not None)
  if osm is not None:
    p.lanes, p.one_way, p.name = int(osm["lanes"]), bool(osm["one_way"]), str(osm["name"])
    p.left = [r for r in osm["left"] if r[0] <= LOOK_MAX]
    p.right = [r for r in osm["right"] if r[0] <= LOOK_MAX]
  if nav is not None and nav.get("distance") is not None and nav["distance"] >= 0:
    p.nav_side = nav_turn_side(str(nav.get("type", "")), str(nav.get("modifier", "")))
    p.nav_distance = float(nav["distance"])
    p.nav_slight = str(nav.get("modifier", "")).startswith("slight")
    if p.nav_side:
      near = [r for r in (p.left if p.nav_side == "left" else p.right) if abs(r[0] - p.nav_distance) <= NAV_OSM_MATCH]
      if near:
        p.nav_angle = float(min(near, key=lambda r: abs(r[0] - p.nav_distance))[1])
  if not side:
    return p
  roads = p.left if side == "left" else p.right
  if p.nav_side == side and p.nav_distance <= NAV_MAX_DIST:
    p.kind, p.source, p.distance = TURN, "nav", p.nav_distance
    near = [r for r in roads if abs(r[0] - p.nav_distance) <= NAV_OSM_MATCH]
    if near:
      r = min(near, key=lambda r: abs(r[0] - p.nav_distance))
      p.source, p.distance, p.angle = "navOsm", float(r[0]), float(r[1])
    return p
  if osm is None:
    p.kind = UNKNOWN
    return p
  if roads and p.lanes <= 1:
    p.kind, p.source, p.distance, p.angle = TURN, "osm", float(roads[0][0]), float(roads[0][1])
  else:
    p.kind = LANE_CHANGE
    if roads:
      p.distance, p.angle = float(roads[0][0]), float(roads[0][1])
  return p


class DesireGate:
  """per blinker: does the planned turn take over from the lane change, and is the turn desire on yet.

  Once a blinker is a planned turn the lane change stays blocked for that blinker; the only ways out are final for the
  blinker (no start/abort cycling): a nudge toward the blinker before the turn desire starts, a lane change that had
  already started, going faster than the plan is trusted for, passing the turn point by PASSED_M without turning, or
  MAX_LATCH_S. A started turn desire is held until then or the blinker goes off."""

  def __init__(self):
    self.reset()

  def reset(self, side: str = ""):
    self.side, self.blocked, self.latched, self.cancelled = side, False, False, False
    self.t_latched, self.remaining, self.max_v = 0.0, math.inf, OSM_ONLY_MAX_SPEED

  def _cancel(self) -> tuple[bool, bool]:
    self.cancelled, self.blocked, self.latched = True, False, False
    return False, False

  def update(self, plan_kind: str, plan_side: str, plan_distance: float, plan_source: str, side: str, v_ego: float,
             dt: float, nudge_toward: bool, turned: bool = False, lane_change_started: bool = False) -> tuple[bool, bool]:
    """-> (turn desire on, lane change blocked)"""
    if side != self.side:
      self.reset(side)
    if not side or self.cancelled:
      return False, False
    is_turn = plan_kind == TURN and plan_side == side
    if is_turn:
      self.max_v = NAV_MAX_SPEED if plan_source in ("nav", "navOsm") else OSM_ONLY_MAX_SPEED
    if lane_change_started and not self.latched:
      return self._cancel()           # a lane change under way is never aborted by the plan
    if not self.latched and nudge_toward:
      return self._cancel()           # a nudge toward the blinker before the turn starts: the driver wants the lane change
    if v_ego > self.max_v + SPEED_MARGIN:
      return self._cancel()           # faster than the plan is trusted for
    if self.latched:
      self.t_latched += dt
      self.remaining -= v_ego * dt
      if self.t_latched > MAX_LATCH_S or (self.remaining < -PASSED_M and not turned):
        return self._cancel()         # drove past the turn (or held too long): no turn desire left on
      return True, True
    if is_turn and plan_distance >= 0.0:
      self.blocked, self.remaining = True, plan_distance
      if plan_distance <= max(DESIRE_LEAD_MIN, v_ego * DESIRE_LEAD_S) and v_ego <= self.max_v:
        self.latched, self.t_latched = True, 0.0
        return True, True
      return False, True
    if self.blocked:
      self.remaining -= v_ego * dt
      if self.remaining < -PASSED_M:
        return self._cancel()         # went past the road without turning, blinker still on: a lane change after all
      return False, True
    return False, False


def turn_speed(angle: float, side: str) -> float:
  if abs(angle) < 60.0:
    return V_TURN_SLIGHT
  return V_TURN_LEFT if side == "left" else V_TURN_RIGHT


# Turn Slow by Corner Shape (FM_TurnPlanSlowGeometry, off by default). Dec 18, the Fairfax -> Gatewood left (0000019c
# --4, --9): Turn Slow aimed for V_TURN_LEFT (6.1 m/s, 13.6 mph) and the truck arrived at 15-18 mph; his hand apex there
# was 12.1 mph and the junction's own vTurn 10.1 mph. At that speed Junction Turn's lateral-acceleration cap
# (kappa <= A / v^2) held it to what the model asked, and he took over on all 3 passes. Junction Turn can steer a corner
# of radius R x scale only up to v = sqrt(A x R x scale), so that is the speed to arrive at:
#     v_turn = min(turn_speed(angle, side), max(GEO_V_MIN, sqrt(A x R x scale)))
# A = FM_JunctionTurnAlat / 10, scale = FM_JunctionTurnRadiusScale / 100, R = fmTurnPlan.junction.pathRadius, when the
# junction (Junction Geometry Log) is valid with a path, on the slow turn's side and within GEO_MATCH_DIST of the slow
# turn's distance. It only ever lowers the target. fm_turnd computes it (logged with the setting off too:
# fmTurnPlan.slowTargetGeometry) and plannerd's Turn Slow takes it from there. FM Pilot original (Dec 18, 2026).
GEO_PARAM = "FM_TurnPlanSlowGeometry"
GEO_MATCH_DIST = 25.0            # m: the junction and the slow turn are the same corner when their distances agree this well
GEO_V_MIN = 4.0                  # m/s (9 mph): never slower than this for a corner's shape


def geometry_turn_speed(junction_ok: bool, junction_side: int, junction_distance: float, path_radius: float,
                        t_side: str, t_distance: float, a_lat: float, radius_scale: float) -> float:
  """m/s Junction Turn can steer this corner at, or 0.0 when the junction isn't the slow turn's (or isn't usable).
  junction_ok: junction.valid and junction.pathValid; junction_side: +1 right, -1 left (fm_junction.side_of);
  t_side / t_distance: the turn Turn Slow slows for ("left" / "right", m)."""
  if not junction_ok or not t_side or junction_side != (-1 if t_side == "left" else 1):
    return 0.0
  values = (junction_distance, path_radius, t_distance, a_lat, radius_scale)
  if not all(math.isfinite(x) for x in values) or path_radius <= 0.0 or a_lat <= 0.0 or radius_scale <= 0.0:
    return 0.0
  if abs(junction_distance - t_distance) >= GEO_MATCH_DIST:
    return 0.0
  return max(GEO_V_MIN, math.sqrt(a_lat * path_radius * radius_scale))


def slow_target(angle: float, side: str, geo_v_turn: float | None) -> float:
  """the turn speed Turn Slow aims for: the constant for the turn, lowered (never raised) by the corner's shape"""
  v = turn_speed(angle, side)
  return min(v, geo_v_turn) if geo_v_turn is not None and geo_v_turn > 0.0 else v


def nav_turn_angle(nav_side: str, nav_angle: float, nav_slight: bool) -> float:
  if nav_angle:
    return nav_angle
  return (45.0 if nav_slight else 90.0) * (-1.0 if nav_side == "left" else 1.0)


def slow_turn(plan_kind: str, plan_side: str, plan_distance: float, plan_angle: float, plan_source: str, blinker: str,
              nav_side: str = "", nav_distance: float = -1.0, nav_angle: float = 0.0,
              nav_slight: bool = False) -> tuple[str, float, float, str, bool]:
  """the turn to slow for -> (side, distance m, angle deg, source, route-backed); side "" for none.

  Only a blinker turn the route agrees with (Frankie, Dec 14: slowing from the route alone, before the blinker, came
  too early; the blinker alone with OSM isn't enough either): the blinker on, and the route's next turn that way within
  NAV_SLOW_MAX_DIST. The plan's OSM-matched distance and angle when it has them, else the route's."""
  if not blinker or nav_side != blinker or not (0.0 <= nav_distance <= NAV_SLOW_MAX_DIST):
    return "", -1.0, 0.0, "", False
  if plan_kind == TURN and plan_side == blinker and plan_source in ("nav", "navOsm") and plan_distance >= 0.0:
    return blinker, plan_distance, plan_angle, plan_source, True
  return blinker, nav_distance, nav_turn_angle(nav_side, nav_angle, nav_slight), "nav", True


def slow_turn_nav(plan_kind: str, plan_side: str, plan_distance: float, plan_angle: float, plan_source: str, blinker: str,
                  nav_side: str = "", nav_distance: float = -1.0, nav_angle: float = 0.0,
                  nav_slight: bool = False) -> tuple[str, float, float, str, bool]:
  """navigation-only mode (FM_TurnPlanSlowBlinker off): the route's next turn within NAV_SLOW_MAX_DIST, no blinker
  needed (bb4f3d01f3). A blinker the other way is not this turn (the slowdown pauses). With the blinker on that way,
  the same turn as slow_turn (the plan's OSM-matched distance and angle when it has them)."""
  if not nav_side or not (0.0 <= nav_distance <= NAV_SLOW_MAX_DIST) or blinker not in ("", nav_side):
    return "", -1.0, 0.0, "", False
  if blinker:
    return slow_turn(plan_kind, plan_side, plan_distance, plan_angle, plan_source, blinker, nav_side, nav_distance,
                     nav_angle, nav_slight)
  return nav_side, nav_distance, nav_turn_angle(nav_side, nav_angle, nav_slight), "nav", True


def pick_slow_turn(require_blinker: bool):
  return slow_turn if require_blinker else slow_turn_nav


class TurnSlow:
  """acceleration cap that brings the truck to turn speed at a planned turn and holds it through the junction.

  require_blinker (FM_TurnPlanSlowBlinker, default on): the turn is a blinker turn the route agrees with (slow_turn);
  the gas pedal pauses it (in the junction hold it ends it for that turn); blinker off releases it and a new blinker
  for the turn re-arms it. Off: the route's next turn without the blinker (slow_turn_nav); the gas pedal while slowing
  cancels it for that turn. Both: a lane change (into the turn lane) pauses it. Both onset and release are
  rate-limited (no step in the planner's output), also when the mode flips."""

  def __init__(self):
    self.side = ""
    self.require_blinker = True
    self.reset()

  def reset(self, side: str = ""):
    self.side, self.cancelled, self.active, self.near = side, False, False, False
    self.v_turn, self.a_cap, self.t_near, self.last_d = 0.0, 0.0, 0.0, -1.0
    self.v_geo: float | None = None  # Turn Slow by Corner Shape: this turn's geometric turn speed (None: off / none yet)

  def _release(self, dt: float) -> float | None:
    if not self.active:
      return None
    self.a_cap += SLOW_RELEASE_JERK * dt
    if self.a_cap >= SLOW_RELEASE_DONE:
      self.active, self.near = False, False
      return None
    return self.a_cap

  def update(self, plan_kind: str, plan_side: str, plan_distance: float, plan_angle: float, side: str, v_ego: float,
             a_prev: float, gas_pressed: bool, long_active: bool, dt: float, plan_source: str = "osm",
             lane_change: bool = False, nav_side: str = "", nav_distance: float = -1.0, nav_angle: float = 0.0,
             nav_slight: bool = False, require_blinker: bool = True, geo_v_turn: float | None = None) -> float | None:
    """side: blinker side; nav_*: the route's next turn (fmTurnPlan navSide / navDistance), or none;
    require_blinker: FM_TurnPlanSlowBlinker; geo_v_turn (FM_TurnPlanSlowGeometry): None = off (nothing changes), else
    the corner's geometric turn speed this frame, m/s (geometry_turn_speed; 0 = none this frame: the turn's last one is
    kept, so a frame without the junction doesn't bounce the target)"""
    if require_blinker != self.require_blinker:
      active, cap = self.active, self.a_cap
      self.reset()                           # the setting flipped: start over (a cap still on continues from where it
      self.active, self.a_cap = active, cap  # is, or ramps off: never a step)
      self.require_blinker = require_blinker
    t_side, dist, angle, source, route = pick_slow_turn(require_blinker)(
      plan_kind, plan_side, plan_distance, plan_angle, plan_source, side, nav_side, nav_distance, nav_angle, nav_slight)
    held_near = self.near and (side or route)  # at the junction the plan's distance can move on before we're through
    jumped = bool(t_side) and self.last_d >= 0.0 and dist > self.last_d + NAV_NEW_TURN_JUMP
    if require_blinker:
      new_turn = t_side != self.side or jumped     # blinker off and on again: a fresh start (re-signalling re-arms)
    else:
      new_turn = bool(t_side) and (t_side != self.side or jumped)  # a blinker the other way or a route dropout is not
    if new_turn and not held_near:                                 # a new turn: a cancel stays for this turn
      active, cap = self.active, self.a_cap
      self.reset(t_side)
      self.active, self.a_cap = active, cap  # a cap still on is ramped off, never dropped in one step
    if t_side and not held_near:
      self.last_d = dist
    if geo_v_turn is None:
      self.v_geo = None
    elif geo_v_turn > 0.0 and t_side and not held_near:
      self.v_geo = geo_v_turn
    if gas_pressed and (t_side or self.active):
      if require_blinker and not self.near:
        return self._release(dt)    # Require the Blinker: paused while the pedal is down; the normal onset picks it up
      if require_blinker or self.active:
        self.cancelled = True       # the gas in the junction hold (blinker) or while slowing (navigation only): this
      else:                         # turn is done
        return self._release(dt)    # navigation only, not slowing yet: nothing starts while the pedal is down
    if require_blinker and lane_change and not route:
      self.cancelled = True
    if self.cancelled or not long_active or (lane_change and route):
      return self._release(dt)
    if held_near:
      t_side, dist = self.side, 0.0
    if not t_side:
      return self._release(dt)
    self.v_turn = slow_target(angle, t_side, self.v_geo) if not held_near else self.v_turn
    max_dist = NAV_SLOW_MAX_DIST if route else SLOW_MAX_DIST
    max_v = NAV_MAX_SPEED if source in ("nav", "navOsm") else OSM_ONLY_MAX_SPEED  # same trust as the turn desire
    if SLOW_AIM_BEFORE <= dist <= max_dist and not self.near and (self.active or v_ego <= max_v):
      d_eff = max(dist - SLOW_AIM_BEFORE, 1.0)
      a_req = (self.v_turn ** 2 - v_ego ** 2) / (2.0 * d_eff)
      if not self.active and a_req > (NAV_SLOW_START_DECEL if route else SLOW_START_DECEL):
        return None
      target = max(a_req, SLOW_A_MIN)
    elif self.active and (self.near or dist < SLOW_AIM_BEFORE):
      self.near = True              # at the junction: hold turn speed through it (at most SLOW_HOLD_S)
      self.t_near += dt
      if self.t_near > SLOW_HOLD_S:
        return self._release(dt)
      target = min(max(0.8 * (self.v_turn - v_ego), SLOW_A_MIN), 0.5)
    else:
      return self._release(dt)
    prev = self.a_cap if self.active else a_prev
    cap = min(max(target, prev - SLOW_JERK * dt), prev + SLOW_RELEASE_JERK * dt)
    self.active, self.a_cap = True, cap
    return cap


SLOW_PARAM = "FM_TurnPlanSlow"
SLOW_BLINKER_PARAM = "FM_TurnPlanSlowBlinker"  # default on (params_keys.h): today's blinker + route requirement
PLAN_MAX_AGE = 1.0  # s


def read_require_blinker(params) -> bool:
  """FM_TurnPlanSlowBlinker, its default (on) when unset: never the navigation-only mode by accident"""
  v = params.get(SLOW_BLINKER_PARAM, return_default=True)
  return True if v is None else bool(v)


class TurnSlowPlanner:
  """plannerd side of the slowdown: reads FM_TurnPlanSlow, FM_TurnPlanSlowBlinker, FM_TurnPlanSlowGeometry (once a
  second) and fmTurnPlan, returns an acceleration cap or None"""

  def __init__(self, dt: float):
    self.dt = dt
    self.slow = TurnSlow()
    self.enabled = False
    self.require_blinker = True
    self.geometry = False  # FM_TurnPlanSlowGeometry
    self.frame = 0
    self.params = None
    self.cap: float | None = None

  def update_from_sm(self, sm, a_prev: float) -> float | None:
    import time
    if self.frame % int(1.0 / self.dt) == 0:
      if self.params is None:
        from openpilot.common.params import Params
        self.params = Params()
      self.enabled = self.params.get_bool(SLOW_PARAM)
      self.require_blinker = read_require_blinker(self.params)
      self.geometry = self.params.get_bool(GEO_PARAM)
    self.frame += 1
    self.cap = None
    if not self.enabled:   # reads nothing from sm while off
      self.slow = TurnSlow()
      return None
    CS = sm['carState']
    side = blinker_side(CS.leftBlinker, CS.rightBlinker)
    kind, plan_side, dist, angle, source = "", "", -1.0, 0.0, ""
    nav_side, nav_dist, nav_angle, nav_slight = "", -1.0, 0.0, False
    geo = 0.0 if self.geometry else None  # Turn Slow by Corner Shape: the corner's turn speed from fm_turnd (None: off)
    if sm.seen['fmTurnPlan'] and sm.alive['fmTurnPlan']:
      age = time.monotonic() - sm.recv_time['fmTurnPlan']
      tp = sm['fmTurnPlan']
      if age <= PLAN_MAX_AGE:
        kind = str(tp.kind)
        plan_side = "left" if tp.side < 0 else ("right" if tp.side > 0 else "")
        dist = float(tp.distance) - CS.vEgo * max(age, 0.0) if tp.distance >= 0 else -1.0
        angle, source = float(tp.angle), str(tp.source)
        if tp.navValid and tp.navDistance >= 0:
          nav_side = "left" if tp.navSide < 0 else ("right" if tp.navSide > 0 else "")
          nav_dist = max(float(tp.navDistance) - CS.vEgo * max(age, 0.0), 0.0)
          nav_angle, nav_slight = float(tp.navAngle), bool(tp.navSlight)
        if self.geometry:
          geo = float(tp.slowTargetGeometry)
    gas = CS.gasPressed or sm['carControl'].cruiseControl.override
    # a lane change under way, or a nudge toward the blinker (moving into the turn lane): the slowdown pauses
    nudge = CS.steeringPressed and ((CS.steeringTorque > 0 and side == "left") or (CS.steeringTorque < 0 and side == "right"))
    lane_change = nudge or sm['modelV2'].meta.laneChangeState != 0
    self.cap = self.slow.update(kind, plan_side, dist, angle, side, CS.vEgo, a_prev, gas, sm['carControl'].longActive,
                                self.dt, source, lane_change, nav_side, nav_dist, nav_angle, nav_slight,
                                self.require_blinker, geo)
    return self.cap
