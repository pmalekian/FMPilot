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
- TurnSlow (FM_TurnPlanSlow, off by default): a planned turn caps acceleration so the truck reaches turn speed at the
  intersection (12.5 mph for a right, 13.7 mph for a left: Frankie's own medians at the turn on 454 turns, Dec 11; 18 mph for a
  slight turn). At most -1.0 m/s^2, jerk-limited; the gas pedal cancels it for that blinker.
  It starts only under the turn desire's speed limits (OSM alone up to 35 mph, with the route up to 45 mph).

Credits: the nav maneuver -> turn mapping follows lukasloetkolben's rivian-nav-intent nav_intent.py (openpilot fork,
MIT); the map is pfeiferj's mapd offline tiles (fm_osm_map.py).
"""
from __future__ import annotations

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

V_TURN_RIGHT = 5.6               # m/s (12.5 mph) for a turn of 60 deg or more: Frankie's median at the turn (Dec 11)
V_TURN_LEFT = 6.1                # m/s (13.7 mph), his median for lefts
V_TURN_SLIGHT = 8.0              # m/s (~18 mph) for 30-60 deg
SLOW_MAX_DIST = 150.0
SLOW_AIM_BEFORE = 6.0            # m: reach turn speed this far before the junction node
SLOW_START_DECEL = -0.25         # m/s^2: the cap starts once the needed decel is at least this
SLOW_A_MIN = -1.0                # m/s^2: a gentle assist; a late blinker arrives faster and the driver/model finish it
SLOW_JERK = 1.0                  # m/s^3, how fast the cap may tighten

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
  """per blinker: does the planned turn take over from the lane change, and is the turn desire on yet"""

  def __init__(self):
    self.reset()

  def reset(self, side: str = ""):
    self.side, self.latched, self.cancelled, self.t_latched = side, False, False, 0.0

  def update(self, plan_kind: str, plan_side: str, plan_distance: float, plan_source: str, side: str, v_ego: float,
             dt: float, nudge_toward: bool) -> tuple[bool, bool]:
    """-> (turn desire on, lane change blocked)"""
    if side != self.side:
      self.reset(side)
    if not side or self.cancelled:
      return False, False
    if self.latched:
      self.t_latched += dt
      if self.t_latched > MAX_LATCH_S:
        self.cancelled = True
        return False, False
      return True, True
    if plan_kind != TURN or plan_side != side:
      return False, False
    if nudge_toward:            # a nudge toward the blinker before the turn starts: the driver wants the lane change
      self.cancelled = True
      return False, False
    max_v = NAV_MAX_SPEED if plan_source in ("nav", "navOsm") else OSM_ONLY_MAX_SPEED
    if 0.0 <= plan_distance <= max(DESIRE_LEAD_MIN, v_ego * DESIRE_LEAD_S) and v_ego <= max_v:
      self.latched, self.t_latched = True, 0.0
      return True, True
    return False, True


def turn_speed(angle: float, side: str) -> float:
  if abs(angle) < 60.0:
    return V_TURN_SLIGHT
  return V_TURN_LEFT if side == "left" else V_TURN_RIGHT


class TurnSlow:
  """acceleration cap that brings the truck to turn speed at a planned turn"""

  def __init__(self):
    self.side, self.cancelled, self.active = "", False, False
    self.v_turn, self.a_cap = 0.0, 0.0

  def update(self, plan_kind: str, plan_side: str, plan_distance: float, plan_angle: float, side: str, v_ego: float,
             a_prev: float, gas_pressed: bool, long_active: bool, dt: float, plan_source: str = "osm") -> float | None:
    if side != self.side:
      self.side, self.cancelled, self.active = side, False, False
    if gas_pressed and side:
      self.cancelled = True
    max_v = NAV_MAX_SPEED if plan_source in ("nav", "navOsm") else OSM_ONLY_MAX_SPEED  # same trust as the turn desire
    ok = (side and not self.cancelled and long_active and plan_kind == TURN and plan_side == side
          and SLOW_AIM_BEFORE <= plan_distance <= SLOW_MAX_DIST and (self.active or v_ego <= max_v))
    if not ok:
      self.active = False
      return None
    self.v_turn = turn_speed(plan_angle, side)
    d_eff = max(plan_distance - SLOW_AIM_BEFORE, 1.0)
    a_req = (self.v_turn ** 2 - v_ego ** 2) / (2.0 * d_eff)
    if a_req > (-0.05 if self.active else SLOW_START_DECEL):
      self.active = False
      return None
    cap = max(a_req, SLOW_A_MIN)
    if self.active:
      cap = max(cap, self.a_cap - SLOW_JERK * dt)
    else:
      cap = max(cap, min(a_prev, 0.0) - SLOW_JERK * dt)
    self.active, self.a_cap = True, cap
    return cap


SLOW_PARAM = "FM_TurnPlanSlow"
PLAN_MAX_AGE = 1.0  # s


class TurnSlowPlanner:
  """plannerd side of the slowdown: reads FM_TurnPlanSlow and fmTurnPlan, returns an acceleration cap or None"""

  def __init__(self, dt: float):
    self.dt = dt
    self.slow = TurnSlow()
    self.enabled = False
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
    self.frame += 1
    self.cap = None
    if not self.enabled:   # reads nothing from sm while off
      self.slow = TurnSlow()
      return None
    CS = sm['carState']
    side = blinker_side(CS.leftBlinker, CS.rightBlinker)
    kind, plan_side, dist, angle, source = "", "", -1.0, 0.0, ""
    if sm.seen['fmTurnPlan'] and sm.alive['fmTurnPlan']:
      age = time.monotonic() - sm.recv_time['fmTurnPlan']
      tp = sm['fmTurnPlan']
      if age <= PLAN_MAX_AGE:
        kind = str(tp.kind)
        plan_side = "left" if tp.side < 0 else ("right" if tp.side > 0 else "")
        dist = float(tp.distance) - CS.vEgo * max(age, 0.0) if tp.distance >= 0 else -1.0
        angle, source = float(tp.angle), str(tp.source)
    gas = CS.gasPressed or sm['carControl'].cruiseControl.override
    self.cap = self.slow.update(kind, plan_side, dist, angle, side, CS.vEgo, a_prev, gas, sm['carControl'].longActive,
                                self.dt, source)
    return self.cap
