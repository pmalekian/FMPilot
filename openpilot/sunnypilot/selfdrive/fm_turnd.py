#!/usr/bin/env python3
"""FM Pilot Turn Plan daemon (FM_TurnPlan, off by default): publishes fmTurnPlan at 5 Hz.

Matches the truck to mapd's offline OSM map (fm_osm_map.py), reads the navigation's next maneuver when a route is
active (navInstruction), and with a blinker on decides what that blinker means (fm_turn_plan.decide). It also runs the
turn desire gate and the slowdown in shadow, so a drive with only FM_TurnPlan on records what FM_TurnPlanDesire and
FM_TurnPlanSlow (in the FM_TurnPlanSlowBlinker mode set) would have done. Map areas load on a background thread;
nothing here changes how the truck drives (modeld and plannerd read fmTurnPlan, each behind its own toggle).

Started by the manager only while FM_TurnPlan is on (process_config.fm_turn_plan); with it off nothing here runs.
FM Pilot original (FM c6f282951: f9a8e9264d, 3e979d5201, bb4f3d01f3, dc10a1de3a), ported onto AdventurePilot: AP's mapd (v1.12.0,
same offline tiles under Paths.mapd_root()/offline) and comma's navd (navInstruction) are the same as FM's.
"""
import math
import os
import threading
import time
from collections import deque

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib import fm_junction as FJ
from openpilot.sunnypilot.selfdrive.controls.lib import fm_junction_turn as JT
from openpilot.sunnypilot.selfdrive.controls.lib import fm_turn_plan as TP
from openpilot.sunnypilot.selfdrive.controls.lib.fm_osm_map import OsmMap

RATE = 5.0
GPS_MAX_AGE = 2.0
NAV_MAX_AGE = 3.0
HEADING_BACK_M = 15.0
JUNCTION_MAX_AGE = 1.0  # s: the last loop's junction (Turn Slow by Corner Shape)
KIND = {TP.NONE: "none", TP.TURN: "turn", TP.LANE_CHANGE: "laneChange", TP.UNKNOWN: "unknown"}
SIDE = {"left": -1, "right": 1, "": 0}


def _dm(a, b) -> float:
  return math.hypot((b[0] - a[0]) * 111320.0, (b[1] - a[1]) * 111320.0 * math.cos(math.radians(a[0])))


def _brg(a, b) -> float:
  return math.degrees(math.atan2((b[1] - a[1]) * math.cos(math.radians(a[0])), b[0] - a[0])) % 360


class Heading:
  """direction of travel from recent GPS positions (GPS bearing is noise when slow or stopped)"""

  def __init__(self):
    self.pts: deque = deque(maxlen=200)
    self.value: float | None = None

  def update(self, lat: float, lon: float, bearing: float, speed: float) -> float | None:
    p = (lat, lon)
    if not self.pts or _dm(self.pts[-1], p) > 0.5:
      self.pts.append(p)
    for q in reversed(self.pts):
      if _dm(q, p) >= HEADING_BACK_M:
        self.value = _brg(q, p)
        return self.value
    if speed > 2.0:
      self.value = bearing
    return self.value


class Loader(threading.Thread):
  def __init__(self, osm: OsmMap):
    super().__init__(daemon=True)
    self.osm, self.want, self.busy = osm, None, False
    self.ev = threading.Event()

  def request(self, lat: float, lon: float) -> None:
    if self.osm.pending(lat, lon):
      self.want = (lat, lon)
      self.ev.set()

  def run(self) -> None:
    while True:
      self.ev.wait()
      self.ev.clear()
      if self.want is None:
        continue
      self.busy = True
      try:
        self.osm.ensure(*self.want)
      except Exception:
        cloudlog.exception("fm_turnd: map load failed")
      self.busy = False


def nav_from(sm, v_ego: float) -> dict | None:
  if not (sm.seen['navInstruction'] and sm.valid['navInstruction']):
    return None
  age = time.monotonic() - sm.recv_time['navInstruction']
  if age > NAV_MAX_AGE:
    return None
  n = sm['navInstruction']
  if n.maneuverDistance <= 0:
    return None
  return {"distance": max(0.0, float(n.maneuverDistance) - v_ego * age),  # moved on by what was driven since
          "type": str(n.maneuverType), "modifier": str(n.maneuverModifier)}


class SlowGeometry:
  """Turn Slow by Corner Shape (FM_TurnPlanSlowGeometry, off by default; fm_turn_plan.geometry_turn_speed): the turn
  speed Junction Turn can steer the next junction at, from the junction this daemon described on its last loop (it is
  worked out after the slowdown each loop) and Junction Turn's two settings. Computed with the setting off too."""

  def __init__(self, params):
    self.params = params
    self.on = False
    self.a_lat, self.radius_scale = JT.A_LAT_CAP, 1.0
    self.junction: tuple[bool, int, float, float, float] | None = None  # (usable, side, distance m, radius m, time s)

  def refresh(self) -> None:  # once a second
    try:
      self.on = bool(self.params.get_bool(TP.GEO_PARAM))
      self.a_lat = JT.a_lat_cap_from_param(self.params.get(JT.PARAM_A_LAT, return_default=True))
      self.radius_scale = JT.share_from_percent(self.params.get(JT.PARAM_RADIUS_SCALE, return_default=True),
                                                JT.RADIUS_SCALE_MIN, JT.RADIUS_SCALE_MAX, JT.RADIUS_SCALE_DEFAULT)
    except Exception:
      self.on, self.a_lat, self.radius_scale = False, JT.A_LAT_CAP, 1.0

  def remember(self, junction, now: float) -> None:
    """this loop's fmTurnPlan.junction (None: not described), for the next loop"""
    self.junction = None
    if junction is not None:
      self.junction = (bool(junction.valid and junction.pathValid), FJ.side_of(junction.turnAngle),
                       float(junction.distance), float(junction.pathRadius), now)

  def target(self, t_side: str, t_distance: float, v_ego: float, now: float) -> float:
    """m/s for the turn Turn Slow slows for, or 0.0: no usable junction for it"""
    if self.junction is None or not 0.0 <= now - self.junction[4] < JUNCTION_MAX_AGE:
      return 0.0
    ok, j_side, j_dist, radius, t = self.junction
    j_dist -= max(v_ego, 0.0) * (now - t)  # moved on by what was driven since
    return TP.geometry_turn_speed(ok, j_side, j_dist, radius, t_side, t_distance, self.a_lat, self.radius_scale)


def car_geometry(params: Params) -> tuple[float, float]:
  """(wheelbase, steer ratio) from CarParams; the R1S defaults when it can't be read"""
  try:
    from openpilot.cereal import car
    cp = messaging.log_from_bytes(params.get("CarParams"), car.CarParams)
    if cp.wheelbase > 1.0 and cp.steerRatio > 1.0:
      return float(cp.wheelbase), float(cp.steerRatio)
  except Exception:
    pass
  return FJ.DEFAULT_WHEELBASE, FJ.DEFAULT_STEER_RATIO


class _Plain:
  """writes into a capnp builder, turning numpy scalars into plain Python values (capnp rejects numpy types:
  Dec 18 drive, 5483 frames lost at outDivided on divided roads)"""

  def __init__(self, builder):
    object.__setattr__(self, "_b", builder)

  def __setattr__(self, name, value):
    if hasattr(value, "item") and not isinstance(value, (str, bytes)):
      value = value.item()
    setattr(self._b, name, value)

  def __getattr__(self, name):
    return getattr(self._b, name)


class JunctionLog:
  """FM Junction Geometry (FM_TurnJunction): fills fmTurnPlan.junction. Logging only."""

  def __init__(self, params: Params):
    self.params = params
    self.enabled = False
    self.data = None
    self.wheelbase, self.steer_ratio = car_geometry(params)
    self.track = FJ.TurnTrack()

  def refresh(self) -> None:  # once a second
    self.enabled = self.params.get_bool("FM_TurnJunction")
    if self.enabled:
      try:
        self.data = self.params.get("FM_NavManeuvers")
      except Exception:
        self.data = None

  def update(self, sm, graph, look, side: int, lat: float, lon: float, heading: float | None, v: float,
             dt: float, out, blinker_osm: bool = False) -> None:
    """blinker_osm: Turn Plan made the blinker an OSM turn (the route's next turn is the other way or beyond 200 m):
    the blinker wins here too, so the junction is OSM's road on the blinker side, not the route's next turn (Dec 20
    000001b5 --24 +51: off the route, right blinker for Gatewood, Turn Plan said "turn right, osm, 30 m" while the
    junction stayed on the route's left 336 m ahead; it came 9 m out, the truck already ~35 deg into the turn)"""
    j = FJ.Junction()
    rl = FJ.rivian_lanes(sm['fmCarState'] if sm.seen['fmCarState'] and sm.valid['fmCarState'] else None)
    nav = None
    if sm.seen['navInstruction'] and sm.valid['navInstruction'] and \
       time.monotonic() - sm.recv_time['navInstruction'] < NAV_MAX_AGE:
      nav = FJ.next_maneuver(self.data, float(sm['navInstruction'].distanceRemaining))
    if blinker_osm and look is not None and side != 0:
      j = FJ.describe_osm(look, side, graph.junction_info, self.wheelbase, self.steer_ratio, rl.width)
    elif nav is not None:
      idx, dist = nav
      m = self.data["m"][idx]
      dist = max(0.0, dist - v * (time.monotonic() - sm.recv_time['navInstruction']))
      info = graph.junction_info(m["lat"], m["lon"], m["bin"], m["bout"]) if graph.n else None
      j = FJ.describe_nav(self.data, idx, dist, info, self.wheelbase, self.steer_ratio, rl.width)
    elif look is not None and side != 0:
      j = FJ.describe_osm(look, side, graph.junction_info, self.wheelbase, self.steer_ratio, rl.width)
    self.track.arm(j, heading)
    yaw = None
    dm = sm['deviceMotion']
    if sm.seen['deviceMotion'] and dm.angularVelocityDevice.valid:
      yaw = float(dm.angularVelocityDevice.z)  # rad/s, + right (checked against GPS course on a Dec 16 drive)
    psi, y_e, k_geo = self.track.update(lat, lon, yaw, v, dt)
    jo = _Plain(out.init('junction'))
    jo.valid, jo.source, jo.distance = j.valid, j.source, j.distance
    jo.latitude, jo.longitude = j.lat, j.lon
    jo.bearingIn, jo.bearingOut, jo.turnAngle = j.bearing_in, j.bearing_out, j.turn_angle
    jo.maneuverType, jo.maneuverModifier, jo.ramp, jo.fork = j.mtype, j.modifier, j.ramp, j.fork
    jo.legs = max(0, min(255, j.legs))
    jo.signal, jo.stopSign, jo.yieldSign = j.signal, j.stop, j.yield_sign
    jo.roadClassIn, jo.roadClassOut = j.road_class_in, j.road_class_out
    jo.lanesApproach = max(0, min(255, j.lanes_approach))
    jo.laneTarget = max(-1, min(127, j.lane_target))
    jo.lanesValid, jo.lanesActive = j.lanes_valid, j.lanes_active
    jo.outLanes = max(0, min(255, j.out_lanes))
    jo.outOneWay, jo.outDivided, jo.outMedian = j.out_one_way, j.out_divided, j.out_median
    jo.laneWidth, jo.landingLane = j.lane_width, max(-1, min(127, j.landing_lane))
    jo.crossWidth, jo.curbRadius = j.cross_width, j.curb_radius
    p = j.path
    jo.pathValid, jo.pathRadius, jo.pathLimit = p.valid, p.radius, p.limit
    jo.turnInX, jo.arcStartX = p.turn_in_x, p.arc_start_x
    jo.turnInDistance = j.distance + p.turn_in_x if p.valid else -1.0
    jo.vTurn, jo.swAnglePeak = p.v_turn, p.sw_angle
    jo.laneOffsetIn, jo.laneOffsetOut = p.y_in, p.y_out
    jo.nextDistance, jo.nextAngle, jo.nextType, jo.nextModifier = j.next_distance, j.next_angle, j.next_type, j.next_modifier
    jo.outHeadingChange, jo.outCurvature, jo.outVCurve = j.out_heading_change, j.out_curvature, j.out_v_curve
    jo.osmMatched = j.osm_matched
    jo.tracking = self.track.active
    jo.psiToGo, jo.yToGo, jo.kappaGeo = psi, y_e, k_geo
    jo.kappaMeasured = yaw / v if yaw is not None and v > 1.0 else 0.0
    jo.outLanesMapbox = max(0, min(255, j.out_lanes_mapbox))
    jo.prevIntersection = j.prev_gap
    jo.laneWidthMeasured = j.lane_width_measured
    jo.egoFromLeft, jo.egoFromRight = rl.from_left, rl.from_right
    jo.inTargetLane = FJ.in_target_lane(j, rl)
    jo.laneSource, jo.laneArrows, jo.osmFull = j.lane_source, j.lane_arrows[:120], j.osm_full
    jo.stopAllWay, jo.crosswalkIn, jo.crosswalkOut = j.stop_all, j.crosswalk_in, j.crosswalk_out
    jo.turnRestricted, jo.outUnmarked, jo.outParking = j.restricted, j.out_unmarked, j.out_parking
    jo.osmClassIn, jo.osmClassOut = j.osm_class_in, j.osm_class_out


def main():
  try:
    os.nice(10)  # below the driving processes; the map build is the heavy part
  except OSError:
    pass
  sm = messaging.SubMaster(['carState', 'carControl', 'gpsLocation', 'gpsLocationExternal', 'navInstruction',
                            'deviceMotion', 'fmCarState'])
  pm = messaging.PubMaster(['fmTurnPlan'])
  osm = OsmMap()
  loader = Loader(osm)
  loader.start()
  heading = Heading()
  gate, slow = TP.DesireGate(), TP.TurnSlow()
  params = Params()
  jlog = JunctionLog(params)
  slow_geo = SlowGeometry(params)  # Turn Slow by Corner Shape (FM_TurnPlanSlowGeometry, off by default)
  require_blinker, frame = True, 0
  rk = Ratekeeper(RATE, print_delay_threshold=None)
  dt = 1.0 / RATE
  while True:
    sm.update(0)
    if frame % int(RATE) == 0:  # the shadow follows Turn Slow's mode (FM_TurnPlanSlowBlinker), read once a second
      require_blinker = TP.read_require_blinker(params)
      jlog.refresh()
      slow_geo.refresh()
    frame += 1
    msg = messaging.new_message('fmTurnPlan', valid=True)
    tp = msg.fmTurnPlan
    tp.distance, tp.navDistance = -1.0, -1.0
    now = time.monotonic()
    # the u-blox (gpsLocationExternal) when it has a fresh fix, else the other receiver; never alternating between them
    srcs = [s for s in ('gpsLocationExternal', 'gpsLocation')
            if sm.seen[s] and sm.valid[s] and sm[s].hasFix and now - sm.recv_time[s] < GPS_MAX_AGE
            and math.isfinite(sm[s].latitude) and math.isfinite(sm[s].longitude)]
    cs = sm['carState']
    side = TP.blinker_side(cs.leftBlinker, cs.rightBlinker)
    if srcs:
      g = sm[srcs[0]]
      lat, lon = g.latitude, g.longitude
      h = heading.update(lat, lon, g.bearingDeg, g.speed)
      loader.request(lat, lon)
      tp.loading = loader.busy
      tp.latitude, tp.longitude = lat, lon
      look = None
      if h is not None:
        try:
          look = osm.look_ahead(lat, lon, h)
        except Exception:
          cloudlog.exception("fm_turnd: look_ahead failed")
        tp.heading = h
      nav = nav_from(sm, cs.vEgo)
      plan = TP.decide(look, nav, side)
      tp.mapValid = look is not None
      if look is not None:
        tp.matchError = look["match_m"]
      tp.kind = KIND[plan.kind]
      tp.side = SIDE[side]
      tp.distance = plan.distance
      tp.angle = plan.angle
      tp.source = plan.source
      tp.lanes = max(0, min(255, plan.lanes))
      tp.oneWay = plan.one_way
      tp.roadName = plan.name
      tp.leftRoads = [float(r[0]) for r in plan.left]
      tp.rightRoads = [float(r[0]) for r in plan.right]
      tp.navValid = nav is not None
      tp.navSide = SIDE[plan.nav_side]
      tp.navDistance = plan.nav_distance
      tp.navAngle = plan.nav_angle
      tp.navSlight = plan.nav_slight
      on, blk = gate.update(plan.kind, side, plan.distance, plan.source, side, cs.vEgo, dt, False)
      tp.desireShadow, tp.laneChangeBlockShadow = on, blk
      t_side, t_dist, t_angle, _, _ = TP.pick_slow_turn(require_blinker)(plan.kind, side, plan.distance, plan.angle,
                                                                         plan.source, side, plan.nav_side, plan.nav_distance,
                                                                         plan.nav_angle, plan.nav_slight)
      # Turn Slow by Corner Shape: the speed Junction Turn can steer this corner at (0: no junction for this turn). Logged
      # with the setting off too; the slowdown (here in shadow, and plannerd's from this message) uses it only when on.
      geo = slow_geo.target(t_side, t_dist, cs.vEgo, now) if t_side else 0.0
      tp.slowTargetGeometry = geo
      cap = slow.update(plan.kind, side, plan.distance, plan.angle, side, cs.vEgo, cs.aEgo, cs.gasPressed,
                        sm['carControl'].longActive, dt, plan.source, False, plan.nav_side, plan.nav_distance,
                        plan.nav_angle, plan.nav_slight, require_blinker, geo if slow_geo.on else None)
      tp.slowTarget = TP.slow_target(t_angle, t_side, slow.v_geo) if t_side else 0.0  # the target actually used
      tp.slowCapShadow = cap if cap is not None else 0.0
      described = False
      if jlog.enabled:
        try:
          jlog.update(sm, osm.graph, look, SIDE[side], lat, lon, h, cs.vEgo, dt, tp,
                      blinker_osm=plan.kind == TP.TURN and plan.source == "osm")
          described = True
        except Exception:
          cloudlog.exception("fm_turnd: junction failed")
      slow_geo.remember(tp.junction if described else None, now)
    else:
      tp.kind = "none"
      slow_geo.remember(None, now)
    pm.send('fmTurnPlan', msg)
    rk.keep_time()


if __name__ == "__main__":
  main()
