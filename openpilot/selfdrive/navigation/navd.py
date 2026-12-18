#!/usr/bin/env python3
import os

import numpy as np
import requests

import openpilot.cereal.messaging as messaging
from openpilot.common.api import API_HOST, Api
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.navigation.helpers import latest_gps_source
from openpilot.selfdrive.navigation.route import along_path, local_meters
from openpilot.selfdrive.navigation.route_vias import DETOUR_TRIES, REFRESH_M, RivianRoute, detour_vias, mapbox_query
from openpilot.sunnypilot.selfdrive.controls.lib.fm_junction import maneuvers_from_steps

REROUTE_DISTANCE = 25
MANEUVER_TRANSITION_THRESHOLD = 10
REROUTE_COUNTER_MIN = 3
ROUTE_RESEND_PERIOD = 10  # updates (seconds); a restarted mapsd gets the route within this
RECOMPUTE_HOLD = 10  # updates (seconds) between route requests


# Mapbox's lane arrows ("slight right", "sharp left", "uturn"...) as navInstruction's Direction
def lane_direction(text: str) -> str:
  if 'straight' in text:
    return 'straight'
  for side in ('left', 'right'):
    if side in text:
      return 'slight' + side.capitalize() if 'slight' in text else side
  return 'none'


def banner_lanes(banner) -> list[dict]:
  """The lanes in a Mapbox banner's sub-banner, leftmost first; empty where Mapbox has no lane data.
  A lane is 'active' when it can be used for the maneuver."""
  sub = banner.get('sub') or {}
  lanes = []
  for component in sub.get('components') or []:
    if component.get('type') != 'lane':
      continue
    lane = {
      'directions': [lane_direction(d) for d in component.get('directions') or []],
      'active': bool(component.get('active', False)),
    }
    if component.get('active_direction'):
      lane['activeDirection'] = lane_direction(component['active_direction'])
    lanes.append(lane)
  return lanes


def set_banner(instruction, banners, distance_to_maneuver):
  """Fill the banner fields from the banner to show now: the last one still ahead of the ego, else the first."""
  if not banners:
    return
  banner = next((b for b in reversed(banners) if distance_to_maneuver < b['distanceAlongGeometry']), banners[0])
  instruction.showFull = distance_to_maneuver < banner['distanceAlongGeometry']
  primary = banner['primary']
  instruction.maneuverPrimaryText = primary.get('text') or ''
  instruction.maneuverType = primary.get('type') or ''
  instruction.maneuverModifier = primary.get('modifier') or ''
  if banner.get('secondary') is not None:
    instruction.maneuverSecondaryText = banner['secondary']['text']
  instruction.lanes = banner_lanes(banner)


class RouteEngine:
  def __init__(self, sm, pm, params=None):
    self.sm = sm
    self.pm = pm
    self.params = params if params is not None else Params()

    self.last_position = None  # (longitude, latitude)
    self.last_bearing = None

    self.nav_destination = None
    self.nav_route_text = None  # FM: the planned route sent with the destination (FM Pilot app, Rivian), if any
    self.rivian_route = None
    self.via_failed = None  # route text whose via request Mapbox refused; plain routing for it
    self.via_progress = None  # progress along the planned route at the last via request
    self.step_idx = None
    self.route = None
    self.route_geometry = None  # an (n, 2) array of (longitude, latitude) per step

    self.recompute_hold = 0
    self.reroute_counter = 0
    self.route_changed = False

    self.mapbox_token = os.environ.get("MAPBOX_TOKEN")
    self.api = Api(self.params.get("DongleId")) if self.mapbox_token is None else None
    self.mapbox_host = "https://api.mapbox.com" if self.mapbox_token is not None else API_HOST.rstrip('/') + '/v1/nav'

  def update(self):
    self.sm.update(0)

    source = latest_gps_source(self.sm)
    if source is not None:
      gps = self.sm[source]
      self.last_position, self.last_bearing = (gps.longitude, gps.latitude), gps.bearingDeg
    route = self.route
    try:
      self.recompute_route(gps_ok=source is not None)
      self.send_instruction()
    except Exception:
      cloudlog.exception("navd.failed_to_compute")
    # mapsd dedupes repeats, so a periodic resend is how a restarted mapsd gets the route
    if self.route is not route or self.sm.frame % ROUTE_RESEND_PERIOD == 0:
      self.send_route()

  def recompute_route(self, gps_ok: bool):
    if self.last_position is None:
      return

    destination = self.params.get("NavDestination")
    if destination is None:
      self.clear_route()
      self.recompute_hold = 0
      return
    new_destination = (destination['longitude'], destination['latitude'])
    route_text = destination.get('route') or None
    if route_text != self.nav_route_text:
      self.set_rivian_route(route_text)
    elif self.rivian_route is not None and self.via_progress is not None and self.step_idx is not None and gps_ok:
      # the vias cover the next stretch only: ask again as the truck gets through it
      if self.rivian_route.progress(self.last_position)[0] - self.via_progress > REFRESH_M:
        self.via_progress = None
        self.route_changed = True

    # Don't recompute when GPS drifts in tunnels
    if not gps_ok and self.step_idx is not None:
      return

    self.recompute_hold -= 1
    if (self.should_recompute() or new_destination != self.nav_destination or self.route_changed) and self.recompute_hold <= 0:
      self.route_changed = False
      self.recompute_hold = RECOMPUTE_HOLD
      self.calculate_route(new_destination)
      self.reroute_counter = 0

  def set_rivian_route(self, route_text):
    """FM: a new planned route came with the destination; the next route request goes through it."""
    self.nav_route_text = route_text
    self.rivian_route = None
    self.via_progress = None
    self.route_changed = True
    self.recompute_hold = 0
    if route_text:
      try:
        self.rivian_route = RivianRoute(route_text)
        cloudlog.warning(f"navd: following a planned route, {self.rivian_route.length:.0f} m")
      except (ValueError, IndexError):
        cloudlog.exception("navd: unreadable planned route; plain routing")

  def calculate_route(self, destination):
    assert self.last_position is not None
    cloudlog.warning(f"Calculating route {self.last_position} -> {destination}")
    self.nav_destination = destination

    lang = self.params.get('LanguageSetting')
    if lang is not None:
      lang = lang.replace('main_', '')

    token = self.mapbox_token
    if self.api is not None:
      token = self.api.get_token()

    params = {
      'access_token': token,
      'geometries': 'geojson',
      'overview': 'full',
      'steps': 'true',
      'banner_instructions': 'true',
      'alternatives': 'false',
      'language': lang,
    }
    if self.last_bearing is not None:
      params['bearings'] = f"{(self.last_bearing + 360) % 360:.0f},90;"

    coords_str = ';'.join(f'{lon},{lat}' for lon, lat in (self.last_position, destination))
    url = self.mapbox_host + '/directions/v5/mapbox/driving-traffic/' + coords_str

    # FM: through the planned route's vias when there is one; if Mapbox refuses, plain routing as before
    vias = []
    if self.rivian_route is not None and self.via_failed != self.nav_route_text:
      vias, progress = self.rivian_route.vias_ahead(self.last_position)
      self.via_progress = progress if vias else None
    for attempt in range(DETOUR_TRIES):
      if not vias:
        break
      via_path, extra = mapbox_query(self.last_position, self.last_bearing, vias, destination)
      try:
        resp = requests.get(self.mapbox_host + '/directions/v5/mapbox/driving-traffic/' + via_path, params={**params, **extra}, timeout=10)
        r = resp.json() if resp.status_code == 200 else {}
        if r.get('routes') and len(r['routes'][0]['legs']) == 1:
          steps = r['routes'][0]['legs'][0]['steps']
          # FM: a via snapped to a parallel road sends Mapbox off Rivian's route and back: drop it and ask again
          kept = detour_vias(self.rivian_route, steps, vias) if attempt < DETOUR_TRIES - 1 else vias
          if kept is not vias and len(kept) < len(vias):
            cloudlog.warning(f"navd: route left the planned route; dropping {len(vias) - len(kept)} of {len(vias)} vias")
            vias = kept
            if vias:
              continue
            break  # no vias left: plain routing below
          self.set_route(steps)
          cloudlog.warning(f"navd: route through {len(vias)} vias of the planned route")
          return
        cloudlog.event("navd: via route refused; plain routing", status_code=resp.status_code, text=resp.text[:300], error=True)
        if 400 <= resp.status_code < 500 or resp.status_code == 200:
          self.via_failed = self.nav_route_text  # Mapbox won't take this request: don't ask again for this route
      except (requests.exceptions.RequestException, ValueError):
        cloudlog.exception("navd: via route failed; plain routing")
      break

    try:
      resp = requests.get(url, params=params, timeout=10)
      if resp.status_code != 200:
        cloudlog.event("API request failed", status_code=resp.status_code, text=resp.text, error=True)
      resp.raise_for_status()

      r = resp.json()
      if len(r['routes']):
        self.set_route(r['routes'][0]['legs'][0]['steps'])
      else:
        cloudlog.warning("Got empty route response")
        self.clear_route()

    except requests.exceptions.RequestException:
      cloudlog.exception("failed to get route")
      self.clear_route()

  def set_route(self, steps):
    self.route = steps
    self.route_geometry = [np.array(step['geometry']['coordinates'], dtype=np.float64).reshape((-1, 2)) for step in self.route]
    self.step_idx = 0
    self.write_maneuvers(steps)

  def write_maneuvers(self, steps):
    """FM Junction Geometry (FM_TurnJunction): the route's Mapbox maneuvers (headings, lanes, junction legs, signals,
    road classes, shape after each) for fm_turnd. Once per route; nothing here changes the route."""
    try:
      if steps is not None and self.params.get_bool("FM_TurnJunction"):
        self.params.put("FM_NavManeuvers", maneuvers_from_steps(steps))
      elif steps is None:
        self.params.remove("FM_NavManeuvers")
    except Exception:
      cloudlog.exception("navd: FM_NavManeuvers")

  def send_instruction(self):
    msg = messaging.new_message('navInstruction', valid=True)

    if self.step_idx is None:
      msg.valid = False
      self.pm.send('navInstruction', msg)
      return

    assert self.route is not None and self.route_geometry is not None and self.last_position is not None
    step = self.route[self.step_idx]
    along_geometry, _ = along_path(self.route_geometry[self.step_idx], self.last_position)
    distance_to_maneuver_along_geometry = step['distance'] - along_geometry

    # Banner instructions are for the following maneuver step, don't use empty last step
    banner_step = step
    if not len(banner_step['bannerInstructions']) and self.step_idx == len(self.route) - 1:
      banner_step = self.route[max(self.step_idx - 1, 0)]

    # Current instruction
    msg.navInstruction.maneuverDistance = distance_to_maneuver_along_geometry
    set_banner(msg.navInstruction, banner_step['bannerInstructions'], distance_to_maneuver_along_geometry)

    # Total remaining distance and time: the rest of this step, then every step after it
    remaining = 1.0 - along_geometry / max(step['distance'], 1)
    future = self.route[self.step_idx + 1:]
    msg.navInstruction.distanceRemaining = step['distance'] * remaining + sum(s['distance'] for s in future)
    msg.navInstruction.timeRemaining = step['duration'] * remaining + sum(s['duration'] for s in future)

    self.pm.send('navInstruction', msg)

    # Transition to next route segment
    if distance_to_maneuver_along_geometry < -MANEUVER_TRANSITION_THRESHOLD:
      if self.step_idx + 1 < len(self.route):
        self.step_idx += 1
        self.recompute_hold = 0
      else:
        cloudlog.warning("Destination reached")

        # Clear route if driving away from destination
        if np.linalg.norm(local_meters(self.last_position, self.nav_destination)) > REROUTE_DISTANCE:
          self.params.remove("NavDestination")
          self.clear_route()

  def send_route(self):
    coords = np.concatenate(self.route_geometry) if self.route_geometry is not None else np.empty((0, 2))
    msg = messaging.new_message('navRoute', valid=True)
    msg.navRoute.coordinates = [{'longitude': lon, 'latitude': lat} for lon, lat in coords.tolist()]
    self.pm.send('navRoute', msg)

  def clear_route(self):
    if self.route is not None:
      self.write_maneuvers(None)
    self.route = None
    self.route_geometry = None
    self.step_idx = None
    self.nav_destination = None

  def should_recompute(self):
    if self.step_idx is None:
      return True

    assert self.route is not None and self.route_geometry is not None and self.last_position is not None
    # Don't recompute in last segment, assume destination is reached
    if self.step_idx == len(self.route) - 1:
      return False

    # TODO: Check for going wrong way in segment
    if along_path(self.route_geometry[self.step_idx], self.last_position)[1] > REROUTE_DISTANCE:
      self.reroute_counter += 1
    else:
      self.reroute_counter = 0
    return self.reroute_counter > REROUTE_COUNTER_MIN


def main():
  pm = messaging.PubMaster(['navInstruction', 'navRoute'])
  sm = messaging.SubMaster(['gpsLocation', 'gpsLocationExternal'])

  rk = Ratekeeper(1.0)
  route_engine = RouteEngine(sm, pm)
  while True:
    route_engine.update()
    rk.keep_time()


if __name__ == "__main__":
  main()
