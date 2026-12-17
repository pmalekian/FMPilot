#!/usr/bin/env python3
"""FM Pilot: the comma follows the truck's Rivian navigation itself (no phone needed once signed in).

Keeps Rivian's subscription web socket (graphql-transport-ws, ParallaxMessages, topic trip_info) open and writes the
next named stop with Rivian's route to it into NavDestination ({latitude, longitude, route, source: "rivian"}), which
navd follows (route_vias.py). Clears NavDestination when Rivian navigation ends, only if it came from here. Writes again
when the stop changes, when Rivian reroutes (over 150 m off the last route written), and after going onroad again if
the offroad transition cleared it mid-trip.

Sign-in: the comma shows a QR code that opens a sign-in page it serves itself (signin_server.py; any phone's browser,
no app), or the FM Pilot app sends the session token and vehicle id through comma connect (athena fmSetRivianSession,
not logged). Only the token is kept, in SESSION_PATH (0600), outside Params, so it is never in a log, a Sunnylink
settings read or a backup.

Runs while FM_RivianNav is on (Sunnylink > Developer > Navigation, off by default). Status: FM_RivianNavStatus.
Login queries and the subscription handshake follow rivian-python-client (bretterer, MIT).
FM Pilot original (FM fm-sync/evp-rivian-route-tt bac58a7a6), ported onto AdventurePilot unchanged.
"""
import base64
import json
import os
import random
import time
import uuid

from websocket import WebSocketTimeoutException, create_connection

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.fm_rivian_nav import rivian_trip
from openpilot.common.hardware import PC

WS_URL = "wss://api.rivian.com/gql-consumer-subscriptions/graphql"
CLIENT_NAME = "com.rivian.ios.consumer-apollo-ios"
USER_AGENT = "RivianApp/707 CFNetwork/1237 Darwin/20.4.0"
TRIP_INFO = "navigation.navigation_service.trip_info"
SUB = "subscription ParallaxMessages($vehicleId: String!, $rvms: [String!]) { parallaxMessages(vehicleId: $vehicleId, rvms: $rvms) { payload timestamp rvm } }"
SESSION_PATH = os.path.expanduser("~/.comma/fm_rivian_session.json") if PC else "/data/fm/rivian_session.json"
PING_S = 30
REROUTE_M = 150.0


class AuthError(Exception):
  pass


def load_session() -> dict | None:
  try:
    with open(SESSION_PATH) as f:
      s = json.load(f)
    return s if s.get("user") and s.get("vehicle") else None
  except (OSError, ValueError):
    return None


def save_session(user: str, vehicle: str) -> None:
  os.makedirs(os.path.dirname(SESSION_PATH), exist_ok=True)
  tmp = SESSION_PATH + ".tmp"
  fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
  with os.fdopen(fd, "w") as f:
    json.dump({"user": user, "vehicle": vehicle}, f)
  os.replace(tmp, SESSION_PATH)


def clear_session() -> None:
  try:
    os.remove(SESSION_PATH)
  except FileNotFoundError:
    pass


def session_mtime() -> float:
  try:
    return os.path.getmtime(SESSION_PATH)
  except OSError:
    return 0.0


class RivianNav:
  """What to write to NavDestination for each trip_info (no I/O besides Params, for tests)."""

  def __init__(self, params):
    self.params = params
    self.last_stop: rivian_trip.Stop | None = None
    self.last_route = ""
    self.navigating = False
    self.status = ""

  def set_status(self, s: str) -> None:
    if s != self.status:
      self.status = s
      self.params.put("FM_RivianNavStatus", time.strftime("%H:%M ") + s)

  def ours(self) -> bool:
    d = self.params.get("NavDestination")
    return isinstance(d, dict) and d.get("source") == "rivian"

  def on_trip(self, payload: bytes) -> None:
    try:
      found = rivian_trip.stops(payload)
    except ValueError as e:
      self.set_status(f"Couldn't read the truck's route ({e})")
      return
    if not found:
      self.navigating = False
      if payload:
        self.set_status("Navigating, but no named stop to send")
        return
      if self.last_stop is not None and self.ours():
        self.params.remove("NavDestination")
      self.last_stop, self.last_route = None, ""
      self.set_status("Connected. No navigation on the truck")
      return
    self.navigating = True
    nxt = found[0]
    try:
      route = rivian_trip.route_to_first_stop(payload, nxt)
    except ValueError:
      route = ""
    missing = self.params.get("NavDestination") is None
    rerouted = bool(route) and rivian_trip.route_changed(self.last_route, route, REROUTE_M)
    if nxt.same(self.last_stop) and not rerouted and not missing:
      return
    self.write(nxt, route)
    what = nxt.name + (f" (stop 1 of {len(found)})" if len(found) > 1 else "")
    self.set_status(f"Navigating to {what}" + (" with Rivian's route" if route else ""))

  def write(self, stop: rivian_trip.Stop, route: str) -> None:
    dest = {"latitude": stop.lat, "longitude": stop.lon, "source": "rivian", "name": stop.name}
    if route:
      dest["route"] = route
    self.params.put("NavDestination", dest)
    self.last_stop, self.last_route = stop, route
    cloudlog.warning(f"fm_rivian_navd: destination set, {len(route)} chars of route")

  def reassert(self) -> None:
    """NavDestination is cleared on the offroad transition; a trip still going gets it back once onroad."""
    if self.navigating and self.last_stop is not None and self.params.get("NavDestination") is None:
      self.write(self.last_stop, self.last_route)


def run_socket(session: dict, nav: RivianNav, params, should_stop) -> None:
  """One connection: subscribe and handle messages until it ends (raises) or should_stop()."""
  ws = create_connection(WS_URL, timeout=15, subprotocols=["graphql-transport-ws"], header=[f"User-Agent: {USER_AGENT}"])
  try:
    ws.send(json.dumps({"type": "connection_init", "payload": {
      "client-name": CLIENT_NAME, "client-version": "1.13.0-1494", "dc-cid": f"m-ios-{uuid.uuid4()}", "u-sess": session["user"]}}))
    sub_id = str(uuid.uuid4())
    ws.settimeout(5)
    last_ping = time.monotonic()
    # IsOnroad is not a param on the AdventurePilot line (it raised UnknownKeyName here and ended every connection): IsOffroad is
    was_onroad = not params.get_bool("IsOffroad")
    while not should_stop():
      try:
        raw = ws.recv()
      except WebSocketTimeoutException:
        raw = None
      now = time.monotonic()
      if now - last_ping > PING_S:
        ws.ping()
        last_ping = now
      onroad = not params.get_bool("IsOffroad")
      if onroad and not was_onroad:
        nav.reassert()
      was_onroad = onroad
      if not raw:
        continue
      m = json.loads(raw)
      t = m.get("type")
      if t == "connection_ack":
        ws.send(json.dumps({"id": sub_id, "type": "subscribe", "payload": {
          "operationName": "ParallaxMessages", "query": SUB, "variables": {"vehicleId": session["vehicle"], "rvms": [TRIP_INFO]}}}))
        nav.set_status("Connected. Waiting for navigation on the truck")
      elif t == "ping":
        ws.send(json.dumps({"type": "pong"}))
      elif t == "next":
        p = m.get("payload") or {}
        if p.get("errors"):
          raise_error(p["errors"])
        msg = (p.get("data") or {}).get("parallaxMessages") or {}
        if msg.get("rvm") == TRIP_INFO:
          b64 = msg.get("payload") or ""
          nav.on_trip(base64.b64decode(b64) if b64 else b"")
      elif t == "error":
        raise_error(m.get("payload"))
      elif t == "complete":
        raise ConnectionError("Rivian ended the subscription")
  finally:
    ws.close()


def raise_error(errs) -> None:
  text = json.dumps(errs)
  if "UNAUTHENTICATED" in text or "nauthorized" in text:
    raise AuthError(text[:200])
  raise ConnectionError(f"subscription error: {text[:200]}")


def main() -> None:
  params = Params()
  nav = RivianNav(params)
  backoff = 5.0
  while True:
    session = load_session()
    if session is None:
      nav.set_status("Not signed in: tap Rivian Sign-In (here or in the comma's Settings) and scan the code on the comma")
      time.sleep(10)
      continue
    if not params.get_bool("NavigationEnabled"):
      nav.set_status("Turn on Navigation (Alpha) too, or the comma won't route")
    mtime = session_mtime()
    started = time.monotonic()
    try:
      run_socket(session, nav, params, lambda m=mtime: session_mtime() != m)
      backoff = 5.0  # a new sign-in arrived: connect with it at once
    except AuthError:
      nav.set_status("Rivian sign-in expired: tap Rivian Sign-In and scan the code on the comma again")
      cloudlog.warning("fm_rivian_navd: session refused")
      while session_mtime() == mtime:
        time.sleep(5)
    except Exception as e:  # network, Rivian, anything: retry with backoff
      if time.monotonic() - started > 60:
        backoff = 5.0
      nav.set_status(f"Reconnecting in {backoff:.0f} s ({type(e).__name__})")
      cloudlog.warning(f"fm_rivian_navd: connection ended: {type(e).__name__}: {str(e)[:200]}")
      time.sleep(backoff * random.uniform(0.8, 1.2))
      backoff = min(backoff * 2, 300.0)


if __name__ == "__main__":
  main()
