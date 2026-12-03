#!/usr/bin/env python3
"""
FM Pilot map process (fm_mapd): publishes fmMap at 5 Hz, the road the truck is on and the next road leaving it toward
each side, from the OpenStreetMap road file in MAP_DIR (fm-roads.npz, built by tools/fm/fm_map_build.py).

Runs only while driving with Turn Lane Log or Keep Right on. It reads GPS, speed and yaw rate; it sends nothing to the car
and nothing to the model: Turn Lane Log and Keep Right (modeld_v2) decide what to do with its message. Small cores,
normal priority. No map file: it keeps publishing status noMap, so the log says why nothing was found.
"""
import os
import time

import openpilot.cereal.messaging as messaging
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.fm_map.core import MapAssist, State, STATUS
from openpilot.sunnypilot.fm_map.roadfile import RoadFile, RoadMap, Junction, Picks

MAP_DIR = os.environ.get("FM_MAP_DIR", "/data/media/0/fmnav")
MAP_FILE = "fm-roads.npz"
PUBLISH_PERIOD = 0.2  # s
SMALL_CORES = (0, 1, 2, 3)
MAP_RETRY_S = 30.0


def open_map(directory: str = MAP_DIR) -> RoadMap | None:
  path = os.path.join(directory, MAP_FILE)
  if not os.path.exists(path):
    return None
  try:
    return RoadMap(RoadFile(path))
  except Exception:
    cloudlog.exception(f"fm_mapd: can't read {path}")
    return None


def fill_junction(m, turns: list[Junction]) -> None:
  if not turns:
    return
  j = turns[0]
  m.valid = True
  m.distance = float(j.distance)
  m.angle = float(j.angle)
  m.name = j.name
  m.roadClass = j.road_class
  m.twoWay = j.two_way
  m.lanesOurWay = min(j.lanes_our_way, 255)
  m.lanesTotal = min(j.lanes_total, 255)
  m.count = min(len(turns), 255)


def fill_message(m, s: State, compute_ms: float) -> None:
  m.status = STATUS.index(s.status)
  m.heading = float(s.heading)
  m.gpsAccuracy = float(s.gps_accuracy)
  m.computeMs = float(compute_ms)
  p: Picks = s.left
  m.roadName = p.name
  m.roadClass = p.road_class
  m.service = p.service
  m.twoWay = p.two_way
  m.lanesOurWay = min(p.lanes_our_way, 255)
  m.lanesTotal = min(p.lanes_total, 255)
  m.turnLanesLeft = p.turn_left
  m.turnLanesRight = p.turn_right
  m.crossTrack = float(p.cross_track)
  fill_junction(m.left, s.left.streets)
  fill_junction(m.right, s.right.streets)


def main() -> None:
  try:
    os.sched_setaffinity(0, SMALL_CORES)
    os.nice(10)
  except (AttributeError, OSError):
    pass

  pm = messaging.PubMaster(["fmMap"])
  sm = messaging.SubMaster(["deviceMotion", "gpsLocationExternal", "carState"], poll="deviceMotion")
  nav = MapAssist(open_map())
  next_map_try = time.monotonic() + MAP_RETRY_S
  last_publish = 0.0
  failures = 0

  while True:
    sm.update(100)
    now = time.monotonic()
    if sm.updated["deviceMotion"]:
      w = sm["deviceMotion"].angularVelocityDevice
      nav.on_pose(sm.logMonoTime["deviceMotion"] * 1e-9, w.z)  # device frame z points down: + is a right turn
    if sm.updated["carState"]:
      nav.on_car(sm["carState"].vEgo)
    if sm.updated["gpsLocationExternal"]:
      g = sm["gpsLocationExternal"]
      if g.hasFix:
        nav.on_gps(sm.logMonoTime["gpsLocationExternal"] * 1e-9, g.longitude, g.latitude, g.speed, g.bearingDeg, g.horizontalAccuracy)

    if now - last_publish >= PUBLISH_PERIOD - 0.01:
      last_publish = now
      if nav.map is None and now > next_map_try:
        nav.map = open_map()
        next_map_try = now + MAP_RETRY_S
      t0 = time.perf_counter()
      try:
        state = nav.tick(now)
      except Exception:  # a bad road must not end the process, or take the message's rate with it
        failures += 1
        if failures <= 3:
          cloudlog.exception("fm_mapd: tick failed")
        state = State(status="noMap")
      msg = messaging.new_message("fmMap")
      msg.valid = state.status == "ok"
      fill_message(msg.fmMap, state, (time.perf_counter() - t0) * 1e3)
      pm.send("fmMap", msg)


if __name__ == "__main__":
  main()
