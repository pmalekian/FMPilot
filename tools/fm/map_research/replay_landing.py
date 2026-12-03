"""Replay Turn Landing and Keep Right (the real classes) and the map (MapAssist on fm-roads.npz) over logged drives.

Open loop: the truck's path is the logged one, so this shows when each would have started, what it would have decided
and how hard it would have pulled, not where the truck would have gone. Rivian's near lines come from canmap.npz caches
(0x2a3, the research decoder; fmCarState wasn't logged before Dec 3 afternoon).
Usage (from tools/fm, the map-lanes worktree on PYTHONPATH):
  python map_research/replay_landing.py <fm-roads.npz> [route prefixes ...]   (default: every route with a drive.npz)
"""
import glob
import math
import os
import re
import sys
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from openpilot.tools.lib.logreader import LogReader
from openpilot.sunnypilot.fm_map.core import MapAssist
from openpilot.sunnypilot.fm_map.roadfile import RoadFile, RoadMap
from openpilot.sunnypilot.modeld_v2 import fm_turn_landing as TL
from openpilot.sunnypilot.modeld_v2.fm_keep_right import KeepRight

LOGS = os.path.expanduser("~/fm-logs")
X_IDXS = None
STATE = ("idle", "armed", "watching", "aiming", "done")
REASON = ("none", "noMap", "lanes", "dualTurn", "inLane", "reached", "hands", "timeout", "speed", "yellow", "edge", "other",
          "blindSpot")


def routes(prefixes):
  by = defaultdict(list)
  for p in glob.glob(f"{LOGS}/*--*--*/rlog.zst"):
    m = re.match(r"(.+)--(\d+)$", os.path.basename(os.path.dirname(p)))
    if m and os.path.exists(os.path.join(os.path.dirname(p), "drive.npz")) and \
       (not prefixes or any(m.group(1).startswith(x) for x in prefixes)):
      by[m.group(1)].append((int(m.group(2)), p))
  return {r: [p for _, p in sorted(v)] for r, v in sorted(by.items())}


def rivian_frames(route):
  """0x2a3 (bus 4) from the canmap.npz caches, read directly (t_4_675 / d_4_675 / wall), in time order."""
  from bits import field
  ts, ds, wall = [], [], np.nan
  for log in glob.glob(f"{LOGS}/{route}--*/rlog.zst"):
    c = os.path.join(os.path.dirname(log), "canmap.npz")
    if not os.path.exists(c):
      continue
    z = np.load(c)
    if "t_4_675" not in z.files:
      continue
    ts.append(z["t_4_675"])
    ds.append(z["d_4_675"])
    if "wall" in z.files and np.isfinite(float(z["wall"])):
      wall = float(z["wall"])
  if not ts:
    return None
  width = max(d.shape[1] for d in ds)
  t = np.concatenate(ts)
  m = np.vstack([np.pad(d, ((0, 0), (0, width - d.shape[1]))) for d in ds])
  o = np.argsort(t)
  t, m = t[o], m[o]
  B = np.unpackbits(m, axis=1, bitorder="big")
  return (t, (B[:, 190] * 2 + B[:, 191]) >= 1, field(m, 117, 3), field(m, 166, 2),
          (B[:, 390] * 2 + B[:, 391]) >= 1, field(m, 269, 3), field(m, 342, 2), wall)


def clock(wall, t):
  import datetime
  if not np.isfinite(wall):
    return f"{t:.0f}"
  return (datetime.datetime.fromtimestamp(t + wall, datetime.UTC) + datetime.timedelta(hours=-6)).strftime("%m-%d %H:%M:%S")


def run(args):
  route, paths, roads_path = args
  from openpilot.cereal import log
  rf = RoadFile(roads_path)
  nav = MapAssist(RoadMap(rf))
  landing, kr = TL.TurnLanding(), KeepRight()
  riv = rivian_frames(route)
  wall = riv[7] if riv is not None else np.nan
  car = {"bsm": (False, False), "v": 0.0, "pressed": False, "lat": False, "curv": 0.0, "turn": 0, "carry": 0, "lc": False, "park": None}
  st = None
  last_tick = -1.0
  events, kr_log, prev, aims = [], [], (0, 0), []
  x_idxs = None
  for p in paths:
    try:
      msgs = list(LogReader(p))
    except Exception:
      continue
    for m in msgs:
      w = m.which()
      t = m.logMonoTime * 1e-9
      if w == "deviceMotion":
        nav.on_pose(t, m.deviceMotion.angularVelocityDevice.z)
      elif w == "gpsLocationExternal":
        g = m.gpsLocationExternal
        if g.hasFix:
          nav.on_gps(t, g.longitude, g.latitude, g.speed, g.bearingDeg, g.horizontalAccuracy)
      elif w == "carState":
        car["v"], car["pressed"] = m.carState.vEgo, m.carState.steeringPressed
        car["bsm"] = (bool(m.carState.leftBlindspot), bool(m.carState.rightBlindspot))
        nav.on_car(m.carState.vEgo)
      elif w == "carControl":
        car["lat"] = m.carControl.latActive
      elif w == "controlsState":
        car["curv"] = m.controlsState.curvature
      elif w == "modelDataV2SP":
        d = m.modelDataV2SP.laneTurnDirection
        car["turn"] = 1 if str(d) == "turnRight" else (-1 if str(d) == "turnLeft" else 0)
      elif w == "fmControls":
        ta = m.fmControls.turnAssist
        car["carry"] = int(ta.sign) if str(ta.source) == "carry" else 0
      elif w == "modelV2":
        md = m.modelV2
        if len(md.laneLines) < 4 or len(md.roadEdges) < 2 or len(md.position.x) < 33:
          continue
        if t - last_tick >= 0.2:
          st, last_tick = nav.tick(t), t
        car["lc"] = md.meta.laneChangeState != log.LaneChangeState.off
        x_idxs = np.array(md.laneLines[0].x)
        edges = np.array([list(md.roadEdges[k].y) for k in range(2)])
        estd = np.array(list(md.roadEdgeStds)[:2])
        probs = np.array(list(md.laneLineProbs)[:4])
        plan_x, plan_y = np.array(md.position.x), np.array(md.position.y)
        r = TL.Rivian()
        if riv is not None:
          k = int(np.searchsorted(riv[0], t))
          if 0 < k < len(riv[0]) and t - riv[0][k - 1] < 0.2:
            k -= 1
            r = TL.Rivian(True, riv[1][k], riv[2][k], riv[3][k], riv[4][k], riv[5][k], riv[6][k])
        sign = car["turn"] or car["carry"]
        fresh = st is not None and st.status == "ok"
        side, turn_here = (False, 0.0, 0, True, False), TL.UNKNOWN
        if fresh and sign != 0:
          picks = st.right if sign > 0 else st.left
          if picks.streets:
            j = picks.streets[0]
            side = (True, j.distance, j.lanes_our_way, j.two_way, j.service)
          turn_here = picks.turn_right if sign > 0 else picks.turn_left
        model_k = float(md.action.desiredCurvature)
        aim, wt = landing.update(True, sign, car["lc"], car["v"], car["curv"], car["lat"], car["pressed"], fresh, side,
                                 turn_here, x_idxs, edges, estd, r, model_k, car["bsm"])
        road_ok = fresh and kr.road_ok(True, st.left.two_way, st.left.road_class, st.left.lanes_total, st.left.service)
        kr.update(True, car["v"], sign != 0, car["lc"], car["lat"], car["pressed"],
                  wt > 0 or landing.state == TL.AIMING or car["bsm"][1],
                  road_ok, probs, r.any_line, x_idxs, edges, estd, plan_x, plan_y, None)
        if landing.weight > 0:
          aims.append((t, landing.delta, landing.delta * car["v"] ** 2, landing.weight, car["v"], model_k, landing.aim))
        cur = (landing.state, landing.reason)
        if cur != prev:
          name = st.left.name if st is not None else ""
          events.append((t, STATE[landing.state], REASON[landing.reason], landing.lanes, landing.target, landing.edge,
                         landing.lane, car["v"] * 2.237, sign, name, round(math.degrees(landing.turned))))
          prev = cur
        if kr.active:
          kr_log.append((t, kr.curvature, kr.offset, kr.position, car["lat"], car["v"]))
  return route, wall, events, kr_log, aims


def main():
  roads = sys.argv[1]
  rs = routes(sys.argv[2:])
  with ProcessPoolExecutor(max_workers=min(len(rs), os.cpu_count() or 4)) as pool:
    results = list(pool.map(run, [(r, p, roads) for r, p in rs.items()]))
  tot_kr, kr_all = 0.0, []
  for route, wall, events, kr_log, aims in results:
    shown = [e for e in events if e[1] in ("watching", "aiming") or e[2] in ("inLane", "reached", "dualTurn", "lanes", "noMap",
                                                                             "hands", "timeout", "edge", "yellow", "speed", "other")]
    if shown:
      print(f"\n{route}")
      for t, s, rsn, n, tgt, e, lane, mph, sign, name, turned in shown:
        print(f"  {clock(wall, t)}  {'R' if sign > 0 else 'L' if sign < 0 else '-'} {s:<9} {rsn:<9} lanes {n} want {tgt} "
              f"edge {e:4.1f} lane {lane:2d} {mph:4.0f} mph turned {turned:4d}  on {name}")
    if aims:
      a = np.array([x[1:] for x in aims])
      ep = np.split(np.arange(len(aims)), np.flatnonzero(np.diff([x[0] for x in aims]) > 0.2) + 1)
      for e in ep:
        i = e[np.argmax(np.abs(a[e, 0]))]
        print(f"    aim {clock(wall, aims[e[0]][0])}: {len(e) * 0.05:.1f} s, biggest change {a[i, 0] * 1e3:+.1f} e-3 1/m "
              f"({a[i, 1]:+.2f} m/s^2 at {a[i, 3] * 2.237:.0f} mph; model {a[i, 4] * 1e3:+.1f}, aim {a[i, 5] * 1e3:+.1f})")
    if kr_log:
      a = np.array([(c, o, pos, la, v) for _, c, o, pos, la, v in kr_log])
      tot_kr += len(a) * 0.05
      kr_all.append(a)
  if kr_all:
    a = np.concatenate(kr_all)
    pull = a[:, 0] > 1e-5
    print(f"\nKeep Right active {tot_kr / 60:.1f} min (openpilot steering {100 * a[:, 3].mean():.0f}%); pulling right "
          f"{100 * pull.mean():.0f}% of that; curvature p50/p90/max {np.percentile(a[:, 0], 50) * 1e3:.2f}/"
          f"{np.percentile(a[:, 0], 90) * 1e3:.2f}/{a[:, 0].max() * 1e3:.2f} e-3 1/m; offset p50/p90 "
          f"{np.median(a[:, 1]):+.2f}/{np.percentile(a[:, 1], 90):+.2f} m; position p10/50/90 "
          f"{np.percentile(a[:, 2], 10):.2f}/{np.median(a[:, 2]):.2f}/{np.percentile(a[:, 2], 90):.2f}")


if __name__ == "__main__":
  main()
