#!/usr/bin/env python3
"""FM Pilot turn scorecard: every turn of a drive (>= 40 deg of heading), how it was driven and who drove it.

  turn_score.py 000001a8--71897f52e2 [--ref 0000019e--fbfa8ebb72]     routes in ~/fm-logs (hash may be left out)
  options: --logs ~/fm-logs, --osm ~/fm-osm/root (street names; --osm '' for none), --json out.json, --min-deg 40

Turns come from the integrated yaw rate (deviceMotion angularVelocityDevice.z, + right): the 0.25 s mean yaw rate above
4 deg/s, runs less than 1 s apart merged, kept when the heading changes by at least --min-deg. Per turn:
  where       segment and seconds into it (from the segment's first carState), streets before -> after (FM OSM file)
  speed       entry speed, apex speed (at the peak lateral accel), minimum speed
  a_lat       peak lateral accel v * yaw (0.5 s mean), the radius there, lateral jerk p95 (d/dt of the 0.25 s mean)
  wheel       jitter (std of the 1.5-8 Hz band of carState.steeringAngleDeg, the turn +-1 s), peak wheel rate
  k@psi       curvature at 10/20/30/45/60/75 deg of heading turned (first sample reaching it), toward the turn, in
              1e-3/m: achieved (yaw / v), the model's request (modelV2.action.desiredCurvature) and the command
              (carControl.actuators.curvature)
  exit        overshoot: the largest opposite-sign achieved curvature (0.5 s mean) within 30 m after the turn (and before
              the next turn starts); flagged beyond 0.01 1/m
  who         share of the turn openpilot steered (latActive) and the driver pressed (steeringPressed), max |torque|,
              torque integral (Nm s, from 3 s before to 1 s after, while openpilot steered)
  intervention  a press episode (steeringPressed while latActive, gaps < 1 s merged, > 0.4 s) from 3 s before the turn to
              1 s after it; direction from the mean driver torque (+ left): toward the turn = tighter, away = wider
  Junction Turn  the highest carControlSP.fmJunctionTurn state from 5 s before (0 off, 1 armed, 2 active, 3 done,
              4 exit settle), its radius, and fmTurnPlan.junction.pathRadius (Junction Geometry) before the turn
  curb        inside front ultrasonics during the turn (right turns: FPS side / FPC corner; left: FDS / FDC), metres,
              decoded from the park-assist bus (src 5; 0x638 bytes 2/4/6 = FPM/FPC/FPS, 0x639 = FDS/FDC/FDM, 2 cm
              per step, 0xff nothing, 0 blocked) and checked against fmCarState.parkSensors (header line)
  landing     5 m after the turn: the truck's offset from the lane centre (+ right) and the lane width, from the comma's
              lane lines (modelV2.laneLines 1/2 at x = 0, both probabilities > 0.5) and from Rivian's camera lanes
              (fmCarState.rivianLeftOffset / rivianRightOffset, both seen; Rivian's frame sits ~0.25 m left of the comma's),
              and the comma's right road edge distance and edge-to-edge width (modelV2.roadEdges at x = 0) for unmarked
              streets; a turn mostly in reverse is marked and left out of the per-drive counts
With --ref <route> (his hand-driven lap): each turn is matched to the reference turn at the same corner (GPS mid-turn
within 35 m, same direction) and the ratios this / reference are printed (apex speed, peak a_lat, radius, and the
achieved / model / command curvature at each heading over his achieved curvature).
Per drive: interventions per openpilot turn, and per minute of openpilot steering by speed band (all press episodes).

Signs: curvature, yaw and lateral accel + right; wheel angle and driver torque + left. FM Pilot's own (Frankie Malekian,
Dec 2026); builds on corners.py / corners_summary.py / drive_review.py from the Dec 18 FM scratch folder.
"""
import argparse
import json
import math
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from latency import BANDS, DT, band_name, find_segments, zoh

PSI = (10, 20, 30, 45, 60, 75)
FEATURE_DEFAULTS = {"radius_scale": 1.0, "turn_end": 0.9, "alat_cap": 2.5, "predictive": 0.0, "delay_extra": 0.0,
                    "low_speed_geo": 0.0, "slow_by_shape": 0.0, "max_lat_accel": 3.0}
FEATURES = ("radius_scale", "turn_end", "alat_cap", "predictive", "delay_extra", "low_speed_geo", "slow_by_shape",
            "max_lat_accel")
LAG_S = 0.3   # s, plant lag used to compare requests with the reference's achieved curvature (--lag)
PARK_ADDR = {0x639: ("FDS", "FDC", "FDM"), 0x638: ("FPM", "FPC", "FPS")}
PARK_ORDER = ("FDS", "FDC", "FDM", "FPM", "FPC", "FPS")  # fmCarState.parkSensors[0:6]
PARK_BUS = 5
MATCH_M = 35.0
SETTINGS = ('FM_JunctionTurn', 'FM_JunctionTurnExit', 'FM_JunctionTurnStrength', 'FM_TurnJunction', 'FM_KeepRight',
            'FM_ParkedCarRoom', 'FM_TurnFollowPlan', 'FM_TurnNoSwingOut', 'FM_TurnQueueGuard', 'FM_AngleCrawlHold',
            'Blendful', 'LaneCenteringEnabled')


# --- math pieces ----------------------------------------------------------------------------------------------------

def decode_park(address, data):
  """The three ultrasonic distances (m) in a park-assist frame: bytes 2, 4, 6 (zero-based), 2 cm per step.
  0xff = nothing in range (inf), 0 = blocked / faulted (nan). Returns {name: metres} or {} for other frames."""
  names = PARK_ADDR.get(address)
  if names is None or len(data) < 7:
    return {}
  out = {}
  for name, i in zip(names, (2, 4, 6), strict=True):
    b = data[i]
    out[name] = math.inf if b == 0xff else (math.nan if b == 0 else b * 0.02)
  return out


def heading_index(psi_toward, values, degs=PSI):
  """values at the first sample where the heading turned (deg toward the turn, from the turn start) reaches each deg.
  The heading is taken as its running maximum, so a wobble back doesn't move the index; NaN when never reached."""
  p = np.maximum.accumulate(np.asarray(psi_toward, dtype=float))
  values = np.asarray(values, dtype=float)
  out = []
  for d in degs:
    i = int(np.searchsorted(p, d, side='left'))
    out.append(float(values[i]) if i < len(values) else math.nan)
  return out


def moving_mean(x, n):
  n = max(int(n), 1)
  return np.convolve(x, np.ones(n) / n, 'same')


def band_std(x, lo=1.5, hi=8.0, dt=DT):
  """std of x's lo-hi Hz band (FFT mask) — the wheel jitter measure of the Dec 18 jitter study."""
  x = np.asarray(x, dtype=float)
  if len(x) < int(2.0 / dt):
    return math.nan
  X = np.fft.rfft(x - x.mean())
  f = np.fft.rfftfreq(len(x), dt)
  X[(f < lo) | (f > hi)] = 0
  return float(np.std(np.fft.irfft(X, len(x))))


def find_turns(yaw, v, valid, min_deg=40.0, dt=DT):
  """(a, b, sign) of every turn: 0.25 s mean |yaw| > 4 deg/s, runs < 1 s apart merged, heading change >= min_deg.
  sign +1 = right. Also returns the integrated heading (deg, + right)."""
  w = np.where(valid, yaw, 0.0)
  psi = np.degrees(np.cumsum(w * dt))
  ws = moving_mean(np.degrees(w), 0.25 / dt)
  idx = np.flatnonzero(np.abs(ws) > 4.0)
  out = []
  if not len(idx):
    return psi, out
  for rn in np.split(idx, np.flatnonzero(np.diff(idx) > int(1.0 / dt)) + 1):
    a, b = int(rn[0]), int(rn[-1])
    d = psi[b] - psi[a]
    if abs(d) >= min_deg:
      out.append((a, b, 1 if d > 0 else -1))
  return psi, out


def episodes(mask, t, gap=1.0, min_dur=0.4):
  """(i0, i1) runs of mask, runs closer than gap s merged, kept when longer than min_dur s."""
  idx = np.flatnonzero(mask)
  if not len(idx):
    return []
  out, s0, p = [], idx[0], idx[0]
  for i in idx[1:]:
    if t[i] - t[p] > gap:
      out.append((s0, p))
      s0 = i
    p = i
  out.append((s0, p))
  return [(int(a), int(b)) for a, b in out if t[b] - t[a] > min_dur]


def lane_offset(y_left, y_right):
  """The truck's offset from the lane centre (m, + right) and the lane width, from the two lines' lateral positions
  (m, + right, at the truck)."""
  return -(y_left + y_right) / 2.0, y_right - y_left


def gps_dist(a, b):
  return math.hypot((a[0] - b[0]) * 111320.0, (a[1] - b[1]) * 111320.0 * math.cos(math.radians(a[0])))


# --- loading --------------------------------------------------------------------------------------------------------

def read_route(route, logs):
  from openpilot.tools.lib.logreader import LogReader
  name, segs = find_segments(route, logs)
  cs, cc, md, dm, gps, jt, jx, fm, park = [], [], [], [], [], [], [], [], {k: [] for k in PARK_ORDER}
  feat = {k: [] for k in FEATURES}  # fm-ap/w-lateral settings as logged (older builds / schemas: absent -> defaults)
  fm_ps = []
  info = {"route": name, "segments": [s for s, _ in segs], "model": None, "commit": None, "settings": {}}
  for seg, path in segs:
    try:
      for m in LogReader(path):
        w = m.which()
        t = m.logMonoTime * 1e-9
        if w == 'carState':
          c = m.carState
          cs.append((t, c.vEgo, c.steeringAngleDeg, c.steeringRateDeg, float(c.steeringPressed), c.steeringTorque,
                     float(c.leftBlinker), float(c.rightBlinker), seg, float(c.gearShifter == 'reverse')))
        elif w == 'carControl':
          cc.append((t, float(m.carControl.latActive), m.carControl.actuators.curvature))
        elif w == 'modelV2':
          mv = m.modelV2
          ll, pr = mv.laneLines, mv.laneLineProbs
          yl = ll[1].y[0] if len(ll) > 2 and len(ll[1].y) else math.nan
          yr = ll[2].y[0] if len(ll) > 2 and len(ll[2].y) else math.nan
          ok = len(pr) > 2 and pr[1] > 0.5 and pr[2] > 0.5
          re = mv.roadEdges
          el = re[0].y[0] if len(re) > 1 and len(re[0].y) else math.nan
          er = re[1].y[0] if len(re) > 1 and len(re[1].y) else math.nan
          md.append((t, mv.action.desiredCurvature, yl if ok else math.nan, yr if ok else math.nan, el, er))
        elif w == 'deviceMotion':
          dm.append((t, m.deviceMotion.angularVelocityDevice.z))
        elif w == 'gpsLocationExternal':
          g = m.gpsLocationExternal
          if g.hasFix:
            gps.append((t, g.latitude, g.longitude, g.bearingDeg))
        elif w == 'carControlSP':
          j = m.carControlSP.fmJunctionTurn
          jt.append((t, j.state, j.added, j.radius))
          feat['radius_scale'].append((t, getattr(j, 'radiusScale', 0.0) or 1.0))
          feat['turn_end'].append((t, getattr(j, 'endShare', 0.0) or 0.9))
          feat['alat_cap'].append((t, getattr(j, 'aLatCap', 0.0) or 2.5))
          lp = getattr(m.carControlSP, 'fmLatPredictive', None)
          feat['predictive'].append((t, float(bool(getattr(lp, 'on', False)))))
          feat['max_lat_accel'].append((t, float(getattr(m.carControlSP, 'fmMaxLateralAccel', 0.0)) or 3.0))
        elif w == 'modelDataV2SP':
          d = m.modelDataV2SP
          feat['delay_extra'].append((t, float(getattr(d, 'fmLatDelayExtra', 0.0))))
          feat['low_speed_geo'].append((t, float(bool(getattr(d, 'fmGeoOn', False)))))
        elif w == 'fmTurnPlan':
          tp = m.fmTurnPlan
          j = tp.junction
          jx.append((t, j.pathRadius if (j.valid and j.pathValid) else math.nan))
          sg_ = float(getattr(tp, 'slowTargetGeometry', 0.0))
          feat['slow_by_shape'].append((t, float(sg_ > 0 and tp.slowTarget > 0 and abs(tp.slowTarget - sg_) < 0.01)))
        elif w == 'fmCarState':
          f = m.fmCarState
          both = f.rivianLanesFresh and f.rivianLeftSeen and f.rivianRightSeen
          fm.append((t, f.rivianLeftOffset if both else math.nan, f.rivianRightOffset if both else math.nan))
          if len(f.parkSensorsRaw) >= 6:
            fm_ps.append((t, *list(f.parkSensorsRaw)[:6]))
        elif w == 'can':
          for fr in m.can:
            if fr.src == PARK_BUS and fr.address in PARK_ADDR:
              for k, val in decode_park(fr.address, fr.dat).items():
                park[k].append((t, val))
        elif w == 'initData' and info['commit'] is None:
          info['commit'] = m.initData.gitCommit[:9]
          for e in m.initData.params.entries:
            if e.key == 'ModelManager_ActiveBundle':
              try:
                info['model'] = json.loads(bytes(e.value)).get('displayName')
              except (ValueError, AttributeError):
                info['model'] = '?'
            elif e.key in SETTINGS:
              info['settings'][e.key] = bytes(e.value).decode(errors='replace')[:8]
    except Exception as e:
      print(f"  partial {path}: {type(e).__name__} {e}", file=sys.stderr)

  arr = lambda a, n: np.array(a, dtype=float).reshape(-1, n)  # noqa: E731
  cs, cc, md, dm, gps, jt, jx, fm = arr(cs, 10), arr(cc, 3), arr(md, 6), arr(dm, 2), arr(gps, 4), arr(jt, 4), arr(jx, 2), arr(fm, 3)
  cs = cs[np.argsort(cs[:, 0])]
  t = np.arange(cs[0, 0], cs[-1, 0], DT)
  j = np.clip(np.searchsorted(cs[:, 0], t), 1, len(cs) - 1)
  S = {"t": t, "valid": np.minimum(np.abs(cs[j, 0] - t), np.abs(cs[j - 1, 0] - t)) < 0.03}
  for k, col in (('v', 1), ('ang', 2), ('rate', 3), ('prs', 4), ('tq', 5), ('lb', 6), ('rb', 7), ('seg', 8), ('rev', 9)):
    S[k] = zoh(cs[:, 0], cs[:, col], t)
  S['lat'] = np.nan_to_num(zoh(cc[:, 0], cc[:, 1], t))
  S['kc'] = np.nan_to_num(zoh(cc[:, 0], cc[:, 2], t))
  S['ka'] = np.nan_to_num(zoh(md[:, 0], md[:, 1], t))
  S['yl'], S['yr'] = zoh(md[:, 0], md[:, 2], t), zoh(md[:, 0], md[:, 3], t)
  S['el'], S['er'] = zoh(md[:, 0], md[:, 4], t), zoh(md[:, 0], md[:, 5], t)
  S['yaw'] = np.interp(t, dm[:, 0], dm[:, 1]) if len(dm) else np.zeros(len(t))
  if len(dm) > 1:
    S['valid'] &= np.interp(t, dm[1:, 0], np.diff(dm[:, 0])) < 0.2
  S['km'] = S['yaw'] / np.maximum(S['v'], 1.0)
  for k, col in (('lat_g', 1), ('lon_g', 2), ('brg', 3)):
    S[k] = zoh(gps[:, 0], gps[:, col], t)
  if len(gps):  # a fix older than 2 s is no position
    gi = np.searchsorted(gps[:, 0], t, side='right') - 1
    stale = (gi < 0) | (t - gps[np.clip(gi, 0, None), 0] > 2.0)
    for k in ('lat_g', 'lon_g', 'brg'):
      S[k][stale] = np.nan
  S['jt_state'] = np.nan_to_num(zoh(jt[:, 0], jt[:, 1], t))
  S['jt_add'] = np.nan_to_num(zoh(jt[:, 0], jt[:, 2], t))
  S['jt_R'] = np.nan_to_num(zoh(jt[:, 0], jt[:, 3], t))
  for k in FEATURES:
    fa = arr(feat[k], 2)
    v_ = zoh(fa[:, 0], fa[:, 1], t) if len(fa) else np.full(len(t), FEATURE_DEFAULTS[k])
    S['f_' + k] = np.where(np.isfinite(v_), v_, FEATURE_DEFAULTS[k])
  S['jx_R'] = zoh(jx[:, 0], jx[:, 1], t)
  S['rl'], S['rr'] = zoh(fm[:, 0], fm[:, 1], t), zoh(fm[:, 0], fm[:, 2], t)
  for k in PARK_ORDER:
    p = arr(park[k], 2)
    S[k] = zoh(p[:, 0], p[:, 1], t) if len(p) else np.full(len(t), np.nan)
  # segment start times (first carState of each segment)
  info['seg_t0'] = {int(s): float(cs[cs[:, 8] == s, 0].min()) for s in np.unique(cs[:, 8])}
  info['park_check'] = park_check(park, arr(fm_ps, 7))
  info['has_jt'] = len(jt) > 0
  return info, S


def park_check(park, fm_ps):
  """Share of fmCarState.parkSensorsRaw samples (in range, both sides) the CAN decode reproduces within 1 cm."""
  if not len(fm_ps):
    return None
  hits = tot = 0
  for i, k in enumerate(PARK_ORDER):
    p = np.array(park[k], dtype=float).reshape(-1, 2)
    if not len(p):
      continue
    dec = zoh(p[:, 0], p[:, 1], fm_ps[:, 0])
    ref = fm_ps[:, 1 + i]
    ok = np.isfinite(dec) & (dec < 5.09) & (ref > 0) & (ref < 5.09)
    hits += int(np.sum(np.abs(dec[ok] - ref[ok]) < 0.011))
    tot += int(ok.sum())
  return (hits / tot, tot) if tot else None


# --- per turn -------------------------------------------------------------------------------------------------------

class Streets:
  def __init__(self, root):
    self.osm = None
    if root and os.path.isdir(root):
      try:
        from openpilot.sunnypilot.selfdrive.controls.lib.fm_osm_map import OsmMap
        self.osm = OsmMap(root=root, cache_dir=tempfile.mkdtemp(prefix="fm_turn_score_"))
      except Exception as e:
        print(f"  no street names: {type(e).__name__} {e}", file=sys.stderr)

  def name(self, lat, lon, brg):
    if self.osm is None or not np.isfinite(lat):
      return "?"
    try:
      self.osm.ensure(lat, lon)
      mt = self.osm.graph.match(lat, lon, brg)
      return (self.osm.graph.names[int(self.osm.graph.E["name"][mt[4]])] or "?") if mt else "?"
    except Exception:
      return "?"


def score_turn(S, info, psi, a, b, sg, eps, streets, next_a=None):
  t, v, yaw = S['t'], S['v'], S['yaw']
  n = len(t)
  sl = slice(a, b + 1)
  ptow = (psi[sl] - psi[a]) * sg
  alat = moving_mean(v * yaw, 0.5 / DT)
  ipk = a + int(np.argmax(np.abs(alat[sl])))
  ws = moving_mean(yaw, 0.5 / DT)
  jerk = np.gradient(moving_mean(v * yaw, 0.25 / DT), DT)
  seg = int(S['seg'][a])
  w0, w1 = max(a - int(1 / DT), 0), min(b + int(1 / DT), n - 1)
  # exit: 30 m after the turn
  dist = np.cumsum(np.where(S['valid'], v, 0.0) * DT)
  e30 = min(int(np.searchsorted(dist, dist[b] + 30.0)), n - 1, n - 1 if next_a is None else next_a)  # not into the next turn
  ks = moving_mean(S['km'], 0.5 / DT)
  ex = -sg * ks[b:e30 + 1][v[b:e30 + 1] > 1.0]
  overshoot = float(max(ex.max(), 0.0)) if len(ex) else math.nan
  # who steered; interventions from 3 s before to 1 s after
  i0, i1 = max(a - int(3 / DT), 0), min(b + int(1 / DT), n - 1)
  lat_w = S['lat'][i0:i1 + 1] > 0.5
  tq_int = float(np.sum(np.abs(S['tq'][i0:i1 + 1])[lat_w]) * DT)
  mine = [(p, q) for p, q in eps if q >= i0 and p <= i1]
  iv = None
  if mine:
    sel = np.concatenate([np.arange(max(p, i0), min(q, i1) + 1) for p, q in mine])
    mt = float(np.mean(S['tq'][sel]))
    iv = {"n": len(mine), "dur": float(sum(t[q] - t[p] for p, q in mine)), "torque": mt,
          "dir": "toward" if -sg * mt > 0 else "away", "seg_t": float(t[mine[0][0]] - info['seg_t0'][int(S['seg'][mine[0][0]])])}
  # Junction Turn and Junction Geometry
  j0 = max(a - int(5 / DT), 0)
  st = S['jt_state'][j0:b + 1].astype(int)
  jt_seq = [int(st[0])] + [int(x) for i, x in enumerate(st[1:], 1) if x != st[i - 1]]
  jt_state = int(st.max())
  jr = S['jt_R'][j0:b + 1][S['jt_state'][j0:b + 1] >= 1]
  jr = jr[jr > 0]
  jx = S['jx_R'][j0:a + int(1 / DT)]
  jx = jx[np.isfinite(jx) & (jx > 0)]
  # curb: the inside front corner during the turn
  side, corner = ("FPS", "FPC") if sg > 0 else ("FDS", "FDC")
  curb = {}
  for k in (side, corner):
    x = S[k][sl]
    x = x[~np.isnan(x)]
    curb[k] = float(x.min()) if len(x) else math.nan  # inf = nothing in range all turn
  # landing 5 m after the turn
  e5 = min(int(np.searchsorted(dist, dist[b] + 5.0)), n - 1)
  comma = lane_offset(S['yl'][e5], S['yr'][e5])
  rivian = lane_offset(S['rl'][e5], S['rr'][e5])
  edge = (float(S['er'][e5]), float(S['er'][e5] - S['el'][e5]))
  mid = a + int(np.searchsorted(np.maximum.accumulate(ptow), ptow.max() / 2))
  gi = lambda i: (S['lat_g'][i], S['lon_g'][i], S['brg'][i])  # noqa: E731
  pre, post = max(a - int(3 / DT), 0), min(b + int(3 / DT), n - 1)
  return {
    "seg": seg, "seg_t": float(t[a] - info['seg_t0'][seg]), "dir": "R" if sg > 0 else "L", "sign": sg,
    "deg": float(abs(psi[b] - psi[a])), "dur": float(t[b] - t[a]),
    "from": streets.name(*gi(pre)), "to": streets.name(*gi(post)), "gps_mid": (float(S['lat_g'][mid]), float(S['lon_g'][mid])),
    "v_in": float(v[a]), "v_apex": float(v[ipk]), "v_min": float(v[sl].min()),
    "alat": float(abs(alat[ipk])), "R": float(v[ipk] / max(abs(ws[ipk]), 1e-3)), "jerk95": float(np.percentile(np.abs(jerk[sl]), 95)),
    "jitter": band_std(S['ang'][w0:w1 + 1]), "wrate": float(np.abs(S['rate'][sl]).max()), "wheel": float(np.abs(S['ang'][sl]).max()),
    "k_ach": heading_index(ptow, sg * S['km'][sl]), "k_act": heading_index(ptow, sg * S['ka'][sl]),
    "k_cmd": heading_index(ptow, sg * S['kc'][sl]),
    "k_ach_lag": heading_index(ptow, sg * lagged(S['km'], sl, LAG_S)),
    "overshoot": overshoot, "overshoot_flag": bool(overshoot > 0.01),
    "lat": float(np.mean(S['lat'][sl] > 0.5)), "prs": float(np.mean(S['prs'][sl] > 0.5)), "tq_max": float(np.abs(S['tq'][sl]).max()),
    "tq_int": tq_int, "intervention": iv,
    "jt_state": jt_state, "jt_seq": jt_seq, "reverse": bool(np.mean(S['rev'][sl]) > 0.2),
    "jt_R": float(np.median(jr)) if len(jr) else math.nan, "jx_R": float(np.median(jx)) if len(jx) else math.nan,
    "curb": curb, "land_comma": comma, "land_rivian": rivian, "land_edge": edge,
    "features": turn_features(S, pre, b),
  }


def score_route(route, logs, streets, min_deg):
  info, S = read_route(route, logs)
  psi, turns = find_turns(S['yaw'], S['v'], S['valid'], min_deg)
  eps = episodes((S['prs'] > 0.5) & (S['lat'] > 0.5) & (S['v'] > 1.0) & S['valid'], S['t'])
  scored = [score_turn(S, info, psi, a, b, sg, eps, streets, turns[k + 1][0] if k + 1 < len(turns) else None)
            for k, (a, b, sg) in enumerate(turns)]
  # per drive: interventions per active minute by speed band
  act = (S['lat'] > 0.5) & S['valid']
  bands = {}
  for lo, hi in BANDS:
    inb = (S['v'] >= lo) & (S['v'] < hi)
    mins = float(np.sum(act & inb) * DT / 60)
    cnt = sum(1 for p, _ in eps if lo <= S['v'][p] < hi)
    bands[band_name(lo, hi)] = {"active_min": mins, "interventions": cnt, "per_min": cnt / mins if mins > 0.05 else math.nan}
  op_turns = [x for x in scored if x['lat'] > 0.5 and not x['reverse']]
  summary = {"turns": len(scored), "op_turns": len(op_turns), "op_turns_with_intervention": sum(1 for x in op_turns if x['intervention']),
             "interventions_total": len(eps), "active_min": float(np.sum(act) * DT / 60), "bands": bands}
  return info, scored, summary


def match_ref(x, ref_turns):
  best = None
  for r in ref_turns:
    if r['dir'] != x['dir'] or not all(np.isfinite(x['gps_mid'])) or not all(np.isfinite(r['gps_mid'])):
      continue
    d = gps_dist(x['gps_mid'], r['gps_mid'])
    if d < MATCH_M and (best is None or d < best[0]):
      best = (d, r)
  return best


def turn_features(S, a, b):
  """the fm-ap/w-lateral settings in force for a turn (from 3 s before it to its end): sliders as their median, switches
  on if on at any point; values as logged, so a mid-drive Sunnylink change is attributed to the right turns"""
  out = {}
  for k in FEATURES:
    x = S['f_' + k][a:b + 1]
    out[k] = float(np.max(x)) if k in ("predictive", "low_speed_geo", "slow_by_shape") else float(np.round(np.median(x), 3))
  return out


def features_label(f):
  """compact, only what differs from the defaults ('defaults' when nothing does)"""
  parts = []
  if abs(f['radius_scale'] - 1.0) > 1e-3:
    parts.append(f"radius {f['radius_scale'] * 100:.0f}%")
  if abs(f['turn_end'] - 0.9) > 1e-3:
    parts.append(f"end {f['turn_end'] * 100:.0f}%")
  if abs(f['alat_cap'] - 2.5) > 1e-3:
    parts.append(f"alat {f['alat_cap']:.1f}")
  if abs(f.get('max_lat_accel', 3.0) - 3.0) > 1e-3:
    parts.append(f"max {f['max_lat_accel']:.1f}")
  if f['delay_extra'] > 1e-4:
    parts.append(f"delay +{f['delay_extra'] * 1000:.0f}ms")
  for k, lab in (("predictive", "predictive"), ("low_speed_geo", "lowspeed-geo"), ("slow_by_shape", "slow-by-shape")):
    if f[k] > 0.5:
      parts.append(lab)
  return ", ".join(parts) or "defaults"


def lagged(x, sl, lag_s):
  """x over slice sl, read lag_s later (padded with nan past the end): what a request at each instant produces once the
  plant has responded (command -> yaw curvature measures 0.26-0.28 s on the R1S)."""
  n = int(round(lag_s / DT))
  out = np.full(sl.stop - sl.start, np.nan)
  src = x[sl.start + n:min(sl.stop + n, len(x))]
  out[:len(src)] = src
  return out


def ratios(x, r):
  div = lambda p, q: p / q if (np.isfinite(p) and np.isfinite(q) and abs(q) > 1e-6) else math.nan  # noqa: E731
  return {"v_apex": div(x['v_apex'], r['v_apex']), "alat": div(x['alat'], r['alat']), "R": div(x['R'], r['R']),
          "ach": [div(p, q) for p, q in zip(x['k_ach'], r['k_ach'], strict=True)],
          # requests (model, command) against what he achieved LAG_S later at the same heading
          "act": [div(p, q) for p, q in zip(x['k_act'], r.get('k_ach_lag', r['k_ach']), strict=True)],
          "cmd": [div(p, q) for p, q in zip(x['k_cmd'], r.get('k_ach_lag', r['k_ach']), strict=True)]}


# --- report ---------------------------------------------------------------------------------------------------------

def f1000(xs):
  return " ".join(f"{x * 1000:4.0f}" if np.isfinite(x) else "   -" for x in xs)


def fr(xs):
  return " ".join(f"{x:4.2f}" if np.isfinite(x) else "   -" for x in xs)


def fnum(x, f="{:.2f}"):
  return f.format(x) if x is not None and np.isfinite(x) else "-"


def print_route(info, scored, summary, ref_name=None, out=sys.stdout):
  pr = lambda s="": print(s, file=out)  # noqa: E731
  pr(f"== {info['route']}: model {info['model']}, build {info['commit']}, segments {info['segments'][0]}-{info['segments'][-1]}"
     + f" ({len(info['segments'])})")
  pr(f"  settings at start: {info['settings']}")
  pc = info.get('park_check')
  pr("  ultrasonic decode (src 5, 0x638/0x639 bytes 2/4/6) vs fmCarState.parkSensorsRaw: "
     + (f"{pc[0] * 100:.1f} % of {pc[1]} in-range samples within 1 cm" if pc else "no fmCarState ultrasonics to check against"))
  if ref_name:
    pr(f"  reference: {ref_name} (ratios = this / reference; achieved vs his achieved at the same heading; "
       + f"model / command vs his achieved {LAG_S:.2f} s later)")
  pr(f"  {summary['turns']} turns >= 40 deg; k@psi in 1e-3/m at {', '.join(map(str, PSI))} deg of heading, toward the turn")
  for i, x in enumerate(scored, 1):
    pr()
    pr(f"#{i:<2d} {x['dir']} {x['deg']:3.0f} deg{' REVERSE' if x['reverse'] else ''}  seg {x['seg']} +{x['seg_t']:5.1f}s  "
       + f"{x['from'][:22]} -> {x['to'][:22]}  |  v in/apex/min "
       + f"{x['v_in'] * 2.237:4.1f}/{x['v_apex'] * 2.237:4.1f}/{x['v_min'] * 2.237:4.1f} mph  a_lat {x['alat']:.2f}  R {x['R']:5.1f} m  "
       + f"jerk95 {x['jerk95']:.1f}  jitter {fnum(x['jitter'])} deg  wheel {x['wheel']:.0f} rate {x['wrate']:.0f}")
    pr(f"     k@psi  achieved {f1000(x['k_ach'])} | model {f1000(x['k_act'])} | command {f1000(x['k_cmd'])}"
       + f"  | settings: {features_label(x['features'])}")
    iv = x['intervention']
    ivs = (f"INTERVENTION {iv['dir']} ({'tighter' if iv['dir'] == 'toward' else 'wider'}) {iv['dur']:.1f} s tq {iv['torque']:+.1f} at +{iv['seg_t']:.1f}s"
           if iv else "no intervention")
    jt = f"JT {'>'.join(map(str, x['jt_seq']))} R {fnum(x['jt_R'], '{:.1f}')} | junction R {fnum(x['jx_R'], '{:.1f}')}"
    curb = " ".join(f"{k} {'none' if val == math.inf else fnum(val)}" for k, val in x['curb'].items())
    lc, lr = x['land_comma'], x['land_rivian']
    pr(f"     who: lat {x['lat']:.2f} prs {x['prs']:.2f} max|tq| {x['tq_max']:.1f} tq-int {x['tq_int']:.1f} | {ivs} | {jt} | exit "
       + f"overshoot {fnum(x['overshoot'], '{:.3f}')}{' FLAG' if x['overshoot_flag'] else ''}")
    pr(f"     curb ({'inside' if x['dir'] == 'R' else 'inside, left'}) {curb} m | landing +5 m: comma {fnum(lc[0], '{:+.2f}')} (w {fnum(lc[1])}) "
       + f"rivian {fnum(lr[0], '{:+.2f}')} (w {fnum(lr[1])}) | right edge {fnum(x['land_edge'][0])} m of {fnum(x['land_edge'][1])}")
    if 'ref' in x:
      if x['ref'] is None:
        pr("     ref: no matching turn")
      else:
        rr = x['ref']
        pr(f"     vs ref #{rr['idx']} ({rr['dist']:.0f} m): v_apex {fnum(rr['v_apex'])}x a_lat {fnum(rr['alat'])}x R {fnum(rr['R'])}x | ach/ref "
           + f"{fr(rr['ach'])} | model/ref {fr(rr['act'])} | cmd/ref {fr(rr['cmd'])}")
  pr()
  s = summary
  pr(f"  summary: {s['turns']} turns, {s['op_turns']} with openpilot steering (lat > 0.5), {s['op_turns_with_intervention']} of them with an "
     + f"intervention ({s['op_turns_with_intervention'] / s['op_turns'] if s['op_turns'] else math.nan:.2f} per turn)")
  pr(f"  {s['interventions_total']} press episodes in {s['active_min']:.1f} min of openpilot steering; per active minute by speed band (m/s):")
  pr("    " + "  ".join(f"{b}: {d['interventions']}/{d['active_min']:.1f} min = {fnum(d['per_min'])}" for b, d in s['bands'].items()))
  groups = {}
  for x in scored:
    if x['lat'] > 0.5 and not x['reverse']:
      groups.setdefault(features_label(x['features']), []).append(x)
  if groups:
    pr("  by settings (openpilot-steered turns; lap A/B): settings | turns | interventions per turn | median torque integral"
       + (" | median model/ref, cmd/ref over the turn" if ref_name else ""))
    for lab, xs in groups.items():
      ivr = sum(1 for x in xs if x['intervention']) / len(xs)
      tqi = float(np.median([x['tq_int'] for x in xs]))
      extra = ""
      if ref_name:
        def med_ratio(key, xs=xs):
          vals = [np.nanmean(x['ref'][key]) for x in xs if x.get('ref') and np.isfinite(np.nanmean(x['ref'][key]))]
          return fnum(float(np.median(vals))) if vals else "-"
        extra = f" | {med_ratio('act')}, {med_ratio('cmd')}"
      pr(f"    {lab:40s} | {len(xs):3d} | {ivr:.2f} | {tqi:.1f}{extra}")


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
  ap.add_argument("route")
  ap.add_argument("--ref", help="reference route (his hand-driven lap) to match corners against")
  ap.add_argument("--logs", default=os.path.expanduser("~/fm-logs"))
  ap.add_argument("--osm", default=os.path.expanduser("~/fm-osm/root"))
  ap.add_argument("--json", help="write the scorecard to this file")
  ap.add_argument("--min-deg", type=float, default=40.0)
  ap.add_argument("--lag", type=float, default=0.3, help="plant lag (s) for request-vs-reference ratios (default 0.3)")
  a = ap.parse_args(argv)
  global LAG_S
  LAG_S = a.lag
  streets = Streets(a.osm)
  info, scored, summary = score_route(a.route, a.logs, streets, a.min_deg)
  ref_name = None
  if a.ref:
    rinfo, rturns, _ = score_route(a.ref, a.logs, streets, a.min_deg)
    ref_name = rinfo['route']
    for x in scored:
      m = match_ref(x, rturns)
      x['ref'] = None if m is None else {"idx": rturns.index(m[1]) + 1, "dist": m[0], **ratios(x, m[1])}
  print_route(info, scored, summary, ref_name)
  if a.json:
    with open(a.json, "w") as f:
      json.dump({"info": info, "turns": scored, "summary": summary, "ref": ref_name}, f, indent=1, default=float)


if __name__ == "__main__":
  main()
