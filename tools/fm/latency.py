#!/usr/bin/env python3
"""FM Pilot latency card: how late each stage of the angle path answers, by speed band, in turns and on straights.

  latency.py 000001a8--71897f52e2 [0000019c ...]      routes in ~/fm-logs (the hash may be left out when one matches)
  options: --logs ~/fm-logs, --json out.json, --yaw devicemotion|gyro, --min-seconds 10

Stages (each fitted as a first-order-plus-dead-time model, FOPDT):
  action -> command     modelV2.action.desiredCurvature (20 Hz, held) -> carControl.actuators.curvature
                        (every FM layer between the model and controls, and the crawl smoothing below 8 m/s)
  command -> applied    the wheel angle the command asks for through the plain vehicle model (wheel = -SR*atan(L*k),
                        SR 15.2, L 3.08) -> carOutput.actuatorsOutput.steeringAngleDeg (the car code's live VM, Curb
                        Guard and limits)
  applied -> wheel      carOutput's angle -> carState.steeringAngleDeg (the EPS)
  command -> achieved   carControl's curvature -> achieved curvature (deviceMotion yaw rate / v, + right)
  action -> achieved    the model's request -> achieved curvature (end to end, from modeld's publish)

Samples: openpilot steering on angle (latActive and |carOutput torqueOutputCan| < 1) for at least the last 1 s (so the
fit's history is the angle plant), without the driver (steeringPressed false and |steeringTorque| < 0.6) for the last
0.3 s. Stages ending in achieved
curvature also need v > 1 m/s. Context: turns = blinker on or |command| > 0.02 1/m, give or take 2 s (so the end of a
turn, where the command drops and the wheel unwinds, stays in the turn); straight = the rest.

Fit: y[n] = K * F_tau(u)[n - d] + b, F_tau a unit-gain first-order lag with time constant tau. The dead time d is a grid
(0-600 ms, 10 ms steps); tau (0-1.5 s) by least squares: a log-spaced grid, then a golden-section refinement at the best
d; K and b by linear least squares. Each fit is refitted twice without its worst 2 % of samples by residual (rate
limits and Curb Guard are nonlinear: a few such moments otherwise pick the dead time). Reported: dead time, tau,
effective delay (dead + tau: the delay of the response's centre of mass), gain K, R^2 (on the samples kept) and seconds
of samples, and a cross-check: the pure delay with the smallest mean |error| (L1), which follows the bulk of the
samples; a FOPDT delay far above it means large transients (limits, unwinding) set it. On straights the split between
dead time and tau is poorly determined (little excitation): read the effective delay. A fit with R^2 < 0.5 says the stage barely moved in that band.

The header also says what lateral delay the model was given (initData LagdToggle / LagdToggleDelay / LagdValueCache,
the lateralDelay messages) and the action time modeld derives from it (lat_delay + one frame + half a frame; below
8 m/s modeld adds the crawl smoothing, CP.lateralSmoothSeconds, on top), the model's frame age at publish
(logMonoTime - timestampEof) and how far deviceMotion's yaw rate lags the raw gyro (locationd's filter): subtract that
from the "-> achieved" stages for the truck's own delay, or use --yaw gyro (the raw gyro's yaw axis on its sensor clock:
device z = -gyroUncalibrated.v[0] as locationd reads it; sign and bias matched to deviceMotion).

Signs: curvature + right, wheel angle + left. FM Pilot's own (Frankie Malekian, Dec 2026); builds on the Dec 18 pure-delay
fits (sysid2.py, lag3.py in the FM scratch folder).
"""
import argparse
import glob
import json
import math
import os
import sys

import numpy as np

SR, WB = 15.2, 3.08
DT = 0.01
BANDS = ((0.0, 3.0), (3.0, 6.0), (6.0, 10.0), (10.0, 16.0), (16.0, 25.0), (25.0, math.inf))
DEAD_GRID = np.arange(0, 61)          # samples: 0-600 ms
TAU_MAX = 1.5
TAU_GRID = np.concatenate(([0.0], np.geomspace(0.01, TAU_MAX, 36)))
HISTORY = 1.0                         # s of openpilot angle control a fitted sample needs behind it
CLEAN_HISTORY = 0.3                   # s without the driver (the torque observer flickers past 0.6 Nm in turns)
STAGES = (
  ("action->command", "ka", "kc", False),
  ("command->applied", "wc", "app", False),
  ("applied->wheel", "app", "ang", False),
  ("command->achieved", "kc", "km", True),
  ("action->achieved", "ka", "km", True),
)
CONTEXTS = ("turns", "straight")
TURN_MARGIN = 2.0                     # s: samples this close to a turn (blinker or |command| > 0.02) count as the turn
TRIM = 0.02                           # share of worst-residual samples left out of each fit (see fit_fopdt)
ACTION_EXTRA = 0.05 + 0.025           # modeld: frame_delay (DT_MDL) + action_delay (DT_MDL / 2)


def band_name(lo, hi):
  return f"{lo:g}+" if math.isinf(hi) else f"{lo:g}-{hi:g}"


def wheel_from_curvature(k, sr=SR, wb=WB):
  """Steering-wheel angle (deg, + left) the plain bicycle model needs for curvature k (1/m, + right)."""
  return -sr * np.degrees(np.arctan(wb * np.asarray(k, dtype=float)))


# --- FOPDT ----------------------------------------------------------------------------------------------------------

def first_order(u, tau, dt=DT):
  """Unit-gain first-order lag of u (time constant tau, s), started at rest at u[0]. Exact discrete step response:
  y[n] = a y[n-1] + (1 - a) u[n], a = exp(-dt / tau); done as an FFT convolution with the (truncated) impulse response."""
  u = np.asarray(u, dtype=float)
  if tau <= 1e-6:
    return u.copy()
  a = math.exp(-dt / tau)
  n_k = min(int(math.ceil(12 * tau / dt)) + 1, len(u) + 1)
  h = (1 - a) * a ** np.arange(n_k)
  h /= h.sum()
  pad = np.concatenate((np.full(n_k - 1, u[0]), u))
  n = len(pad) + n_k - 1
  nfft = 1 << (n - 1).bit_length()
  y = np.fft.irfft(np.fft.rfft(pad, nfft) * np.fft.rfft(h, nfft), nfft)[:len(pad)]
  return y[n_k - 1:]


def _ls_all_d(f, y, idx, dead_grid):
  """For every dead time d: the least-squares K, b of y[idx] ~ K f[idx - d] + b. Returns sse, K, b arrays over d."""
  yv = y[idx]
  yc = yv - yv.mean()
  syy = float(yc @ yc)
  X = f[idx[None, :] - dead_grid[:, None]]
  xc = X - X.mean(axis=1, keepdims=True)
  sxx = np.einsum('ij,ij->i', xc, xc)
  sxy = xc @ yc
  with np.errstate(divide='ignore', invalid='ignore'):
    K = np.where(sxx > 1e-12, sxy / sxx, 0.0)
    sse = np.where(sxx > 1e-12, syy - sxy * sxy / sxx, syy)
  b = yv.mean() - K * X.mean(axis=1)
  return sse, K, b, syy


def fit_fopdt(u, y, mask, dead_grid=DEAD_GRID, tau_grid=TAU_GRID, filtered=None, dt=DT, trim=0.0, passes=2):
  """Fit y ~ K * first_order(u, tau)[n - d] + b on the samples where mask is true. Returns a dict (None if too few).
  `filtered` may hold first_order(u, tau) for tau_grid, computed once per input (it doesn't depend on the mask).
  trim > 0: refit `passes` times without the worst `trim` share of the samples by residual (of the whole mask, at the
  previous fit), so a few rate-limited or Curb Guard moments (a nonlinearity, tens of degrees off for a fraction of a
  second) don't pick the dead time; "trimmed" says what share was left out and r2 is on the samples kept."""
  if filtered is None:
    filtered = [first_order(u, tau, dt) for tau in tau_grid]
  r = _fit_once(u, y, mask, dead_grid, tau_grid, filtered, dt)
  if r is None or trim <= 0:
    if r is not None:
      r["trimmed"] = 0.0
    return r
  idx = np.flatnonzero(mask)
  idx = idx[idx >= int(dead_grid.max())]
  for _ in range(passes):
    f = first_order(u, r["tau"], dt)
    res = np.abs(y[idx] - (r["gain"] * f[idx - int(round(r["dead"] / dt))] + r["bias"]))
    keep = res <= np.quantile(res, 1 - trim)
    m2 = np.zeros(len(mask), dtype=bool)
    m2[idx[keep]] = True
    r2 = _fit_once(u, y, m2, dead_grid, tau_grid, filtered, dt)
    if r2 is None:
      break
    r = r2
  r["trimmed"] = float(1 - r["seconds"] / (len(idx) * dt))
  return r


def l1_delay(u, y, mask, dead_grid=DEAD_GRID, dt=DT):
  """Cross-check: the pure delay (no lag) with the smallest mean |error| (K, b by least squares at each delay). Unlike
  the FOPDT fit it follows the bulk of the samples, not the large transients (rate limits, unwinding)."""
  idx = np.flatnonzero(mask)
  idx = idx[idx >= int(dead_grid.max())]
  if len(idx) < 50:
    return None
  _, K, b, _ = _ls_all_d(np.asarray(u, dtype=float), y, idx, dead_grid)
  X = np.asarray(u, dtype=float)[idx[None, :] - dead_grid[:, None]]
  mae = np.mean(np.abs(y[idx][None, :] - (K[:, None] * X + b[:, None])), axis=1)
  return float(dead_grid[int(np.argmin(mae))] * dt)


def _fit_once(u, y, mask, dead_grid, tau_grid, filtered, dt):
  idx = np.flatnonzero(mask)
  idx = idx[idx >= int(dead_grid.max())]
  if len(idx) < 50:
    return None
  best = None
  for i, f in enumerate(filtered):
    sse, K, b, syy = _ls_all_d(f, y, idx, dead_grid)
    j = int(np.argmin(sse))
    if best is None or sse[j] < best[0]:
      best = (float(sse[j]), i, int(dead_grid[j]), float(K[j]), float(b[j]), syy)
  sse, i, d, K, b, syy = best
  # tau by golden section between the neighbouring grid values at the best d (and d re-checked +-3 samples)
  lo, hi = tau_grid[max(i - 1, 0)], tau_grid[min(i + 1, len(tau_grid) - 1)]
  dg = np.arange(max(d - 3, 0), min(d + 3, int(dead_grid.max())) + 1)

  def cost(tau):
    s, Kd, bd, _ = _ls_all_d(first_order(u, tau, dt), y, idx, dg)
    j = int(np.argmin(s))
    return float(s[j]), int(dg[j]), float(Kd[j]), float(bd[j])

  g = (math.sqrt(5) - 1) / 2
  x1, x2 = hi - g * (hi - lo), lo + g * (hi - lo)
  c1, c2 = cost(x1), cost(x2)
  for _ in range(18):
    if c1[0] < c2[0]:
      hi, x2, c2 = x2, x1, c1
      x1 = hi - g * (hi - lo)
      c1 = cost(x1)
    else:
      lo, x1, c1 = x1, x2, c2
      x2 = lo + g * (hi - lo)
      c2 = cost(x2)
  tau = tau_grid[i]
  for x, c in ((x1, c1), (x2, c2)):
    if c[0] < sse:
      sse, d, K, b = c
      tau = x
  r2 = 1 - sse / syy if syy > 0 else float('nan')
  return {"dead": d * dt, "tau": float(tau), "eff": d * dt + float(tau), "gain": K, "bias": b, "r2": float(r2), "seconds": len(idx) * dt}


# --- loading --------------------------------------------------------------------------------------------------------

def find_segments(route, logs):
  """[(seg, path)] for a route name ('0000019c--4654d936be' or a unique prefix like '0000019c')."""
  out = {}
  for d in glob.glob(os.path.join(logs, f"{route}*--*")):
    name = os.path.basename(d)
    r, _, s = name.rpartition('--')
    if not s.isdigit() or not os.path.exists(os.path.join(d, 'rlog.zst')):
      continue
    out.setdefault(r, []).append((int(s), os.path.join(d, 'rlog.zst')))
  if len(out) != 1:
    raise SystemExit(f"{route}: {'no' if not out else 'several'} routes match in {logs}: {sorted(out)}")
  (name, segs), = out.items()
  return name, sorted(segs)


def zoh(ts, xs, t):
  """Zero-order hold of samples (ts, xs) at times t (the last sample at or before t; NaN before the first)."""
  if len(ts) == 0:
    return np.full(len(t), np.nan)
  i = np.searchsorted(ts, t, side='right') - 1
  out = np.asarray(xs, dtype=float)[np.clip(i, 0, len(ts) - 1)]
  return np.where(i < 0, np.nan, out)


def read_route(route, logs, yaw_source='devicemotion'):
  """Read a route into a uniform 100 Hz grid on the carState clock. Returns (info, signals dict)."""
  from openpilot.tools.lib.logreader import LogReader
  name, segs = find_segments(route, logs)
  cs, cc, co, md, dm, gy, age, lagd = [], [], [], [], [], [], [], []
  info = {"route": name, "segments": [s for s, _ in segs], "params": {}, "model": None, "commit": None, "steerActuatorDelay": None}
  for seg, path in segs:
    try:
      for m in LogReader(path):
        w = m.which()
        t = m.logMonoTime * 1e-9
        if w == 'carState':
          c = m.carState
          cs.append((t, c.vEgo, c.steeringAngleDeg, float(c.steeringPressed), c.steeringTorque,
                     float(c.leftBlinker or c.rightBlinker), seg))
        elif w == 'carControl':
          cc.append((t, float(m.carControl.latActive), m.carControl.actuators.curvature))
        elif w == 'carOutput':
          a = m.carOutput.actuatorsOutput
          co.append((t, a.steeringAngleDeg, a.torqueOutputCan))
        elif w == 'modelV2':
          md.append((t, m.modelV2.action.desiredCurvature))
          if m.modelV2.timestampEof:
            age.append(t - m.modelV2.timestampEof * 1e-9)
        elif w == 'deviceMotion':
          dm.append((t, m.deviceMotion.angularVelocityDevice.z))
        elif w == 'gyroscope':
          g = m.gyroscope
          if g.which() == 'gyroUncalibrated' and len(g.gyroUncalibrated.v) == 3:
            gy.append((t, g.timestamp * 1e-9, g.gyroUncalibrated.v[0]))  # locationd: device z = -v[0]
        elif w == 'lateralDelay':
          ld = m.lateralDelay
          lagd.append((t, ld.lateralDelay, ld.lateralDelayEstimate, ld.validBlocks, ld.status.raw))
        elif w == 'carParams' and info['steerActuatorDelay'] is None:
          info['steerActuatorDelay'] = m.carParams.steerActuatorDelay
        elif w == 'initData' and info['commit'] is None:
          info['commit'] = m.initData.gitCommit[:9]
          for e in m.initData.params.entries:
            if e.key in ('LagdToggle', 'LagdToggleDelay', 'LagdValueCache'):
              info['params'][e.key] = bytes(e.value).decode(errors='replace')
            elif e.key == 'ModelManager_ActiveBundle':
              try:
                info['model'] = json.loads(bytes(e.value)).get('displayName')
              except (ValueError, AttributeError):
                info['model'] = '?'
    except Exception as e:
      print(f"  partial {path}: {type(e).__name__} {e}", file=sys.stderr)
  cs, cc, co, md, dm = (np.array(a, dtype=float).reshape(-1, n) for a, n in ((cs, 7), (cc, 3), (co, 3), (md, 2), (dm, 2)))
  cs = cs[np.argsort(cs[:, 0])]
  t = np.arange(cs[0, 0], cs[-1, 0], DT)
  j = np.clip(np.searchsorted(cs[:, 0], t), 1, len(cs) - 1)
  gap = np.minimum(np.abs(cs[j, 0] - t), np.abs(cs[j - 1, 0] - t))
  S = {"t": t, "valid": gap < 0.03}
  for k, col in (('v', 1), ('ang', 2), ('prs', 3), ('tq', 4), ('blink', 5), ('seg', 6)):
    S[k] = zoh(cs[:, 0], cs[:, col], t)
  S['lat'] = zoh(cc[:, 0], cc[:, 1], t)
  S['kc'] = zoh(cc[:, 0], cc[:, 2], t)
  S['app'] = zoh(co[:, 0], co[:, 1], t)
  S['tqo'] = zoh(co[:, 0], co[:, 2], t)
  S['ka'] = zoh(md[:, 0], md[:, 1], t)
  yaw_t, yaw = dm[:, 0], dm[:, 1]
  dm_gap = np.interp(t, yaw_t[1:], np.diff(yaw_t)) if len(yaw_t) > 1 else np.full(len(t), 1.0)
  info['yaw_lag'] = None
  gyr = np.array(gy, dtype=float).reshape(-1, 3)
  if len(gyr) > 1000 and len(dm) > 100:
    info['yaw_lag'] = yaw_lag_vs_gyro(dm, gyr)
    if yaw_source == 'gyro' and info['yaw_lag']:
      lg = info['yaw_lag']
      gt = gyr[:, 1] + lg['clock_offset']
      o = np.argsort(gt)
      yaw_t, yaw = gt[o], lg['sign'] * gyr[o, 2] - lg['bias']
      dm_gap = np.interp(t, yaw_t[1:], np.diff(yaw_t))
  S['yaw'] = np.interp(t, yaw_t, yaw)
  S['valid'] &= dm_gap < 0.2
  S['km'] = S['yaw'] / np.maximum(S['v'], 1.0)
  S['wc'] = wheel_from_curvature(S['kc'])
  for k in ('lat', 'kc', 'app', 'tqo', 'ka'):
    S['valid'] &= np.isfinite(S[k])
    S[k] = np.nan_to_num(S[k])
  ag = np.array(age)
  ag = ag[(ag > 0) & (ag < 1)]
  info['frame_age'] = float(np.median(ag)) if len(ag) else None
  lg = np.array(lagd, dtype=float).reshape(-1, 5)
  if len(lg):
    info['lateralDelay'] = {"median": float(np.median(lg[:, 1])), "last": float(lg[-1, 1]), "estimate_last": float(lg[-1, 2]),
                                "validBlocks_last": int(lg[-1, 3]), "status_last": ['unestimated', 'estimated', 'invalid'][int(lg[-1, 4])]
                                if int(lg[-1, 4]) < 3 else str(int(lg[-1, 4]))}
  else:
    info['lateralDelay'] = None
  return info, S


def yaw_lag_vs_gyro(dm, gyr):
  """How far deviceMotion's yaw rate lags the raw gyro z (sensor clock): sign, bias, delay by a 5 ms grid."""
  clock_offset = float(np.median(gyr[:, 0] - gyr[:, 1]))
  gt = gyr[:, 1] + clock_offset
  o = np.argsort(gt)
  gt, gz = gt[o], gyr[o, 2]
  t = np.arange(max(dm[0, 0], gt[0]) + 1, min(dm[-1, 0], gt[-1]) - 1, 0.005)
  if len(t) < 2000:
    return None
  d = np.interp(t, dm[:, 0], dm[:, 1])
  best = None
  for sign in (1.0, -1.0):
    for lag in range(61):
      g = sign * np.interp(t - lag * 0.005, gt, gz)
      bias = float(np.median(g - d))
      e = float(np.mean((d - (g - bias)) ** 2))
      if best is None or e < best[0]:
        best = (e, lag * 0.005, sign, bias)
  e, lag, sign, bias = best
  return {"lag": lag, "sign": sign, "bias": bias, "rms": math.sqrt(e), "clock_offset": clock_offset}


# --- masks and fits -------------------------------------------------------------------------------------------------

def held_for(mask, n):
  """True where mask has been true for at least the last n samples (inclusive)."""
  mask = np.asarray(mask, dtype=bool)
  idx = np.arange(len(mask))
  last_false = np.maximum.accumulate(np.where(mask, -1, idx))
  return mask & (idx - last_false >= n)


def base_mask(S):
  angle = (S['lat'] > 0.5) & (np.abs(S['tqo']) < 1)
  clean = (S['prs'] < 0.5) & (np.abs(S['tq']) < 0.6)
  return held_for(S['valid'] & angle, int(HISTORY / DT)) & held_for(clean, int(CLEAN_HISTORY / DT))


def context_masks(S):
  turn = (S['blink'] > 0.5) | (np.abs(S['kc']) > 0.02)
  n = int(TURN_MARGIN / DT)
  near = np.convolve(turn.astype(float), np.ones(2 * n + 1), 'same') > 0.5
  return {"turns": near, "straight": ~near}


def concat_routes(sigs, pad_s=2.0):
  """Join several routes' signals with an invalid gap between them (inputs held, so filters don't ring)."""
  n = int(pad_s / DT)
  out = {}
  for k in sigs[0]:
    parts = []
    for S in sigs:
      parts.append(S[k])
      fill = False if S[k].dtype == bool else S[k][-1]
      parts.append(np.full(n, fill, dtype=S[k].dtype))
    out[k] = np.concatenate(parts)
  return out


def latency_card(S, min_seconds=10.0):
  base = base_mask(S)
  ctx = context_masks(S)
  v = S['v']
  res = {}
  for stage, uk, yk, needs_v in STAGES:
    u, y = S[uk], S[yk]
    filtered = [first_order(u, tau) for tau in TAU_GRID]
    res[stage] = {}
    for lo, hi in BANDS:
      bn = band_name(lo, hi)
      res[stage][bn] = {}
      for c in CONTEXTS:
        m = base & ctx[c] & (v >= lo) & (v < hi)
        if needs_v:
          m &= v > 1.0
        if m.sum() * DT < min_seconds:
          res[stage][bn][c] = {"seconds": round(float(m.sum() * DT), 1)}
          continue
        r = fit_fopdt(u, y, m, filtered=filtered, trim=TRIM)
        if r:
          r["l1_delay"] = l1_delay(u, y, m)
        res[stage][bn][c] = {k: round(val, 4) for k, val in r.items()} if r else None
  return res


# --- report ---------------------------------------------------------------------------------------------------------

def lat_delay_lines(info):
  p = info['params']
  out = []
  tog = p.get('LagdToggle')
  cache = p.get('LagdValueCache')
  given = None
  if tog is not None:
    if tog.strip() in ('1', 'True', 'true'):
      ld = info.get('lateralDelay')
      given = ld['median'] if ld else None
      src = "LagdToggle on: lagd's live value"
    else:
      given = float(cache) if cache else None
      src = f"LagdToggle off: LagdValueCache = steerActuatorDelay + LagdToggleDelay {p.get('LagdToggleDelay')}"
    out.append(f"  model's lat delay: {given:.3f} s ({src})" if given is not None else f"  model's lat delay: ? ({src})")
  ld = info.get('lateralDelay')
  if ld:
    out.append(f"  lateralDelay messages: median {ld['median']:.3f} s, last {ld['last']:.3f} (estimate {ld['estimate_last']:.3f}, "
               + f"{ld['validBlocks_last']} valid blocks, {ld['status_last']})")
  if info.get('steerActuatorDelay') is not None:
    out.append(f"  carParams.steerActuatorDelay {info['steerActuatorDelay']:.3f} s")
  if given is not None:
    out.append(f"  modeld action time = lat delay + {ACTION_EXTRA:.3f} = {given + ACTION_EXTRA:.3f} s from the frame (+ crawl smoothing "
               + "below 8 m/s)")
  if info.get('frame_age') is not None:
    fa = info['frame_age']
    out.append(f"  frame age at modelV2 publish {fa * 1000:.0f} ms -> the action targets {(given or 0) + ACTION_EXTRA - fa:.3f} s after "
               + "publish" if given is not None else f"  frame age at publish {fa * 1000:.0f} ms")
  yl = info.get('yaw_lag')
  if yl:
    out.append(f"  deviceMotion yaw lags the raw gyro by {yl['lag'] * 1000:.0f} ms (rms {yl['rms']:.4f} rad/s): subtract it from the "
               + "'-> achieved' stages for the truck's own delay")
  return out, given


def fmt_cell(r, kind):
  if not r or 'eff' not in r:
    return f"{'-':>19s}"
  if kind == 'eff':
    return f"{r['eff'] * 1000:8.0f} ({r['dead'] * 1000:3.0f}+{r['tau'] * 1000:3.0f})"
  return f"{r['gain']:4.2f} {r['r2']:4.2f} {r['seconds']:3.0f}s {r['l1_delay'] * 1000:3.0f}"


def print_card(title, info, res, out=sys.stdout):
  bands = [band_name(lo, hi) for lo, hi in BANDS]
  print(f"\n== {title}", file=out)
  if info:
    for ln in info:
      print(ln, file=out)
  for c in CONTEXTS:
    print(f"\n  {c}: effective delay ms (dead + tau), by speed band m/s", file=out)
    print(f"  {'stage':20s}" + "".join(f"{b:>20s}" for b in bands), file=out)
    for stage, *_ in STAGES:
      print(f"  {stage:20s}" + "".join(" " + fmt_cell(res[stage][b][c], 'eff') for b in bands), file=out)
    print(f"  {c}: gain, R^2, seconds, L1 pure delay ms (cross-check: the bulk of the samples, not the transients)", file=out)
    for stage, *_ in STAGES:
      print(f"  {stage:20s}" + "".join(" " + fmt_cell(res[stage][b][c], 'gain') for b in bands), file=out)


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
  ap.add_argument("routes", nargs="+")
  ap.add_argument("--logs", default=os.path.expanduser("~/fm-logs"))
  ap.add_argument("--json", help="write every fit to this file")
  ap.add_argument("--yaw", choices=("devicemotion", "gyro"), default="devicemotion")
  ap.add_argument("--min-seconds", type=float, default=10.0, help="fit a band only with this many seconds of samples")
  a = ap.parse_args(argv)
  out_json = {"yaw_source": a.yaw, "dead_grid_ms": [0, 600], "tau_max_s": TAU_MAX, "routes": {}}
  sigs = []
  for r in a.routes:
    info, S = read_route(r, a.logs, a.yaw)
    sigs.append(S)
    base = base_mask(S)
    lines, given = lat_delay_lines(info)
    head = [(f"  model {info['model']}, build {info['commit']}, segments {info['segments'][0]}-{info['segments'][-1]} "
            + f"({len(info['segments'])}); clean angle-mode samples {base.sum() * DT / 60:.1f} min of {S['valid'].sum() * DT / 60:.1f}")] + lines
    res = latency_card(S, a.min_seconds)
    print_card(info['route'], head, res)
    out_json['routes'][info['route']] = {"info": info, "lat_delay_given": given, "clean_seconds": float(base.sum() * DT), "fits": res}
  if len(sigs) > 1:
    S = concat_routes(sigs)
    res = latency_card(S, a.min_seconds)
    lags = [x['info']['yaw_lag']['lag'] for x in out_json['routes'].values() if x['info'].get('yaw_lag')]
    head = [f"  {len(sigs)} routes pooled; clean angle-mode samples {base_mask(S).sum() * DT / 60:.1f} min"]
    if lags:
      head.append(f"  deviceMotion yaw lag vs raw gyro per route: {', '.join(f'{x * 1000:.0f}' for x in lags)} ms")
    print_card("ALL ROUTES", head, res)
    out_json['pooled'] = res
  if a.json:
    with open(a.json, "w") as f:
      json.dump(out_json, f, indent=1, default=float)


if __name__ == "__main__":
  main()
