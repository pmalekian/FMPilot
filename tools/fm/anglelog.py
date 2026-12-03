"""Angle-steering signals for the log tools (fm-dev-sync-a, the red panda's angle harness).

On the angle harness openpilot steers mostly through the EPAS angle servo (ACM_SteeringControl 0x110) and falls back to
torque (0x120) when the driver's hands take over. turns.py's torque lines only describe the torque share, so it uses
these to say which channel steered each turn, when it switched, when the driver started pushing, how closely the truck
followed openpilot's request and how much the wheel wobbled.

Signals (all from the rlog, nothing new is logged):
  EPAS_AdasStatus (0x390, bus 0) EPAS_EacStatus: 2 = the EPAS is steering on angle
  ACM_SteeringControl (0x110) as sent by openpilot on bus 0: ACM_EacEnabled and ACM_SteeringAngleRequest (left-positive)
  RCM_IMU_LatAccYaw (0x130, bus 0) RCM_IMU_Yaw, deg/s, left-positive: the truck's own yaw rate, so the driven curve
    doesn't depend on the steering ratio
  fmModel.queueGuard: Queue Guard holding a turn behind a car
  park-assist 0x639 / 0x638 on the red panda's park-assist tap (bus 5): the front side and corner ultrasonics (Frankie's
    Dec 3 map: 0x639 bytes 2/4 = driver side/corner, 0x638 bytes 6/4 = passenger side/corner; 2 cm per step, 255 = none)
  gpsLocationExternal: wall clock, for local times
"""
import datetime
import math

import numpy as np

EPAS_ADAS_STATUS = 0x390
ACM_STEERING_CONTROL = 0x110
RCM_LAT_ACC_YAW = 0x130
EAC_ACTIVE = 2
PARK_ASSIST_BUS = 5
PARK_FRONT_LEFT, PARK_FRONT_RIGHT = 0x639, 0x638
PARK_SIDE_CORNER = {PARK_FRONT_LEFT: (2, 4), PARK_FRONT_RIGHT: (6, 4)}  # byte of the side, of the corner
PARK_NONE = 255
PARK_STEP_M = 0.02
PARK_MIN_VALID = 5  # raw: a 0 (blocked or faulted sensor) isn't a reading

PUSH_NM = 1.0         # hand torque toward the turn that counts as pushing it
PUSH_HOLD_S = 0.3     # held this long
FOLLOW_FRAC = 0.5     # of the request's peak: where "follows the request" is measured
WOBBLE_WINDOW_S = 0.5  # wheel wobble = RMS of the wheel angle around its moving average over this window
MIN_SAMPLES = 20


def eac_status(dat) -> int:
  """EPAS_EacStatus: Motorola start bit 35, 3 bits."""
  return (dat[4] >> 1) & 0x7


def angle_request(dat) -> tuple[float, int]:
  """(ACM_SteeringAngleRequest in deg, left-positive; ACM_EacEnabled) from a 0x110 payload."""
  raw = (dat[2] << 7) | (dat[3] >> 1)
  return raw * 0.1 - 1638.4, (dat[1] >> 4) & 0x3


def yaw_rate(dat) -> float:
  """RCM_IMU_Yaw in deg/s, left-positive (Motorola start bit 55, 16 bits, 0.0125, -409.6)."""
  return ((dat[6] << 8) | dat[7]) * 0.0125 - 409.6


def series(drive):
  """{name: (n, 2) array of (t, value)} for 'eac' (EacStatus), 'cmd' (requested angle), 'enabled' (EacEnabled), 'yaw'
  (deg/s) and 'queue' (Queue Guard holding); empty arrays when a log doesn't have them."""
  out = {k: [] for k in ("eac", "cmd", "enabled", "yaw", "queue", "park_left", "park_right")}
  for e in drive.evs:
    w = e.which()
    if w == "can":
      t = drive.t(e)
      for x in e.can:
        if x.src == PARK_ASSIST_BUS and x.address in PARK_SIDE_CORNER and len(x.dat) >= 8:
          side, corner = (park_distance(x.dat[i]) for i in PARK_SIDE_CORNER[x.address])
          out["park_left" if x.address == PARK_FRONT_LEFT else "park_right"].append((t, side, corner))
          continue
        if x.src != 0:
          continue
        if x.address == EPAS_ADAS_STATUS and len(x.dat) >= 5:
          out["eac"].append((t, eac_status(x.dat)))
        elif x.address == RCM_LAT_ACC_YAW and len(x.dat) >= 8:
          out["yaw"].append((t, yaw_rate(x.dat)))
    elif w == "sendcan":
      t = drive.t(e)
      for x in e.sendcan:
        if x.src == 0 and x.address == ACM_STEERING_CONTROL and len(x.dat) >= 4:
          ang, en = angle_request(x.dat)
          out["cmd"].append((t, ang))
          out["enabled"].append((t, en))
    elif w == "fmModel":
      out["queue"].append((drive.t(e), float(getattr(e.fmModel, "queueGuard", False))))
  return {k: np.array(v, float).reshape(-1, 3 if k.startswith("park") else 2) for k, v in out.items()}


def park_distance(raw: int) -> float:
  """A park-assist byte in m, inf for nothing (255) or a 0-ish reading."""
  return math.inf if raw >= PARK_NONE or raw < PARK_MIN_VALID else raw * PARK_STEP_M


def nearest_park(arr, t_from, t_to):
  """(closest side, its time, closest corner, its time) between t_from and t_to; inf / nan where nothing was seen."""
  m = (arr[:, 0] >= t_from) & (arr[:, 0] <= t_to) if len(arr) else np.zeros(0, bool)
  out = []
  for col in (1, 2):
    v = arr[m, col] if len(arr) else np.zeros(0)
    if len(v) and np.isfinite(v).any():
      i = int(np.argmin(v))
      out += [float(v[i]), float(arr[m, 0][i])]
    else:
      out += [math.inf, math.nan]
  return tuple(out)


def steered_on_angle(sig) -> bool:
  """The drive steered on angle at some point (the EPAS reported angle control active)."""
  return bool(len(sig["eac"]) and np.any(sig["eac"][:, 1] == EAC_ACTIVE))


def hold(arr, t, default=0.0):
  """arr's value in force at each time t (last sample at or before it)."""
  t = np.asarray(t, float)
  if not len(arr):
    return np.full(len(t), default)
  i = np.searchsorted(arr[:, 0], t, side="right") - 1
  return np.where(i >= 0, arr[np.clip(i, 0, len(arr) - 1), 1], default)


def driven_curvature(sig, t, v):
  """The truck's curve from its own yaw rate (right-positive, like controlsState.curvature), smoothed over 0.2 s;
  None without yaw in the log."""
  if len(sig["yaw"]) < 2:
    return None
  yaw = np.interp(t, sig["yaw"][:, 0], sig["yaw"][:, 1])
  k = np.where(np.asarray(v) > 1.0, -np.radians(yaw) / np.maximum(v, 1.0), 0.0)
  n = max(1, int(round(0.2 / max(float(np.median(np.diff(t))) if len(t) > 1 else 0.01, 1e-3))))
  return np.convolve(k, np.ones(n) / n, mode="same")


def channel_shares(eac, lat_active):
  """Shares of the openpilot-steered time on angle and on torque, as fractions (nan when openpilot never steered)."""
  la = np.asarray(lat_active, bool)
  if not la.any():
    return float("nan"), float("nan")
  on = (np.asarray(eac) == EAC_ACTIVE) & la
  return float(on.sum() / la.sum()), float((la & ~on).sum() / la.sum())


def switches(t, eac, lat_active):
  """[(t, 'torque' | 'angle')] each time the steering channel changed while openpilot kept steering."""
  la = np.asarray(lat_active, bool)
  on = np.asarray(eac) == EAC_ACTIVE
  out = []
  for i in np.flatnonzero(on[1:] != on[:-1]) + 1:
    if la[i] and la[i - 1]:
      out.append((float(t[i]), "angle" if on[i] else "torque"))
  return out


def push_onset(t, hand, turn_lp, t_from, t_to):
  """When the driver started pushing the wheel into the turn (hand torque toward it over PUSH_NM for PUSH_HOLD_S),
  between t_from and t_to; nan if they didn't. hand is left-positive, turn_lp +1 for a left turn."""
  t, hand = np.asarray(t, float), np.asarray(hand, float)
  m = (t >= t_from) & (t <= t_to)
  idx = np.flatnonzero(m)
  if not len(idx):
    return float("nan")
  push = hand[idx] * turn_lp > PUSH_NM
  start = None
  for j, p in enumerate(push):
    if p and start is None:
      start = j
    elif not p:
      start = None
    if start is not None and t[idx[j]] - t[idx[start]] >= PUSH_HOLD_S:
      return float(t[idx[start]])
  return float("nan")


def follow_ratio(driven, request, mask):
  """Median of driven / requested curvature where the request is at least FOLLOW_FRAC of its peak toward the turn (both
  signed toward the turn) and mask is set: 1.00 = the truck drove exactly the curve asked for, under 1 = wider."""
  driven, request, mask = (np.asarray(x) for x in (driven, request, mask))
  if not len(request) or request.max() <= 0:
    return float("nan")
  m = mask & (request >= FOLLOW_FRAC * request.max())
  if m.sum() < MIN_SAMPLES:
    return float("nan")
  return float(np.median(driven[m] / request[m]))


def wobble(t, angle, mask):
  """RMS (deg) of the wheel angle around its WOBBLE_WINDOW_S moving average, over the samples in mask."""
  t, angle, mask = np.asarray(t, float), np.asarray(angle, float), np.asarray(mask, bool)
  if mask.sum() < MIN_SAMPLES or len(t) < 2:
    return float("nan")
  n = max(1, int(round(WOBBLE_WINDOW_S / max(float(np.median(np.diff(t))), 1e-3))))
  pad = np.pad(angle, (n // 2, n - 1 - n // 2), mode="edge")
  avg = np.convolve(pad, np.ones(n) / n, mode="valid")
  return float(np.sqrt(np.mean((angle - avg)[mask] ** 2)))


def wheel_lag(t, cmd, angle, mask):
  """How long after the angle command the wheel reached half the command's peak (s), on angle only; nan if the window
  wasn't mostly on angle or never got there."""
  t, cmd, angle, mask = (np.asarray(x) for x in (t, cmd, angle, mask))
  if mask.mean() < 0.7 or not len(cmd):
    return float("nan")
  s = np.sign(cmd[np.argmax(np.abs(cmd))])
  pk = float(np.max(s * cmd))
  if pk < 20:
    return float("nan")
  c, a = np.flatnonzero(s * cmd >= pk / 2), np.flatnonzero(s * angle >= pk / 2)
  if not len(c) or not len(a):
    return float("nan")
  return float(t[a[0]] - t[c[0]])


def queue_hold(sig, t_from, t_to):
  """(first, last) drive time Queue Guard held a turn between t_from and t_to, or None."""
  q = sig["queue"]
  if not len(q):
    return None
  m = (q[:, 0] >= t_from) & (q[:, 0] <= t_to) & (q[:, 1] > 0.5)
  return (float(q[m, 0][0]), float(q[m, 0][-1])) if m.any() else None


def clock(drive):
  """A function drive time -> 'HH:MM:SS' local (the PC's time zone), from the GPS clock; None without a GPS fix."""
  for e in drive.evs:
    if e.which() == "gpsLocationExternal" and e.gpsLocationExternal.unixTimestampMillis > 1.6e12:
      wall0 = e.gpsLocationExternal.unixTimestampMillis / 1000 - drive.t(e)
      return lambda t: datetime.datetime.fromtimestamp(wall0 + t).strftime("%H:%M:%S")
  return None
