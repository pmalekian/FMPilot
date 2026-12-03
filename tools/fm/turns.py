#!/usr/bin/env python3
"""Every sharp turn (radius under 40 m, moving) in a drive: what the model asked for, what the truck did, where torque
was held back (at the limit, or still climbing / unwinding at the ramp rate), and how hard and which way the driver's
hands pushed.

usage: turns.py rlog.zst [rlog.zst ...] [--each]
  Segments of one drive are joined, so a turn across a segment boundary is one turn. Times read "--3 +12.4s":
  segment 3, 12.4 s in.

Torque line (counts, left-positive; shares are of the time openpilot was steering in the turn):
  peak sent / limit  most torque sent in the turn, and the limit in force at that moment
  at limit           sent torque within LIMIT_MARGIN of the limit while openpilot asked for at least that much
  climbing           asked for more than was sent, torque still rising: the ramp (3 or 5 per message) is the limit
  held               asked for more than was sent and torque not rising: something else holds it back (hands on the
                     wheel, the driver-torque limiter)
  unwinding          more torque is still being sent than asked for, or the opposite way: the same ramp, on the way down
Timing line: when the model (modelV2 action, or the raw model curve while openpilot isn't steering), openpilot (its
desired curvature, after Turn Lead / Hold / Boost) and the truck each first reached ONSET_FRAC of the turn's tightest
driven curve, searched back up to ONSET_LOOKBACK_S before the turn. Times are relative to the truck. The verdict:
  model late   the model asked less than MODEL_LATE_S before the truck turned in (or never asked that much): the model
               is late, and only Turn Lead / Hold (or you) can start the turn on time
  wheel late   the model asked more than WHEEL_LATE_S before the truck turned in: the request was there, the steering
               followed slowly (torque ramp, controller)
  on time      in between
These thresholds are working guesses, to sort turns, not limits of anything.
Path timing (fm-dev-max d189ccc): the same line also says when the model's planned path started curving, read the way
Turn Lead reads it (a circle from the truck through the path point LEAD_S ahead, LEAD_MIN_M to LEAD_MAX_M), and when the
model's request did, each at ONSET_FRAC of its own peak (so a driver-tightened turn doesn't make the request look late).
"request lags path" is the late turn-in Turn Lead covers; the drive's median over openpilot-steered turns is printed at
the end.
Release line (only for turns where you pressed the wheel into the turn while openpilot steered): how long you pressed
into it, the most and average torque openpilot sent against you meanwhile, and when you let go: what was still being
sent out of the turn, how far the wheel then went past center (within RELEASE_LOOK_S) and how long openpilot's torque
kept pushing it that way after it crossed center. With Release Guard on (fmControls.releaseGuard; carControlSP.releaseGuard before fm-dev-sync) also the
share of the pressing time it limited the push and the most it cut; "guard off" when it never ran in this log.

Assist line (fmControls.turnAssist; carControlSP.turnAssist from Nov 13, 2026 until fm-dev-sync): which Turn Assist part acted in the turn, from up to
ONSET_LOOKBACK_S before it to RELEASE_LOOK_S after: where the turn came from (blinker, Carry-Through), each part that
added more than ASSIST_MIN 1/m (Turn Lead, Hold Adds Your Steering, Hold Path Source, Turn Hold's floor, Turn Boost,
Turn Nudge, a fading hold) with when it first and last acted and the most it added, Turn Hold's release (time, reason,
degrees turned), early corrections, what was asked at the truck's turn-in (model alone or which part added the most),
and "kept past the model": the time after the truck's tightest point that the request stayed more than ASSIST_MIN
tighter than the model.

The limit is the logged `fmCarState.steerCap` (`carStateSP.fmSteerCap` before fm-dev-sync) frame by frame (so Max Torque, the 95% cap past 90 degrees and the
speed curve all count). Logs from before it existed fall back to the base speed curve, and logs without
`carOutput.torqueOutputCan` use the logged torque times the same curve.

Angle line (fm-dev-sync-a's angle harness; anglelog.py): only for drives where the EPAS steered on angle. Which channel
steered the turn (shares of the openpilot-steered time), when it switched (relative to the truck's turn-in), when you
started pushing the wheel into the turn (over 1 Nm for 0.3 s) and the radius openpilot was asking for at that moment,
how closely the truck followed openpilot's request mid-turn on each channel (driven / asked curvature where the request
is at least half its peak and you weren't pressing: 1.00 exact, under 1 wider, over 1 tighter), the driven radius from
the truck's own yaw rate, how long the wheel took to follow the angle command, the wheel's wobble (deg RMS around its
0.5 s average while openpilot steered) and whether Queue Guard held the turn. On these drives the torque line covers
only the torque share, and the hands split (made for torque) says little.

Hand torque is the column's torsion bar, which also twists when openpilot's torque turns a loosely held wheel. That
reaction always reads AGAINST openpilot's torque, so while openpilot steers the hands are split by openpilot's sent
torque: "with" it is certainly the driver helping; "against" it is the driver resisting OR the wheel's reaction, which
this sensor can't tell apart. While the driver steers alone, "into the turn" is the driver's own effort.
"""
import math

import numpy as np

import anglelog
from fmlog import FM_PART_MSGS, MPH, fm_part, load_drives, log_args, model_name, model_requests, pct, split_runs

TURN_RADIUS_M = 40.0
HANDS_NM = 0.5     # column torque that counts as pushing
SENT_MIN = 0.05    # openpilot torque (fraction of max) that counts as steering one way
LIMIT_MARGIN = 5   # counts: sent torque this close to the limit is at it
RAMP_GAP = 20      # counts: asked and sent further apart than this means the ramp (or something else) holds it back
# Rivian base speed curve (m/s -> counts), the scale of carControl.actuators.torque. Mirrors
# CarControllerParams.STEER_MAX_LOOKUP in opendbc/car/rivian/values.py; a test keeps the two equal.
STEER_MAX_LOOKUP = ([9, 13, 25, 27], [385, 350, 295, 275])
ONSET_FRAC = 0.3        # of the turn's tightest driven curve
ONSET_LOOKBACK_S = 4.0  # s before the turn window to look for the start of the request
LEAD_S, LEAD_MIN_M, LEAD_MAX_M = 1.3, 4.0, 14.0  # Turn Lead's look-ahead (fm_turn_assist.py)
PATH_STEERED = 0.8  # share of the turn openpilot steered for its request-behind-path lag to count in the median
MODEL_LATE_S = 0.3
WHEEL_LATE_S = 0.8
PRESS_CURVATURE = 0.003  # 1/m: the truck already turning that way (as Release Guard and Hold Adds Your Steering)
RELEASE_LOOK_S = 2.0    # s after letting go to look for the wheel passing center
PRESS_MIN_S = 0.3       # s: shorter presses into the turn get no release line
PRESS_GAP_S = 0.2       # s: breaks shorter than this are one press
ASSIST_MIN = 0.003  # 1/m: an assist part adding less than this doesn't count as acting
ASSIST_PARTS = (("lead", "Turn Lead"), ("driverAdds", "your steering (Hold Adds)"), ("holdPath", "Hold Path Source"),
                ("holdFloor", "Turn Hold floor"), ("boost", "Turn Boost"), ("nudge", "Turn Nudge"),
                ("exitFade", "hold fading out"))
RELEASE_NAMES = {"driverAgainst": "you steered against the turn", "maxTurned": "75 deg limit", "maxTime": "8 s limit",
                 "modelExit": "the model let go"}
AMBIGUOUS_NOTE = ("* against openpilot = you resisting OR the loose wheel's reaction to openpilot's torque; the column "
                  "sensor can't tell them apart")


def hand_split(hand, sent, lat_active, turn_lp):
  """Where the hands pushed during one turn. All torques left-positive (Nm for hands, fraction of max for sent);
  turn_lp is +1 for a left turn, -1 for a right one. Returns percentages of the openpilot-steered time pushing
  with / against openpilot's torque, and of the driver-steered time pushing into the turn (nan when there was none)."""
  hand, sent, lat_active = np.asarray(hand, float), np.asarray(sent, float), np.asarray(lat_active, bool)
  pushing = np.abs(hand) > HANDS_NM
  op = lat_active & (np.abs(sent) > SENT_MIN)
  pct = lambda m, n: float(np.sum(m) / np.sum(n) * 100) if np.any(n) else float("nan")  # noqa: E731
  return {
    "with_op": pct(op & pushing & (np.sign(hand) == np.sign(sent)), op),
    "against_op": pct(op & pushing & (np.sign(hand) != np.sign(sent)), op),
    "driver_into": pct(~lat_active & pushing & (np.sign(hand) == turn_lp), ~lat_active),
  }


def torque_limits(asked, sent, limit, lat_active):
  """Where openpilot's torque was held back during one turn. asked, sent and limit are in counts, left-positive for
  asked and sent, one value per frame at a steady rate; limit is the most that could be sent at that moment.
  Returns percentages of the openpilot-steered frames (nan when openpilot never steered) for the torque sitting at the
  limit, still climbing toward what was asked, held below it (not rising), and unwinding (still more sent than asked
  for, or the opposite way), plus the peak sent (absolute) and the limit in force at that peak."""
  asked, sent, limit = (np.asarray(x, float) for x in (asked, sent, limit))
  la = np.asarray(lat_active, bool)
  if not la.any():
    return {"at_limit": np.nan, "climbing": np.nan, "held": np.nan, "unwinding": np.nan, "peak": 0.0, "limit": 0.0}
  a, s = np.abs(asked), np.abs(sent)
  same = asked * sent >= 0
  rising = np.diff(s, prepend=s[0]) > 0
  if len(s) > 1:
    rising[0] = rising[1]  # the first frame has nothing before it to compare with
  at_limit = la & same & (s >= limit - LIMIT_MARGIN) & (a >= limit - LIMIT_MARGIN)
  below = la & same & ~at_limit & (a - s > RAMP_GAP)
  unwinding = la & ~at_limit & ((~same & (s > RAMP_GAP)) | (same & (s - a > RAMP_GAP)))
  share = lambda m: float(m.sum() / la.sum() * 100)  # noqa: E731
  pk = int(np.argmax(np.where(la, s, -1.0)))
  return {"at_limit": share(at_limit), "climbing": share(below & rising), "held": share(below & ~rising),
          "unwinding": share(unwinding), "peak": float(s[pk]), "limit": float(limit[pk])}


def onset_time(t, toward, threshold, end):
  """Time the signal (toward the turn, positive) last rose to the threshold before index end, or nan if it was below
  it at end."""
  above = np.asarray(toward[:end + 1], float) >= threshold
  if not len(above) or not above[-1]:
    return float("nan")
  below = np.flatnonzero(~above)
  return float(t[below[-1] + 1] if below.size else t[0])


def path_curvature(x, y, v):
  """Curvature (right-positive, like modelV2's y) of the circle from the truck, tangent to its heading, through the
  planned path point LEAD_S ahead (by distance, clipped to LEAD_MIN_M..LEAD_MAX_M). nan without a usable path."""
  x, y = np.asarray(x, float), np.asarray(y, float)
  d = float(np.clip(LEAD_S * v, LEAD_MIN_M, LEAD_MAX_M))
  if len(x) < 2 or x[-1] < d or np.any(np.diff(x) <= 0):
    return float("nan")
  py = float(np.interp(d, x, y))
  return 2 * py / (d * d + py * py)


def own_onset(t, sig, t_from, t_to):
  """When sig (signed toward the turn) last rose above ONSET_FRAC of its own peak in [t_from, t_to], before that
  peak. nan without a peak toward the turn, or if it was already above at t_from."""
  t, sig = np.asarray(t, float), np.asarray(sig, float)
  m = (t >= t_from) & (t <= t_to) & ~np.isnan(sig)
  tt, ss = t[m], sig[m]
  if not len(ss) or ss.max() <= 0:
    return float("nan")
  i = int(np.argmax(ss))
  below = np.flatnonzero(ss[:i + 1] < ONSET_FRAC * ss[i])
  return float(tt[below[-1] + 1]) if len(below) else float("nan")


def path_series(drive, cs):
  """[(t, planned-path curvature)] per modelV2 frame (see path_curvature), at the truck's speed then."""
  out = []
  for e in drive.evs:
    if e.which() == "modelV2":
      t, p = drive.t(e), e.modelV2.position
      v = float(np.interp(t, cs[:, 0], cs[:, 1])) if len(cs) else 0.0
      out.append((t, path_curvature(list(p.x), list(p.y), v)))
  return np.array(out, float).reshape(-1, 2)


def turn_timing(t, model, openpilot, truck, peak):
  """Onsets of the model's request, openpilot's request and the truck's curve (all toward the turn, 1/m) at ONSET_FRAC
  of the truck's curve at index peak, relative to the truck, and a verdict ('model late', 'wheel late', 'on time')."""
  thr = ONSET_FRAC * truck[peak]
  truck_on = onset_time(t, truck, thr, peak)
  model_on, op_on = onset_time(t, model, thr, peak), onset_time(t, openpilot, thr, peak)
  model_lead = truck_on - model_on if np.isfinite(model_on) else -np.inf
  verdict = "model late" if model_lead < MODEL_LATE_S else ("wheel late" if model_lead > WHEEL_LATE_S else "on time")
  return {"truck": truck_on, "model": model_on - truck_on, "openpilot": op_on - truck_on, "verdict": verdict}


def series(drive):
  cs, ctl, cc, md, co, sp, rg = [], [], [], [], [], [], []
  for e in drive.evs:
    w = e.which()
    if w not in ("carState", "controlsState", "carControl", "carOutput", "carStateSP", "carControlSP", "fmCarState",
                 "fmControls"):
      continue
    t = drive.t(e)
    if w == "carState":
      c = e.carState
      cs.append((t, c.vEgo, c.steeringAngleDeg, float(c.steeringPressed), c.steeringTorque, c.vEgoRaw))
    elif w == "controlsState":
      lat = e.controlsState.lateralControlState
      ts = getattr(lat, lat.which())
      ctl.append((t, e.controlsState.curvature, e.controlsState.desiredCurvature, getattr(ts, "output", np.nan)))
    elif w == "carControl":
      cc.append((t, float(e.carControl.latActive), e.carControl.actuators.torque))
    elif w in FM_PART_MSGS["steerCap"] or w in FM_PART_MSGS["releaseGuard"]:
      if (cap := fm_part(e, "steerCap")) is not None:
        sp.append((t, cap))
      if (g := fm_part(e, "releaseGuard")) is not None:
        rg.append((t, float(g.active), abs(g.cut), g.limit))
    else:
      out = e.carOutput.actuatorsOutput
      co.append((t, out.torque, out.torqueOutputCan))
  co = co or [(0.0, 0.0, 0.0)]
  sp = sp or [(0.0, 0.0)]
  rg = rg or [(0.0, 0.0, 0.0, 0.0)]
  md = model_requests(drive)
  return [np.array(x, float) for x in (cs, ctl, cc)] + [md, np.array(co, float), np.array(sp, float), np.array(rg, float)]


def torque_counts(tt, cs, cc, co, sp):
  """(asked, sent, limit) in counts over the times tt, and a note when something had to be worked out from the speed
  curve because the log lacks it (logs from before carStateSP.fmSteerCap / carOutput.torqueOutputCan existed)."""
  at = lambda arr, c: np.interp(tt, arr[:, 0], arr[:, c])  # noqa: E731
  scale = np.interp(at(cs, 5), *STEER_MAX_LOOKUP)
  asked = at(cc, 2) * scale
  can = at(co, 2)
  sent = can if np.any(can != 0) else at(co, 1) * scale
  cap = at(sp, 1)
  notes = []
  if not np.any(cap > 0):
    cap = scale
    notes.append("limit from the speed curve")
  if not np.any(can != 0):
    notes.append("sent from the logged torque")
  return asked, sent, cap, notes


def release_check(t, ang, hand, pressed, curv, sent, lat_active, turn_lp, guard_active=None, guard_cut=None,
                  guard_logged=False):
  """The release line's numbers, or None when you didn't press into the turn for PRESS_MIN_S while openpilot steered.
  Angle, hand and sent are left-positive, curv right-positive, turn_lp the turn's side (+1 left). The longest press into
  the turn is the one checked (not a short catch afterwards); 'released' is False when the log ends (or the window does)
  before you let go."""
  toward = -np.asarray(curv) * turn_lp  # the truck's curve toward the turn
  into_all = pressed & lat_active & (np.asarray(hand) * turn_lp > 0) & (toward > PRESS_CURVATURE)
  if not into_all.any():
    return None
  dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.01
  runs = []
  for r in split_runs(t, into_all):
    if runs and t[r[0]] - t[runs[-1][-1]] < PRESS_GAP_S:
      runs[-1] = [runs[-1][0], int(r[-1])]
    else:
      runs.append([int(r[0]), int(r[-1])])
  run = max(runs, key=lambda r: t[r[-1]] - t[r[0]])
  into = np.zeros(len(t), bool)
  into[run[0]:run[-1] + 1] = into_all[run[0]:run[-1] + 1]
  if into.sum() * dt < PRESS_MIN_S:
    return None
  against = np.clip(-np.asarray(sent) * turn_lp, 0, None)  # sent out of the turn
  out = {"press_s": into.sum() * dt, "against_max": against[into].max(), "against_avg": against[into].mean(),
         "released": False}
  if guard_logged and guard_active is not None:
    out["guard_share"] = float(np.mean(guard_active[into] > 0.5))
    out["guard_cut"] = float(np.max(guard_cut[into])) if len(guard_cut[into]) else 0.0
  last = int(np.where(into)[0][-1])
  after = np.where(~pressed[last + 1:])[0]
  if not len(after):
    return out
  rel = last + 1 + int(after[0])
  end = int(np.searchsorted(t, t[rel] + RELEASE_LOOK_S))
  side = np.asarray(ang[rel:end]) * turn_lp  # positive while still on the turn's side
  out.update(released=True, t=t[rel], at_release=against[rel], crossed=False, past_deg=0.0, push_past_s=0.0)
  cross = np.where(side <= 0)[0]
  if len(cross):
    c = rel + int(cross[0])
    out.update(crossed=True, past_deg=float(max(-side.min(), 0.0)), at_center=against[c])
    pushing = against[c:end] > 0
    out["push_past_s"] = (int(np.argmin(pushing)) if not pushing.all() else len(pushing)) * dt
  return out


def assist_series(drive):
  """Turn Assist (carControlSP.turnAssist, fmControls.turnAssist from fm-dev-sync) as {field: array} with 't', or None
  when this log doesn't have it. Turn Boost's field is 0 in the new layout (dropped)."""
  rows = []
  for e in drive.evs:
    if e.which() not in FM_PART_MSGS["turnAssist"] or (ta := fm_part(e, "turnAssist")) is None:
      continue
    rows.append((drive.t(e), ta.sign, str(ta.source), ta.requestIn, ta.requestOut, ta.lead, ta.driverAdds, ta.holdPath,
                 ta.holdFloor, getattr(ta, "boost", 0.0), ta.nudge, ta.exitFade, ta.holdActive, str(ta.releaseReason), ta.turned,
                 ta.earlyCorrection, ta.leadYield, ta.restarts))
  if not rows or not any(r[3] != 0.0 or r[1] != 0 for r in rows):
    return None
  names = ("t", "sign", "source", "requestIn", "requestOut", "lead", "driverAdds", "holdPath", "holdFloor", "boost", "nudge",
           "exitFade", "holdActive", "releaseReason", "turned", "earlyCorrection", "leadYield", "restarts")
  cols = list(zip(*rows, strict=True))
  return {n: np.array(c, dtype=object if n in ("source", "releaseReason") else float) for n, c in zip(names, cols, strict=True)}


def assist_summary(ta, lo, hi, turn_sign, truck_in_t, peak_t):
  """What Turn Assist did between drive times lo and hi in a turn whose curvature sign is turn_sign (+1 right)."""
  m = (ta["t"] >= lo) & (ta["t"] <= hi)
  if not m.any():
    return None
  q = {k: v[m] for k, v in ta.items()}
  t = q["t"]
  mine = q["sign"] == turn_sign
  out = {"sources": sorted({s for s, x in zip(q["source"], mine, strict=True) if x and s != "none"}), "parts": []}
  for key, name in ASSIST_PARTS:
    act = mine & (q[key] > ASSIST_MIN)
    if act.any():
      out["parts"].append((name, t[act][0], t[act][-1], float(q[key][act].max())))
  carry = mine & (q["source"] == "carry")
  out["carry"] = (t[carry][0], t[carry][-1]) if carry.any() else None
  rel = np.flatnonzero(mine & (q["releaseReason"] != "none"))
  out["release"] = None
  if len(rel):
    i = rel[0]
    out["release"] = (t[i], str(q["releaseReason"][i]), float(q["turned"][i]))
  out["early_s"] = float(np.sum(mine & (q["earlyCorrection"] > 0.5)) * np.median(np.diff(t))) if len(t) > 1 else 0.0
  # Turn Lead Yields to Your Hands (1 paused, 2 off) and Stop Before Turning Starts Over (count), Nov 20 2026 logs on
  paused, off = mine & (q["leadYield"] == 1), mine & (q["leadYield"] == 2)
  out["lead_paused"] = t[paused][0] if paused.any() else None
  out["lead_off"] = t[off][0] if off.any() else None
  out["restarts"] = int(q["restarts"][mine].max()) if mine.any() else 0
  # at the truck's turn-in: model alone, or which part added the most
  i = int(np.clip(np.searchsorted(t, truck_in_t), 0, len(t) - 1))
  adds = [(float(q[k][i]), name) for k, name in ASSIST_PARTS if mine[i]]
  best = max(adds, default=(0.0, ""))
  out["at_turn_in"] = best[1] if best[0] > ASSIST_MIN else "model"
  # kept past the model: after the truck's tightest point, the request still tighter than the model
  toward_in, toward_out = turn_sign * q["requestIn"], turn_sign * q["requestOut"]
  past = mine & (t >= peak_t) & (toward_out - toward_in > ASSIST_MIN)
  out["kept_past_s"] = float(np.sum(past) * np.median(np.diff(t))) if len(t) > 1 and past.any() else 0.0
  return out


def find_turns(t, curv, v):
  """(start, end) index windows of turns tighter than TURN_RADIUS_M lasting over 1 s, padded 0.6 s before and 0.2 s
  after, never across a gap in the log."""
  turning = (np.abs(curv) > 1 / TURN_RADIUS_M) & (v > 1.5)
  out = []
  for r in split_runs(t, turning):
    if t[r[-1]] - t[r[0]] > 1:
      a, b = r[0], r[-1] + 1
      while a > 0 and r[0] - a < 60 and t[a] - t[a - 1] < 1:
        a -= 1
      while b < len(t) - 1 and b - r[-1] < 20 and t[b + 1] - t[b] < 1:
        b += 1
      out.append((a, b))
  return out


def main(drive):
  cs, ctl, cc, md, co, sp, rg = series(drive)
  if not len(cs) or not len(ctl):
    print(f"{drive.label()}: no carState / controlsState")
    return
  at = lambda arr, t, c: np.interp(t, arr[:, 0], arr[:, c])  # noqa: E731
  t, curv = ctl[:, 0], ctl[:, 1]
  v = at(cs, t, 1)
  turns = find_turns(t, curv, v)
  guard_logged = bool(np.any(rg[:, 3] > 0))
  ta = assist_series(drive)
  kp = path_series(drive, cs)
  lags = []
  sig = anglelog.series(drive)
  angle_drive = anglelog.steered_on_angle(sig)
  clk = anglelog.clock(drive)
  print(f"{drive.label()}: model {model_name(drive.evs)}, {len(turns)} sharp turns"
        + (" (angle steering: see the angle line; the torque line covers only the torque share)" if angle_drive else ""))
  if turns:
    print(f"  {AMBIGUOUS_NOTE}")
  for a, b in turns:
    tt = t[a:b]
    la = at(cc, tt, 1) > 0.5
    ang, hand = at(cs, tt, 2), at(cs, tt, 4)
    mk, ak = np.abs(at(md, tt, 1)), np.abs(curv[a:b])
    big = np.abs(ang) > 30
    turn_lp = np.sign(np.mean(ang[big])) if big.any() else np.sign(np.mean(ang))  # angle is left-positive
    h = hand_split(hand, at(co, tt, 1), la, turn_lp)
    print(f"  {drive.where(tt[0])}{' ' + clk(tt[0]) if clk else ''} {np.mean(v[a:b]) * MPH:4.1f} mph {'L' if turn_lp > 0 else 'R'} | openpilot steering "
          f"{la.mean() * 100:3.0f}% | wheel max {np.abs(ang).max():4.0f} deg | tightest asked r {1 / max(mk.max(), 1e-4):5.1f} m, "
          f"driven r {1 / max(ak.max(), 1e-4):5.1f} m | hands "
          f"{np.abs(hand).mean():.2f} Nm avg; openpilot steering: with it {pct(h['with_op'])}, against it* {pct(h['against_op'])}; "
          f"you steering: into the turn {pct(h['driver_into'])}")
    onset, lag = print_timing(drive, t, ctl, md, curv, a, b, turn_lp, kp)
    if la.mean() > PATH_STEERED and np.isfinite(lag):
      lags.append(lag)
    if ta is not None and onset is not None:
      print_assist(drive, ta, t, a, b, turn_lp, *onset)
    if angle_drive and onset is not None:
      print_angle(drive, sig, t, cs, cc, ctl, curv, a, b, turn_lp, *onset)
    asked, sent, cap, notes = torque_counts(tt, cs, cc, co, sp)
    q = torque_limits(asked, sent, cap, la)
    if np.isnan(q["at_limit"]):
      print("      torque: openpilot not steering")
      continue
    print(f"      torque: peak sent {q['peak']:3.0f} of {q['limit']:3.0f} limit | at limit {pct(q['at_limit'])}, climbing "
          f"{pct(q['climbing'])}, held {pct(q['held'])}, unwinding {pct(q['unwinding'])}"
          + (f"  ({'; '.join(notes)})" if notes else ""))
    print_release(drive, t, cs, cc, co, sp, rg, curv, a, b, turn_lp, guard_logged)
  if lags:
    print(f"  request lags path: median {np.median(lags):+.1f} s over {len(lags)} openpilot-steered turns "
          f"(range {min(lags):+.1f} to {max(lags):+.1f})")


def angle_summary(sig, t, cs, cc, ctl, curv, a, b, turn_lp, truck_in_t, peak_t):
  """The angle line's numbers for the turn window [a, b), looking back up to ONSET_LOOKBACK_S before the truck's
  turn-in for the push (see the module doc). Times are drive times."""
  start = a
  while start > 0 and truck_in_t - t[start - 1] <= ONSET_LOOKBACK_S and t[start] - t[start - 1] < 1:
    start -= 1
  tw = t[start:b]
  at = lambda arr, c: np.interp(tw, arr[:, 0], arr[:, c])  # noqa: E731
  v, ang, pressed, hand = at(cs, 1), at(cs, 2), at(cs, 3) > 0.5, at(cs, 4)
  la = at(cc, 1) > 0.5
  eac = anglelog.hold(sig["eac"], tw)
  on = (eac == anglelog.EAC_ACTIVE) & la
  toward = lambda x: -turn_lp * np.asarray(x, float)  # noqa: E731  curvature is right-positive, turn_lp left-positive
  yaw_k = anglelog.driven_curvature(sig, tw, v)
  driven = toward(yaw_k if yaw_k is not None else curv[start:b])
  request = toward(ctl[start:b, 2])
  w = tw >= t[a]  # the turn itself, without the look-back
  angle_share, torque_share = anglelog.channel_shares(eac[w], la[w])
  out = {"angle": angle_share, "torque": torque_share, "switches": anglelog.switches(tw[w], eac[w], la[w]),
         "driven_r": 1 / max(float(driven[w].max()), 1e-4), "yaw": yaw_k is not None}
  out["push"] = anglelog.push_onset(tw, hand, turn_lp, truck_in_t - ONSET_LOOKBACK_S, peak_t)
  out["push_r"] = float("nan")
  if np.isfinite(out["push"]):
    k = float(np.interp(out["push"], tw, request))
    out["push_r"] = 1 / k if k > 1e-3 else float("inf")
  out["follow_angle"] = anglelog.follow_ratio(driven[w], request[w], (on & ~pressed)[w])
  out["follow_torque"] = anglelog.follow_ratio(driven[w], request[w], (la & ~on & ~pressed)[w])
  cmd = anglelog.hold(sig["cmd"], tw)
  out["lag"] = anglelog.wheel_lag(tw[w], cmd[w], ang[w], on[w])
  out["wobble"] = anglelog.wobble(tw, ang, la & w)
  out["queue"] = anglelog.queue_hold(sig, tw[0], peak_t)
  # the front parking sensors on the inside and outside of the turn (turn_lp +1 = left)
  inside, outside = ("park_left", "park_right") if turn_lp > 0 else ("park_right", "park_left")
  out["park_in"] = anglelog.nearest_park(sig[inside], t[a], t[b - 1]) if len(sig[inside]) else None
  out["park_out"] = anglelog.nearest_park(sig[outside], t[a], t[b - 1]) if len(sig[outside]) else None
  return out


def print_angle(drive, sig, t, cs, cc, ctl, curv, a, b, turn_lp, truck_in_t, peak_t):
  q = angle_summary(sig, t, cs, cc, ctl, curv, a, b, turn_lp, truck_in_t, peak_t)
  if np.isnan(q["angle"]):
    return  # openpilot not steering: the torque line says so
  rel = lambda x: f"{x - truck_in_t:+.1f} s"  # noqa: E731
  line = f"      angle: on angle {pct(q['angle'] * 100)}, torque {pct(q['torque'] * 100)}"
  if q["switches"]:
    line += " | " + ", ".join(f"to {ch} {rel(ts)}" for ts, ch in q["switches"][:4])
  if np.isfinite(q["push"]):
    asked = "straight" if q["push_r"] > 999 else f"r {q['push_r']:.0f} m"
    line += f" | you pushed into it from {rel(q['push'])} (openpilot asking {asked} then)"
  fa, ft = q["follow_angle"], q["follow_torque"]
  if np.isfinite(fa) or np.isfinite(ft):
    line += " | follows the request: " + ", ".join(f"x{x:.2f} on {n}" for x, n in ((fa, "angle"), (ft, "torque")) if np.isfinite(x))
  line += f" | driven r {q['driven_r']:.1f} m{' (yaw)' if q['yaw'] else ''}"
  if np.isfinite(q["lag"]):
    line += f" | wheel lag {q['lag']:.2f} s"
  if np.isfinite(q["wobble"]):
    line += f" | wobble {q['wobble']:.1f} deg"
  if q["queue"]:
    line += f" | Queue Guard held {rel(q['queue'][0])}..{rel(q['queue'][1])}"
  if q["park_in"] is not None:
    line += " | " + park_text(q["park_in"], q["park_out"], rel)
  print(line)


def park_text(inside, outside, rel):
  """'inside side 0.74 m at +1.2 s, corner none; outside 0.62 m': the closest the front parking sensors read in the turn"""
  def one(d, t):
    return "none" if not math.isfinite(d) else f"{d:.2f} m at {rel(t)}"
  out_min = min(outside[0], outside[2]) if outside is not None else math.inf
  return (f"inside side {one(inside[0], inside[1])}, corner {one(inside[2], inside[3])}; outside "
          + ("none" if not math.isfinite(out_min) else f"{out_min:.2f} m"))


def print_release(drive, t, cs, cc, co, sp, rg, curv, a, b, turn_lp, guard_logged):
  """The release line for the turn window [a, b), carried on RELEASE_LOOK_S past it to see the wheel cross center."""
  end = min(int(np.searchsorted(t, t[b - 1] + RELEASE_LOOK_S)), len(t))
  while end > b and t[end - 1] - t[b - 1] > RELEASE_LOOK_S + 1:
    end -= 1
  tt = t[a:end]
  at = lambda arr, c: np.interp(tt, arr[:, 0], arr[:, c])  # noqa: E731
  _, sent, _, _ = torque_counts(tt, cs, cc, co, sp)
  r = release_check(tt, at(cs, 2), at(cs, 4), at(cs, 3) > 0.5, curv[a:end], sent, at(cc, 1) > 0.5, turn_lp,
                    at(rg, 1), at(rg, 2), guard_logged)
  if r is None:
    return
  guard = "guard off"
  if "guard_share" in r:
    guard = f"guard on {pct(r['guard_share'])} of it, cut up to {r['guard_cut']:.1f} m/s^2"
  line = (f"      release: you pressed into the turn {r['press_s']:.1f} s, openpilot against you max {r['against_max']:3.0f} "
          f"avg {r['against_avg']:3.0f} ({guard})")
  if not r["released"]:
    line += " | still pressing at the end"
  elif not r["crossed"]:
    line += f" | let go at {drive.where(r['t'])}: {r['at_release']:3.0f} still pushing out, wheel stayed on the turn's side"
  else:
    line += (f" | let go at {drive.where(r['t'])}: {r['at_release']:3.0f} still pushing out, {r['at_center']:3.0f} at center, "
             f"wheel {r['past_deg']:3.0f} deg past center, pushed past center {r['push_past_s']:.2f} s")
  print(line)


def print_assist(drive, ta, t, a, b, turn_lp, truck_in_t, peak_t):
  """The assist line for the turn window [a, b): ONSET_LOOKBACK_S before it to RELEASE_LOOK_S after."""
  turn_sign = -int(turn_lp)  # curvature is right-positive, turn_lp left-positive
  q = assist_summary(ta, t[a] - ONSET_LOOKBACK_S, t[b - 1] + RELEASE_LOOK_S, turn_sign, truck_in_t, peak_t)
  if q is None:
    return
  if not q["sources"] and not q["parts"]:
    print("      assist: none (no turn desire)")
    return
  src = " + ".join({"desire": "blinker", "carry": "Carry-Through"}.get(x, x) for x in q["sources"]) or "none"
  parts = "; ".join(f"{name} {drive.where(t0)}..{t1 - t0:+.1f} s max {mx:.3f}" for name, t0, t1, mx in q["parts"]) or "nothing added"
  line = f"      assist: from {src} | {parts} | at turn-in: {q['at_turn_in']}"
  if q["carry"]:
    line += f" | carry {drive.where(q['carry'][0])}..{q['carry'][1] - q['carry'][0]:+.1f} s"
  if q["release"]:
    rt, why, deg = q["release"]
    line += f" | hold released {drive.where(rt)} ({RELEASE_NAMES.get(why, why)}, {deg:.0f} deg turned)"
  if q["early_s"] >= 0.05:
    line += f" | early correction {q['early_s']:.1f} s"
  if q["lead_paused"] is not None:
    line += f" | Turn Lead paused by your hands {drive.where(q['lead_paused'])}"
  if q["lead_off"] is not None:
    line += f" | Turn Lead off by your hands {drive.where(q['lead_off'])}"
  if q["restarts"]:
    line += f" | started over after a stop x{q['restarts']}"
  line += f" | kept past the model {q['kept_past_s']:.1f} s"
  print(line)


def print_timing(drive, t, ctl, md, curv, a, b, turn_lp, kp=None):
  """The timing line for the turn window [a, b), looking back up to ONSET_LOOKBACK_S without crossing a gap in the log.
  kp: the planned path's curvature (path_series). Returns ((truck turn-in time, truck's tightest time) or None, the
  model request's lag behind the path in s or nan)."""
  start = a
  while start > 0 and t[a] - t[start - 1] <= ONSET_LOOKBACK_S and t[start] - t[start - 1] < 1:
    start -= 1
  toward = lambda x: -turn_lp * np.asarray(x, float)  # noqa: E731  curvature is right-positive, turn_lp left-positive
  tw = t[start:b]
  truck = toward(curv[start:b])
  model = toward(np.interp(tw, md[:, 0], md[:, 1])) if len(md) else np.zeros_like(tw)
  op = toward(ctl[start:b, 2])
  peak = int(np.argmax(truck))
  if truck[peak] <= 0:
    return None, float("nan")
  q = turn_timing(tw, model, op, truck, peak)
  rel = lambda x: "never" if np.isnan(x) else f"{x:+.1f} s"  # noqa: E731
  lag, path_txt = float("nan"), ""
  if kp is not None and len(kp):
    t_from, t_to = tw[0], tw[peak] + 1.0
    o_path = own_onset(kp[:, 0], toward(kp[:, 1]), t_from, t_to)
    o_req = own_onset(md[:, 0], toward(md[:, 1]), t_from, t_to) if len(md) else float("nan")
    lag = o_req - o_path
    path_txt = f" | path curved {rel(o_path - q['truck'])}, request lags path {rel(lag)}"
  print(f"      timing: truck turned in at {drive.where(q['truck'])} | model asked {rel(q['model'])}, openpilot asked "
        f"{rel(q['openpilot'])} (before is -) | {q['verdict']}{path_txt}")
  return (q["truck"], tw[peak]), lag


if __name__ == "__main__":
  args = log_args(__doc__).parse_args()
  for d in load_drives(args.rlog, args.each):
    main(d)
