"""
FM Pilot: Follow the Plan in Turns (FM_TurnFollowPlan, off by default, Dec 8 2026). FM original (Frankie Malekian),
ported unchanged to AdventurePilot from FM Pilot c6f282951 (fm-evp-tt). EVPilot port of FM Pilot's
58daffc9 (Turn Assist's Follow the Plan), standalone because EVPilot has no Turn Assist, and reading the plan 1 s ahead
instead of 0.3 s.

During a blinker turn (the model's turn desire, modelDataV2SP.laneTurnDirection: full under 15 mph, gone by 20, faded in
and out over FADE_TIME) the model's request is kept within a band around its own planned path's curve LOOK s ahead (yaw
rate over planned speed, as modeld turns a plan into a request; low-passed over TAU): within BAND of it plus MARGIN, on
either side. Where request and plan agree nothing changes.

Why 1 s (Dec 8, EVPilot's model on angle): at 0.3 s the plan was as late as the request in every turn checked, so the
0.3 s version changed nothing. Read 1 s ahead, the plan starts the turn earlier: 0000014e --5 +47 s (a creep into a
right, Frankie took over at +47.6 s) the request was 0.005-0.007 1/m, guarded 0.023-0.027; 0000014f --7 +58.8 s (a
pull-away right that turned in late and then cut in tight, bookmarked) 0.003 -> 0.012, the turn-in starting ~0.5 s
sooner. 0000014f --3 +55 s (stopped at the line) barely changed: the plan itself showed no turn while stopped.

Queued car gate (Dec 9): no plan boost while a slow or stopped car is in the truck's path within GATE_LEAD
(radarState.leadOne under GATE_LEAD_SPEED), and for GATE_HOLD after it is last seen (turning toward the turn takes it
out of the radar's view). 00000154 --11 +42.4 s (Dec 8 21:18, Chronos, left blinker turn rolling up at 9 mph to a car
stopped 19-25 m ahead): Chronos asked 0.002-0.005 1/m left, the plan 1 s ahead pulled it to 0.035 and the wheel to
102 deg toward the stopped car before Frankie steered right and braked; with the gate the request stays Chronos's own.
Only a car seen for GATE_SEEN while the wheel is still less than GATE_WHEEL into the turn counts: mid-turn the radar
flickers onto parked cars and cross traffic around the corner (00000147 --5 +341 s, 00000148 --5 +304 s, 0000014e --6
+405 s: tight right turns where the boost is wanted), and those must not switch it off.

Stopped mid-turn (Dec 9): the plan's curve is its yaw rate over its own speed, and with the truck stopped the plan's
speed and yaw rate both go to about zero, so its curve reads near straight. 00000148 --1 +69-73 s (stopped mid right turn,
wheel at -173 deg, request 0.068): the band pulled the request to 0.011, unwinding the wheel at a standstill. Now the
boost scales out as the plan's speed at LOOK falls from PLAN_SPEED_FULL to PLAN_SPEED_LOW.

Tracker (Turn Follow = Tracker, FM_TurnFollowPlan 3, Dec 12 2026; from the Turns fork research): during the same blinker
turn desire the request is held between TRACKER_SOFT softer than the model's own plan and no harder than it (the plan's
curve TRACKER_LOOK s ahead, the mean of the last TRACKER_AVG model frames, no low-pass): -10 %/+0 % of the plan, never a
lift above 1.0x it. No 15-20 mph fade (the turn desire itself ends by 20 mph); the fade in/out, the queued car gate and
the near-stop scale-out (plan speed at TRACKER_LOOK) are FM Pilot's above. Closed-loop bench on 280 community turns: the
best of the variants tested (read-ahead, averaging, band, gating).
"""
import math
from collections import deque

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL

PARAM = "FM_TurnFollowPlan"
# Turn Follow selector (Dec 11 2026): one setting picks which turn follower runs, so the two can't stack. Stored "1" from
# the old on/off toggle still means FM Pilot's. Tracker (3, Dec 12 2026) runs in this class, like FM Pilot's.
TURN_FOLLOW_OFF, TURN_FOLLOW_FM, TURN_FOLLOW_EVP, TURN_FOLLOW_TRACKER = 0, 1, 2, 3


def read_turn_follow_mode(params) -> int:
  try:
    value = int(params.get(PARAM, return_default=True))
  except (TypeError, ValueError):
    return TURN_FOLLOW_OFF
  return value if value in (TURN_FOLLOW_FM, TURN_FOLLOW_EVP, TURN_FOLLOW_TRACKER) else TURN_FOLLOW_OFF
LOOK = 1.0        # s ahead on the plan
BAND = 0.2        # the request may differ from the plan's curve by this share of it...
MARGIN = 0.01     # ...plus this (1/m): near-straight plans still leave room for lane keeping
TAU = 0.15        # s: low-pass on the plan's curve
MIN_PLAN_SPEED = 1.0  # m/s: the planned speed the path's curve is worked out with is floored here
FULL_SPEED = 15 * CV.MPH_TO_MS
MAX_SPEED = 20 * CV.MPH_TO_MS
FADE_TIME = 0.5   # s
PARAMS_PERIOD_FRAMES = 50
GATE_LEAD = 30.0       # m: a car this close in the truck's path...
GATE_LEAD_SPEED = 2.0  # m/s: ...doing under this (stopped or crawling in a queue) blocks the boost
GATE_HOLD = 1.5        # s: the block lasts this long after that car was last seen
GATE_SEEN = 0.3        # s: the car must be seen this long...
GATE_WHEEL = 30.0      # deg: ...while the wheel is less than this into the turn
PLAN_SPEED_LOW = 1.0   # m/s: the plan's speed 1 s ahead under this: no change (its curve is unreliable near a stop)
PLAN_SPEED_FULL = 2.0  # m/s: full change from here
TRACKER_LOOK = 0.5     # s ahead on the plan (Tracker)
TRACKER_AVG = 6        # model frames (20 Hz) the plan's curve is averaged over (Tracker)
TRACKER_SOFT = 0.1     # the request may be up to this share softer than the plan... (Tracker)
TRACKER_HARD = 0.0     # ...and this share harder: never above 1.0x the plan (Tracker)


def plan_yaw_curvature(model_v2, t: float) -> float:
  """The planned path's own curve t s from now (1/m, positive right): yaw rate over planned speed, interpolated."""
  try:
    ts, yr, vx = model_v2.orientationRate.t, model_v2.orientationRate.z, model_v2.velocity.x
    n = min(len(ts), len(yr), len(vx))
    if n == 0:
      return 0.0
    k = [float(yr[i]) / max(float(vx[i]), MIN_PLAN_SPEED) for i in range(n)]
    out = float(np.interp(t, [float(ts[i]) for i in range(n)], k))
    return out if math.isfinite(out) else 0.0
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return 0.0


def plan_speed_scale(model_v2, t: float) -> float:
  """0 when the plan's speed t s ahead is under PLAN_SPEED_LOW, 1 from PLAN_SPEED_FULL."""
  try:
    ts, vx = model_v2.velocity.t, model_v2.velocity.x
    n = min(len(ts), len(vx))
    if n == 0:
      return 0.0
    v = float(np.interp(t, [float(ts[i]) for i in range(n)], [float(vx[i]) for i in range(n)]))
    return float(np.interp(v, [PLAN_SPEED_LOW, PLAN_SPEED_FULL], [0.0, 1.0])) if math.isfinite(v) else 0.0
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return 0.0


class FmFollowPlan:
  def __init__(self, params=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.mode = TURN_FOLLOW_OFF
    self.enabled = False
    self.frame = 0
    self.amount = 0.0     # 0..1 fade
    self.sign = 0         # the turn: +1 right, -1 left
    self.plan_filt = None  # toward: the low-passed plan curve
    self.change = 0.0     # what it changed this frame (1/m, positive right)
    self.gate_s = GATE_HOLD  # time since a queued car was last in the path (>= GATE_HOLD: no block)
    self.seen_s = 0.0  # how long a queued car has been seen
    self.plan_avg: deque[float] = deque(maxlen=TRACKER_AVG)  # Tracker: the plan's curve, one per model frame
    self.plan_frame: int | None = None  # Tracker: modelV2.frameId last added to plan_avg
    self.read_params()

  def read_params(self) -> None:
    mode = read_turn_follow_mode(self.params)
    if mode != self.mode:  # switched mid-drive (e.g. FM Pilot <-> Tracker): start over, fading in again
      self.amount, self.plan_filt = 0.0, None
      self._reset_tracker()
    self.mode = mode
    self.enabled = mode in (TURN_FOLLOW_FM, TURN_FOLLOW_TRACKER)

  def _reset_tracker(self) -> None:
    self.plan_avg.clear()
    self.plan_frame = None

  def _track_plan(self, model_v2) -> None:
    """Tracker: add the plan's curve TRACKER_LOOK s ahead once per new model frame (controlsd runs 5x as often)."""
    frame_id = getattr(model_v2, 'frameId', None)
    if frame_id is None or frame_id != self.plan_frame or not self.plan_avg:
      self.plan_avg.append(plan_yaw_curvature(model_v2, TRACKER_LOOK))
      self.plan_frame = frame_id

  def update(self, desired_curvature: float, turn_sign: int, v_ego: float, lat_active: bool, lane_changing: bool,
             model_v2, lead=None, steering_angle_deg: float = 0.0, allowed: bool = True) -> float:
    """desired_curvature: the model's request (1/m, positive right); turn_sign: +1 right, -1 left, 0 no turn desire;
    lead: radarState.leadOne (or None), for the queued car gate; steering_angle_deg: the wheel (positive left);
    allowed: controlsd's Turn Follow says FM Pilot or Tracker and EVPilot's follower has fully blended out (False: off at
    once)."""
    self.frame += 1
    if self.frame % PARAMS_PERIOD_FRAMES == 0:
      self.read_params()
    self.change = 0.0
    tracker = self.mode == TURN_FOLLOW_TRACKER
    on = self.enabled and allowed and lat_active and not lane_changing and turn_sign != 0
    if on and turn_sign != self.sign:
      self.sign, self.plan_filt, self.amount = turn_sign, None, 0.0
      self._reset_tracker()
    queued = bool(lead is not None and getattr(lead, 'present', False) and float(lead.dRel) < GATE_LEAD
                  and float(lead.vLead) < GATE_LEAD_SPEED
                  and -(turn_sign or self.sign) * steering_angle_deg < GATE_WHEEL)  # angle positive left, turn +1 right
    self.seen_s = self.seen_s + DT_CTRL if queued else 0.0
    self.gate_s = 0.0 if self.seen_s >= GATE_SEEN - 1e-6 else min(self.gate_s + DT_CTRL, GATE_HOLD)
    gated = self.gate_s < GATE_HOLD
    if tracker:
      target = 1.0 if on and not gated else 0.0  # no speed fade: the turn desire itself ends by 20 mph
    else:
      target = float(np.interp(v_ego, [FULL_SPEED, MAX_SPEED], [1.0, 0.0])) if on and not gated else 0.0
    step = DT_CTRL / FADE_TIME
    self.amount = min(max(target, self.amount - step), self.amount + step)
    if not self.enabled or not allowed or not lat_active:
      self.amount = 0.0
    if self.amount <= 0.0 or self.sign == 0:
      if not on:
        self.sign, self.plan_filt = 0, None
        self._reset_tracker()
      elif tracker:
        self._track_plan(model_v2)  # held at zero by the gate: keep the average current for when it lifts
      return desired_curvature

    if tracker:
      return self._update_tracker(desired_curvature, model_v2)

    plan = self.sign * plan_yaw_curvature(model_v2, LOOK)
    if self.plan_filt is None:
      self.plan_filt = plan
    else:
      self.plan_filt += (plan - self.plan_filt) * min(DT_CTRL / TAU, 1.0)
    p = self.plan_filt
    toward = self.sign * desired_curvature
    room = abs(p) * BAND + MARGIN
    guarded = min(max(toward, p - room), p + room)
    new = toward + (guarded - toward) * self.amount * plan_speed_scale(model_v2, LOOK)
    self.change = self.sign * (new - toward)
    return self.sign * new

  def _update_tracker(self, desired_curvature: float, model_v2) -> float:
    """Tracker: the request held within [1 - TRACKER_SOFT, 1 + TRACKER_HARD] x the averaged plan curve, in road terms
    (1/m, positive right, either way of the turn), as the closed-loop bench (fmbench controllers.py 'tracker')."""
    self._track_plan(model_v2)
    tgt = float(np.mean(self.plan_avg))
    s = 1.0 if tgt >= 0.0 else -1.0
    lo, hi = sorted((s * abs(tgt) * (1.0 - TRACKER_SOFT), s * abs(tgt) * (1.0 + TRACKER_HARD)))
    guarded = min(max(desired_curvature, lo), hi)
    new = desired_curvature + (guarded - desired_curvature) * self.amount * plan_speed_scale(model_v2, TRACKER_LOOK)
    self.change = new - desired_curvature
    return new
