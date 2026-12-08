"""
FM Pilot: Follow the Plan in Turns (FM_TurnFollowPlan, off by default, Dec 8 2026). EVPilot port of FM Pilot's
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
"""
import math

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL

PARAM = "FM_TurnFollowPlan"
LOOK = 1.0        # s ahead on the plan
BAND = 0.2        # the request may differ from the plan's curve by this share of it...
MARGIN = 0.01     # ...plus this (1/m): near-straight plans still leave room for lane keeping
TAU = 0.15        # s: low-pass on the plan's curve
MIN_PLAN_SPEED = 1.0  # m/s: the planned speed the path's curve is worked out with is floored here
FULL_SPEED = 15 * CV.MPH_TO_MS
MAX_SPEED = 20 * CV.MPH_TO_MS
FADE_TIME = 0.5   # s
PARAMS_PERIOD_FRAMES = 50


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


class FmFollowPlan:
  def __init__(self, params=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.enabled = False
    self.frame = 0
    self.amount = 0.0     # 0..1 fade
    self.sign = 0         # the turn: +1 right, -1 left
    self.plan_filt = None  # toward: the low-passed plan curve
    self.change = 0.0     # what it changed this frame (1/m, positive right)
    self.read_params()

  def read_params(self) -> None:
    self.enabled = self.params.get_bool(PARAM)

  def update(self, desired_curvature: float, turn_sign: int, v_ego: float, lat_active: bool, lane_changing: bool,
             model_v2) -> float:
    """desired_curvature: the model's request (1/m, positive right); turn_sign: +1 right, -1 left, 0 no turn desire."""
    self.frame += 1
    if self.frame % PARAMS_PERIOD_FRAMES == 0:
      self.read_params()
    self.change = 0.0
    on = self.enabled and lat_active and not lane_changing and turn_sign != 0
    if on and turn_sign != self.sign:
      self.sign, self.plan_filt, self.amount = turn_sign, None, 0.0
    target = float(np.interp(v_ego, [FULL_SPEED, MAX_SPEED], [1.0, 0.0])) if on else 0.0
    step = DT_CTRL / FADE_TIME
    self.amount = min(max(target, self.amount - step), self.amount + step)
    if not self.enabled or not lat_active:
      self.amount = 0.0
    if self.amount <= 0.0 or self.sign == 0:
      if not on:
        self.sign, self.plan_filt = 0, None
      return desired_curvature

    plan = self.sign * plan_yaw_curvature(model_v2, LOOK)
    if self.plan_filt is None:
      self.plan_filt = plan
    else:
      self.plan_filt += (plan - self.plan_filt) * min(DT_CTRL / TAU, 1.0)
    p = self.plan_filt
    toward = self.sign * desired_curvature
    room = abs(p) * BAND + MARGIN
    guarded = min(max(toward, p - room), p + room)
    new = toward + (guarded - toward) * self.amount
    self.change = self.sign * (new - toward)
    return self.sign * new
