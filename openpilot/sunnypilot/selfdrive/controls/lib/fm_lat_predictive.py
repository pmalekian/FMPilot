"""FM Pilot Predictive Steering Request (FM_LatPredictive, off by default): the model's request sampled at 100 Hz along
its own curvature forecast, instead of a 20 Hz staircase.

Why (Dec 18, 2026 lateral plan, A2): controlsd runs at 100 Hz, the model at 20 Hz, so the request is a step every 50 ms
that the angle path passes straight to the wheel: the 1.5-8 Hz wheel jitter under openpilot (0.80-0.95 deg) is the model
action's own (0.88-0.90). A low-pass would calm it and add lag. The model already says where its curvature is going:
its plan.

Math. kappa_plan(t) = plan yaw rate(t) / max(plan speed(t), 1) (modelV2 orientationRate.z / velocity.x at its T_IDXS:
the same sign as action.desiredCurvature, positive right). The plan's curvature rate at the action's horizon t_a:
    s = (kappa_plan(t_a + h) - kappa_plan(t_a - h)) / 2h          (h = SLOPE_H; limited to +-slope_limit(v))
On each new model frame (a fixed-gain Kalman filter whose process model is the plan's rate):
    kappa_pred = kappa_f + s_prev x DT_MDL                        (where the last estimate said the request would be)
    kappa_f    = kappa_pred + K (kappa_action - kappa_pred)       (K = 0.6)
Between model frames, tau = controlsd frames since the current modelV2 arrived x DT_CTRL (0..TAU_MAX; counted, not
wall time, so a log replay or the bench in lockstep gets the same request):
    kappa_req  = kappa_f + s x tau
At a crawl the action no longer moves with the plan: under STANDSTILL_SPEED modeld holds its last request, and under
CRAWL_SPEED its low-speed smoothing (0.4 s) keeps the action far behind the plan's rate, so following s there would
park the request off the action (by (1 - K) / K x s x DT_MDL plus a 20 Hz sawtooth: up to ~0.0125 1/m, ~33 deg of wheel,
stopped at a junction with a turning plan). So: under STANDSTILL_SPEED s = 0 and kappa_f = the action (the request is
the action); under CRAWL_SPEED s is scaled by 1 - the share of the low-speed smoothing in use
(modelDataV2SP.fmLatSmoothScale: 1 with Slow-Speed Steering Smoothing on, so no rate there).
Properties (tested): an action that ramps at the plan's rate is tracked with zero lag (kappa_pred lands on the next
action, so the innovation is 0) and the request is the straight line between frames; a constant is returned unchanged;
white frame-to-frame noise on the action is cut to K / (2 - K) = 0.43 of its variance; the request is never further
than s x TAU_MAX from kappa_f, and s is limited (SLOPE_MAX, and the lateral-jerk rate clip_curvature allows), so a wild
plan can't move it far. kappa_req replaces the raw action at the head of controlsd's chain, so every FM layer and
clip_curvature still apply after it.

Off: the action is returned untouched. The filter still runs and is logged (carControlSP.fmLatPredictive: the raw
action, kappa_f, s, tau, the request it would send), so a drive with it off shows what it would have done; any error in
that shadow computation resets it and returns the action.

FM Pilot original (Dec 18, 2026).
"""
import math

import numpy as np

from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_LATERAL_JERK

PARAM = "FM_LatPredictive"
K = 0.6                # fixed filter gain on a new model frame
TAU_MAX = 0.06         # s, the request is advanced along the plan for at most this long after a model frame
SLOPE_H = 0.1          # s, half-width of the finite difference around the action's horizon
SLOPE_MAX = 0.15       # 1/m per s (~400 deg/s of wheel on the R1S), the most plan rate used
STANDSTILL_SPEED = 0.3 # m/s: under this modeld holds its request (MIN_LAT_CONTROL_SPEED): no rate, the action as it is
CRAWL_SPEED = 2.0      # m/s: under this modeld's low-speed smoothing is at its full time (drive_helpers.LAT_SMOOTH_BP)
NO_MODEL_FRAMES = 1000 # controlsd frames "since the last modelV2" before one has arrived
PARAMS_PERIOD_FRAMES = 100  # controlsd frames: once a second


def slope_limit(v_ego: float) -> float:
  """the most curvature rate (1/m per s) used at this speed: SLOPE_MAX, or the rate clip_curvature allows"""
  return min(SLOPE_MAX, MAX_LATERAL_JERK / max(v_ego, 1.0) ** 2)


def plan_curvature_slope(t_idxs, yaw_rate, vel_x, action_t: float, h: float = SLOPE_H) -> float | None:
  """d kappa_plan / dt (1/m per s, positive = more to the right) around action_t; None if the plan is unusable."""
  n = len(t_idxs)
  if n < 2 or len(yaw_rate) != n or len(vel_x) != n or not math.isfinite(action_t):
    return None
  lo, hi = max(action_t - h, float(t_idxs[0])), min(action_t + h, float(t_idxs[-1]))
  if hi - lo <= 1e-6:
    return None
  k_lo = float(np.interp(lo, t_idxs, yaw_rate)) / max(float(np.interp(lo, t_idxs, vel_x)), 1.0)
  k_hi = float(np.interp(hi, t_idxs, yaw_rate)) / max(float(np.interp(hi, t_idxs, vel_x)), 1.0)
  s = (k_hi - k_lo) / (hi - lo)
  return s if math.isfinite(s) else None


def slope_from_model(model_v2, action_t: float) -> float | None:
  """controlsd, on a new modelV2: the plan's curvature rate at the action's horizon; None when it can't be read."""
  try:
    rate = model_v2.orientationRate
    return plan_curvature_slope(list(rate.t), list(rate.z), list(model_v2.velocity.x), action_t)
  except Exception:
    return None


class FmLatPredictive:
  def __init__(self, params=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.enabled = False
    self.frame = 0
    self.frames = NO_MODEL_FRAMES  # controlsd frames since the last new modelV2
    self.read_params()
    self.reset(0.0)

  def read_params(self) -> None:
    try:
      self.enabled = bool(self.params.get_bool(PARAM))
    except Exception:  # no such key / a params stub without get_bool: off
      self.enabled = False

  def reset(self, action: float) -> None:
    self.kf = action       # kappa_f, the filtered request at the last model frame (1/m, positive right)
    self.slope = 0.0       # s, the plan's curvature rate in use (1/m per s)
    self.tau = 0.0         # s since the model frame, clamped
    self.request = action  # kappa_req: what is sent when on
    self.action = action   # the raw action this frame (logged)
    self.primed = False    # a model frame has been filtered since the last reset

  def update(self, action: float, new_frame: bool, slope: float | None, v_ego: float, lat_active: bool,
             smooth_share: float = 0.0) -> float:
    """Every controlsd frame. action: modelV2.action.desiredCurvature; new_frame: a new modelV2 arrived this frame;
    slope: plan_curvature_slope() for that frame (read only on a new frame; None = unusable plan, no rate);
    smooth_share: the share of modeld's low-speed smoothing in use, 0-1 (modelDataV2SP.fmLatSmoothScale).
    Returns the request for the rest of the chain: kappa_req when on, the action itself when off."""
    self.frame += 1
    if self.frame % PARAMS_PERIOD_FRAMES == 0:
      self.read_params()
    self.frames = 0 if new_frame else min(self.frames + 1, NO_MODEL_FRAMES)
    try:
      self._filter(float(action), new_frame, self.frames * DT_CTRL, slope, v_ego, lat_active, smooth_share)
    except Exception:  # the (possibly shadow) filter must never take controlsd down
      self.reset(action if isinstance(action, float) and math.isfinite(action) else 0.0)
      return action
    return self.request if self.enabled else action

  def _filter(self, action: float, new_frame: bool, tau: float, slope: float | None, v_ego: float, lat_active: bool,
              smooth_share: float) -> None:
    if not lat_active or not math.isfinite(action):
      self.reset(action)   # not steering: follow the action, start fresh on engage
      return
    if not v_ego >= STANDSTILL_SPEED:
      self.reset(action)   # stopped (modeld holds its request): the action as it is, no rate; fresh on moving off
      return
    self.action = action
    if new_frame or not self.primed:
      limit = slope_limit(v_ego)
      s = slope if slope is not None and math.isfinite(slope) else 0.0
      s = min(max(s, -limit), limit)
      if v_ego < CRAWL_SPEED:  # the smoothed action can't follow the plan's rate: only the unsmoothed share of it
        s *= 1.0 - min(max(smooth_share, 0.0), 1.0) if math.isfinite(smooth_share) else 0.0
      if self.primed:
        pred = self.kf + self.slope * DT_MDL
        self.kf = pred + K * (action - pred)
      else:
        self.kf = action
        self.primed = True
      self.slope = s
    self.tau = 0.0 if math.isnan(tau) else min(max(tau, 0.0), TAU_MAX)
    self.request = self.kf + self.slope * self.tau

  def fill(self, msg) -> None:
    """carControlSP.fmLatPredictive"""
    msg.on = bool(self.enabled)
    msg.action = float(self.action)
    msg.filtered = float(self.kf)
    msg.slope = float(self.slope)
    msg.tau = float(self.tau)
    msg.request = float(self.request)
