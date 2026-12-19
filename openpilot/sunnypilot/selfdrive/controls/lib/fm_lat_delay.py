"""FM Pilot Extra Lateral Delay (FM_LatDelayExtra, steps of 10 ms, 0-30, default 0 = off = unchanged).

Why (Dec 18, 2026, drives 000001a8 / 0000019c on Crumbly Cheddar, angle steering): the model is told its steering takes
0.20 s to act (LagdToggle off -> LagdValueCache; lagd's own estimate is 0.214 s, and lagd only learns above 50 mph), but
the model's action -> the curvature the truck reaches measures 0.31-0.47 s (median ~0.38 s). The model aims its action
at t + lat_delay, so it steers ~0.15 s late in city turns: at 4.5 m/s on a 10 m radius that is ~4 deg of heading at
turn-in.

What it does, with extra = FM_LatDelayExtra x 10 ms:
  1. adds extra to the lateral delay modeld gives the model (action_t and lateral_control_params) and to the lat_delay
     controlsd hands its lateral controller, so both agree;
  2. reads the model's own plan that much further ahead (the plan shift). Crumbly Cheddar ignores action_t (FM Bench job
     41, Dec 18: 65 turns open loop, action_t 0.275 vs 0.475 s moved the action 0.00 s and its peak 0.5 %), so step 1
     alone does nothing on it. With kappa_plan(t) = plan yaw rate(t) / max(plan speed(t), 1) (modelV2 orientationRate.z /
     velocity.x, the same sign as the action: positive right) and t_a the action time without the extra,
         request = action + clip(kappa_plan(t_a + extra) - kappa_plan(t_a), +-SHIFT_MAX)
     On a plan whose curvature ramps linearly in time this is exactly the action `extra` seconds later. It is added where
     modeld_v2 produces the curvature, before Blendful and the low-speed smoothing, so everything downstream (controlsd's
     chain, FM_LatPredictive) sees it as the model's request. A model with an action head that does follow action_t
     gets both (twice the lead): the slider is tuned per model by driving. A model without an action head gets no
     shift: modeld reads its curvature from the plan at the action time, which already carries the extra.
     Only in turns: the shift is multiplied by w_turn. Measured Dec 18 (tools/fm/latency.py): on straights the model's
     action reaches the truck's yaw in 0.13-0.16 s, at or under what the model is told, so a lead there would over-lead
     and invite weave; in 6-10 m/s turns it takes ~0.5 s (the rate / jerk limits). So
         w_turn = clip((kappa_max - TURN_CURV_MIN) / TURN_CURV_SPAN, 0, 1) x clip((TURN_SPEED_OUT - v) / TURN_SPEED_SPAN, 0, 1)
     with kappa_max the largest |kappa_plan| over the plan's next TURN_HORIZON seconds (full below 10 m/s on a plan
     bending tighter than R ~29 m, none on a plan straighter than R ~67 m or from 14 m/s), passed through a first-order
     filter of TURN_TAU so it can't step. Step 1 (the delay the model is given) is not gated.
modeld reads the setting once a second and eases a change in at RAMP_PER_SECOND, so the request doesn't step when the
slider moves; the drive starts at the stored value. modeld publishes what it used (modelDataV2SP.fmLatDelay = the whole
lateral delay it gave the model this frame, crawl smoothing included, fmLatDelayExtra, fmLatDelayShift = the plan
shift added, and fmLatDelayTurnWeight = w_turn) and controlsd adds the extra modeld reports, so the two can never
disagree (a modeld that doesn't report one, e.g. stock modeld, adds none in both places). At 0 the shift is exactly 0.0
and nothing changes (w_turn is still tracked and logged).

FM Pilot original (Dec 18, 2026).
"""
import math

import numpy as np

from openpilot.common.realtime import DT_MDL

PARAM = "FM_LatDelayExtra"
STEP_SECONDS = 0.01        # s per slider step
MAX_STEPS = 30             # 0.30 s
READ_PERIOD_FRAMES = 20    # model frames: once a second at 20 Hz
RAMP_PER_SECOND = 0.2      # s of delay per second while a slider change eases in (0.15 s takes 0.75 s)
# modeld: action_t = lat_delay + the frame's age (DT_MDL) + half a model interval (DT_MDL / 2)
ACTION_T_OFFSET = 1.5 * DT_MDL
SHIFT_MAX = 0.05           # 1/m, the plan shift is never more than this either way
# the plan shift only in turns (w_turn)
TURN_HORIZON = 2.0         # s of the plan searched for its tightest curvature
TURN_CURV_MIN = 0.015      # 1/m (R ~67 m): no shift on a plan straighter than this
TURN_CURV_SPAN = 0.02      # 1/m: full shift from 0.035 (R ~29 m)
TURN_SPEED_OUT = 14.0      # m/s: no shift from here
TURN_SPEED_SPAN = 4.0      # m/s: full shift below 10 m/s
TURN_TAU = 0.3             # s, first-order filter on w_turn
TURN_SNAP = 1e-3           # the filter lands on its target once this close (so it reaches exactly 0 and 1)


def extra_seconds_from_param(value) -> float:
  """FM_LatDelayExtra (steps of 10 ms) -> seconds, 0..0.30; unset or unreadable -> 0 (unchanged)."""
  try:
    steps = int(value)
  except (TypeError, ValueError):
    return 0.0
  return min(max(steps, 0), MAX_STEPS) * STEP_SECONDS


def plan_curvature_at(t: float, t_idxs, yaw_rate, vel_x) -> float:
  """kappa_plan(t), 1/m positive right: the plan's yaw rate over its speed (floored at 1 m/s), interpolated in time"""
  return float(np.interp(t, t_idxs, yaw_rate)) / max(float(np.interp(t, t_idxs, vel_x)), 1.0)


def plan_shift(t_idxs, yaw_rate, vel_x, action_t: float, extra: float) -> float:
  """kappa_plan(action_t + extra) - kappa_plan(action_t), clipped to +-SHIFT_MAX; 0.0 without an extra or a usable plan"""
  if extra <= 0.0 or yaw_rate is None or vel_x is None:
    return 0.0
  if len(t_idxs) < 2 or len(yaw_rate) != len(t_idxs) or len(vel_x) != len(t_idxs):
    return 0.0
  shift = plan_curvature_at(action_t + extra, t_idxs, yaw_rate, vel_x) - plan_curvature_at(action_t, t_idxs, yaw_rate, vel_x)
  if not math.isfinite(shift):
    return 0.0
  return min(max(shift, -SHIFT_MAX), SHIFT_MAX)


def plan_max_curvature(t_idxs, yaw_rate, vel_x, horizon: float = TURN_HORIZON) -> float:
  """the largest |kappa_plan| over the plan's next `horizon` seconds (its points up to there, and the point at it)"""
  t = np.asarray(t_idxs, dtype=np.float64)
  k = np.asarray(yaw_rate, dtype=np.float64) / np.maximum(np.asarray(vel_x, dtype=np.float64), 1.0)
  k_end = abs(plan_curvature_at(horizon, t_idxs, yaw_rate, vel_x))
  return float(max(np.max(np.abs(k[t <= horizon]), initial=0.0), k_end))


def turn_weight(max_curvature: float, v_ego: float) -> float:
  """w_turn before its filter: 0 on a plan that stays near straight or at speed, 1 in a slow turn"""
  if not (math.isfinite(max_curvature) and math.isfinite(v_ego)):
    return 0.0
  by_curvature = min(max((max_curvature - TURN_CURV_MIN) / TURN_CURV_SPAN, 0.0), 1.0)
  by_speed = min(max((TURN_SPEED_OUT - v_ego) / TURN_SPEED_SPAN, 0.0), 1.0)
  return by_curvature * by_speed


def wrap_curvature_hook(blendful, *corrections):
  """modeld_v2's get_action_from_model takes one hook on the curvature it produced, `blendful` (curvature -> what to add
  to it), and its signature is fixed (the Jetlink seam). This puts FM Pilot's corrections ahead of Blendful in that hook:
  each is a callable (curvature so far -> what to add), applied in order. When they all return 0.0 (off), the hook is
  blendful(curvature), as before."""
  def hook(curvature):
    total = 0.0
    for correction in corrections:
      total += correction(curvature + total)
    if total == 0.0:
      return blendful(curvature)
    return total + blendful(curvature + total)
  return hook


class FmLatDelayExtra:
  """modeld side: the extra delay in use this model frame, and the plan shift that goes with it."""

  def __init__(self, params, dt: float = DT_MDL):
    self.params = params
    self.ramp_step = RAMP_PER_SECOND * dt
    self.turn_alpha = 1.0 - math.exp(-dt / TURN_TAU)
    self.w_turn = 0.0         # 0-1, the share of the plan shift in use (turns only), filtered
    self.frame = 0
    self.target = 0.0
    self.read_params()
    self.extra = self.target  # the drive starts with the stored setting, no ramp
    self.shift = 0.0          # 1/m, the plan shift added to the request this frame (positive right)

  def read_params(self) -> None:
    try:
      self.target = extra_seconds_from_param(self.params.get(PARAM, return_default=True))
    except Exception:  # no such key / a params stub without get: unchanged
      self.target = 0.0

  def update(self) -> float:
    """Once per model frame: the setting once a second, then one ramp step. Returns the extra delay (s)."""
    if self.frame % READ_PERIOD_FRAMES == 0:
      self.read_params()
    self.frame += 1
    self.extra = min(max(self.target, self.extra - self.ramp_step), self.extra + self.ramp_step)
    self.shift = 0.0
    return self.extra

  def plan(self, t_idxs, yaw_rate, vel_x, action_t: float, v_ego: float, from_action: bool = True) -> None:
    """This frame's plan (yaw_rate / vel_x None without one); action_t: the model's lateral action time WITHOUT the
    extra. Sets w_turn and the plan shift (w_turn x the plan's change over `extra`); exactly 0.0 when the extra is 0.
    from_action False: the model has no action head, so modeld read its curvature from the plan at the action time,
    the extra already in it: no shift on top (it would lead twice)."""
    self.shift = 0.0
    try:
      target = 0.0
      if yaw_rate is not None and vel_x is not None and len(yaw_rate) == len(t_idxs) == len(vel_x) and len(t_idxs) >= 2:
        target = turn_weight(plan_max_curvature(t_idxs, yaw_rate, vel_x), v_ego)
      self.w_turn += self.turn_alpha * (target - self.w_turn)
      if abs(target - self.w_turn) < TURN_SNAP:
        self.w_turn = target
      if self.extra > 0.0 and self.w_turn > 0.0 and from_action:
        self.shift = self.w_turn * plan_shift(t_idxs, yaw_rate, vel_x, action_t, self.extra)
    except Exception:  # a plan that can't be read: no shift, and the weight starts over
      self.shift = 0.0
      self.w_turn = 0.0

  def correction(self, curvature: float) -> float:
    """for wrap_curvature_hook: what to add to the model's curvature this frame"""
    return self.shift

  def fill(self, md_sp, lat_delay: float) -> None:
    """lat_delay: the whole lateral delay the model was given this frame (s), the extra included."""
    md_sp.fmLatDelay = float(lat_delay)
    md_sp.fmLatDelayExtra = float(self.extra)
    md_sp.fmLatDelayShift = float(self.shift)
    md_sp.fmLatDelayTurnWeight = float(self.w_turn)


def extra_from_model(md_sp, seen: bool) -> float:
  """controlsd: the extra delay modeld used (modelDataV2SP); 0 before modeld has reported, or when it reports none."""
  if not seen:
    return 0.0
  extra = float(md_sp.fmLatDelayExtra)
  return extra if 0.0 < extra <= MAX_STEPS * STEP_SECONDS + 1e-6 else 0.0


def model_lat_delay(md_sp, seen: bool, fallback: float) -> float:
  """controlsd: the lateral delay modeld gave the model this frame (so action_t = this + ACTION_T_OFFSET), or fallback
  when modeld hasn't reported one."""
  if seen and md_sp.fmLatDelay > 0.0:
    return float(md_sp.fmLatDelay)
  return fallback
