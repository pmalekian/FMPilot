"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Blendful lane centering by James Vecellio-Grant (Discountchubbs), from sunnypilot / AdventurePilot
(openpilot/sunnypilot/modeld_v2/blendful.py), with the minimum speed FM Pilot made adjustable.

FM Pilot's StarPilot port: the math is unchanged. It takes its input from modelV2 (LaneView) instead of the raw model
output, because it runs in controlsd (blendful_runtime.py), and the lane borrowed from the car's camera is left out.
The caller owns model freshness, when it may act, the hand-over with Lane Centering and the final curvature limits.
Signs are modelV2's: y and curvature positive right.
"""
from typing import Any, NamedTuple

import numpy as np

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants

LANE_WIDTH_DEFAULT = 3.6  # m
LANE_WIDTH_CLIP = (2.8, 4.5)  # m
LOOKAHEAD_TIME = 1.5  # s
MIN_LOOKAHEAD = 10.0  # m
MIN_SPEED = 5.0  # m/s, AdventurePilot's; the highest setting and the default
MIN_SPEED_LOWEST = 0.3  # m/s, what Blendful's author and FM Pilot's own fork ran; the lowest setting
LINE_STD = (0.2, 0.6)
POINT_STD = 0.1
YIELD = (0.2, 0.45)
BUILD_JERK = 0.5  # m/s^3
RELEASE_JERK = 2.0  # m/s^3, letting go while it acts
FADE_JERK = 0.5  # m/s^3, letting go because it may not act
X_IDXS = np.array(ModelConstants.X_IDXS)


class LaneView(NamedTuple):
  """The two lines of the current lane and the model's path, all in modelV2's axes."""
  lines: np.ndarray  # (2, 33) left and right line y at X_IDXS
  stds: np.ndarray  # (2, 33) their standard deviations
  probs: np.ndarray  # (2,)
  plan_x: np.ndarray
  plan_y: np.ndarray


def lane_view(model: Any) -> LaneView | None:
  """Read modelV2; None without finite lines, their per-point stds (modeld fills yStd) and path."""
  try:
    left, right = model.laneLines[1], model.laneLines[2]
    view = LaneView(np.array((left.y, right.y), dtype=float), np.array((left.yStd, right.yStd), dtype=float),
                    np.array(model.laneLineProbs, dtype=float)[1:3],
                    np.array(model.position.x, dtype=float), np.array(model.position.y, dtype=float))
  except (AttributeError, IndexError, KeyError, TypeError, ValueError):
    return None
  if (view.lines.shape != (2, len(X_IDXS)) or view.stds.shape != view.lines.shape or view.probs.shape != (2,) or
      view.plan_x.ndim != 1 or len(view.plan_x) < 2 or view.plan_x.shape != view.plan_y.shape or
      not all(np.isfinite(values).all() for values in view)):
    return None
  return view


def slew(value: float, target: float, v_ego: float, dt: float, release_jerk: float) -> float:
  """Blendful's rate limit: it lets go faster than it builds, and past zero it builds like any other pull."""
  scale = dt / max(v_ego, 1.0) ** 2
  build, release = BUILD_JERK * scale, release_jerk * scale
  low = max(value - release, -build) if value > 0 else value - build
  high = min(value + release, build) if value < 0 else value + build
  return float(min(max(target, low), high))


class Blendful:
  def __init__(self, min_speed: float = MIN_SPEED):
    self.min_speed = min_speed
    self.reset()

  def reset(self) -> None:
    self.lane_width = FirstOrderFilter(LANE_WIDTH_DEFAULT, 10.0, DT_MDL, initialized=False)
    self.line_gone = FirstOrderFilter(np.zeros(2), 2.0, DT_MDL)
    self.line_probs_slow = FirstOrderFilter(np.zeros(2), 3.0, DT_MDL)
    self.line_probs = FirstOrderFilter(np.zeros(2), 0.5, DT_MDL)
    self.usual_offset = FirstOrderFilter(0.0, 10.0, DT_MDL, initialized=False)
    self.going_around = False
    self.since_turning = 0.0
    self.trust = 0.0
    self.line_trust = 0.0
    self.dk = 0.0  # delta kappa; difference between lane center and model plan
    self.l_prob = 0.0
    self.r_prob = 0.0
    self.model_curvature = 0.0
    self.smooth = 0.0  # smooths the correction target below .53 lat accel
    self.curvature = 0.0

  def update(self, view: LaneView | None, v_ego: float, active: bool, model_curvature: float) -> float:
    """Once per model frame: the curvature to add to the model's. Without a view it lets go."""
    self.l_prob = self.r_prob = 0.0
    self.model_curvature = model_curvature
    fading = not active or view is None or v_ego < self.min_speed
    if fading:
      self.trust = self.line_trust = 0.0
      self.usual_offset.initialized = False
      self.lane_width.initialized = False
      self.going_around = False
    target = 0.0 if fading else self._target(view, v_ego, model_curvature)
    tau = np.interp(abs(model_curvature) * v_ego ** 2, [0.18, 0.53], [0.5, 0.0])
    self.smooth = self.smooth + (target - self.smooth) * DT_MDL / (DT_MDL + tau)
    self.curvature = slew(self.curvature, self.smooth, v_ego, DT_MDL, FADE_JERK if fading else RELEASE_JERK)
    return self.curvature

  def _target(self, view: LaneView, v_ego: float, model_curvature: float) -> float:
    lookahead = max(v_ego * LOOKAHEAD_TIME, MIN_LOOKAHEAD)
    left, right = view.lines
    left_std, right_std = view.stds

    lone_weight = np.interp(abs(model_curvature) * v_ego ** 2, [0.18, 0.53], [0.5, 1.0])  # 0.5 on straights, 1.0 in curves
    probs = self.line_probs.update(view.probs)
    absent = (probs < 0.3) & (lone_weight > 0.5)
    gone = self.line_gone.update((view.probs < 0.3).astype(float))
    missing = np.where(absent, 1.0, gone)
    dropping = bool(np.any((probs < 0.6 * self.line_probs_slow.update(view.probs)) & ~absent))
    l_prob = float(probs[0] * np.interp(np.interp(0.5 * lookahead, X_IDXS, left_std), LINE_STD, [1.0, 0.0]))
    r_prob = float(probs[1] * np.interp(np.interp(0.5 * lookahead, X_IDXS, right_std), LINE_STD, [1.0, 0.0]))
    self.l_prob, self.r_prob = l_prob, r_prob
    # one line steadily on its own still centers at lone_weight. a line that is disappearing gives control back to laneless
    if missing[1] > 0.8 and l_prob > 0.5:
      lane_trust = l_prob * lone_weight
    elif missing[0] > 0.8 and r_prob > 0.5:
      lane_trust = r_prob * lone_weight
    elif dropping:
      lane_trust = min(l_prob, r_prob)
    else:
      lane_trust = l_prob + r_prob - l_prob * r_prob
    if lone_weight > 0.5 and lane_trust < self.line_trust:
      lane_trust = self.line_trust + (lane_trust - self.line_trust) * DT_MDL / (lone_weight - 0.5 + DT_MDL)
    self.line_trust = lane_trust
    if lane_trust <= 0.0:
      self.trust = 0.0
      return 0.0
    if l_prob + r_prob <= 0.0:  # keep the last fit while trust lets go
      self.trust = min(self.trust, lane_trust)
      return float(self.trust * self.dk)

    win = (X_IDXS >= 0.5 * lookahead) & (X_IDXS <= 1.5 * lookahead)
    x = X_IDXS[win]
    half_width = self.lane_width.x / 2
    if l_prob * r_prob > 0.5:
      width = np.interp(lookahead, X_IDXS, right) - np.interp(lookahead, X_IDXS, left)
      self.lane_width.update(float(np.clip(width, *LANE_WIDTH_CLIP)))
      half_width = np.clip(right[win] - left[win], *LANE_WIDTH_CLIP) / 2
    l_var = left_std[win] ** 2 / max(l_prob, 1e-4)
    r_var = right_std[win] ** 2 / max(r_prob, 1e-4)
    center = (r_var * (left[win] + half_width) + l_var * (right[win] - half_width)) / (l_var + r_var)
    weight = 1.0 / (l_var * r_var / (l_var + r_var) + POINT_STD ** 2)

    # Fit curvature to place the plant in center: e ~ dk x^2 / 2
    plan_x = np.interp(x, view.plan_x, view.plan_y)
    plan_share = np.interp(abs(model_curvature) * lookahead ** 2 / 2, [0.5, 2.0], [0.3, 0.5])  # up to 50% plan y vs curvature parabola in sharp curves
    error = np.clip(center - ((1 - plan_share) * model_curvature * x ** 2 / 2 + plan_share * plan_x), -1.0, 1.0)
    dk = 2.0 * np.sum(weight * error * x ** 2) / np.sum(weight * x ** 4)

    # A model planning to end up further from its usual spot in the lane than the plant is now is likely going around something
    hw_now = np.clip(right[0] - left[0], *LANE_WIDTH_CLIP) / 2 if l_prob * r_prob > 0.5 else self.lane_width.x / 2
    center_now = (l_prob * (left[0] + hw_now) + r_prob * (right[0] - hw_now)) / (l_prob + r_prob)
    plan_y = np.interp(lookahead, view.plan_x, view.plan_y)
    offset = plan_y - np.interp(lookahead, x, center)
    if min(gone) > 0.5:  # both lines gone: turns, intersections, relearn ideal model position
      self.usual_offset.initialized = False
    usual = self.usual_offset.x if self.usual_offset.initialized else offset
    swerve = abs(offset - usual) - 0.25 * abs(model_curvature) * lookahead ** 2 / 2
    away = swerve - abs(-center_now - usual)
    lane_curvature = 2.0 * np.polyfit(x, center, 2)[0]
    inside_curve = abs(lane_curvature) * lookahead ** 2 / 2 > 0.1 and (offset - usual) * lane_curvature > 0
    self.since_turning = 0.0 if abs(model_curvature) * lookahead ** 2 / 2 > 0.5 else self.since_turning + DT_MDL
    if inside_curve:
      self.going_around = False
    elif away > YIELD[0] and self.since_turning > 2.0:
      self.going_around = True
    elif swerve < YIELD[0] / 2:
      self.going_around = False
    self.usual_offset.update_alpha(20.0 if self.going_around else 10.0)
    self.usual_offset.update(offset)

    if inside_curve:
      lane_trust *= np.interp(abs(offset) - abs(center_now) - 0.25 * abs(model_curvature) * lookahead ** 2 / 2, (0.5, 1.0), [1.0, 0.0])
    else:
      lane_trust *= np.interp(swerve, (YIELD[0] / 2, YIELD[0]), [1.0, 0.0]) if self.going_around else np.interp(away, YIELD, [1.0, 0.0])

    if lane_trust < self.trust:
      dk = float(np.clip(dk, min(self.dk, 0.0), max(self.dk, 0.0)))
    self.trust = lane_trust if lane_trust < self.trust else self.trust + (lane_trust - self.trust) * DT_MDL / (1.5 + DT_MDL)
    self.dk = dk
    return float(self.trust * dk)
