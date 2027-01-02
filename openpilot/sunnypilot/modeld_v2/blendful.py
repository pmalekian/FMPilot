"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

FM Pilot: settable minimum speed (FM_BlendfulMinSpeed) and, with FM_BlendfulTurnRelease on, two extra rules for letting go
(low_speed_release). Both from FM Pilot's StarPilot port (blendful.py, blendful_runtime.py; 0922dbd172, 210cb36d6). And the right curb:
fm_curb.py (FM_BlendfulCenterLine, FM_BlendfulRightCurb).
"""
import math

import numpy as np

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
from openpilot.sunnypilot.modeld_v2.fm_curb import CenterLine, RightCurb

LANE_WIDTH_DEFAULT = 3.6  # m
LANE_WIDTH_CLIP = (2.8, 4.5)  # m
LOOKAHEAD_TIME = 1.5  # s
MIN_LOOKAHEAD = 10.0  # m
MIN_SPEED = 5.0  # m/s, the default and the highest setting
MIN_SPEED_LOWEST = 0.3  # m/s, the lowest setting
SIGNAL_RELEASE_SPEED = 20 * CV.MPH_TO_MS  # m/s, below this a turn signal is a turn
TURN_DESIRE_PROB = 0.5
LINE_STD = (0.2, 0.6)
POINT_STD = 0.1
YIELD = (0.2, 0.45)
RELEASE = 2.0  # m/s^3
# FM Pilot, the curb's pull: how fast it goes when it ends by itself, and when the curb rule has to let go. At 2.0, 0.5 m/s^2 was gone in
# 0.25 s and the model's own pull to the left came out as a jerk (Jan 1, 2027, 62--2 +13 s)
CURB_RELEASE, CURB_LETS_GO = 0.5, 0.7
X_IDXS = np.array(ModelConstants.X_IDXS)


def clamp_min_speed(value) -> float:
  """A usable minimum speed in m/s: MIN_SPEED_LOWEST to MIN_SPEED, or MIN_SPEED if the value is not a finite number."""
  try:
    speed = float(value)
  except (TypeError, ValueError, OverflowError):
    return MIN_SPEED
  return min(max(speed, MIN_SPEED_LOWEST), MIN_SPEED) if math.isfinite(speed) else MIN_SPEED


def model_turn_prob(model_output: dict[str, np.ndarray]) -> float:
  """The model's own turn prediction for this frame, P(turnLeft) + P(turnRight), as published in modelV2.meta.desireState. Not the desire
  fed to the model, nor desire_pred (the forecast). 0.0 if the model has none."""
  if 'desire_state' not in model_output:
    return 0.0
  state = model_output['desire_state'][0].reshape(-1)
  return float(state[log.Desire.turnLeft] + state[log.Desire.turnRight])


def low_speed_release(v_ego: float, left_blinker: bool, right_blinker: bool, turn_desire_prob: float) -> bool:
  """Whether Blendful must let go (active=False) because the car is turning: any turn signal below 20 mph, or the model itself predicts a turn,
  at any speed. Asked only with FM_BlendfulTurnRelease on, whatever the minimum speed."""
  signal = left_blinker or right_blinker
  return bool((signal and v_ego < SIGNAL_RELEASE_SPEED) or turn_desire_prob > TURN_DESIRE_PROB)


class Blendful:
  def __init__(self, min_speed: float = MIN_SPEED):
    self.set_min_speed(min_speed)
    self.lane_width = FirstOrderFilter(LANE_WIDTH_DEFAULT, 10.0, DT_MDL, initialized=False)
    self.line_gone = FirstOrderFilter(np.zeros(2), 2.0, DT_MDL)
    self.line_probs_slow = FirstOrderFilter(np.zeros(2), 3.0, DT_MDL)
    self.line_probs = FirstOrderFilter(np.zeros(2), 0.5, DT_MDL)
    self.usual_offset = FirstOrderFilter(0.0, 10.0, DT_MDL, initialized=False)
    self.going_around = False
    self.since_turning = 0.0
    self.trust = 0.0
    self.line_trust = 0.0
    self.dk = 0.0 # delta kappa; difference between lane center and model plan
    self.l_prob = 0.0
    self.r_prob = 0.0
    self.model_curvature = 0.0
    self.smooth = 0.0 # smooths the correction target below .53 lat accel
    self.curvature = 0.0
    # FM Pilot: the distance to keep from a left line that is on its own, and the one to the right curb without lines
    self.center_line = CenterLine()
    self.right_curb = RightCurb()
    self.release = RELEASE  # m/s^3. Slower while the curb steers, or just did

  def set_curb(self, center_line_distance: float | None, curb_distance: float | None) -> None:
    """m, None = off."""
    self.center_line.distance, self.right_curb.distance = center_line_distance, curb_distance

  def set_min_speed(self, value) -> None:
    self.min_speed = clamp_min_speed(value)

  def update(self, model_output: dict[str, np.ndarray], v_ego: float, active: bool, model_curvature: float, enabled: bool = True,
             turning: bool = False, standing: list[tuple[float, float]] | None = None) -> float:
    """FM Pilot, for the right curb only. turning: a turn signal or a turn. standing: fm_curb.standing_still()."""
    self.l_prob = self.r_prob = 0.0
    self.model_curvature = model_curvature
    if not enabled:
      if self.curvature or self.trust:
        distances = self.center_line.distance, self.right_curb.distance
        self.__init__(self.min_speed)
        self.set_curb(*distances)
      elif self.right_curb.curb is not None:
        self.right_curb.reset()
      return 0.0
    fading = not active or v_ego < self.min_speed
    if fading:
      self.trust = self.line_trust = 0.0
      self.usual_offset.initialized = False
      self.lane_width.initialized = False
      self.going_around = False
      self.center_line.extra = 0.0
    target = 0.0 if fading else self._target(model_output, v_ego, model_curvature)
    if self.right_curb.distance is not None or self.right_curb.trust > 0.0:
      target += self._curb_target(model_output, v_ego, model_curvature, turning or fading, standing)
    elif self.center_line.distance is not None:
      self.release = CURB_RELEASE if self.center_line.extra > 0.0 and not self.going_around else RELEASE
    target = self.smooth = self.smooth + (target - self.smooth) * DT_MDL / (DT_MDL + np.interp(abs(model_curvature) * v_ego ** 2, [0.18, 0.53], [0.5, 0.0]))
    build = 0.5 / max(v_ego, 1.0) ** 2 * DT_MDL  # jerk over 1 second
    release = (0.5 if fading else self.release) / max(v_ego, 1.0) ** 2 * DT_MDL  # lets go fast, but past zero it builds like any other pull
    k = self.curvature
    self.curvature = float(np.clip(target, max(k - release, -build) if k > 0 else k - build, min(k + release, build) if k < 0 else k + build))
    return self.curvature

  def _curb_target(self, model_output: dict[str, np.ndarray], v_ego: float, model_curvature: float, turning: bool, standing) -> float:
    """FM Pilot: the right curb's pull, in the room the lane lines leave."""
    lookahead = max(v_ego * LOOKAHEAD_TIME, MIN_LOOKAHEAD)
    window = (X_IDXS >= 0.5 * lookahead) & (X_IDXS <= 1.5 * lookahead)
    path = self._model_path(model_output, model_curvature, lookahead, X_IDXS)
    no_lines = bool(np.max(model_output['lane_lines_prob'][0, 1::2][1:3]) < 0.3 and self.line_trust < 0.1)
    curb, ahead = self.right_curb, int(np.argmin(np.abs(X_IDXS - lookahead)))
    pull = curb.update(model_output, X_IDXS, v_ego, path, window, ahead, model_curvature, no_lines, turning, standing)
    if self.going_around:
      self.release = RELEASE
    elif curb.let_go:
      self.release = CURB_LETS_GO
    elif curb.trust > 0.0 or curb.hold > 0.0 or self.center_line.extra > 0.0:
      self.release = CURB_RELEASE if curb.trust > 0.0 or curb.hold == 0.0 else self.release
    elif abs(self.curvature) <= 1e-5:  # nothing of its pull is left
      self.release = RELEASE
    return pull * (1.0 - self.trust)

  @staticmethod
  def _model_path(model_output: dict[str, np.ndarray], model_curvature: float, lookahead: float, x: np.ndarray) -> np.ndarray:
    plan_x = np.interp(x, model_output['plan'][0, :, 0], model_output['plan'][0, :, 1])
    plan_share = np.interp(abs(model_curvature) * lookahead ** 2 / 2, [0.5, 2.0], [0.3, 0.5]) # up to 50% plan y vs curvature parabola in sharp curves
    return (1 - plan_share) * model_curvature * x ** 2 / 2 + plan_share * plan_x

  def _target(self, model_output: dict[str, np.ndarray], v_ego: float, model_curvature: float) -> float:
    lookahead = max(v_ego * LOOKAHEAD_TIME, MIN_LOOKAHEAD)
    lines = model_output['lane_lines'][0, :, :, 0]
    stds = model_output['lane_lines_stds'][0, :, :, 0]

    lone_weight = np.interp(abs(model_curvature) * v_ego ** 2, [0.18, 0.53], [0.5, 1.0])  # 0.5 on straights, 1.0 in curves
    probs = self.line_probs.update(model_output['lane_lines_prob'][0, 1::2][1:3])
    absent = (probs < 0.3) & (lone_weight > 0.5)
    gone = self.line_gone.update((model_output['lane_lines_prob'][0, 1::2][1:3] < 0.3).astype(float))
    missing = np.where(absent, 1.0, gone)
    dropping = bool(np.any((probs < 0.6 * self.line_probs_slow.update(model_output['lane_lines_prob'][0, 1::2][1:3])) & ~absent))
    l_prob = float(probs[0] * np.interp(np.interp(0.5 * lookahead, X_IDXS, stds[1]), LINE_STD, [1.0, 0.0]))
    r_prob = float(probs[1] * np.interp(np.interp(0.5 * lookahead, X_IDXS, stds[2]), LINE_STD, [1.0, 0.0]))
    self.l_prob, self.r_prob = l_prob, r_prob
    # one line steadily on its own still centers at lone_weight. a line that is disappearing gives control back to laneless
    left_only = bool(missing[1] > 0.8 and l_prob > 0.5)
    self.center_line.update(model_output, X_IDXS, lookahead, self.lane_width.x / 2, left_only)
    if left_only:
      lane_trust = l_prob * max(lone_weight, self.center_line.weight)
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
      width = np.interp(lookahead, X_IDXS, lines[2]) - np.interp(lookahead, X_IDXS, lines[1])
      self.lane_width.update(float(np.clip(width, *LANE_WIDTH_CLIP)))
      half_width = np.clip(lines[2, win] - lines[1, win], *LANE_WIDTH_CLIP) / 2
    l_var = stds[1, win] ** 2 / max(l_prob, 1e-4)
    r_var = stds[2, win] ** 2 / max(r_prob, 1e-4)
    center = (r_var * (lines[1, win] + half_width) + l_var * (lines[2, win] - half_width)) / (l_var + r_var)
    weight = 1.0 / (l_var * r_var / (l_var + r_var) + POINT_STD ** 2)

    # Fit curvature to place the plant in center: e ~ dk x^2 / 2
    error = np.clip(center + self.center_line.extra - self._model_path(model_output, model_curvature, lookahead, x), -1.0, 1.0)
    if self.center_line.extra > 0.0:
      error = np.maximum(error, 0.0)  # FM Pilot: away from the line only
    dk = 2.0 * np.sum(weight * error * x ** 2) / np.sum(weight * x ** 4)

    # A model planning to end up further from its usual spot in the lane than the plant is now is likely going around something
    hw_now = np.clip(lines[2, 0] - lines[1, 0], *LANE_WIDTH_CLIP) / 2 if l_prob * r_prob > 0.5 else self.lane_width.x / 2
    center_now = (l_prob * (lines[1, 0] + hw_now) + r_prob * (lines[2, 0] - hw_now)) / (l_prob + r_prob)
    plan_y = np.interp(lookahead, model_output['plan'][0, :, 0], model_output['plan'][0, :, 1])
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
