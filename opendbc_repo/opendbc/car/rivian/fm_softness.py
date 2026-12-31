"""
DD-Angle's softness: shapes the angle command like a steering wheel with some weight, strong near center, almost off in a deep turn.

Copyright (c) 2020, Comma.ai, Inc.
SPDX-License-Identifier: MIT
Copyright (c) 2024, Haibin Wen, SUNNYPILOT LLC (custom MIT license, opendbc_repo/LICENSE.md):
"This software is licensed under a custom license requiring permission for use."

Ported for FM Pilot from DeliciousDairy's AdventurePilot-Dev-Tweaking, dd/DD-Angle-Fix 7abea60c7c: opendbc/car/rivian/ext_controller.py
(_angle_tau and the filter part of _update_angle) and common/filter_simple.py CriticallyDampedFilter, numbers unchanged. Not ported: the
low-speed wheel speed caps and turn-in floor that DD applies after it; the filter doesn't depend on them.
"""
import math
from enum import IntEnum

import numpy as np

from opendbc.car import DT_CTRL

PARAM_MODE = "FM_SmoothingMode"
PARAM_LEVEL = "FM_SoftnessLevel"

SOFT_BP = [0.0, 4.17, 8.33]  # m/s (0, 15, 30 kph), nothing left from there on
SOFT_TAU = {  # s
  1: [0.08, 0.06, 0.0],  # Light
  2: [0.12, 0.09, 0.0],  # Medium
  3: [0.18, 0.13, 0.0],  # Heavy
}
DEFAULT_LEVEL = 2
# back toward center crisply: a lagged unwind holds the turn and tracks wide on the exit
UNWIND_TAU = 0.03  # s
# full near center, where a wheel hunts; down to the floor in deep turns, where the lag would run wide
FADE_BP = [20.0, 60.0]  # deg of the target
FADE_V = [1.0, 0.0]
FADE_FLOOR = 0.03  # s
# switched off while angle steers: once the filter holds back less than this, so the command doesn't step
SWITCH_OFF_DEG = 0.3


class SmoothingMode(IntEnum):
  """FM_SmoothingMode, the low-speed smoothing of the angle harness. 3 is reserved."""
  OFF = 0
  ADVENTUREPILOT = 1  # its low-pass on the model's curvature with the matching delay, for angle and torque alike
  DD_SOFTNESS = 2  # none of that; DD's softness on the angle command only


def smoothing_mode(value) -> SmoothingMode:
  """Whatever the settings store holds. Anything that isn't a mode is AdventurePilot's."""
  if isinstance(value, bytes):
    value = value.decode(errors="replace")
  try:
    return SmoothingMode(int(value))
  except (TypeError, ValueError):
    return SmoothingMode.ADVENTUREPILOT


class CriticallyDampedFilter:
  """Second-order low-pass without overshoot: a position and a velocity that follow the target."""
  # below this many time steps the integrator would ring: pass through instead
  TAU_MIN_FACTOR = (2.0 ** 0.5 + 1.0) / 2.0  # ~1.2071

  def __init__(self, x0: float, tau: float, dt: float):
    self.x = x0
    self.v = 0.0
    self._dt = dt
    self.update_tau(tau)

  def update_tau(self, tau: float) -> None:
    self._passthrough = tau <= self._dt * self.TAU_MIN_FACTOR
    self._wn = 0.0 if self._passthrough else 1.0 / tau

  def reset(self, x: float) -> None:
    self.x = x
    self.v = 0.0

  def update(self, target: float) -> float:
    if self._passthrough:
      self.x = target
      self.v = 0.0
      return self.x
    if self._wn * self._dt <= 0.5:  # Euler, as long as it can't alternate
      self.v += self._dt * (self._wn * self._wn * (target - self.x) - 2.0 * self._wn * self.v)
      self.x += self._dt * self.v
      return self.x
    error = self.x - target
    b = self.v + self._wn * error
    decay = math.exp(-self._wn * self._dt)
    self.x = target + (error + b * self._dt) * decay
    self.v = (self.v - self._wn * b * self._dt) * decay
    return self.x


def valid_level(level) -> int:
  return level if level in SOFT_TAU else DEFAULT_LEVEL


class AngleSoftness:
  def __init__(self, level: int):
    self.level = valid_level(level)
    self.filter = CriticallyDampedFilter(0.0, 0.0, DT_CTRL)
    self.held_back = 0.0  # deg, target minus what goes out, for logs

  def reset(self, wheel: float) -> None:
    """While angle doesn't steer: the first command after it starts from the wheel."""
    self.filter.reset(wheel)
    self.held_back = 0.0

  def update(self, v_ego: float, target: float) -> float:
    full = float(np.interp(v_ego, SOFT_BP, SOFT_TAU[self.level]))
    tau = max(full * float(np.interp(abs(target), FADE_BP, FADE_V)), min(FADE_FLOOR, full))
    if abs(target) < abs(self.filter.x):
      tau = min(tau, UNWIND_TAU)
    self.filter.update_tau(tau)
    angle = self.filter.update(target)
    self.held_back = target - angle
    return angle


def follow_setting(softness: AngleSoftness | None, level: int | None, angle_active: bool, angle: float) -> AngleSoftness | None:
  """The setting changed while driving, once per frame. level: None for off. angle: the angle command on the wire. Switching on starts from
  it, a new level goes on from where the filter is, and switching off waits until the filter has caught up."""
  if level is None:
    return softness if softness is not None and angle_active and abs(softness.held_back) > SWITCH_OFF_DEG else None
  if softness is None:
    softness = AngleSoftness(level)
    softness.reset(angle)
  softness.level = valid_level(level)
  return softness
