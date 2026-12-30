"""
Wobble damping for AdventurePilot's own torque controllers (FM_WobbleDamping): low-passes the error correction and the feed-forward while
the wheel is settled, where fast corrections close a loop around the rack's 2-5 Hz response and the wheel weaves.

Copyright (c) 2018, Comma.ai, Inc.
SPDX-License-Identifier: MIT
Copyright (c) 2024, Haibin Wen, SUNNYPILOT LLC (custom MIT license, LICENSE.md):
"This software is licensed under a custom license requiring permission for use."

Ported for FM Pilot from DeliciousDairy's AdventurePilot-Dev-Tweaking, dd/DD-Angle-Fix 7abea60c7c, latcontrol_torque_v0.py (f9d5cc962c,
da8c76d7ad): the damping with its constants, not the minimum torque in turns next to it. DD has it in the V0 law only; here the V1 law calls it
at the same two points. A turn that builds or unwinds, or a wheel that falls behind, bypasses the filters and reseeds them, so none of
that is delayed.
"""
import math
from collections import deque

import numpy as np

from openpilot.common.filter_simple import FirstOrderFilter

MIN_SPEED = 4.7  # m/s, 10.5 mph; below this the parking response stays intact
FULL_SPEED = 17.9  # m/s, full damping through 40 mph
MAX_SPEED = 20.0  # m/s, back to raw by 44.7 mph
MAX_GAP_DEG = 12.0
MAX_DESIRED_DEG = 60.0
CUTOFF_HZ = 1.2
TURN_HISTORY_SECONDS = 0.2
TURN_BUILD_MIN_DESIRED_DEG = 20.0
TURN_GROWTH_DEG = 4.0


class WobbleDamping:
  def __init__(self, dt: float):
    self.enabled = False  # the setting, controlsd_ext.get_params_sp
    self.weight = 0.0  # how much of the filtered values goes out, for logs too
    self.error_filter, self.ff_filter = (FirstOrderFilter(0.0, 1 / (2 * np.pi * CUTOFF_HZ), dt, initialized=False) for _ in range(2))
    self.desired_history: deque[float] = deque(maxlen=max(2, int(TURN_HISTORY_SECONDS / dt)))

  def reset(self) -> None:
    self.weight = 0.0
    self.error_filter.initialized = self.ff_filter.initialized = False
    self.desired_history.clear()

  def update(self, CS, VM, params, desired_curvature: float, error: float, ff: float) -> tuple[float, float]:
    """The controller's error and feed-forward (friction included) of an active frame, as its PID should get them."""
    if not self.enabled:
      self.reset()
      return error, ff

    desired = math.degrees(VM.get_steer_from_curvature(-desired_curvature, CS.vEgo, params.roll)) + params.angleOffsetDeg
    gap = desired - CS.steeringAngleDeg
    growth = abs(desired) - abs(self.desired_history[0]) if len(self.desired_history) == self.desired_history.maxlen else 0.0
    self.desired_history.append(desired)
    building = desired * gap > 0.0 and abs(desired) >= TURN_BUILD_MIN_DESIRED_DEG and growth >= TURN_GROWTH_DEG
    settled = (MIN_SPEED <= CS.vEgo <= MAX_SPEED and abs(gap) <= MAX_GAP_DEG and abs(desired) <= MAX_DESIRED_DEG and
               not building and growth > -TURN_GROWTH_DEG)
    self.weight = float(np.interp(CS.vEgo, [FULL_SPEED, MAX_SPEED], [1.0, 0.0])) if settled else 0.0

    filtered_error, filtered_ff = self.error_filter.update(error), self.ff_filter.update(ff)
    if not settled:
      self.error_filter.x, self.ff_filter.x = error, ff
    return self.weight * filtered_error + (1.0 - self.weight) * error, self.weight * filtered_ff + (1.0 - self.weight) * ff
