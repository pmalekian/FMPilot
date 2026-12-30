"""
Shared constants and small functions of the turn modules.

Ported from StarPilot via FM Pilot's StarPilot port 546ad3b68: starpilot/lateral/model_turn_assist.py (constants, plan
helpers), starpilot/lateral/auto_lane_change.py (clocks, steering_capable) and common/scalar_clip.py.

Copyright (c) 2018, Comma.ai, Inc.
Copyright (c) 2026, firestar5683 and StarPilot contributors
SPDX-License-Identifier: MIT
"""
import math
import time
from enum import IntEnum

import numpy as np

from opendbc.car import structs
from opendbc.car.rivian.values import RivianFlags
from openpilot.common.constants import CV

CURVATURE_HOLD_HARD_SPEED = 4.5 * CV.MPH_TO_MS
CURVATURE_HOLD_RELEASE_SPEED = 10.0 * CV.MPH_TO_MS
CURVATURE_HOLD_SWEPT_EXIT = 0.9
CURVATURE_HOLD_CONFIRM_MIN = 0.003
STOP_HOLD_MAX_SPEED = 2.5
STANDSTILL_SPEED = 0.3  # m/s, controlsd's limit for a car without a minimum steering speed (the Rivian)


class TurnHintReason(IntEnum):
  """ModelDataV2SP.fmTurnHintReason, for logs only."""
  OFF = 0  # setting off or not adopted yet, or a car or model that can't take the hint
  SENT = 1
  NO_SIGNAL = 2  # or both blinkers
  NOT_READY = 3  # lateral off, not in drive, stale inputs, another desire in place, or the driver steering above 20 mph
  STOP = 4  # stopped, or a stop is requested
  FORECAST = 5  # the evidence isn't there yet: 100 ms, the model's forecast, no braking above 20 mph
  PLAN_SLOWING = 6  # the plan slows to a crawl
  BLIND_SPOT = 7
  ALREADY_SENT = 8  # this signal had its hint and no repeat is due, or the one empty frame before a repeat
  AFTER_TURN = 9  # EVPilot's repeat rule: the signal came on within 5 s after a turn
  TOO_FAST = 10  # Lane Turn Desire: above the Lane Turn Speed setting


def rolling_lat_active(lat_active: bool, cs) -> bool:
  """latActive as Turn Assist knew it on StarPilot: off at a standstill and up to 0.3 m/s. The Rivian doesn't set steerAtStandstill
  there, so controlsd dropped latActive at every stop. AdventurePilot's angle harness sets it and keeps lateral on; without the
  harness this changes nothing. T1, T2 and T3 all go by this."""
  return bool(lat_active and not (abs(cs.vEgo) <= STANDSTILL_SPEED or cs.standstill))


def is_rivian(cp) -> bool:
  return cp is not None and cp.brand == 'rivian'


def rivian_gen1(cp) -> bool:
  """An R1 Gen 1. StarPilot tested flags == 0, which AdventurePilot's ANGLE_HARNESS flag breaks."""
  return is_rivian(cp) and not cp.flags & RivianFlags.GEN2


def steering_capable(cp) -> bool:
  try:
    return bool(cp is not None and cp.carFingerprint and not (cp.notCar or cp.passive or cp.dashcamOnly) and
                cp.steerControlType in (structs.CarParams.SteerControlType.torque, structs.CarParams.SteerControlType.angle,
                                       structs.CarParams.SteerControlType.curvature) and
                cp.safetyConfigs and not any(config.safetyModel == structs.CarParams.SafetyModel.allOutput for config in cp.safetyConfigs) and
                any(config.safetyModel not in
                  (structs.CarParams.SafetyModel.silent, structs.CarParams.SafetyModel.noOutput,
                   structs.CarParams.SafetyModel.allOutput) for config in cp.safetyConfigs))
  except (AttributeError, TypeError, ValueError):
    return False


def boottime_ns() -> int:
  return time.clock_gettime_ns(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC))


def paired_clocks_ns() -> tuple[int, int, int]:
  mono_before = time.monotonic_ns()
  boot = boottime_ns()
  mono_after = time.monotonic_ns()
  return (mono_before + mono_after) // 2, boot, mono_after - mono_before


def clip_scalar(value, lower, upper):
  if ((type(value) is float or type(value) is np.float64) and
      (type(lower) is float or type(lower) is np.float64) and
      (type(upper) is float or type(upper) is np.float64)):
    scalar, lo, hi = float(value), float(lower), float(upper)
    if (math.isfinite(scalar) and math.isfinite(lo) and math.isfinite(hi) and
        lo < hi and scalar != lo and scalar != hi):
      return lo if scalar < lo else hi if scalar > hi else scalar
  return float(np.clip(value, lower, upper))


def _plan_circle_curvature(xs, ys, lookahead: float) -> float:
  px, py = (0.0, 0.0)
  for x, y in zip(xs, ys, strict=False):
    try:
      x, y = (float(x), float(y))
    except (TypeError, ValueError, OverflowError):
      return 0.0
    if not (math.isfinite(x) and math.isfinite(y)):
      return 0.0
    px, py = (x, y)
    if math.hypot(x, y) >= lookahead:
      break
  d2 = px * px + py * py
  if d2 < 1.0:
    return 0.0
  return 2.0 * py / d2


def _plan_dual_probe(model_v2, d_near: float, d_far: float) -> float:
  xs, ys = (model_v2.position.x, model_v2.position.y)
  near = _plan_circle_curvature(xs, ys, d_near)
  far = _plan_circle_curvature(xs, ys, d_far)
  if near * far <= 0.0:
    return 0.0
  return near if abs(near) < abs(far) else far


def get_plan_reach(model_v2) -> float:
  try:
    xs = model_v2.position.x
    return float(xs[-1]) if len(xs) else 0.0
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return 0.0


def _plan_positions_are_finite(model_v2) -> bool:
  try:
    xs, ys = (model_v2.position.x, model_v2.position.y)
    return len(xs) == len(ys) and all((math.isfinite(float(x)) and math.isfinite(float(y)) for x, y in zip(xs, ys, strict=True)))
  except (AttributeError, TypeError, ValueError, OverflowError):
    return False
