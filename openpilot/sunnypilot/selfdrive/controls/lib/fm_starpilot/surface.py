"""
The saved values' math: how each value reshapes feedforward, friction threshold, deadband and low-speed torque.

Copyright (c) 2018, Comma.ai, Inc.
Copyright (c) 2026, firestar5683 and StarPilot contributors
SPDX-License-Identifier: MIT

Ported for FM Pilot from its StarPilot port 947265cb7: starpilot/flm/torque_surface.py (the "torque_universal" surface),
canonical_surface_adapter.py and offroad_surface.py, on the path of "accepted findings" (hand-edited values took an older path
there in which most of them did nothing). `v` is a mapping of the internal values (fractions, values.SurfaceValues).
Lateral accel and jerk are positive to the right; "_left" values act for setpoint >= 0 (see value_table.py).

A value set that leaves StarPilot's limits at the current speed doesn't act: each function then returns its input unchanged.
"""
import math
from collections.abc import Mapping

import numpy as np

PHASE_SCALE = 0.1  # (m/s^2) * (m/s^3)
TRANSITION_SPEED = 10.0  # m/s
MAX_STAGE_CHANGE = 0.25  # largest change of feedforward or low-speed torque, as a fraction
MAX_SPEED = 90.0  # m/s

# Center deadband: speed knots in m/s, and the most degrees of wheel each value may come to
DEADBAND_SPEEDS = (0.0, 5.0, 10.0, 15.0, 25.0)
DEADBAND_LIMITS_DEG = {
  "center_deadband_crawl_deg": 0.30,
  "center_deadband_low_deg": 0.30,
  "center_deadband_mid_deg": 0.20,
  "center_deadband_fast_deg": 0.12,
  "center_deadband_highway_deg": 0.08,
}

# Curve windows in m/s; their edges move with the four curvy speed values
CURVY_SPEED_MIN, CURVY_SPEED_MAX = 7.2, 21.5
TRIM_SPEED_MIN, TRIM_SPEED_MAX = 11.5, 20.5


def _sigmoid(x: float) -> float:
  if x >= 0.0:
    return 1.0 / (1.0 + math.exp(-x))
  z = math.exp(x)
  return z / (1.0 + z)


def _side(v: Mapping[str, float], name: str, setpoint: float) -> float:
  return v[name + ("_left" if setpoint >= 0.0 else "_right")]


def _phase(setpoint: float, jerk: float) -> tuple[float, float]:
  """(turn-in, unwind) weights, 0 to 1; one of them is always 0."""
  phase = math.tanh(setpoint * jerk / PHASE_SCALE)
  return max(phase, 0.0), max(-phase, 0.0)


def center_taper_scale(v: Mapping[str, float], setpoint: float, speed: float) -> float:
  accel = abs(setpoint)
  reduction = v["center_taper_max"] * _sigmoid((speed - 18.0) / 2.5) * _sigmoid((0.24 - accel) / 0.025)
  reduction += v["highway_center_taper_max"] * _sigmoid((speed - 24.5) / 1.8) * _sigmoid((0.10 - accel) / 0.035)
  return 1.0 - min(reduction, 0.20)


def feedforward_scale(v: Mapping[str, float], setpoint: float, jerk: float, speed: float) -> float:
  if setpoint == 0.0:
    return 1.0
  accel = abs(setpoint)
  turn_in, unwind = _phase(setpoint, jerk)

  relative = 1.0 + _side(v, "ff_gain", setpoint) + _side(v, "turn_in_boost", setpoint) * turn_in - _side(v, "unwind_taper", setpoint) * unwind

  # Less feedforward in fast curves, on the way out and on the way in
  low, high = CURVY_SPEED_MIN * (1 + v["curvy_speed_min"]), CURVY_SPEED_MAX * (1 + v["curvy_speed_max"])
  unwind_weight = (_sigmoid((speed - low) / 1.1) * _sigmoid((high - speed) / 1.8) *
                   _sigmoid((accel - 0.45) / 0.14) * _sigmoid((3.6 - accel) / 0.55) * unwind)
  curve = 1.0 - _side(v, "curvy_unwind_extra_reduction", setpoint) * unwind_weight - _side(v, "curvy_unwind_floor_relief", setpoint) * unwind_weight

  low, high = TRIM_SPEED_MIN * (1 + v["curvy_turn_in_trim_speed_min"]), TRIM_SPEED_MAX * (1 + v["curvy_turn_in_trim_speed_max"])
  trim_weight = (_sigmoid((speed - low) / 1.2) * _sigmoid((high - speed) / 1.2) *
                 _sigmoid((accel - 1.0) / 0.18) * _sigmoid((2.5 - accel) / 0.3) * turn_in)
  curve *= 1.0 - _side(v, "curvy_turn_in_trim", setpoint) * trim_weight

  if setpoint * jerk > 0.0:
    curve += _side(v, "crawl_turn_in_ff_boost", setpoint) * _sigmoid(5.3 - speed) * _sigmoid((accel - 0.06) / 0.035)

  return relative * curve * center_taper_scale(v, setpoint, speed)


def friction_threshold(v: Mapping[str, float], threshold: float, setpoint: float, jerk: float, speed: float) -> float:
  turn_in, unwind = _phase(setpoint, jerk)
  envelope = 1.0 / (1.0 + (speed / TRANSITION_SPEED) ** 2) * (1.0 - math.exp(-abs(setpoint) / 0.20)) * (1.0 - math.exp(-abs(jerk) / 0.24))
  scale = 1.0 - _side(v, "turn_in_threshold_reduction", setpoint) * envelope * turn_in
  scale += _side(v, "unwind_threshold_increase", setpoint) * envelope * unwind * _sigmoid((speed - 23.2) / 1.7)
  return threshold * min(max(scale, 0.82), 1.18)


def feedforward_stage(v: Mapping[str, float], setpoint: float, jerk: float, speed: float, ff: float, threshold: float) -> tuple[float, float]:
  """(feedforward, friction threshold). Both stay as they were when the combined change of feedforward is too large."""
  if not 0.0 <= speed <= MAX_SPEED:
    return ff, threshold
  shaped = ff * feedforward_scale(v, setpoint, jerk, speed)
  if not abs(shaped - ff) <= MAX_STAGE_CHANGE * abs(ff) + 1e-12:  # `not <=` also catches NaN
    return ff, threshold
  return shaped, friction_threshold(v, threshold, setpoint, jerk, speed)


def center_deadband(v: Mapping[str, float], speed: float, accel_per_degree: float, friction_accel: float) -> float:
  """Extra lateral accel deadzone. The values are fractions of the friction accel, limited in degrees of wheel: at low speed a degree
  is little accel, so they grow in degrees, and when one passes its limit all five drop out."""
  if not accel_per_degree > 0.0:
    return 0.0
  degrees = [v[name] * (friction_accel / accel_per_degree) for name in DEADBAND_LIMITS_DEG]
  if any(deg > limit for deg, limit in zip(degrees, DEADBAND_LIMITS_DEG.values(), strict=True)):
    return 0.0
  return float(np.interp(speed, DEADBAND_SPEEDS, degrees)) * accel_per_degree


def low_speed_angle_assist(v: Mapping[str, float], speed: float, desired_angle: float, actual_angle: float, torque: float, friction: float) -> float:
  """Torque (positive right) with extra effort toward the desired wheel angle (degrees, positive left) at a crawl."""
  normalizer = max(abs(torque), abs(friction))
  max_torque = v["low_speed_angle_assist_max_torque"] * normalizer
  if max_torque <= 1e-4:
    return torque

  error = desired_angle - actual_angle
  if desired_angle * error > 0.0:  # turning in
    tracking = abs(actual_angle) / max(abs(desired_angle), 1e-3)
    assist = (max_torque * _sigmoid((3.25 - speed) / 0.45) * _sigmoid((abs(error) - 1.9) / 1.2) * _sigmoid((abs(desired_angle) - 5.5) / 2.4) *
              max(1.0 - _sigmoid((tracking - 0.66) / 0.12), 0.26))
    same_direction_scale = float(np.interp(abs(torque), [0.0, 0.35, 0.65, 1.0], [1.0, 1.0, 0.88, 0.08]))
  else:  # unwinding: a fixed torque, not scaled by the value
    assist = 0.30 * _sigmoid((3.35 - speed) / 0.5) * _sigmoid((abs(error) - 1.6) / 0.95) * _sigmoid((abs(actual_angle) - 10.5) / 4.0)
    same_direction_scale = 0.52
  if assist < 1e-4:
    return torque

  assist = math.copysign(assist, -error)
  if torque * assist >= 0.0:
    assist *= same_direction_scale
  assisted = float(np.clip(torque + assist, -1.0, 1.0))
  # Not a clip: StarPilot leaves the torque alone when the assist would change it by more than this
  return assisted if abs(assisted - torque) <= MAX_STAGE_CHANGE * normalizer + 1e-12 else torque
