"""
Where the saved values act inside a torque controller: AdventurePilot's stock LatControlTorque and the StarPilot one use the same hooks.

Copyright (c) 2018, Comma.ai, Inc.
Copyright (c) 2026, firestar5683 and StarPilot contributors
SPDX-License-Identifier: MIT

Ported for FM Pilot from its StarPilot port 947265cb7: starpilot/flm/selected_effects.py, torque_stages.py and their call sites in
selfdrive/controls/lib/latcontrol_torque.py. Every hook returns its input unchanged when `values` is None.
"""
import math

import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot import surface
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.values import SurfaceValues

MIN_ASSIST_SPEED = 0.1 * 0.44704  # m/s


def frame_values(values: SurfaceValues | None, active, CS, steer_limited_by_safety, curvature_limited) -> SurfaceValues | None:
  """The values to give the hooks this frame: None while lateral is off, the driver steers, or the request is limited."""
  if not active or CS.steeringPressed or steer_limited_by_safety or curvature_limited:
    return None
  return values


def deadzone(values: SurfaceValues | None, v_ego, VM, torque_params, lateral_accel_deadzone):
  if values is None:
    return lateral_accel_deadzone
  accel_per_degree = abs(VM.calc_curvature(math.radians(1.0), v_ego, 0.0)) * v_ego ** 2
  friction_accel = abs(torque_params.friction * torque_params.latAccelFactor)
  return lateral_accel_deadzone + surface.center_deadband(values, v_ego, accel_per_degree, friction_accel)


def feedforward(values: SurfaceValues | None, v_ego, setpoint, desired_lateral_jerk, ff, threshold):
  """(ff, friction threshold), from the feedforward before friction is added and the controller's own friction threshold."""
  if values is None:
    return ff, threshold
  return surface.feedforward_stage(values, float(setpoint), float(desired_lateral_jerk), v_ego, float(ff), threshold)


def output(values: SurfaceValues | None, CS, VM, params, desired_curvature, torque_params, steer_max, output_torque):
  """The torque in the controller's own sign, positive right, before the final minus."""
  if values is None or values["low_speed_angle_assist_max_torque"] == 0.0 or CS.vEgo < MIN_ASSIST_SPEED:
    return output_torque
  desired_angle = math.degrees(VM.get_steer_from_curvature(-desired_curvature, CS.vEgo, params.roll))
  actual_angle = CS.steeringAngleDeg - params.angleOffsetDeg
  assisted = surface.low_speed_angle_assist(values, CS.vEgo, desired_angle, actual_angle, float(output_torque), torque_params.friction)
  return float(np.clip(assisted, -steer_max, steer_max))
