"""
Low-speed torque assist in a signaled turn (T1).

Ported from StarPilot via FM Pilot's StarPilot port 546ad3b68: starpilot/lateral/torque_turn_assist.py
(FM Max headroom: 6d440dda6b), ioniq6_policy.py (the assist torque), torque_shaping.py (sigmoid), torque_extension.py and
controller_selection.py (the functions at the end).

Copyright (c) 2018, Comma.ai, Inc.
Copyright (c) 2026, firestar5683 and StarPilot contributors
SPDX-License-Identifier: MIT
"""
import math

import numpy as np

from opendbc.car import structs
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.helpers import (
  CURVATURE_HOLD_CONFIRM_MIN, CURVATURE_HOLD_RELEASE_SPEED, clip_scalar, is_rivian,
)

# Tuned by StarPilot for the Ioniq 6 and used by it for every torque car
IONIQ_6_LOW_SPEED_ANGLE_ASSIST_MAX_TORQUE = 0.46
IONIQ_6_LOW_SPEED_ANGLE_ASSIST_SPEED = 3.25
IONIQ_6_LOW_SPEED_ANGLE_ASSIST_SPEED_WIDTH = 0.45
IONIQ_6_LOW_SPEED_ANGLE_ASSIST_ERROR = 1.9
IONIQ_6_LOW_SPEED_ANGLE_ASSIST_ERROR_WIDTH = 1.20
IONIQ_6_LOW_SPEED_ANGLE_ASSIST_DESIRED_ANGLE = 5.5
IONIQ_6_LOW_SPEED_ANGLE_ASSIST_DESIRED_ANGLE_WIDTH = 2.4
IONIQ_6_LOW_SPEED_ANGLE_ASSIST_TRACK_RATIO_START = 0.66
IONIQ_6_LOW_SPEED_ANGLE_ASSIST_TRACK_RATIO_WIDTH = 0.12
IONIQ_6_LOW_SPEED_ANGLE_ASSIST_TRACK_RATIO_FLOOR = 0.26
IONIQ_6_LOW_SPEED_ANGLE_ASSIST_ADD_BP = [0.0, 0.35, 0.65, 1.0]
IONIQ_6_LOW_SPEED_ANGLE_ASSIST_ADD_V = [1.0, 1.0, 0.88, 0.08]
IONIQ_6_LOW_SPEED_UNWIND_ASSIST_MAX_TORQUE = 0.30
IONIQ_6_LOW_SPEED_UNWIND_ASSIST_SPEED = 3.35
IONIQ_6_LOW_SPEED_UNWIND_ASSIST_SPEED_WIDTH = 0.50
IONIQ_6_LOW_SPEED_UNWIND_ASSIST_ERROR = 1.6
IONIQ_6_LOW_SPEED_UNWIND_ASSIST_ERROR_WIDTH = 0.95
IONIQ_6_LOW_SPEED_UNWIND_ASSIST_ACTUAL_ANGLE = 10.5
IONIQ_6_LOW_SPEED_UNWIND_ASSIST_ACTUAL_ANGLE_WIDTH = 4.0
IONIQ_6_LOW_SPEED_UNWIND_ASSIST_BLEND = 0.52


def _sigmoid(x: float) -> float:
  if x >= 0.0:
    z = math.exp(-x)
    return 1.0 / (1.0 + z)
  z = math.exp(x)
  return z / (1.0 + z)


def get_ioniq_6_low_speed_angle_assist_torque(desired_angle_deg: float, actual_angle_deg: float,
                                              current_output_torque: float, v_ego: float) -> float:
  angle_error = desired_angle_deg - actual_angle_deg
  turn_in_output = None
  if desired_angle_deg * angle_error > 0.0:
    speed_weight = _sigmoid((IONIQ_6_LOW_SPEED_ANGLE_ASSIST_SPEED - max(v_ego, 0.0)) /
                            IONIQ_6_LOW_SPEED_ANGLE_ASSIST_SPEED_WIDTH)
    error_weight = _sigmoid((abs(angle_error) - IONIQ_6_LOW_SPEED_ANGLE_ASSIST_ERROR) /
                            IONIQ_6_LOW_SPEED_ANGLE_ASSIST_ERROR_WIDTH)
    # Sigmoid tails remain nonzero at zero error. Taper only inside the
    # existing transition width so sign reversals cannot introduce a torque step.
    error_weight *= min(abs(angle_error) / IONIQ_6_LOW_SPEED_ANGLE_ASSIST_ERROR_WIDTH, 1.0)
    desired_angle_weight = _sigmoid((abs(desired_angle_deg) - IONIQ_6_LOW_SPEED_ANGLE_ASSIST_DESIRED_ANGLE) /
                                    IONIQ_6_LOW_SPEED_ANGLE_ASSIST_DESIRED_ANGLE_WIDTH)
    tracking_ratio = abs(actual_angle_deg) / max(abs(desired_angle_deg), 1e-3)
    tracking_taper = _sigmoid((tracking_ratio - IONIQ_6_LOW_SPEED_ANGLE_ASSIST_TRACK_RATIO_START) /
                              IONIQ_6_LOW_SPEED_ANGLE_ASSIST_TRACK_RATIO_WIDTH)
    tracking_scale = max(1.0 - tracking_taper, IONIQ_6_LOW_SPEED_ANGLE_ASSIST_TRACK_RATIO_FLOOR)
    assist_torque = math.copysign(
      IONIQ_6_LOW_SPEED_ANGLE_ASSIST_MAX_TORQUE *
      speed_weight * error_weight * desired_angle_weight * tracking_scale,
      -angle_error,
    )
    if abs(assist_torque) < 1e-4:
      turn_in_output = current_output_torque
    elif current_output_torque * assist_torque >= 0.0:
      add_scale = float(np.interp(abs(current_output_torque),
                                  IONIQ_6_LOW_SPEED_ANGLE_ASSIST_ADD_BP,
                                  IONIQ_6_LOW_SPEED_ANGLE_ASSIST_ADD_V))
      turn_in_output = clip_scalar(current_output_torque + (assist_torque * add_scale), -1.0, 1.0)
    else:
      turn_in_output = clip_scalar(current_output_torque + assist_torque, -1.0, 1.0)
    if abs(desired_angle_deg) >= IONIQ_6_LOW_SPEED_ANGLE_ASSIST_DESIRED_ANGLE_WIDTH:
      return turn_in_output

  speed_weight = _sigmoid((IONIQ_6_LOW_SPEED_UNWIND_ASSIST_SPEED - max(v_ego, 0.0)) /
                          IONIQ_6_LOW_SPEED_UNWIND_ASSIST_SPEED_WIDTH)
  error_weight = _sigmoid((abs(angle_error) - IONIQ_6_LOW_SPEED_UNWIND_ASSIST_ERROR) /
                          IONIQ_6_LOW_SPEED_UNWIND_ASSIST_ERROR_WIDTH)
  error_weight *= min(abs(angle_error) / IONIQ_6_LOW_SPEED_UNWIND_ASSIST_ERROR_WIDTH, 1.0)
  actual_angle_weight = _sigmoid((abs(actual_angle_deg) - IONIQ_6_LOW_SPEED_UNWIND_ASSIST_ACTUAL_ANGLE) /
                                 IONIQ_6_LOW_SPEED_UNWIND_ASSIST_ACTUAL_ANGLE_WIDTH)
  assist_torque = math.copysign(IONIQ_6_LOW_SPEED_UNWIND_ASSIST_MAX_TORQUE * speed_weight * error_weight * actual_angle_weight, -angle_error)
  opposition = max(-current_output_torque * math.copysign(1.0, assist_torque), 0.0)
  assist_torque *= float(np.interp(opposition, [0.0, IONIQ_6_LOW_SPEED_ANGLE_ASSIST_ADD_BP[1]],
                                  [IONIQ_6_LOW_SPEED_UNWIND_ASSIST_BLEND, 1.0]))
  unwind_output = (current_output_torque if abs(assist_torque) < 1e-4 else
                   clip_scalar(current_output_torque + assist_torque, -1.0, 1.0))
  if turn_in_output is None:
    return unwind_output
  turn_in_weight = abs(desired_angle_deg) / IONIQ_6_LOW_SPEED_ANGLE_ASSIST_DESIRED_ANGLE_WIDTH
  return unwind_output + (turn_in_output - unwind_output) * turn_in_weight


class TorqueTurnAssist:
  def __init__(self, cp):
    minimum = float(cp.minSteerSpeed)
    self.minimum_speed = max(0.044704, minimum) if math.isfinite(minimum) else math.inf
    self.rivian = is_rivian(cp)
    self.last_angle = None
    self.winding = False

  def driver_limit(self, active, cs, vm, params, curvature, torque):
    if not self.rivian:
      return torque
    if not (active and cs.steeringPressed and self.minimum_speed <= cs.vEgo and 1.5 < cs.vEgo < CURVATURE_HOLD_RELEASE_SPEED and
            math.isfinite(cs.aEgo) and cs.aEgo > 0. and cs.gearShifter == structs.CarState.GearShifter.drive and cs.canValid and
            not (cs.canTimeout or cs.standstill or cs.brakePressed or cs.steeringDisengage or cs.steerFaultTemporary or
                 cs.steerFaultPermanent or cs.leftBlindspot or cs.rightBlindspot)):
      self.last_angle = None
      self.winding = False
      return torque

    direction = int(cs.leftBlinker) - int(cs.rightBlinker)
    driver = cs.steeringTorque * direction
    actual = (cs.steeringAngleDeg - params.angleOffsetDeg) * direction
    if not (math.isfinite(driver) and driver > 0. and math.isfinite(actual) and actual > 0. and
            math.isfinite(curvature) and curvature * direction < -CURVATURE_HOLD_CONFIRM_MIN):
      self.last_angle = None
      self.winding = False
      return torque

    # Some steering speed signals are unsigned. Preserve unwind across repeated sensor samples.
    if self.last_angle is None or (self.last_angle - params.angleOffsetDeg) * direction <= 0.:
      self.winding = False
    elif cs.steeringAngleDeg != self.last_angle:
      self.winding = (cs.steeringAngleDeg - self.last_angle) * direction > 0.
    self.last_angle = cs.steeringAngleDeg
    if not self.winding or torque * direction >= 0.:
      return torque
    # steeringPressed already uses the vehicle's own effort threshold. Measure overtravel in wheel degrees.
    desired = math.degrees(vm.get_steer_from_curvature(-curvature, cs.vEgo, params.roll)) * direction
    if not 0. < desired < actual:
      return torque
    ratio = desired / actual

    weight = min(1., cs.vEgo - 1.5, CURVATURE_HOLD_RELEASE_SPEED - cs.vEgo)
    limit = 1. - weight * (1. - ratio ** 2)
    return clip_scalar(torque, -limit, limit)

  def apply(self, cs, vm, params, curvature, output, limit):
    if (not self.rivian or not math.isfinite(cs.vEgo) or cs.vEgo < self.minimum_speed or cs.standstill or cs.steeringPressed or
        cs.steerFaultTemporary or cs.steerFaultPermanent or cs.gearShifter not in (structs.CarState.GearShifter.drive, structs.CarState.GearShifter.low)):
      return output
    desired = math.degrees(vm.get_steer_from_curvature(-curvature, cs.vEgo, params.roll))
    actual = cs.steeringAngleDeg - params.angleOffsetDeg
    if not all(math.isfinite(value) for value in (desired, actual, output, limit)) or limit < 0:
      return output
    # The assist works within +-1. FM Pilot: what the controller asks beyond that (the Rivian FM Max tune's headroom) is kept
    # on top instead of cut off; it is 0 everywhere else.
    within = max(-1.0, min(1.0, output))
    adjusted = get_ioniq_6_low_speed_angle_assist_torque(desired, actual, within, cs.vEgo) + (output - within)
    return max(-limit, min(limit, adjusted))


def turn_assist_supported(CP) -> bool:
  return bool(is_rivian(CP) and CP.steerControlType == structs.CarParams.SteerControlType.torque and
              CP.lateralTuning.which() == 'torque' and not CP.notCar and not CP.passive and not CP.dashcamOnly and
              any(config.safetyModel not in (structs.CarParams.SafetyModel.noOutput,
                  structs.CarParams.SafetyModel.silent, structs.CarParams.SafetyModel.allOutput)
                  for config in CP.safetyConfigs))


def create_turn_assist(cp):
  """The setting is live here, so this only looks at the car. The caller admits the assist per frame (prefs.py)."""
  return TorqueTurnAssist(cp) if turn_assist_supported(cp) else None


def apply_turn_assist(parent, cs, vm, params, curvature, output):
  """The torque controllers' call, on their internal output (positive right) before their own limit. controlsd sets the controller's
  turn_assist, turn_assist_maneuver and turn_assist_torque every frame (controls.py)."""
  if parent.turn_assist is None or not parent.turn_assist_maneuver:
    return output
  assisted = parent.turn_assist.apply(cs, vm, params, curvature, output, parent.steer_max)
  parent.turn_assist_torque = output - assisted  # for logs, positive left
  return assisted
