"""
StarPilot's low-speed curvature (FM_StarPilotLowSpeedCurvature, Rivian only): the 2.5 m/s floor when the model's lateral
acceleration becomes a curvature, and the creep turn correction that gives part of it back in a turn below that speed.

Ported from StarPilot via FM Pilot's StarPilot port 546ad3b68: selfdrive/modeld/modeld.py.

Copyright (c) 2018, Comma.ai, Inc.
Copyright (c) 2026, firestar5683 and StarPilot contributors
SPDX-License-Identifier: MIT
"""
import math

from opendbc.car import structs
from openpilot.selfdrive.controls.lib.drive_helpers import smooth_value
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.helpers import _plan_circle_curvature

ACTION_MIN_SPEED = 2.5  # m/s, AdventurePilot's modeld_v2 has 1.0
CREEP_MIN_SPEED = 0.3
DEPARTURE_SPEED = 1.0  # m/s, a pull-away starts at or below this
DEPARTURE_ACCEL = 0.5
GearShifter = structs.CarState.GearShifter


def action_curvature(lateral_accel, v_ego: float):
  return lateral_accel / max(ACTION_MIN_SPEED, v_ego) ** 2


def creep_turn_correction(model, speed: float, previous: float, *, departure_from: float | None = None) -> tuple[float, float]:
  """(curvature to add, state for the next frame), positive right. model: the modelV2 message with this frame's action."""
  current = model.action.desiredCurvature
  if not CREEP_MIN_SPEED < speed < ACTION_MIN_SPEED or not math.isfinite(current) or current == 0.:
    return 0., 0.
  xs, ys = model.position.x, model.position.y
  if len(xs) != len(ys) or not len(xs) or not all(math.isfinite(x) and math.isfinite(y) for x, y in zip(xs, ys, strict=True)):
    return 0., 0.
  direction = math.copysign(1., current)
  support = 0.
  straight = False
  if xs[-1] >= 1.5:
    near = _plan_circle_curvature(xs, ys, 1.)
    far = _plan_circle_curvature(xs, ys, 1.5)
    support = min(near * direction, far * direction)
    straight = max(abs(near), abs(far)) < .01
  if support < -.015:
    return 0., 0.

  # Filter only the extra turn request, so fast corrections keep the stock attenuation.
  weight = min(1., max(0., (support - .015) / .025))
  gain = (ACTION_MIN_SPEED / max(1., speed)) ** 2 - 1.
  prior = max(0., previous * direction)
  # On pull-away, build only on a sustained same-direction correction corroborated by the path.
  building = (departure_from is not None and 0. < departure_from * direction <= abs(current) and
              not model.action.shouldStop and prior >= .0006 and support >= .03 and .002 <= abs(current) < .01)
  if building:
    gain = max(gain, .75)
  requested = min(abs(current) * gain, max(0., support - abs(current)), .016) * weight
  decay_limit = .0012 if straight else .0006
  filtered = min(max(smooth_value(requested, prior, .12 if straight else .2), prior - decay_limit), prior + (.0012 if building else .0006))
  speed_weight = min(1., (speed - CREEP_MIN_SPEED) / .25, (ACTION_MIN_SPEED - speed) / .35)
  return float(direction * filtered * speed_weight), float(direction * filtered)


class CreepTurn:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.state = 0.
    self.departure = False

  def update(self, sm, model, v_ego: float, previous_curvature: float, *, valid: bool) -> float:
    """After modelV2 is filled: the curvature to add to its action. previous_curvature: last frame's action, without its correction.
    valid: the model gives a lateral acceleration, its message is valid and no camera frame was dropped."""
    cs = sm['carState']
    if not (CREEP_MIN_SPEED < v_ego < ACTION_MIN_SPEED and valid and sm.all_checks(['carState', 'carControl']) and
            sm['carControl'].latActive and cs.canValid and not
            (cs.canTimeout or cs.standstill or cs.steeringPressed or cs.steeringDisengage or cs.steerFaultTemporary or
             cs.steerFaultPermanent or cs.brakePressed) and cs.gearShifter in (GearShifter.drive, GearShifter.low)):
      self.reset()
      return 0.
    self.departure |= v_ego <= DEPARTURE_SPEED
    direction = int(cs.rightBlinker) - int(cs.leftBlinker)
    departing = (self.departure and DEPARTURE_ACCEL < cs.aEgo and math.isfinite(cs.aEgo) and not (cs.leftBlinker and cs.rightBlinker) and
                 direction * model.action.desiredCurvature >= 0.)
    correction, self.state = creep_turn_correction(model, v_ego, self.state, departure_from=previous_curvature if departing else None)
    return correction
