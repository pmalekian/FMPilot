"""Shared by the golden-vector generator (runs in the StarPilot tree) and the parity tests (run in this one).

Only numpy and what the caller passes in: both sides must feed exactly the same numbers. Every input is stored and fed
as float32, the width CarState carries.
"""
from types import SimpleNamespace

import numpy as np

DT = 0.01
FLOATS = ('v_ego', 'v_ego_raw', 'a_ego', 'angle', 'driver', 'roll', 'offset', 'curvature', 'delay')
BOOLS = ('active', 'pressed', 'safety_limited', 'curvature_limited', 'left', 'right', 'left_blindspot', 'right_blindspot',
         'standstill', 'brake', 'maneuver')
INPUTS = FLOATS + BOOLS
OUTPUTS = ('torque', 'p', 'i', 'f', 'desired', 'jerk')


def fill_car_state(cs, x, n):
  """CarState (capnp builder) for frame n of the input arrays."""
  cs.vEgo, cs.vEgoRaw, cs.aEgo = float(x['v_ego'][n]), float(x['v_ego_raw'][n]), float(x['a_ego'][n])
  cs.steeringAngleDeg, cs.steeringTorque = float(x['angle'][n]), float(x['driver'][n])
  cs.steeringPressed, cs.standstill, cs.brakePressed = bool(x['pressed'][n]), bool(x['standstill'][n]), bool(x['brake'][n])
  cs.leftBlinker, cs.rightBlinker = bool(x['left'][n]), bool(x['right'][n])
  cs.leftBlindspot, cs.rightBlindspot = bool(x['left_blindspot'][n]), bool(x['right_blindspot'][n])
  cs.gearShifter = 'drive'
  cs.canValid = True
  return cs


def run(controller, update, vm, new_car_state, x, *, steer_ratio, stiffness, torque_params=()):
  """Drive a controller over the arrays. `update(controller, active, cs, vm, params, safety_limited, curvature,
  curvature_limited, delay)` hides the one argument the two trees differ in. torque_params: (frame, factor, offset,
  friction) rows, as live torque learning would send them."""
  vm.update_params(stiffness, steer_ratio)
  live = {int(row[0]): tuple(map(float, row[1:])) for row in torque_params}
  cs, out = new_car_state(), {k: np.zeros(len(x['v_ego'])) for k in OUTPUTS}
  for n in range(len(x['v_ego'])):
    if n in live:
      controller.update_torque_parameters(*live[n])
    params = SimpleNamespace(roll=float(x['roll'][n]), angleOffsetDeg=float(x['offset'][n]), steerRatio=steer_ratio, stiffnessFactor=stiffness)
    active = bool(x['active'][n])
    if not active:
      controller.reset()
    controller.turn_assist_maneuver = bool(x['maneuver'][n])
    torque, _, log = update(controller, active, fill_car_state(cs, x, n), vm, params, bool(x['safety_limited'][n]),
                            float(x['curvature'][n]), bool(x['curvature_limited'][n]), float(x['delay'][n]))
    out['torque'][n] = torque
    out['p'][n], out['i'][n], out['f'][n] = log.p, log.i, log.f
    out['desired'][n], out['jerk'][n] = log.desiredLateralAccel, log.desiredLateralJerk
  return out
