"""FM Pilot: apply the driver's Rivian steering mode and torque tune to CarParams when a drive starts.

Called from StarPilot's startup preferences (openpilot/starpilot/vehicle_preferences.py) with the saved values
(openpilot/starpilot/car/rivian/steering_settings.py). Everything here is fixed for the drive: openpilot's steering
type, the car code's mode and the panda's limits.

- Torque tune (every base GEN1 truck): CarParams flag bits and the panda's tune bits (rivian.h torque limits).
- Stalk steering (every base GEN1 truck; acts only with StarPilot's AOL): flag + panda bit.
- Steering modes 1 and 2 (only with the dual-intercept harness detected): the panda's angle channel, the red panda's
  mirror config (second safety config: pandad gives it to the second panda, the red one), the angle plant's actuator
  delay, and for mode 2 openpilot's angle controller.
Without the harness an angle mode reads as stock torque, so the setting can never strand a truck without the hardware.
"""
from opendbc.car import get_safety_config, structs
from opendbc.car.rivian.values import (RivianFlags, RivianSafetyFlags, TUNE_FLAG_SHIFT, TUNE_SAFETY_SHIFT, TORQUE_TUNES,
                                       base_gen1)

STEER_MODE_TORQUE = 0
STEER_MODE_TORQUE_ANGLE = 1
STEER_MODE_ANGLE = 2
ANGLE_STEER_ACTUATOR_DELAY = 0.1  # s, the angle plant responds faster than the torque plant (AdventurePilot)


def apply_steering_settings(CP: structs.CarParams, steer_mode: int, torque_tune: int,
                            stalk_steering: bool = False) -> structs.CarParams:
  if CP.brand != "rivian" or not base_gen1(CP) or (CP.flags & RivianFlags.GEN2) or len(CP.safetyConfigs) != 1:
    return CP
  if CP.safetyConfigs[0].safetyModel != structs.CarParams.SafetyModel.rivian:
    return CP

  tune = int(torque_tune) if 0 <= int(torque_tune) < len(TORQUE_TUNES) else 0
  CP.flags |= tune << TUNE_FLAG_SHIFT
  CP.safetyConfigs[0].safetyParam |= tune << TUNE_SAFETY_SHIFT
  if stalk_steering:
    CP.flags |= RivianFlags.STALK_STEERING.value
    CP.safetyConfigs[0].safetyParam |= RivianSafetyFlags.STALK_STEERING.value

  if steer_mode in (STEER_MODE_TORQUE_ANGLE, STEER_MODE_ANGLE) and CP.flags & RivianFlags.DUAL_INTERCEPT:
    CP.flags |= (RivianFlags.STEER_TORQUE_ANGLE if steer_mode == STEER_MODE_TORQUE_ANGLE else RivianFlags.STEER_ANGLE).value
    CP.safetyConfigs[0].safetyParam |= RivianSafetyFlags.ANGLE_CONTROL.value
    # copy the first config's values before replacing the list (CarParams is capnp: the old elements go with it)
    first = get_safety_config(structs.CarParams.SafetyModel.rivian, int(CP.safetyConfigs[0].safetyParam))
    CP.safetyConfigs = [first, get_safety_config(structs.CarParams.SafetyModel.rivian, RivianSafetyFlags.SECONDARY_TX.value)]
    CP.steerActuatorDelay = ANGLE_STEER_ACTUATOR_DELAY
    if steer_mode == STEER_MODE_ANGLE:
      CP.steerControlType = structs.CarParams.SteerControlType.angle
  return CP
