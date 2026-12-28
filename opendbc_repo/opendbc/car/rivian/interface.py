from opendbc.car import get_safety_config, scale_rot_inertia, scale_tire_stiffness, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.rivian.carcontroller import CarController
from opendbc.car.rivian.carstate import CarState
from opendbc.car.rivian.radar_interface import RADAR_MSG_COUNT, RADAR_START_ADDR, RadarInterface
from opendbc.car.rivian.values import CAR, CarControllerParams, ModelLine, RivianFlags, RivianSafetyFlags, WMI
from opendbc.car.vin import is_valid_vin, VIN_UNKNOWN

# FM Pilot (dual-intercept angle harness, FM Pilot 8a3b2cfb3): the external red panda carries the front-object network
# on its CAN0/CAN2 (global buses 4/6) and park-assist on its tap (bus 5). Wired the other way round park-assist shows
# on bus 4, and the comma can't replace front-object frames, so no angle.
FRONT_OBJECT_BUS = 4
PARK_ASSIST_SIGNATURE = {0x31a, 0x350}  # WheelButtons, BSM_BlindSpotIndicator (rivian_park_assist_can.dbc)


def angle_harness_present(fingerprint) -> bool:
  """FM Pilot's dual-intercept angle harness: front-object traffic on bus 4 without the park-assist signature."""
  front_object = fingerprint.get(FRONT_OBJECT_BUS, {})
  return len(front_object) > 0 and not (set(front_object) & PARK_ASSIST_SIGNATURE)


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  @staticmethod
  def get_pid_accel_limits(CP, current_speed, cruise_speed, *, faster_takeoffs=False):
    # FM Pilot: the car controller caps at ACCEL_MAX, faster takeoffs too; a higher limit here would wind up the integrator
    if CP.flags & RivianFlags.GEN2:
      return CarInterfaceBase.get_pid_accel_limits(CP, current_speed, cruise_speed, faster_takeoffs=faster_takeoffs)
    return CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX

  @classmethod
  def get_params(cls, candidate, fingerprint, car_fw, alpha_long, is_release, docs, *, vin=VIN_UNKNOWN):
    ret = super().get_params(candidate, fingerprint, car_fw, alpha_long, is_release, docs)
    if not ret.flags & RivianFlags.GEN2 and is_valid_vin(vin) and vin[:4] == WMI.RIVIAN_TRUCK + ModelLine.R1T and vin[9] in 'NPR':
      ret.wheelbase = 3.45
      ret.centerToFront = ret.wheelbase * CAR.RIVIAN_R1.config.specs.centerToFrontRatio
      ret.rotationalInertia = scale_rot_inertia(ret.mass, ret.wheelbase)
      ret.tireStiffnessFront, ret.tireStiffnessRear = scale_tire_stiffness(ret.mass, ret.wheelbase, ret.centerToFront, ret.tireStiffnessFactor)
    return ret

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "rivian"

    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.rivian)]

    # GEN2 (2025+) doesn't have SCCM_WheelTouch on the bus
    if 0x321 not in fingerprint[0]:
      ret.flags |= RivianFlags.GEN2.value

    # FM Pilot: only flags the harness here. The steering mode and torque tune are the driver's settings, applied
    # when the drive starts (openpilot/starpilot/car/rivian/steering_prepare.py); without them this is stock StarPilot.
    if angle_harness_present(fingerprint) and not (ret.flags & RivianFlags.GEN2):
      ret.flags |= RivianFlags.DUAL_INTERCEPT.value

    ret.steerActuatorDelay = 0.15
    ret.steerLimitTimer = 0.4
    CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    ret.steerControlType = structs.CarParams.SteerControlType.torque
    ret.radarUnavailable = not (
      not ret.flags & RivianFlags.GEN2 and 0x1310 not in fingerprint[1] and 0x131A in fingerprint[1] and
      all(fingerprint[1].get(address) == 8 for address in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT))
    )

    # TODO is GEN2 the same?
    ret.alphaLongitudinalAvailable = docs or not (ret.flags & RivianFlags.GEN2)
    if alpha_long and ret.alphaLongitudinalAvailable:
      ret.openpilotLongitudinalControl = True
      ret.safetyConfigs[0].safetyParam |= RivianSafetyFlags.LONG_CONTROL.value

    ret.longitudinalActuatorDelay = 0.35
    ret.stopAccel = 0
    if not (ret.flags & RivianFlags.GEN2):
      # AdventurePilot (interface.py): takes out what the drag feedforward leaves (values.py ACCEL_FF_DRAG). Without it the
      # truck slowed 0.15-0.2 m/s^2 more than asked (route 0000001a, Dec 24); with it AP's drives are within 0.04.
      ret.longitudinalTuning.kiBP = [0.]
      ret.longitudinalTuning.kiV = [0.2]
      # and its stop request: the last output is held through the final creep, with the integral in it
      ret.stopAccel = -0.2

    return ret
