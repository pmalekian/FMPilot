from opendbc.car import get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.rivian.carcontroller import CarController
from opendbc.car.rivian.carstate import CarState
from opendbc.car.rivian.radar_interface import RadarInterface
from opendbc.car.rivian.values import RivianFlags, RivianSafetyFlags
from opendbc.sunnypilot.car.rivian.values import RivianFlagsSP


# FM Pilot (fm-evp-lead, from fm-dev-sync-a): the dual-intercept harness's external red panda carries the front-object
# network on its CAN0/CAN2 (global buses 4/6) and park-assist on its tap (bus 5). Wired the other way round park-assist
# shows on bus 4, and the comma can't replace front-object frames, so no angle.
FRONT_OBJECT_BUS = 4
PARK_ASSIST_SIGNATURE = {0x31a, 0x350}  # WheelButtons, BSM_BlindSpotIndicator (rivian_park_assist_can.dbc)


def angle_harness_present(fingerprint) -> bool:
  front_object = fingerprint.get(FRONT_OBJECT_BUS, {})
  return len(front_object) > 0 and not (set(front_object) & PARK_ASSIST_SIGNATURE)


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  # the EPAS and VDM fault on a stale or skipped control message, re-send frames the panda blocked
  RESEND_BLOCKED = True

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "rivian"

    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.rivian)]

    # GEN2 (2025+) doesn't have SCCM_WheelTouch on the bus
    if 0x321 not in fingerprint[0]:
      ret.flags |= RivianFlags.GEN2.value

    # FM Pilot (fm-evp-lead): FM's dual-intercept harness steers on angle without xnor's box: the red panda (second
    # config) sends the matching 0x110/0x100 copies on the front-object network
    if angle_harness_present(fingerprint):
      ret.flags |= RivianFlags.ANGLE_HARNESS.value
      ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.rivian),
                           get_safety_config(structs.CarParams.SafetyModel.rivian, RivianSafetyFlags.SECONDARY_TX.value)]

    # no angle upgrade installed
    if 0x1310 not in fingerprint[1] and not (ret.flags & RivianFlags.ANGLE_HARNESS):
      ret.dashcamOnly = True

    ret.steerActuatorDelay = 0.1
    ret.steerAtStandstill = True
    ret.steerLimitTimer = 0.8  # 0.4 flagged normal low-speed turn-in lag as steerSaturated
    CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    # torque is the primary channel, the angle command comes in via actuators.steeringAngleDeg
    ret.steerControlType = structs.CarParams.SteerControlType.torque
    ret.radarUnavailable = True

    # TODO is GEN2 the same?
    ret.alphaLongitudinalAvailable = docs or not (ret.flags & RivianFlags.GEN2)
    if alpha_long and ret.alphaLongitudinalAvailable:
      ret.openpilotLongitudinalControl = True
      ret.safetyConfigs[0].safetyParam |= RivianSafetyFlags.LONG_CONTROL.value

    ret.longitudinalActuatorDelay = 0.25
    ret.stopAccel = -0.2
    ret.longitudinalTuning.kiBP = [0.]
    ret.longitudinalTuning.kiV = [0.2]

    return ret

  @staticmethod
  def _get_params_sp(stock_cp: structs.CarParams, ret: structs.CarParamsSP, candidate, fingerprint: dict[int, dict[int, int]],
                     car_fw: list[structs.CarParams.CarFw], alpha_long: bool, is_release_sp: bool, docs: bool) -> structs.CarParamsSP:
    if 0x131a in fingerprint[1]:
      ret.flags |= RivianFlagsSP.LONGITUDINAL_HARNESS_UPGRADE.value
      stock_cp.radarUnavailable = False
      stock_cp.alphaLongitudinalAvailable = True

    if alpha_long and stock_cp.alphaLongitudinalAvailable:
      stock_cp.openpilotLongitudinalControl = True
      stock_cp.safetyConfigs[0].safetyParam |= RivianSafetyFlags.LONG_CONTROL.value

    return ret
