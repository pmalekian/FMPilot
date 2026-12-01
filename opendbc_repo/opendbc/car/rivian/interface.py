from opendbc.car import get_safety_config, scale_rot_inertia_per_mass, scale_tire_stiffness_per_mass, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.rivian.carcontroller import CarController
from opendbc.car.rivian.carstate import CarState
from opendbc.car.rivian.radar_interface import RadarInterface
from opendbc.car.rivian.values import CAR, R1T_WHEELBASE, RivianFlags, RivianSafetyFlags, is_r1t
from opendbc.sunnypilot.car.rivian.values import RivianFlagsSP

# FM Pilot angle steering (fm-dev-sync-a): the dual-intercept harness's external red panda carries the front-object
# network on its CAN0/CAN2 (global buses 4/6) and park-assist on its tap (bus 5). Wired the other way round (as the
# harness diagram image has it) park-assist shows on bus 4, and the comma can't replace front-object frames, so no angle.
FRONT_OBJECT_BUS = 4
PARK_ASSIST_SIGNATURE = {0x31a, 0x350}  # WheelButtons, BSM_BlindSpotIndicator (rivian_park_assist_can.dbc)


def angle_harness_present(fingerprint) -> bool:
  front_object = fingerprint.get(FRONT_OBJECT_BUS, {})
  return len(front_object) > 0 and not (set(front_object) & PARK_ASSIST_SIGNATURE)


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "rivian"

    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.rivian)]

    # GEN2 (2025+) doesn't have SCCM_WheelTouch on the bus
    if 0x321 not in fingerprint[0]:
      ret.flags |= RivianFlags.GEN2.value

    ret.steerActuatorDelay = 0.15
    ret.steerLimitTimer = 0.8  # FM Pilot: 0.4 flagged normal turn-in lag as steerSaturated; EVPilot 9214103e (Gerry / gerrylum, MIT)
    CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    ret.steerControlType = structs.CarParams.SteerControlType.torque
    ret.radarUnavailable = True

    # FM Pilot angle steering: torque stays the control type (as on AdventurePilot dev-a): the car code derives the angle
    # from the requested curvature and uses cooperative torque for driver overrides and as the fallback. The internal
    # panda gets the angle checks, the red panda (second config) may send only the matching 0x110/0x100 copies.
    # "Enable angle steering" off removes all of it again (sunnypilot interfaces, before the car code is built).
    if angle_harness_present(fingerprint):
      ret.flags |= RivianFlags.ANGLE_HARNESS.value
      ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.rivian, RivianSafetyFlags.ANGLE_CONTROL.value),
                           get_safety_config(structs.CarParams.SafetyModel.rivian, RivianSafetyFlags.SECONDARY_TX.value)]
      # the angle channel can hold the wheel at a standstill; lateral is limited to Drive in the car code
      ret.steerAtStandstill = True

    # TODO: pending finding/handling missing set speed
    ret.alphaLongitudinalAvailable = False
    # openpilot longitudinal is turned on in _get_params_sp, and only when the longitudinal harness (0x131a) is present

    # Measured command->aEgo lag = 0.26-0.38 s (xcorr across routes c17ea97d 0000000b/00000002, corr 0.98;
    # tools plant_tracking.py). 0.2 was UNDER the plant delay, so the planner under-anticipated the VDM ->
    # commands land ~0.1 s late, which reads as "slow to react" on lead-brake and sluggish on resume. Set to
    # 0.3 to match the measured lag so the command leads the plant correctly. Drop toward 0.25 if it overshoots.
    ret.longitudinalActuatorDelay = 0.3
    # vEgoStopping is NOT settable any more: commaai df1663c58d ("the one true car.capnp") moved it into
    # the deprecated block, so assigning it raises at car init (capnp "struct has no such member"). AP had
    # it at 0.25 vs the old 0.5 default; the stop transition is upstream's now. If the truck starts easing
    # off the brake too early on a stop, that is where it went.
    ret.stopAccel = -0.2
    # kp intentionally left at default (0): a proportional term on (a_target - aEgo) amplifies the noisy
    # low-speed aEgo (d/dt of wheel-speed vEgo) into a ~12 Hz command dither ("stutter"), and it only
    # marginally corrected the VDM's decel bias anyway. That bias is now cancelled deterministically by a
    # speed-scheduled feedforward at the actuator (see CarControllerParams.ACCEL_FF_DRAG_* / carcontroller).
    # ki=0.2 still cleans up any steady-state residual, noise-free.
    ret.longitudinalTuning.kiBP = [0.]
    ret.longitudinalTuning.kiV = [0.2]

    return ret

  @staticmethod
  def _get_params_sp(stock_cp: structs.CarParams, ret: structs.CarParamsSP, candidate, fingerprint: dict[int, dict[int, int]],
                     car_fw: list[structs.CarParams.CarFw], alpha_long: bool, is_release_sp: bool, docs: bool) -> structs.CarParamsSP:
    # The VIN is only known here, after get_params. Set the R1T's own wheelbase and everything derived from it
    # the way get_params does. The panda and get_safety_CP never see a VIN, so they stay on 3.08 m together.
    if is_r1t(stock_cp.carVin):
      stock_cp.wheelbase = R1T_WHEELBASE
      stock_cp.centerToFront = stock_cp.wheelbase * CAR.RIVIAN_R1.config.specs.centerToFrontRatio
      stock_cp.rotationalInertiaPerMass = scale_rot_inertia_per_mass(stock_cp.wheelbase)
      stock_cp.tireStiffnessFrontPerMass, stock_cp.tireStiffnessRearPerMass = scale_tire_stiffness_per_mass(stock_cp.wheelbase,
                                                                                     stock_cp.centerToFront,
                                                                                     stock_cp.tireStiffnessFactor)

    if 0x131a in fingerprint[1]:
      ret.flags |= RivianFlagsSP.LONGITUDINAL_HARNESS_UPGRADE.value
      stock_cp.radarUnavailable = False
      stock_cp.alphaLongitudinalAvailable = True

    if alpha_long and stock_cp.alphaLongitudinalAvailable:
      stock_cp.openpilotLongitudinalControl = True
      stock_cp.safetyConfigs[0].safetyParam |= RivianSafetyFlags.LONG_CONTROL.value

    return ret
