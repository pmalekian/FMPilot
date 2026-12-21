import numpy as np
from opendbc.car import ACCEL_MAX_TAKEOFF, DT_CTRL
from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.rivian.riviancan import (create_lka_steering, create_longitudinal, create_wheel_touch, create_adas_status,
                                          create_angle_steering, create_acm_status)
from opendbc.car.rivian.values import (CarControllerParams, RivianFlags, TORQUE_FILTER_RC, base_gen1, steer_mode_flags,
                                       torque_tune)
from opendbc.car.rivian.toi_controller import TOI_MAX_ANGLE_DEG, ToiController, ToiState
from opendbc.car.vehicle_model import VehicleModel

# FM Pilot angle modes (dual-intercept harness)
FRONT_OBJECT_TX_BUS = 4  # the red panda's CAN0: the same 0x110/0x100 on the front-object network
AOL_ALTERNATIVE_EXPERIENCE = 32
# the rack stopped taking torque on a torque stint without a ToiFlt (EPAS_HandsOnLevel 2 drops ToiActive until the
# request is sent again; AdventurePilot ext_controller.py, 12 of 12 times on 3 trucks): release and re-arm
TOI_DROPOUT_FRAMES = 30


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_torque_last = 0
    self.packer = CANPacker(dbc_names[Bus.pt])

    self.cancel_frames = 0
    self.base_gen1 = base_gen1(CP)
    self.toi_controller = ToiController() if self.base_gen1 else None

    # FM Pilot: torque tune and steering mode (values.py, steering_config.py)
    self.tune = torque_tune(CP)
    self.torque_filter = FirstOrderFilter(0.0, TORQUE_FILTER_RC[1][0], DT_CTRL) if self.tune.filtered else None
    mode_torque_angle, mode_angle = steer_mode_flags(CP)
    self.angle_mode = self.base_gen1 and bool(CP.flags & RivianFlags.DUAL_INTERCEPT) and (mode_torque_angle or mode_angle)
    self.aol = CP.alternativeExperience == AOL_ALTERNATIVE_EXPERIENCE
    self.angle_limited = False
    if self.angle_mode:
      from opendbc.car.rivian.angle_steer import Hands, Handover, RateBudget, TorqueFallback
      # the static vehicle model: CarParams' wheelbase / steer ratio / slip are the panda's (rivian.h)
      self.VM = VehicleModel(CP)
      self.hands = Hands()
      self.handover = Handover()
      self.rate_budget = RateBudget()
      self.fallback = TorqueFallback(CP, self.VM) if mode_angle else None
      self.apply_angle_last = 0.0
      self.toi_seen_active = False
      self.toi_inactive_frames = 0

  def update(self, CC, CS, now_nanos):
    _projection = self.learning_projection_observer
    if _projection is not None:
      _projection.begin(CC.actuators.torque, self.frame)
    actuators = CC.actuators
    can_sends = []

    v_ego_raw = CS.out.vEgoRaw
    steer_scale = self.tune.steer_scale(v_ego_raw)
    limits = self.tune.limits(v_ego_raw)
    new_actuators = actuators.as_builder()

    if self.angle_mode:
      apply_torque, torque_request = self._update_angle_mode(CC, CS, can_sends, steer_scale, limits, new_actuators)
    else:
      if self.base_gen1:
        lat_active = CC.latActive and CS.out.gearShifter == structs.CarState.GearShifter.drive
        torque_request, torque_allowed = self.toi_controller.update(
          lat_active, abs(CS.out.steeringAngleDeg) >= TOI_MAX_ANGLE_DEG,
          CS.toi_fault, CS.toi_active, CS.toi_unavailable,
        )
      else:
        # Preserve current upstream GEN2/unknown-profile behavior verbatim.
        lat_active = torque_request = torque_allowed = CC.latActive
      apply_torque = 0
      if lat_active and torque_allowed:
        new_torque = int(round(self._filtered(CC.actuators.torque * steer_scale, v_ego_raw)))
        if _projection is not None:
          _projection.input(new_torque, limits.STEER_MAX, self.apply_torque_last, CS.out.steeringTorque, limits, limiter='driver')
        apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last,
                                                        CS.out.steeringTorque, limits, limits.STEER_MAX)
      elif self.torque_filter is not None:
        self.torque_filter.x = 0.0  # re-engage from neutral

    # send steering command
    self.apply_torque_last = apply_torque
    can_sends.append(create_lka_steering(self.packer, self.frame, CS.acm_lka_hba_cmd, apply_torque, CC.enabled, torque_request))
    if _projection is not None:
      _projection.emit('rivian.ACM_lkaHbaCmd', apply_torque, torque_request, can_sends[-1])

    if self.frame % 5 == 0 and not (self.CP.flags & RivianFlags.GEN2):
      can_sends.append(create_wheel_touch(self.packer, CS.sccm_wheel_touch, CC.enabled))

    # Longitudinal control
    if self.CP.openpilotLongitudinalControl:
      if self.base_gen1:
        cruise_active = (CC.enabled and not CC.cruiseControl.cancel and CS.out.canValid and CS.out.cruiseState.enabled and not CS.out.accFaulted and
                         not CS.out.brakePressed and CS.out.gearShifter == structs.CarState.GearShifter.drive)
        # Keep the VDM interface engaged through accelerator override with a neutral request.
        long_active = cruise_active and (CC.longActive or CS.out.gasPressed)
        accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, ACCEL_MAX_TAKEOFF)) if long_active and not CS.out.gasPressed else 0.0
      else:
        long_active = CC.enabled
        accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, ACCEL_MAX_TAKEOFF))
      can_sends.append(create_longitudinal(self.packer, self.frame, accel, long_active))
    else:
      interface_status = None
      if CC.cruiseControl.cancel:
        # if there is a noEntry, we need to send a status of "available" before the ACM will accept "unavailable"
        # send "available" right away as the VDM itself takes a few frames to acknowledge
        interface_status = 1 if self.cancel_frames < 5 else 0
        self.cancel_frames += 1
      else:
        self.cancel_frames = 0

      for msg in CS.vdm_adas_status:
        can_sends.append(create_adas_status(self.packer, msg, interface_status, cancel=self.base_gen1 and CC.cruiseControl.cancel))

    new_actuators.torque = apply_torque / steer_scale
    new_actuators.torqueOutputCan = apply_torque

    self.frame += 1
    if _projection is not None:
      _projection.finish(new_actuators.torque)
    return new_actuators, can_sends

  def _filtered(self, desired: float, v_ego_raw: float) -> float:
    """AdventurePilot's extended tune: low-pass the requested torque at low speed (values.py TORQUE_FILTER_RC)."""
    if self.torque_filter is None:
      return desired
    self.torque_filter.update_alpha(float(np.interp(v_ego_raw, *TORQUE_FILTER_RC)))
    return self.torque_filter.update(desired)

  def _panda_lateral_ok(self, CS) -> bool:
    """False when the panda takes lateral away on this frame's CAN, so neither channel asks for it on this frame: a
    0x110 the panda refuses is a counter gap, and the EPAS latches EacErrorCode 7 until the truck sleeps
    (AdventurePilot carcontroller.py, the same fix for the brake). Mirrors rivian.h: without AOL a brake press ends
    controls; with StarPilot's AOL the lateral grant needs drive, the rack's EAC healthy and TOI clear."""
    if CS.out.gearShifter != structs.CarState.GearShifter.drive:
      return False
    if self.aol:
      return (CS.eac_status <= 3 and CS.eac_error == 0 and not CS.toi_fault and not CS.toi_unavailable and
              CS.out.cruiseState.available)
    return not CS.out.brakePressed

  def _update_angle_mode(self, CC, CS, can_sends, steer_scale: int, limits, new_actuators) -> tuple[int, bool]:
    from opendbc.car.rivian.angle_steer import Channel, deliverable_angle, limit_angle
    actuators = CC.actuators
    v_ego_raw = CS.out.vEgoRaw
    lat_active = CC.latActive and self._panda_lateral_ok(CS)
    ho = self.handover

    self.hands.update(CS.out.steeringTorque, CS.wheel_touch, CS.hands_on_level)
    # openpilot's angle (mode 2: its angle controller; mode 1: controlsd's curvature -> angle)
    desired_angle = float(actuators.steeringAngleDeg)
    headroom = self.tune.headroom(v_ego_raw)
    if self.fallback is not None:
      roll = float(CC.orientationNED[0]) if len(CC.orientationNED) == 3 else 0.0
      torque_norm = self.fallback.update(ho.channel == Channel.TORQUE and lat_active, CS.out.vEgo, roll,
                                         float(actuators.curvature), CS.out.steeringAngleDeg, CS.out.steeringPressed, headroom)
    else:
      torque_norm = float(np.clip(actuators.torque, -headroom, headroom))

    ho.update(lat_active, self.hands, CS.out.steeringPressed, CS.eac_status, CS.eac_error, CS.out.steeringAngleDeg,
              CS.out.steeringRateDeg, desired_angle, self.apply_torque_last, torque_norm * steer_scale,
              self.toi_controller.recovering)

    # angle channel
    angle_active = ho.angle_active
    if not angle_active:
      self.rate_budget.reset(CS.out.steeringAngleDeg)
    apply_angle = limit_angle(desired_angle, self.apply_angle_last, v_ego_raw, CS.out.aEgo, CS.out.steeringAngleDeg,
                              angle_active, self.VM, self.rate_budget)
    self.apply_angle_last = apply_angle
    self.rate_budget.push(apply_angle)

    # torque channel (StarPilot's TOI handshake; "prearm" while the torque builds under a held angle)
    ramping_out = ho.channel == Channel.ANGLE and self.apply_torque_last != 0
    torque_wanted = lat_active and (ho.torque_wanted or self.apply_torque_last != 0)
    dropout = self._toi_dropout(CS, ho.channel == Channel.TORQUE and lat_active)
    torque_request, torque_allowed = self.toi_controller.update(
      torque_wanted, abs(CS.out.steeringAngleDeg) >= TOI_MAX_ANGLE_DEG, CS.toi_fault or dropout, CS.toi_active,
      CS.toi_unavailable, prearming=ho.prearming or ramping_out,
    )
    apply_torque = 0
    if torque_wanted and torque_allowed:
      if ramping_out or ho.torque_release(CS.eac_status):
        target = 0
      elif ho.torque_hold(CS.eac_status):
        target = self.apply_torque_last
      else:
        target = int(round(self._filtered(torque_norm * steer_scale, v_ego_raw)))
      apply_torque = apply_driver_steer_torque_limits(target, self.apply_torque_last, CS.out.steeringTorque, limits,
                                                      limits.STEER_MAX)
    elif self.torque_filter is not None:
      self.torque_filter.x = 0.0

    # 0x110 + 0x100 every frame: the harness cuts the stock ACM's, so ours replace them on both networks. FeatureStatus
    # 2 (Hwp) unlocks the external angle, 1 while the torque overlay steers; otherwise it mirrors the stock cruise state.
    if lat_active:
      feature_status = 2 if angle_active else 1
    else:
      feature_status = 1 if CS.out.cruiseState.enabled else 0
    can_sends.append(create_angle_steering(self.packer, self.frame, apply_angle, angle_active, 0))
    can_sends.append(create_acm_status(self.packer, self.frame, feature_status, 0))
    can_sends.append(create_angle_steering(self.packer, self.frame, apply_angle, angle_active, FRONT_OBJECT_TX_BUS))
    can_sends.append(create_acm_status(self.packer, self.frame, feature_status, FRONT_OBJECT_TX_BUS, CS.acm_unknown1_fo))

    # what openpilot's angle saturation check compares (mode 2): the limiter's clip while the angle steers; while the
    # torque overlay steers the angle channel isn't limiting anything, so report openpilot's own angle
    new_actuators.steeringAngleDeg = apply_angle if angle_active else desired_angle
    self.angle_limited = angle_active and abs(desired_angle) > deliverable_angle(v_ego_raw, self.VM)
    return apply_torque, torque_request

  def _toi_dropout(self, CS, torque_stint: bool) -> bool:
    if not torque_stint or self.toi_controller.state != ToiState.TORQUE:
      self.toi_seen_active = False
      self.toi_inactive_frames = 0
      return False
    self.toi_seen_active |= CS.toi_active
    self.toi_inactive_frames = 0 if (CS.toi_active or not self.toi_seen_active) else self.toi_inactive_frames + 1
    if self.toi_inactive_frames >= TOI_DROPOUT_FRAMES:
      self.toi_seen_active = False
      self.toi_inactive_frames = 0
      return True
    return False
