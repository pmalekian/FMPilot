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
from opendbc.car.rivian.standstill_hold import StandstillHold
from opendbc.car.rivian.toi_controller import TOI_MAX_ANGLE_DEG, ToiController, ToiState
from opendbc.car.rivian.torque_guard import TorqueGuard
from opendbc.car.vehicle_model import VehicleModel

# FM Pilot angle modes (dual-intercept harness)
FRONT_OBJECT_TX_BUS = 4  # the red panda's CAN0: the same 0x110/0x100 on the front-object network
AOL_ALTERNATIVE_EXPERIENCE = 32
# the rack stopped taking torque on a torque stint without a ToiFlt (EPAS_HandsOnLevel 2 drops ToiActive until the
# request is sent again; AdventurePilot ext_controller.py, 12 of 12 times on 3 trucks): release and re-arm
TOI_DROPOUT_FRAMES = 30
# Alpha Long: openpilot dropped out with the ACM still in ACC for this long: cancel it. The ACM latches an ACC fault after
# ~270 ms (AdventurePilot); a few frames keep the normal engage race from reading as a dropout
LONG_CANCEL_FRAMES = 5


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
    self.torque_guard = TorqueGuard()
    self.toi_seen_active = False
    self.toi_inactive_frames = 0
    # Alpha Long (AdventurePilot): card says whether openpilot could engage; a hidden cruise press is reported back
    self.openpilot_engageable = True
    self.engage_request_blocked = False
    self.engage_request_prev = False
    self.long_dropout_frames = 0
    self.standstill_hold = StandstillHold(min(float(CP.stopAccel), CarControllerParams.STANDSTILL_HOLD_ACCEL))
    if self.angle_mode:
      from opendbc.car.rivian.angle_steer import Hands, Handover, RateBudget, TorqueFallback
      # the static vehicle model: CarParams' wheelbase / steer ratio / slip are the panda's (rivian.h)
      self.VM = VehicleModel(CP)
      self.hands = Hands()
      self.handover = Handover()
      self.rate_budget = RateBudget()
      self.fallback = TorqueFallback(CP, self.VM) if mode_angle else None
      self.apply_angle_last = 0.0
      self.lat_granted = False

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

    if CS.torque_refused:
      self.apply_torque_last = 0  # the panda zeroed its torque memory: restart from zero
      self.torque_guard.reset()

    if self.angle_mode:
      apply_torque, torque_request = self._update_angle_mode(CC, CS, can_sends, steer_scale, limits, new_actuators)
    else:
      if self.base_gen1:
        lat_active = CC.latActive and CS.out.gearShifter == structs.CarState.GearShifter.drive
        dropout = self._toi_dropout(CS, lat_active)
        # past 90 deg the 2-frame release below keeps torque alive, so StarPilot's full release never has to
        torque_request, torque_allowed = self.toi_controller.update(
          lat_active, False, CS.toi_fault or dropout, CS.toi_active, CS.toi_unavailable,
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
        apply_torque = self._guard_torque(apply_torque, CS, limits)
      elif self.torque_filter is not None:
        self.torque_filter.x = 0.0  # re-engage from neutral

    # send steering command. A high-angle release puts 0 on the wire; the rate limiter's torque freezes with the panda's
    if self.base_gen1 and torque_request and self.torque_guard.blip(CS.out.steeringAngleDeg):
      apply_torque, torque_request = 0, False
    else:
      self.apply_torque_last = apply_torque
      if torque_request:
        self.torque_guard.sent(apply_torque)
      else:
        self.torque_guard.reset()
    # the EPAS rejects a torque request with the lane-keep symbol off and flags ToiFlt (AdventurePilot e5f87cd24), so the
    # symbol goes with the request: steering without cruise (always on lateral) has CC.enabled False
    lka_symbol = CC.enabled or (self.base_gen1 and (CC.latActive or torque_request))
    can_sends.append(create_lka_steering(self.packer, self.frame, CS.acm_lka_hba_cmd, apply_torque, lka_symbol, torque_request))
    if _projection is not None:
      _projection.emit('rivian.ACM_lkaHbaCmd', apply_torque, torque_request, can_sends[-1])

    if self.frame % 5 == 0 and not (self.CP.flags & RivianFlags.GEN2):
      can_sends.append(create_wheel_touch(self.packer, CS.sccm_wheel_touch, lka_symbol))

    # Longitudinal control
    if self.CP.openpilotLongitudinalControl:
      if self.base_gen1:
        cruise_active = (CC.enabled and not CC.cruiseControl.cancel and CS.out.canValid and CS.out.cruiseState.enabled and not CS.out.accFaulted and
                         not CS.out.brakePressed and CS.out.gearShifter == structs.CarState.GearShifter.drive)
        # Keep the VDM interface engaged through accelerator override with a neutral request.
        long_active = cruise_active and (CC.longActive or CS.out.gasPressed)
        long_allowed = long_active and CC.longActive and not CS.out.gasPressed
        accel = self.standstill_hold.update(actuators.accel, actuators.longControlState, CS.out.standstill, CS.out.vEgo, long_allowed)
        if long_allowed:
          accel += float(np.interp(CS.out.vEgo, CarControllerParams.ACCEL_FF_DRAG_BP, CarControllerParams.ACCEL_FF_DRAG_V))
          # AdventurePilot's limit for this truck, StarPilot's faster takeoffs (3.5) included
          accel = float(np.clip(accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
        else:
          accel = 0.0
      else:
        long_active = CC.enabled
        accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, ACCEL_MAX_TAKEOFF))
      can_sends.append(create_longitudinal(self.packer, self.frame, accel, long_active))
      if self.base_gen1:
        self._relay_adas_status(CC, CS, can_sends)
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

    # the limited torque, kept through a high-angle release so the controller doesn't read it as a safety limit
    new_actuators.torque = self.apply_torque_last / steer_scale
    new_actuators.torqueOutputCan = apply_torque

    self.frame += 1
    if _projection is not None:
      _projection.finish(new_actuators.torque)
    return new_actuators, can_sends

  def _guard_torque(self, apply_torque: int, CS, limits) -> int:
    if self.tune.high_angle_cap < 1.0 and abs(CS.out.steeringAngleDeg) > TOI_MAX_ANGLE_DEG:
      cap = int(round(limits.STEER_MAX * self.tune.high_angle_cap))
      apply_torque = max(-cap, min(cap, apply_torque))
    return self.torque_guard.limit(apply_torque)

  def _relay_adas_status(self, CC, CS, can_sends) -> None:
    """Alpha Long: forward the truck's VDM_AdasSts to the ACM ourselves (AdventurePilot carcontroller.py). An ACM left in
    ACC with nothing accepting its long request latches an ACC fault that only clears when the truck sleeps, so cancel it
    when openpilot drops out, and hide a cruise press openpilot would refuse."""
    self.long_dropout_frames = self.long_dropout_frames + 1 if CC.cruiseControl.cancel and CS.out.cruiseState.enabled else 0
    interface_status = None
    if self.long_dropout_frames > LONG_CANCEL_FRAMES:
      # the ACM must see "available" before it accepts "unavailable"
      interface_status = 1 if self.long_dropout_frames <= LONG_CANCEL_FRAMES + 5 else 0

    block_engage = not self.openpilot_engageable and not CS.out.cruiseState.enabled
    if CS.vdm_adas_status:
      # the stalk is also the gear selector: only a stalk-down already in Drive is a cruise press
      engage_request = (any(msg["VDM_UserAdasRequest"] in (3, 4) for msg in CS.vdm_adas_status) and
                        CS.out.gearShifter == structs.CarState.GearShifter.drive)
      if block_engage and engage_request and not self.engage_request_prev:
        self.engage_request_blocked = True
      self.engage_request_prev = engage_request
    for msg in CS.vdm_adas_status:
      can_sends.append(create_adas_status(self.packer, msg, interface_status, cancel=interface_status == 1, block_engage=block_engage))

  def _filtered(self, desired: float, v_ego_raw: float) -> float:
    """AdventurePilot's extended tune: low-pass the requested torque at low speed (values.py TORQUE_FILTER_RC)."""
    if self.torque_filter is None:
      return desired
    self.torque_filter.update_alpha(float(np.interp(v_ego_raw, *TORQUE_FILTER_RC)))
    return self.torque_filter.update(desired)

  @property
  def aol(self) -> bool:
    # read live: card adds the AOL experience to CarParams after it has built this controller
    return self.CP.alternativeExperience == AOL_ALTERNATIVE_EXPERIENCE

  def _panda_lateral_ok(self, CS) -> bool:
    """False when the panda takes lateral away on this frame's CAN, so neither channel asks for it on this frame: a
    0x110 the panda refuses is a counter gap, and the EPAS latches EacErrorCode 7 until the truck sleeps
    (AdventurePilot carcontroller.py, the same fix for the brake). Mirrors rivian.h: without AOL a brake press or a
    cruise cancel ends controls; with StarPilot's AOL the lateral grant needs drive, no latched EAC fault and TOI clear
    (an EAC error only stops the angle: Handover moves to torque)."""
    if CS.out.gearShifter != structs.CarState.GearShifter.drive:
      return False
    if self.aol:
      return (CS.eac_status <= 3 and not CS.toi_fault and not CS.toi_unavailable and
              CS.out.cruiseState.available)
    # the panda ends controls when the ACM leaves ACC (a stalk cancel) too
    return not CS.out.brakePressed and CS.out.cruiseState.enabled

  def _update_angle_mode(self, CC, CS, can_sends, steer_scale: int, limits, new_actuators) -> tuple[int, bool]:
    from opendbc.car.rivian.angle_steer import Channel, deliverable_angle, limit_angle
    actuators = CC.actuators
    v_ego_raw = CS.out.vEgoRaw
    # One inactive 0x110 after lateral goes on, before the first active one. Without permission the panda restarts its rate
    # limit from its newest wheel angle (lateral.h), ahead of the one we have; an inactive frame it accepts with permission
    # sets it to ours. On a moving wheel the first active frame was refused without it, and the EPAS latched the gap.
    lat_granted = CC.latActive and self._panda_lateral_ok(CS)
    lat_active = lat_granted and self.lat_granted
    self.lat_granted = lat_granted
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
              CS.out.steeringRateDeg, desired_angle, self.toi_controller.recovering,
              abs(CS.out.steeringAngleDeg) < deliverable_angle(v_ego_raw, self.VM))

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
    # hand-back (TO_ANGLE): the request goes off at once, the rack won't take the angle while it is on
    torque_wanted = lat_active and (ho.torque_wanted or ramping_out)
    dropout = self._toi_dropout(CS, ho.channel == Channel.TORQUE and lat_active)
    torque_request, torque_allowed = self.toi_controller.update(
      torque_wanted, False, CS.toi_fault or dropout, CS.toi_active,
      CS.toi_unavailable, prearming=ho.prearming or ramping_out,
    )
    apply_torque = 0
    if torque_wanted and torque_allowed:
      if ramping_out:
        target = 0
      else:
        target = int(round(self._filtered(torque_norm * steer_scale, v_ego_raw)))
      apply_torque = apply_driver_steer_torque_limits(target, self.apply_torque_last, CS.out.steeringTorque, limits,
                                                      limits.STEER_MAX)
      apply_torque = self._guard_torque(apply_torque, CS, limits)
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

    # what openpilot's angle saturation checks compare (mode 2: latcontrol_angle.py; mode 1: AngleSaturation in controlsd):
    # the limiter's clip while the angle steers; while the torque overlay steers the angle channel isn't limiting anything,
    # so report openpilot's own angle
    new_actuators.steeringAngleDeg = apply_angle if angle_active else desired_angle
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
