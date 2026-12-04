import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import apply_driver_steer_torque_limits, common_fault_avoidance
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.rivian.angle_toggle import AngleSteerToggle
from opendbc.car.rivian.ext_controller import ExternalController, get_safety_CP  # noqa: F401
from opendbc.car.rivian.riviancan import (create_acm_status, create_angle_steering, create_lka_steering, create_longitudinal,
                                          create_wheel_touch, create_adas_status)
from opendbc.car.rivian.torque_rt import TorqueRtLimiter
from opendbc.car.rivian.values import CarControllerParams, RivianFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

from opendbc.sunnypilot.car.rivian.mads import MadsCarController
from opendbc.sunnypilot.car.rivian.values import RivianFlagsSP, high_torque_cap

GearShifter = structs.CarState.GearShifter

MAX_ANGLE_DEG = 90
MAX_ANGLE_FRAMES = 89
BLIP_FRAMES = 2
# Right turns require more torque to achieve equivalent lateral acceleration (measured asymmetry on R1T/R1S 2023)
# Above this wheel angle the rack is saturated >75% of the time (route data); cap output so the
# controller can recover from saturation faster when geometry eases
HIGH_ANGLE_THRESHOLD_DEG = 90
HIGH_ANGLE_CAP_FRAC = 0.95

# A latched EPAS ToiFlt does not time out: the EPAS ignored torque for 59 s and 75 s on route
# 2bba20cd6136cc27/0000007a--9d80d483b8 while openpilot showed engaged. It clears ~20 ms after any frame with the
# TOI request low (5 of 5 times on that route), so release the request for a blip once it has latched. Not while the
# panda is still refusing torque frames: the EPAS loses 0x120 again and the fault comes straight back.
TOI_CLEAR_LATCH_FRAMES = 3       # ToiFlt seen this many frames in a row before releasing
TOI_CLEAR_QUIET_FRAMES = 5       # and no panda refusal for this many frames
TOI_CLEAR_RETRY_FRAMES = 50      # at most one release every 0.5 s while it stays latched
# A release is itself a blip. Two blips inside one 250 ms panda interval leave its real-time reference older than
# TorqueRtLimiter allows for, and the resume is refused, so keep every release at least this far from any other blip.
TOI_CLEAR_BLIP_GAP_FRAMES = 30
# The EPAS can also stop taking torque with no ToiFlt: when the driver overpowers it (EPAS_HandsOnLevel 2) it drops
# ToiActive and ignores torque until the request is released and sent again (231 s on route
# 2bba20cd6136cc27/000000ea--8e6d69adcc), so the same release re-arms it.
TOI_DROPOUT_FRAMES = 30          # rack not taking torque this long, after it had taken it on this torque stint
TOI_START_FRAMES = 150           # the EPAS takes up to 1.1 s to start after a fresh request (route data): wait longer
TOI_DROPOUT_WARN_FRAMES = 70     # still not taking torque this long after the release point: warn the driver
# Keep the warning up after it turns lateral off, which would otherwise clear it on the next frame.
# Route 4440a486580ed7c6/00000038, 20 ms.
TOI_DROPOUT_WARN_HOLD_FRAMES = 300
# FM Pilot angle steering (fm-dev-sync-a): the matching angle/status copies go to the primary-actuator network (bus 0,
# internal panda) and the front-object network (bus 4, the red panda); the EPAS takes external angle only with both
ANGLE_TX_BUSES = (0, 4)
# the stock ACM drops EacEnabled about 30 ms before ACM_FeatureStatus leaves 2 (Highway+, Frankie's Nov drive)
HWP_STATUS_HOLD_FRAMES = 3
# "Always-Torque Below Speed": leave torque only this far above the setting (AdventurePilot dev-a)
LOW_SPEED_TORQUE_HYST_MS = 3 * CV.MPH_TO_MS
# MADS modes in which the panda revokes lateral on a brake press (mads.h, MADS_DISENGAGE_REASON_BRAKE)
BRAKE_DROPS_LATERAL = ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE | ALTERNATIVE_EXPERIENCE.MADS_PAUSE_LATERAL_ON_BRAKE

# The stock ACM answers an ACC stalk press within ~30 ms when it takes it. If it hasn't after this long, it declined.
ACM_ENGAGE_TIMEOUT_FRAMES = 50  # 0.5 s
# The stock ACM refuses ACC below this speed unless it has a lead
ACM_MIN_ENGAGE_SPEED = 20 * CV.MPH_TO_MS


class CarController(CarControllerBase, MadsCarController):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    MadsCarController.__init__(self)
    self.apply_torque_last = 0
    self.packer = CANPacker(dbc_names[Bus.pt])
    # set by card: False while selfdrived has a NO_ENTRY event (openpilot would refuse to engage)
    self.openpilot_engageable = True
    # set here when a driver ACC engage request was hidden from the ACM; card reads and clears it
    self.engage_request_blocked = False
    self.engage_request_prev = False
    # set here when the ACM declined a driver ACC engage press that openpilot passed on; card reads and clears it.
    # 'notReady': the ACM was not ready (ACM_FaultSupervisorState != 0), 'lowSpeed': below its minimum speed, no lead
    self.engage_request_refused = None
    self.engage_press_frames = 0
    self.engage_press_not_ready = False
    self.engage_press_low_speed = False
    self.angle_limit_counter = 0
    self.cancel_frames = 0
    self.rt_limiter = TorqueRtLimiter()  # keeps torque requests inside the panda's real-time check
    # releasing the TOI request to clear a latched EPAS ToiFlt
    self.toi_fault_frames = 0
    self.frames_since_refusal = TOI_CLEAR_QUIET_FRAMES
    self.toi_clear_frames = 0    # release frames still to send
    self.toi_clear_cooldown = 0
    # re-arming an EPAS that stopped taking torque without a ToiFlt
    self.toi_act_sent = False    # the TOI request as sent last frame
    self.toi_seen_active = False  # the EPAS has taken torque since lateral came on
    self.toi_inactive_frames = 0
    self.toi_dropout_warn = False  # releases have not brought it back: carstate reports a steering fault
    self.toi_dropout_warn_hold = 0
    # FM Pilot "Max Torque": above 385 this drive (set once at onroad start, the same value the panda enforces), the
    # higher low-speed cap, the faster ramp below 25 mph and the full cap past 90 degrees all apply. At 385 every line
    # below behaves exactly as AP's.
    self.high_torque = bool(CP_SP.flags & RivianFlagsSP.HIGH_TORQUE_PANDA)
    self.high_torque_lookup = CarControllerParams.steer_max_lookup_high(high_torque_cap(CP_SP.safetyParam))
    self.fm_steer_cap = 0
    self.fm_max_torque = self.high_torque_lookup[1][0] if self.high_torque else CarControllerParams.STEER_MAX
    self.fast_ramp_params = type("FastRampParams", (CarControllerParams,), {"STEER_DELTA_UP": CarControllerParams.STEER_DELTA_UP_FAST})

    # FM Pilot angle steering (fm-dev-sync-a): only with the dual-intercept harness detected and "Enable angle steering"
    # on (see interface.py and sunnypilot's interfaces); otherwise everything below the torque path is unused.
    # From AdventurePilot dev-a-src (3a3e151f, AdventurePilotDev, MIT).
    self.angle_harness = bool(CP.flags & RivianFlags.ANGLE_HARNESS)
    self.erc = ExternalController(CP)
    self.erc.high_torque = self.high_torque
    self.erc.high_torque_lookup = self.high_torque_lookup
    self.hwp_hold = 0
    # lazy openpilot import: opendbc must stay importable on its own (safety tests). None outside a device.
    self._params = None
    if self.angle_harness:
      try:
        from openpilot.common.params import Params
        self._params = Params()
      except Exception:
        self._params = None
    self._angle_toggle = AngleSteerToggle()
    self._angle_req_last = False
    self._angle_tap = False
    self._angle_eff_last = False
    self._angle_phase_last = 0
    self._angle_sat_last = None  # first frame always writes, so a stale value from an earlier boot can't stick
    self._angle_min_speed_ms = 0.0
    self._low_speed_torque = False
    if self._params is not None:
      self._angle_min_speed_ms = int(self._params.get("RivianAngleSteerMinSpeed", return_default=True)) * CV.MPH_TO_MS

  def update_live_params(self, roll, angle_offset_deg):
    """card: vehicleParameters, for the angle the car code works out from curvature"""
    self.erc.roll = roll
    self.erc.angle_offset_deg = angle_offset_deg

  def _update_toi_dropout(self, CS) -> bool:
    """True once the EPAS has not been taking the torque we request for long enough to release the request."""
    rack_active = getattr(CS, "toi_active", True)
    self.toi_seen_active = self.toi_seen_active or rack_active
    if rack_active:
      self.toi_inactive_frames = 0
    elif self.toi_act_sent:
      # counts only frames that followed a sent request; our own release frames hold the count
      self.toi_inactive_frames += 1
    limit = TOI_DROPOUT_FRAMES if self.toi_seen_active else TOI_START_FRAMES
    if self.toi_inactive_frames >= limit + TOI_DROPOUT_WARN_FRAMES:
      self.toi_dropout_warn_hold = TOI_DROPOUT_WARN_HOLD_FRAMES
    elif rack_active:
      self.toi_dropout_warn_hold = 0
    self._count_down_toi_dropout_warn()
    return self.toi_inactive_frames >= limit

  def _count_down_toi_dropout_warn(self):
    # the warning outlives the lateral stint it was raised in, and clears early only once the EPAS takes torque again
    self.toi_dropout_warn = self.toi_dropout_warn_hold > 0
    self.toi_dropout_warn_hold = max(self.toi_dropout_warn_hold - 1, 0)

  def _toi_clear_release(self, CS, lka_act_toi: bool) -> bool:
    """True on the frames where the TOI request must be released to clear a latched EPAS ToiFlt, or to re-arm an EPAS
    that stopped taking torque without one. The release goes out as a blip (torque 0, request low), which the panda
    accepts at any time as a matching steer request."""
    if not self.mads.lat_active:
      self.toi_fault_frames = 0
      self.toi_clear_frames = 0
      self.toi_clear_cooldown = 0
      self.toi_seen_active = False
      self.toi_inactive_frames = 0
      self._count_down_toi_dropout_warn()
      return False
    self.toi_fault_frames = self.toi_fault_frames + 1 if getattr(CS, "toi_fault", False) else 0
    self.toi_clear_cooldown = max(self.toi_clear_cooldown - 1, 0)
    dropout = self._update_toi_dropout(CS)
    if (self.toi_clear_frames == 0 and self.toi_clear_cooldown == 0 and (self.toi_fault_frames >= TOI_CLEAR_LATCH_FRAMES or dropout) and
        self.frames_since_refusal >= TOI_CLEAR_QUIET_FRAMES and lka_act_toi and
        self.rt_limiter.frames_since_blip >= TOI_CLEAR_BLIP_GAP_FRAMES):
      self.toi_clear_frames = BLIP_FRAMES
      self.toi_clear_cooldown = TOI_CLEAR_RETRY_FRAMES
      # the release also serves the high-angle blip, so restart that count: the next one is a full interval away
      self.angle_limit_counter = 0
    if self.toi_clear_frames > 0:
      self.toi_clear_frames -= 1
      return True
    return False

  def _update_angle_steering(self, CC, CS, can_sends):
    """FM Pilot angle steering: AdventurePilot dev-a's ExternalController steers on angle and hands over to cooperative
    torque for the driver; sends ACM_lkaHbaCmd and the angle/status copies. Returns (torque sent, steer_max)."""
    # lateral only in Drive (the angle channel can hold the wheel at a standstill: not while parking in R/P/N), and off on
    # this frame's brake press when MADS drops lateral on the brake: the panda revokes it straight off the bus and would
    # refuse the next 0x110 frames, and missing 0x110 frames fault the EPAS (AdventurePilot dev-a 8787f12ae)
    lat_active = self.mads.lat_active and CS.out.gearShifter == GearShifter.drive
    # the panda keeps lateral through a brake press only with MADS on and its steering mode "remain active"
    brake_keeps_lateral = bool(self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.ENABLE_MADS) and \
                          not (self.CP.alternativeExperience & BRAKE_DROPS_LATERAL)
    if lat_active and CS.out.brakePressed and not brake_keeps_lateral:
      lat_active = False
    if lat_active != self.mads.lat_active:
      self.mads = self.mads._replace(lat_active=lat_active)

    steer_max = round(float(np.interp(CS.out.vEgoRaw, CarControllerParams.STEER_MAX_LOOKUP[0],
                                      CarControllerParams.STEER_MAX_LOOKUP[1])))
    steer_cap = steer_max
    if self.high_torque:
      steer_cap = max(steer_max, round(float(np.interp(CS.out.vEgoRaw, *self.high_torque_lookup))))
    high_angle_cap = abs(CS.out.steeringAngleDeg) > HIGH_ANGLE_THRESHOLD_DEG and not self.high_torque
    self.fm_steer_cap = int(round(steer_cap * HIGH_ANGLE_CAP_FRAC)) if high_angle_cap else steer_cap

    # FM Pilot Smooth Return to Angle, Push Into the Turn Stays on Angle, Curb Guard (live toggles, polled once a second)
    if self._params is not None and self.frame % 100 == 0:
      self.erc.smooth_return = self._params.get_bool("FM_AngleSmoothReturn")
      self.erc.push_into_turn = self._params.get_bool("FM_AnglePushIntoTurn")
      self.erc.curb_guard = self._params.get_bool("FM_AngleCurbGuard")
      self.erc.smooth_turn_in = self._params.get_bool("FM_AngleSmoothTurnIn")
      self.erc.smooth_steps = self._params.get_bool("FM_AngleSmoothSteps")

    # the driver's angle/torque toggle and "Always-Torque Below Speed" (params polled, as on dev-a)
    master_on = True
    if self._params is not None and self.frame % 10 == 0:
      req = self._params.get_bool("RivianForceTorqueSteerReq")
      if req != self._angle_req_last:
        self._angle_tap = True  # a tap flips the request; taken as a one-frame edge below
      self._angle_req_last = req
    if self._angle_min_speed_ms > 0.0:
      if CS.out.vEgo < self._angle_min_speed_ms:
        self._low_speed_torque = True
      elif CS.out.vEgo > self._angle_min_speed_ms + LOW_SPEED_TORQUE_HYST_MS:
        self._low_speed_torque = False
    else:
      self._low_speed_torque = False
    self.erc.low_speed_force = self._low_speed_torque
    tap = self._angle_tap and not self._low_speed_torque
    self._angle_tap = False
    self.erc.force_torque = self._angle_toggle.update(tap, self.erc.hands_on, self.erc.torque_active, lat_active, master_on)
    if self._params is not None:
      effective_force_torque = self.erc.force_torque or self._low_speed_torque
      if effective_force_torque != self._angle_eff_last:
        self._params.put_bool("RivianForceTorqueSteer", effective_force_torque)
        self._angle_eff_last = effective_force_torque
      phase = int(self._angle_toggle.phase)
      if phase != self._angle_phase_last:
        self._params.put("RivianAngleSteerPhase", phase)
        self._angle_phase_last = phase

    if getattr(CS, "torque_tx_refused", False):
      self.erc.notify_torque_refused()
    self.erc.update(CS, lat_active, CC.actuators)
    apply_torque = self.erc.torque_cmd
    # the EPAS is ignoring our torque and releasing the request has not brought it back: carstate reports it next frame
    CS.toi_dropout_warn = self.erc.toi_dropout_warn
    self.apply_torque_last = apply_torque
    self.toi_act_sent = self.erc.toi_act_cmd
    can_sends.append(create_lka_steering(self.packer, self.frame, CS.acm_lka_hba_cmd, apply_torque, CC.enabled, CC.latActive,
                                         self.mads, self.erc.toi_act_cmd))

    # 0x110 and 0x100 replace the stock ACM's on both networks (the harness cuts them), every frame, identical on both
    # buses. 0x100 carries the stock ACM's own fields, with ACM_FeatureStatus 2 while the angle channel steers and for
    # a few frames after, as the stock ACM drops EacEnabled before FeatureStatus.
    if self.erc.angle_active:
      self.hwp_hold = HWP_STATUS_HOLD_FRAMES
    # The angle command is identical on both networks. ACM_Status starts from the stock ACM's own copy on each network:
    # they differ (ACM_Unkown1, route 0000010e--df3403a37f), so each network keeps what the ACM puts there; the
    # front-object copy falls back to the primary one when it isn't fresh. FeatureStatus is set the same on both.
    no_status = {"ACM_FeatureStatus": 0, "ACM_FaultStatus": 0, "ACM_FaultSupervisorState": 0, "ACM_Unkown1": 0}
    stock_status = CS.acm_status or no_status
    stock_status_fo = getattr(CS, "acm_status_fo", None) or stock_status
    feature_status = 2 if (self.erc.angle_active or self.hwp_hold > 0) else int(stock_status["ACM_FeatureStatus"])
    if not self.erc.angle_active and self.hwp_hold > 0:
      self.hwp_hold -= 1
    for bus in ANGLE_TX_BUSES:
      can_sends.append(create_angle_steering(self.packer, self.frame, self.erc.apply_angle_last, self.erc.angle_active, bus))
      can_sends.append(create_acm_status(self.packer, self.frame, stock_status if bus == 0 else stock_status_fo, feature_status, bus))

    # the angle channel can't reach the commanded angle: selfdrived shows the stock take-control alert
    if self._params is not None and self.erc.angle_saturated != self._angle_sat_last:
      self._params.put_bool("RivianAngleSaturated", self.erc.angle_saturated)
      self._angle_sat_last = self.erc.angle_saturated

    return apply_torque, steer_max

  def update(self, CC, CC_SP, CS, now_nanos):
    MadsCarController.update_mads(self, CC, CC_SP, CS)
    actuators = CC.actuators
    can_sends = []

    if self.angle_harness:
      apply_torque, steer_max = self._update_angle_steering(CC, CS, can_sends)
    else:
      if getattr(CS, "torque_tx_refused", False):
        # the panda refused a torque frame: it has zeroed its torque memory, so restart from zero
        self.apply_torque_last = 0
        self.rt_limiter.refused()
        self.frames_since_refusal = 0
      else:
        self.frames_since_refusal = min(self.frames_since_refusal + 1, TOI_CLEAR_QUIET_FRAMES)

      apply_torque = 0
      steer_max = round(float(np.interp(CS.out.vEgoRaw, CarControllerParams.STEER_MAX_LOOKUP[0],
                                        CarControllerParams.STEER_MAX_LOOKUP[1])))
      # steer_max scales openpilot's request (1.0 = AP's curve). steer_cap is the most that may be sent: the same curve, or
      # FM Pilot's higher low-speed curve with Max Torque above 385. openpilot only asks past 1.0 then (its torque
      # controller's Headroom); otherwise the result is the same as with steer_cap = steer_max.
      steer_cap = steer_max
      if self.high_torque:
        steer_cap = max(steer_max, round(float(np.interp(CS.out.vEgoRaw, *self.high_torque_lookup))))
      # FM Pilot Top Readout: card logs the cap alongside this frame's actuator output.
      high_angle_cap = abs(CS.out.steeringAngleDeg) > HIGH_ANGLE_THRESHOLD_DEG and not self.high_torque
      self.fm_steer_cap = int(round(steer_cap * HIGH_ANGLE_CAP_FRAC)) if high_angle_cap else steer_cap
      if self.mads.lat_active:
        new_torque = int(round(CC.actuators.torque * steer_max))
        limits = CarControllerParams
        if self.high_torque and CS.out.vEgoRaw < CarControllerParams.FAST_RAMP_MAX_SPEED:
          limits = self.fast_ramp_params
        apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last,
                                                        CS.out.steeringTorque, limits, steer_cap)
        if abs(CS.out.steeringAngleDeg) > HIGH_ANGLE_THRESHOLD_DEG and not self.high_torque:
          cap = int(round(steer_cap * HIGH_ANGLE_CAP_FRAC))
          apply_torque = max(-cap, min(cap, apply_torque))
        apply_torque = self.rt_limiter.limit(apply_torque)
      else:
        self.rt_limiter.reset()

      self.angle_limit_counter, lka_act_toi = common_fault_avoidance(
        abs(CS.out.steeringAngleDeg) >= MAX_ANGLE_DEG,
        self.mads.lat_active,
        self.angle_limit_counter,
        MAX_ANGLE_FRAMES,
        BLIP_FRAMES,
      )
      if self._toi_clear_release(CS, lka_act_toi):
        lka_act_toi = False
      self.toi_act_sent = lka_act_toi
      # the EPAS is ignoring our torque and releasing the request has not brought it back: carstate reports it next frame
      CS.toi_dropout_warn = self.toi_dropout_warn

      blip = self.mads.lat_active and not lka_act_toi
      send_torque = 0 if blip else apply_torque
      if not blip:
        self.apply_torque_last = apply_torque
        if self.mads.lat_active:
          self.rt_limiter.sent(apply_torque)
      else:
        self.rt_limiter.blip()

      can_sends.append(create_lka_steering(self.packer, self.frame, CS.acm_lka_hba_cmd, send_torque, CC.enabled, CC.latActive, self.mads, lka_act_toi))

    if self.frame % 5 == 0 and not (self.CP.flags & RivianFlags.GEN2):
      can_sends.append(create_wheel_touch(self.packer, CS.sccm_wheel_touch, self.mads.lat_active))

    # Stock ACC cancel: openpilot declined (noEntry) or dropped (soft/immediate disable) an engagement while the ACM is
    # in ACC. Tell the ACM the driver cancelled so it exits ACC cleanly; under openpilot long it would otherwise sit in
    # ACC with nothing accepting its long request and latch an ACC fault. The ACM needs to see "available" before it
    # will accept "unavailable"; send "available" right away as the VDM itself takes a few frames to acknowledge.
    interface_status = None
    if CC.cruiseControl.cancel:
      interface_status = 1 if self.cancel_frames < 5 else 0
      self.cancel_frames += 1
    else:
      self.cancel_frames = 0

    # Longitudinal control
    if self.CP.openpilotLongitudinalControl:
      # Keep the acceleration request at exactly zero whenever the panda would refuse it. The panda
      # drops longitudinal permission the moment it sees the driver's brake, the driver's gas, or the
      # stock ACM clearing its feature status, and from then on it rejects every 0x160 whose request
      # is not exactly zero. It reads all three straight off the bus, a frame or two before carControl
      # can react, so the frames openpilot keeps sending in the meantime never reach the VDM at all.
      # The VDM puts up with roughly 30 ms of missing request; past about 40 ms it reports an
      # implausible command, and the ACM can then shut itself down for the rest of the ignition cycle,
      # leaving the truck with no cruise control until it is restarted. Mirroring the panda's own
      # condition here, against this frame's CarState, gets the request to zero in time so the stream
      # never breaks. Nothing about the safety checks changes; openpilot just agrees with them sooner.
      long_allowed = CC.longActive and CS.out.cruiseState.enabled and not CS.out.gasPressed and not CS.out.brakePressed
      if long_allowed:
        # Cancel the VDM's uncompensated regen/creep drag so the truck delivers the accel we ask for
        # (less over-braking, more willing accel). Speed-scheduled, ramps from 0 at standstill so we
        # still hold the brake at a stop. See CarControllerParams.ACCEL_FF_DRAG_*.
        accel = actuators.accel + float(np.interp(CS.out.vEgo, CarControllerParams.ACCEL_FF_DRAG_BP, CarControllerParams.ACCEL_FF_DRAG_V))
        accel = float(np.clip(accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
      else:
        accel = 0.0
      # Record what we asked for next to what the car answered, for the ACC fault snapshot.
      # getattr because the car-level tests drive this controller with a stand-in CarState.
      recorder = getattr(CS, "acc_fault_recorder", None)
      if recorder is not None:
        recorder.record_command(accel, CC.enabled, long_allowed)
      can_sends.append(create_longitudinal(self.packer, self.frame, accel, CC.enabled))

      # Forward VDM_AdasSts to the ACM. If openpilot would refuse to engage (NO_ENTRY), hide the driver's ACC-on stalk
      # request so the ACM never enters ACC: once it is in ACC with nothing accepting its long request, it latches an
      # ACC fault that only clears when the car sleeps (a spoofed cancel does not prevent it). Cancels pass through.
      block_engage = not self.openpilot_engageable and not CS.out.cruiseState.enabled
      if CS.vdm_adas_status:
        engage_request = any(msg["VDM_UserAdasRequest"] in (3, 4) for msg in CS.vdm_adas_status)
        # VDM_UserAdasRequest: 0=IDLE, 1=UP_1, 2=UP_2, 3=DOWN_1, 4=DOWN_2. The ACC stalk is also the gear selector, so
        # only a stalk-down while already in Drive is an ACC press; a stalk-down out of R/N/P is a gear change.
        in_drive = CS.out.gearShifter == GearShifter.drive
        # rising edge of a blocked request: card surfaces it so selfdrived shows the noEntry reason
        if block_engage and engage_request and in_drive and not self.engage_request_prev:
          self.engage_request_blocked = True

        # an ACC-on press (stalk down in Drive) that openpilot passes to the ACM: watch whether the ACM takes it
        if engage_request and in_drive and not self.engage_request_prev and not block_engage and not CS.out.cruiseState.enabled:
          self.engage_press_frames = 1
          self.engage_press_not_ready = False
          self.engage_press_low_speed = CS.out.vEgo < ACM_MIN_ENGAGE_SPEED
        self.engage_request_prev = engage_request

      # the ACM declined the press: tell the driver the likely reason, the truck only says ACC is not available
      if self.engage_press_frames > 0:
        if CS.out.cruiseState.enabled:
          self.engage_press_frames = 0
        else:
          self.engage_press_not_ready |= CS.acm_fault_supervisor_state != 0
          self.engage_press_frames += 1
          if self.engage_press_frames > ACM_ENGAGE_TIMEOUT_FRAMES:
            self.engage_press_frames = 0
            if self.engage_press_not_ready:
              self.engage_request_refused = 'notReady'
            elif self.engage_press_low_speed:
              self.engage_request_refused = 'lowSpeed'
      for msg in CS.vdm_adas_status:
        can_sends.append(create_adas_status(self.packer, msg, interface_status, block_engage, cancel_request=True))
    else:
      for msg in CS.vdm_adas_status:
        can_sends.append(create_adas_status(self.packer, msg, interface_status))

    new_actuators = actuators.as_builder()
    new_actuators.torque = apply_torque / steer_max
    new_actuators.torqueOutputCan = apply_torque
    if self.angle_harness:
      new_actuators.steeringAngleDeg = self.erc.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
