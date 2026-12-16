import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.rivian.angle_toggle import AngleSteerToggle
from opendbc.car.rivian.ext_controller import ExternalController, get_safety_CP, HANDBACK_AP, HANDBACK_EVP  # noqa: F401
from opendbc.car.rivian.riviancan import create_angle_steering, create_lka_steering, create_longitudinal, create_wheel_touch, create_adas_status, create_acm_status
from opendbc.car.rivian.standstill_hold import StandstillHold
from opendbc.car.rivian.values import CarControllerParams, RivianFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

from opendbc.sunnypilot.car.rivian.mads import MadsCarController
from opendbc.sunnypilot.car.rivian.values import RivianFlagsSP, high_torque_cap

GearShifter = structs.CarState.GearShifter

# xnor box: angle stream on the car-side bus only (the box carries it to the front-object network).
ANGLE_TX_BUSES = (0,)
# FM Pilot: the dual-intercept harness has no box for that: the red panda sends the same frames on the front-object
# network (bus 4), the EPAS takes external angle only with both
FRONT_OBJECT_TX_BUS = 4

# single-sided hysteresis on the "always torque below speed" threshold: enter torque immediately
# below the set speed (the guarantee the feature exists for), release only once 3 mph above it so
# cruise ripple at min-speed ~= set speed cannot chatter the tint / forced-torque channel.
LOW_SPEED_TORQUE_HYST_MS = 3 * CV.MPH_TO_MS

# MADS modes in which the panda revokes lateral on a brake press (mads.h, MADS_DISENGAGE_REASON_BRAKE)
BRAKE_DROPS_LATERAL = ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE | ALTERNATIVE_EXPERIENCE.MADS_PAUSE_LATERAL_ON_BRAKE

# The stock ACM answers an ACC stalk press within ~30 ms when it takes it. If it hasn't after this long, it declined.
ACM_ENGAGE_TIMEOUT_FRAMES = 50  # 0.5 s
# The stock ACM refuses ACC below this speed unless it has a lead
ACM_MIN_ENGAGE_SPEED = 20 * CV.MPH_TO_MS


def read_handback_mode(params) -> int:
  """FM Pilot FM_AngleHandBack: HANDBACK_EVP only for a stored 1; anything else (unset, unreadable) is AdventurePilot's."""
  try:
    return HANDBACK_EVP if int(params.get("FM_AngleHandBack", return_default=True) or 0) == HANDBACK_EVP else HANDBACK_AP
  except Exception:
    return HANDBACK_AP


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
    self.cancel_frames = 0
    self.standstill_hold = StandstillHold(CP.stopAccel)  # keeps the brake on at a stop until a real move-off
    # EVPilot Speed Limit Follow (FM Pilot: Speed Limit Mode "Follow"): card sets set_speed_request (m/s, counter) from
    # longitudinalPlanSP.speedLimit.follow; a new counter moves the set speed openpilot keeps (CarStateExt)
    self.set_speed_counter = 0
    self.set_speed_request = (0., 0)
    self.erc = ExternalController(CP)
    # FM Pilot "Torque Limit" (FM_TorqueLimitMode), fixed for the drive at onroad start (sunnypilot setup_interfaces):
    # AdventurePilot's curve unless EVPilot's is set, or FM Max Torque above 385 with a panda that enforces the same level
    # (high_torque_cap reads it from the safety param the panda gets)
    # (getattr: AP's frozen-dev equivalence test hands in a CarControlSP here)
    sp_flags, sp_safety_param = getattr(CP_SP, "flags", 0), getattr(CP_SP, "safetyParam", 0)
    self.erc.set_torque_limit(evp=bool(sp_flags & RivianFlagsSP.EVP_TORQUE_LIMIT),
                              high_cap=high_torque_cap(sp_safety_param) if sp_flags & RivianFlagsSP.HIGH_TORQUE_PANDA else 0)
    self.angle_harness = bool(CP.flags & RivianFlags.ANGLE_HARNESS)
    self.dual_intercept = bool(CP.flags & RivianFlags.DUAL_INTERCEPT)

    # lazy openpilot import: opendbc must stay importable standalone (safety test suite). Used to
    # poll the driver's angle-steering toggle intent / master switch; None outside a device so tests run.
    try:
      from openpilot.common.params import Params
      self._params = Params()
    except Exception:
      self._params = None

    # angle-steering hold-to-confirm toggle (angle hardware only)
    self._angle_toggle = AngleSteerToggle()
    self._angle_req_last = False
    self._angle_tap = False
    self._angle_master_on = True
    self._angle_eff_last = False
    self._angle_phase_last = 0
    self._angle_sat_last = None  # None sentinel: first frame always writes, seeding the param so a
                                 # stale True from a prior boot cannot latch the warning on
    # "always torque below speed" setting (mph param -> m/s, 0 = off) and its latched state
    self._angle_min_speed_ms = 0.0
    self._low_speed_torque = False
    if self._params is not None:
      self._angle_master_on = self._params.get_bool("RivianEnableAngleSteering")
      self._angle_min_speed_ms = int(self._params.get("RivianAngleSteerMinSpeed", return_default=True)) * CV.MPH_TO_MS
      # FM Pilot "Hand-Back Between Torque and Angle": AdventurePilot's (0, default) or EVPilot's (1); angle hardware only
      # (a base truck never hands back). Read here for the first frame, then polled once a second below.
      if self.angle_harness:
        self.erc.handback_mode = read_handback_mode(self._params)

  def update_live_params(self, roll, angle_offset_deg, stiffness_factor, steer_ratio):
    self.erc.roll = roll
    self.erc.angle_offset_deg = angle_offset_deg
    # only the curvature -> angle conversion tracks the learned plant; the limiters stay on VM_safety.
    # Same clamp controlsd applies before feeding its own VehicleModel.
    self.erc.VM.update_params(max(stiffness_factor, 0.1), max(steer_ratio, 0.1))

  def update(self, CC, CC_SP, CS, now_nanos):
    MadsCarController.update_mads(self, CC, CC_SP, CS)
    # EVPilot: a speed limit change the driver didn't deny moves the set speed (openpilot long keeps it in CarStateExt)
    speed, counter = self.set_speed_request
    if counter != self.set_speed_counter:
      self.set_speed_counter = counter
      if self.CP.openpilotLongitudinalControl:
        CS.apply_set_speed(speed, CS.out.cruiseState.enabled)
    # Stop steering on this frame's brake press when MADS drops lateral on the brake. The panda reads the
    # pedal straight off the bus and revokes lateral at once, a few frames before carControl catches up,
    # and rejects every 0x110 still asking for angle in between. The EPAS sees those missing frames as a
    # counter jump and latches EPAS_Angle_Control_Cntr_Err ("LKAS Fault: Restart the car"), seen on a brake
    # at walking pace with the angle channel active (route f4741a2f2621ce11/00000011--86a8e0bc99 seg 5).
    # Agreeing with the panda here keeps the 0x110 stream unbroken, as the 0x160 path below already does.
    if self.mads.lat_active and CS.out.brakePressed and (self.CP.alternativeExperience & BRAKE_DROPS_LATERAL):
      self.mads = self.mads._replace(lat_active=False)
    actuators = CC.actuators
    can_sends = []

    steer_max = self.erc.steer_max_at(CS.out.vEgoRaw)  # AP's STEER_MAX_LOOKUP unless the Torque Limit picks EVPilot's

    # Rivian angle-steering hold-to-confirm toggle (angle hardware only). The state machine reads the
    # capacitive-touch hands-on signal + current channel from the ExternalController (prior frame), sets
    # force_torque for this frame, and publishes the effective state + UI message phase via params.
    if self.angle_harness:
      if self._params is not None:
        if self.frame % 10 == 0:
          req = self._params.get_bool("RivianForceTorqueSteerReq")
          if req != self._angle_req_last:
            self._angle_tap = True  # a tap flips the request bool; consumed as a one-frame edge below
          self._angle_req_last = req
        if self.frame % 50 == 0:
          self._angle_master_on = self._params.get_bool("RivianEnableAngleSteering")
          self._angle_min_speed_ms = int(self._params.get("RivianAngleSteerMinSpeed", return_default=True)) * CV.MPH_TO_MS
      # below the configured speed, pin torque even in angle mode (0 = off). Latched with a small
      # single-sided hysteresis band; pushed to the ExternalController before erc.update() so the channel sees it now.
      if self._angle_min_speed_ms > 0.0:
        # deliberately vEgo (filtered actual speed), unlike steer_max / the ext_controller firmware
        # envelopes which stay on vEgoRaw (those model EPAS/panda behaviour keyed to raw wheel speed).
        # vEgo matches the "true speed" display, is immune to cluster offset, and is correct on
        # branches with no wheel-speed correction. Do not "harmonize" back to vEgoRaw.
        if CS.out.vEgo < self._angle_min_speed_ms:
          self._low_speed_torque = True
        elif CS.out.vEgo > self._angle_min_speed_ms + LOW_SPEED_TORQUE_HYST_MS:
          self._low_speed_torque = False
      else:
        self._low_speed_torque = False
      self.erc.low_speed_force = self._low_speed_torque
      # suppress wheel-tap toggling below the speed: steering is torque there regardless, and feeding a
      # tap while torque_active is pinned would skip the hold-to-confirm (angle_toggle.py IDLE_ANGLE path).
      tap = self._angle_tap and not self._low_speed_torque
      self._angle_tap = False
      self.erc.force_torque = self._angle_toggle.update(tap, self.erc.hands_on, self.erc.torque_active,
                                                        self.mads.lat_active, self._angle_master_on)
      if self._params is not None:
        # effective torque state for the wheel tint: driver toggle OR the low-speed override
        effective_force_torque = self.erc.force_torque or self._low_speed_torque
        if effective_force_torque != self._angle_eff_last:
          self._params.put_bool("RivianForceTorqueSteer", effective_force_torque)
          self._angle_eff_last = effective_force_torque
        phase = int(self._angle_toggle.phase)
        if phase != self._angle_phase_last:
          self._params.put("RivianAngleSteerPhase", phase)  # INT param: must be an int, not str
          self._angle_phase_last = phase

    # FM Pilot toggles, polled once a second: "Let Me Tighten Slow Turns" (FM_TorqueAssistYield, EVPilot's torque yield),
    # Curb Guard (FM_AngleCurbGuard and its sliders; the dual-intercept harness only: the ultrasonics come from it) and
    # the hand-back rule (FM_AngleHandBack; ext_controller._resolve_handback_mode applies a change without a step)
    if self._params is not None and self.frame % 100 == 0:
      self.erc.assist_yield = self._params.get_bool("FM_TorqueAssistYield")
      if self.angle_harness:
        self.erc.handback_request = read_handback_mode(self._params)
      self.erc.curb_guard.enabled = self.dual_intercept and self._params.get_bool("FM_AngleCurbGuard")
      self.erc.curb_guard.rear = self._params.get_bool("FM_AngleCurbGuardRear")
      self.erc.curb_guard.set_distances(self._params.get("FM_CurbGuardSlowDist", return_default=True),
                                        self._params.get("FM_CurbGuardHoldDist", return_default=True))

    if getattr(CS, "torque_tx_refused", False):
      self.erc.notify_torque_refused()
    self.erc.update(CS, self.mads.lat_active, actuators)
    apply_torque = self.erc.torque_cmd
    # the EPAS is ignoring our torque and releasing the request has not brought it back: carstate reports it next frame
    CS.toi_dropout_warn = self.erc.toi_dropout_warn

    # send steering command; torque is 0 and toi_act_cmd low during a ToiFlt-avoidance blip
    # (erc freezes its rate-limiter memory through the blip so assist resumes instantly)
    self.apply_torque_last = apply_torque
    can_sends.append(create_lka_steering(self.packer, self.frame, CS.acm_lka_hba_cmd, apply_torque, CC.enabled, self.erc.toi_act_cmd, self.mads))

    if self.angle_harness:
      # 0x110 angle stream + 0x100 status: streamed continuously - the harness cuts the stock
      # ACM's copies, so ours replace them; EacEnabled/Hwp only flip while actively steering,
      # otherwise 0x100 mirrors the stock cruise state. Without angle hardware these MUST NOT
      # be sent: the live stock ACM still broadcasts them (counter/checksum collision).
      if self.mads.lat_active:
        feature_status = 1 if self.erc.torque_active else 2  # 1=Acc, 2=Hwp unlocks external 0x110
      else:
        feature_status = 1 if CS.out.cruiseState.enabled else 0  # mirror stock cruise state
      for bus in ANGLE_TX_BUSES:
        can_sends.append(create_angle_steering(self.packer, self.frame, self.erc.apply_angle_last, self.erc.angle_active, bus))
        can_sends.append(create_acm_status(self.packer, self.frame, feature_status, bus))
      if self.dual_intercept:
        # FM Pilot: the same 0x110 and 0x100 on the front-object network; its 0x100 keeps the stock ACM's ACM_Unkown1
        can_sends.append(create_angle_steering(self.packer, self.frame, self.erc.apply_angle_last, self.erc.angle_active,
                                               FRONT_OBJECT_TX_BUS))
        can_sends.append(create_acm_status(self.packer, self.frame, feature_status, FRONT_OBJECT_TX_BUS,
                                           CS.acm_unknown1_fo))

      # angle channel can't reach the commanded angle -> steerSaturated (read in CarSpecificEventsSP).
      # Edge-write like the phase param; the None sentinel forces a first-frame write (seed).
      if self._params is not None and self.erc.angle_saturated != self._angle_sat_last:
        self._params.put_bool("RivianAngleSaturated", self.erc.angle_saturated)
        self._angle_sat_last = self.erc.angle_saturated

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
      # At a stop, hold the brake until openpilot clearly asks to move off, so a plan that hovers on the stop/go
      # threshold does not nudge the truck forward. See standstill_hold.py.
      long_accel = self.standstill_hold.update(actuators.accel, actuators.longControlState, CS.out.standstill,
                                               CS.out.vEgo, long_allowed)
      if long_allowed:
        # Cancel the VDM's uncompensated regen/creep drag so the truck delivers the accel we ask for
        # (less over-braking, more willing accel). Speed-scheduled, ramps from 0 at standstill so we
        # still hold the brake at a stop. See CarControllerParams.ACCEL_FF_DRAG_*.
        accel = long_accel + float(np.interp(CS.out.vEgo, CarControllerParams.ACCEL_FF_DRAG_BP, CarControllerParams.ACCEL_FF_DRAG_V))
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
    # Report the ACTUAL applied torque, never the request. In angle mode the torque channel is idle
    # (apply_torque stays 0) while the angle channel steers, so this reports 0, which keeps
    # steer_limited_by_safety true and therefore freezes the lateral PID integrator. Echoing the
    # request instead (to restore the angle-mode saturation warning) makes that flag false and lets
    # the integrator wind up against an output that is being discarded; it then dumps near full
    # scale torque on the first handoff to torque mode and fights the driver.
    #
    # THIS LINE IS LOAD-BEARING. It is the whole of our integrator freeze in angle mode, and it is
    # deliberately the only one: xnor solves the same problem with a brand-gated `angle_steering`
    # flag in controlsd.py plus an extra freeze_integrator term in latcontrol_torque.py, which we do
    # not take, because it puts Rivian behaviour in shared brand-agnostic control code and because
    # layering a second freeze on this one invites the same accident that caused the original bug
    # (1b0e402f6 broke the freeze as a side effect of changing the saturation warning, since one flag
    # fed both). The cost is that steer_limited_by_safety reads as "torque channel idle" throughout
    # angle mode rather than "safety limited us"; the angle-mode saturation warning is therefore
    # raised Rivian-side instead, from ext_controller.angle_saturated. Do not change this line to the
    # requested torque without moving the integrator freeze somewhere else first.
    #
    # What carOutput reports. Base trucks match dev exactly: the limited torque, kept through a
    # TOI-blip frame (dev's CAN carries send_torque=0 there while carOutput holds apply_torque, and
    # steer_limited_by_safety reads carOutput). Angle trucks report the wire value: in angle mode
    # the torque channel is idle while the angle channel steers, and reporting the applied 0 is the
    # whole of the integrator freeze (see the comment above).
    reported_torque = self.erc.torque_cmd if self.angle_harness else self.erc.torque_limited
    new_actuators.torque = reported_torque / steer_max
    new_actuators.torqueOutputCan = reported_torque
    if self.angle_harness:
      # the angle channel's applied angle, for the angle-mode log. Angle hardware only: on a base
      # harness erc.apply_angle_last tracks the MEASURED angle (the limiter returns steering_angle
      # while the angle channel is inactive) and dev leaves this field at 0.0 - nothing reads it on
      # a torque-type car (controlsd only reads it for SteerControlType.angle), so reporting it
      # would be an ungated deviation from dev with no consumer.
      new_actuators.steeringAngleDeg = self.erc.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
