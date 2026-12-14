#!/usr/bin/env python3
import math
from numbers import Number

from openpilot.cereal import custom, log
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.controls.lib.lane_guard import STOCK, TUNES, LaneGuard, fill_lane_guard_state
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.sunnypilot.modeld_v2.modeld_base import get_lat_smooth_seconds
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
from openpilot.sunnypilot.selfdrive.controls.lib.rivian_offtrack import offtrack_curvature, offtrack_side_gain
from openpilot.sunnypilot.selfdrive.controls.lib.fm_queue_straight import FmQueueStraight
from openpilot.sunnypilot.selfdrive.controls.lib.fm_follow_plan import (FmFollowPlan, TURN_FOLLOW_EVP, TURN_FOLLOW_FM, TURN_FOLLOW_TRACKER,
                                                                        read_turn_follow_mode)
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_gain import LaneTurnGain, plan_curvature
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn_start import FmTurnStart
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn_smooth import FmTurnSmooth
from openpilot.sunnypilot.selfdrive.controls.lib.fm_lane_guard_ultrasonic import PARAM as FM_LG_US_PARAM, UltrasonicObjects
from openpilot.sunnypilot.selfdrive.controls.lib.fm_soft_stop_fb import PARAM as FM_SOFT_FB_PARAM, BrakeFeedback, Lead

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
TurnDirection = custom.ModelDataV2SP.TurnDirection
LaneChangeDirection = log.LaneChangeDirection

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())


class Controls(ControlsExt):
  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    # Initialize sunnypilot controlsd extension and base model state
    ControlsExt.__init__(self, self.CP, self.params)

    self.CI = interfaces[self.CP.carFingerprint](self.CP, self.CP_SP)

    self.sm = messaging.SubMaster(['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState',
                                   'extrinsicsCalibration', 'deviceMotion', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance', 'modelDataV2SP', 'fmCarState'] + self.sm_services_ext,
                                  poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'] + self.pm_services_ext)

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.desired_curvature = 0.0
    self.offtrack_gain = 0.0
    self.offtrack_left_gain = 0.0  # FM Pilot: off-tracking gain on lefts (the same as offtrack_gain unless split)
    self.fm_queue_straight = FmQueueStraight(self.params)  # FM Pilot: Keep Steering Straight During a Hold
    self.fm_follow_plan = FmFollowPlan(self.params)  # FM Pilot: Follow the Plan in Turns (Turn Follow = FM Pilot or Tracker)
    self.lane_turn_gain = LaneTurnGain()  # EVPilot's turn follower (Turn Follow = EVPilot)
    self.turn_follow_mode = read_turn_follow_mode(self.params)
    self.fm_turn_start = FmTurnStart(self.params)  # FM Pilot: No Swing-Out at the Start of a Turn
    self.fm_turn_smooth = FmTurnSmooth(self.params)  # FM Pilot: Smooth the Turn Request
    self.lane_guard = LaneGuard(TUNES.get(self.CP.brand, STOCK))
    self.lane_guard_enabled = self.left_hand_traffic = False
    self.fm_lane_guard_us = False  # FM Pilot Lane Guard: Watch the Side Sensors (Rivian)
    self.fm_lane_guard_objects = UltrasonicObjects()

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    self.LoC = LongControl(self.CP, self.CP_SP)
    self.VM = VehicleModel(self.CP)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CP_SP, self.CI, DT_CTRL)
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      self.LaC = LatControlCurvature(self.CP, self.CP_SP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CP_SP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CP_SP, self.CI, DT_CTRL)

    self.LaC = ControlsExt.initialize_lateral_control(self, self.LaC, self.CI, DT_CTRL)

    # Rivian steers on the angle channel with a cooperative torque fallback; run the stock
    # angle controller alongside so angle mode gets upstream saturation warnings
    self.LaC_angle = LatControlAngle(self.CP, self.CP_SP, self.CI, DT_CTRL) if self.CP.brand == 'rivian' else None
    self.angle_steering = False

  def update(self):
    self.sm.update(15)
    if self.sm.updated["extrinsicsCalibration"]:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated["deviceMotion"]:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

  def update_params_1hz(self):
    self.lane_guard_enabled = self.params.get_bool("LaneGuardEnabled")
    self.left_hand_traffic = self.params.get_bool("IsRhdDetected")  # a right-hand drive car most likely drives on the left
    if self.CP.brand == 'rivian':
      on = self.params.get_bool("RivianOfftrackCompensationEnabled")
      self.offtrack_gain = float(self.params.get("RivianOfftrackCompensationGain", return_default=True)) if on else 0.
      split = on and self.params.get_bool("FM_OfftrackSplit")
      self.offtrack_left_gain = float(self.params.get("FM_OfftrackLeftGain", return_default=True)) if split else self.offtrack_gain
      self.LoC.soft_stop = self.params.get_bool("FM_SoftFinalStop")  # FM Pilot Soft Final Stop (longcontrol.py)
      self.LoC.fm_soft_fb_active = self.params.get_bool(FM_SOFT_FB_PARAM)  # its feedback candidate (hidden, off)
      self.fm_lane_guard_us = self.params.get_bool(FM_LG_US_PARAM)
    self.turn_follow_mode = read_turn_follow_mode(self.params)

  def state_control(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['vehicleParameters']
    x = max(lp.stiffnessFactor, 0.1)
    sr = max(lp.steerRatio, 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if isinstance(self.LaC, (LatControlTorque, LatControlTorqueV0)):
      torque_params = self.sm['lateralTorqueParameters']
      if self.sm.all_checks(['lateralTorqueParameters']) and torque_params.useParams:
        self.LaC.update_torque_parameters(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

        self.LaC.extension.update_limits()

      self.LaC.extension.update_model_v2(self.sm['modelV2'])

      self.LaC.extension.update_lateral_lag(self.lat_delay)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    # Check which actuators can be enabled
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill

    # Get which state to use for active lateral control
    _lat_active = self.get_lat_active(self.sm)

    CC.latActive = _lat_active and not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                   (not standstill or self.CP.steerAtStandstill)
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and \
                    (self.CP.openpilotLongitudinalControl or not self.CP_SP.pcmCruiseSpeed)

    actuators = CC.actuators
    actuators.longControlState = self.LoC.long_control_state

    # Enable blinkers while lane changing
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left
      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right

    if not CC.latActive:
      self.LaC.reset()
    if not CC.longActive:
      self.LoC.reset()

    # FM Pilot Soft Final Stop feedback candidate (fm_soft_stop_fb.py): the brakes' feedback and the lead, every frame
    fm = self.sm['fmCarState']
    fm_ok = self.sm.seen['fmCarState'] and self.sm.alive['fmCarState'] and self.sm.valid['fmCarState'] and fm.brakeFeedbackFresh
    self.LoC.fm_brake_fb = BrakeFeedback.from_fm_car_state(fm) if fm_ok else None
    rs_ok = self.sm.seen['radarState'] and self.sm.alive['radarState'] and self.sm.valid['radarState']
    self.LoC.fm_lead = Lead.from_radar(self.sm['radarState'].leadOne) if rs_ok else None  # stale: the normal path

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, self.CP_SP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    actuators.accel = float(self.LoC.update(CC.longActive, CS, long_plan.aTarget, long_plan.shouldStop, pid_accel_limits))

    # Steering PID loop and lateral MPC
    # Reset desired curvature to current to avoid violating the limits on engage
    if self.sm.frame % int(1. / DT_CTRL) == 0:
      self.update_params_1hz()
    # FM Pilot Lane Guard: Watch the Side Sensors (FM_LaneGuardUltrasonics, Rivian, off by default): what the side
    # ultrasonics see beside the body, guarded like a road edge (fm_lane_guard_ultrasonic.py)
    objects = (None, None)
    if self.fm_lane_guard_us:
      objects = self.fm_lane_guard_objects.update(self.sm['fmCarState'], self.sm.seen['fmCarState'] and self.sm.alive['fmCarState'])
    else:
      self.fm_lane_guard_objects.reset()
    lane_guard_curvature = self.lane_guard.update(CS.vEgo, model_v2, self.lane_guard_enabled and CC.latActive,
                                                  CS.leftBlinker or CS.rightBlinker, self.left_hand_traffic,
                                                  driver_steering=CS.steeringPressed, objects=objects)
    turn_sign = 0
    if self.sm.valid['lateralManeuverPlan']:
      new_desired_curvature = self.sm['lateralManeuverPlan'].desiredCurvature if CC.latActive else self.curvature
    else:
      # FM Pilot Follow the Plan in Turns (Turn Follow = FM Pilot, FM_TurnFollowPlan 1, off by default): the model's request kept near its own
      # plan's curve 1 s ahead during a blinker turn under 20 mph. Tracker (FM_TurnFollowPlan 3, off by default), same class:
      # the request held within -10 %/+0 % of the plan's curve 0.5 s ahead (averaged over 6 model frames) during the turn desire
      ltd = self.sm['modelDataV2SP'].laneTurnDirection if self.sm.seen['modelDataV2SP'] else TurnDirection.none
      turn_sign = 1 if ltd == TurnDirection.turnRight else (-1 if ltd == TurnDirection.turnLeft else 0)
      lead = self.sm['radarState'].leadOne if self.sm.seen['radarState'] else None
      # Turn Follow: one follower at a time, even across a picker switch mid-turn: FM Pilot's (or Tracker) waits until
      # EVPilot's has blended out, and EVPilot's (below) until FM Pilot's / Tracker is at zero
      fm_allowed = self.turn_follow_mode in (TURN_FOLLOW_FM, TURN_FOLLOW_TRACKER) and self.lane_turn_gain.blend <= 0.0
      # FM Pilot Smooth the Turn Request (FM_TurnDesireSmooth, off by default): a very light low-pass on the model's
      # request during a blinker turn (fm_turn_smooth.py)
      model_request = self.fm_turn_smooth.update(model_v2.action.desiredCurvature, turn_sign, CC.latActive)
      model_curvature = self.fm_follow_plan.update(model_request, turn_sign, CS.vEgo, CC.latActive,
                                                   model_v2.meta.laneChangeState != LaneChangeState.off, model_v2, lead,
                                                   CS.steeringAngleDeg, allowed=fm_allowed)
      new_desired_curvature = model_curvature + lane_guard_curvature if CC.latActive else self.curvature
    if CC.latActive:
      # EVPilot's turn follower (lane_turn_gain.py), only with Turn Follow = EVPilot (FM_TurnFollowPlan 2, off by default):
      # FM Pilot's follower / Tracker above is then off, so they never stack. Switched off mid-turn it blends out over 0.5 s.
      evp_follow = (self.turn_follow_mode == TURN_FOLLOW_EVP and not self.sm.valid['lateralManeuverPlan']
                    and self.fm_follow_plan.amount <= 0.0)
      lane_turn_direction = self.sm['modelDataV2SP'].laneTurnDirection if self.sm.alive['modelDataV2SP'] else None
      plan_k = plan_curvature(list(model_v2.orientationRate.t), list(model_v2.orientationRate.z), list(model_v2.velocity.x))
      new_desired_curvature = self.lane_turn_gain.update(new_desired_curvature, CS.vEgo, lane_turn_direction, evp_follow, plan_k)
      gain = offtrack_side_gain(new_desired_curvature, self.offtrack_gain, self.offtrack_left_gain)
      new_desired_curvature = offtrack_curvature(new_desired_curvature, self.CP.wheelbase, gain)
    else:
      self.lane_turn_gain.reset()
    # FM Pilot Keep Steering Straight During a Hold (FM_TurnQueueStraight, off by default): after off-tracking
    side = int(self.sm['modelDataV2SP'].fmQueueStraight) if self.sm.seen['modelDataV2SP'] else 0
    new_desired_curvature = self.fm_queue_straight.update(new_desired_curvature, side, CC.latActive, self.curvature)
    # FM Pilot No Swing-Out at the Start of a Turn (FM_TurnNoSwingOut, off by default): steering away from a slow
    # blinker turn held to the approach's own steering until the turn is under way (fm_turn_start.py)
    new_desired_curvature = self.fm_turn_start.update(new_desired_curvature, turn_sign, CS.vEgo, CC.latActive,
                                                      model_v2.meta.laneChangeState != LaneChangeState.off,
                                                      CS.steeringAngleDeg)
    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll)
    lat_delay = self.sm["lateralDelay"].lateralDelay + get_lat_smooth_seconds(CS.vEgo, LAT_SMOOTH_SECONDS)

    actuators.curvature = self.desired_curvature
    if self.LaC_angle is not None:
      # steering on the angle channel, the torque output is idle
      self.angle_steering = CC.latActive and self.sm['carOutput'].actuatorsOutput.torqueOutputCan == 0
    steer, lateral_output, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                     self.steer_limited_by_safety or self.angle_steering, self.desired_curvature,
                                                     self.calibrated_pose, curvature_limited, lat_delay)
    actuators.torque = float(steer)
    if self.LaC_angle is not None:
      # always publish the angle: the carcontroller steers on it in angle mode
      # and gates the torque-to-angle handoff on it in torque mode
      _, lateral_output, angle_log = self.LaC_angle.update(CC.latActive, CS, self.VM, lp,
                                                           self.steer_limited_by_safety, self.desired_curvature,
                                                           self.calibrated_pose, curvature_limited, lat_delay)
      if self.angle_steering:
        lac_log = angle_log
      else:
        self.LaC_angle.reset()
        # Publish one lateralControlState variant for the whole drive. Flipping between torqueState and angleState
        # within a segment lines up with Connect failing to process that segment. Keep the torque controller's
        # saturation so torque-mode steer-saturated alerts and lagd behave as before.
        angle_log.saturated = lac_log.saturated
        lac_log = angle_log
    if self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      actuators.curvature = float(lateral_output)
    else:
      actuators.steeringAngleDeg = float(lateral_output)
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

    return CC, lac_log

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    if self.calibrated_pose is not None:
      CC.orientationNED = self.calibrated_pose.orientation.xyz.tolist()
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()

    CC.cruiseControl.override = CC.enabled and not CC.longActive and (self.CP.openpilotLongitudinalControl or not self.CP_SP.pcmCruiseSpeed)
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)
    CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and not self.sm['longitudinalPlan'].shouldStop

    hudControl = CC.hudControl
    hudControl.setSpeed = float(CS.vCruiseCluster * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = CC.enabled
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    hudControl.leadDistanceBars = self.sm['selfdriveState'].personality.raw + 1
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture

    if self.lat_active:
      CO = self.sm['carOutput']
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle or self.angle_steering:
        self.steer_limited_by_safety = abs(CC.actuators.steeringAngleDeg - CO.actuatorsOutput.steeringAngleDeg) > \
                                              STEER_ANGLE_SATURATION_THRESHOLD
      else:
        self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.desired_curvature
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool(self.sm['driverMonitoringState'].noResponseForceDecel or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    # trigger the car's stock driver monitoring escalation
    CC.driverMonitoringEscalation = cs.forceDecel

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle or self.LaC_angle is not None:
      cs.lateralControlState.angleState = lac_log
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      cs.lateralControlState.curvatureState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    self.pm.send('controlsState', dat)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)

  def state_control_ext(self, sm):
    CC_SP = super().state_control_ext(sm)
    fill_lane_guard_state(CC_SP.laneGuard, self.lane_guard_enabled, self.lane_guard.status)
    CC_SP.fmTurnStartCut = float(self.fm_turn_start.cut)  # FM Pilot No Swing-Out at the Start of a Turn
    self.LoC.fm_soft_fb.fill(CC_SP.fmSoftStopFb, self.LoC.fm_soft_fb_active)  # FM Pilot Soft Final Stop feedback candidate
    return CC_SP

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      self.get_params_sp(self.sm)
      self.run_ext(self.sm, self.pm)
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
