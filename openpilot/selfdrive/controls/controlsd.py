#!/usr/bin/env python3
import math
import time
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
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, max_lat_accel_from_param, FM_MAX_LAT_ACCEL_PARAM
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_LATERAL_ACCEL_NO_ROLL
from openpilot.selfdrive.controls.lib.lane_guard import STOCK, TUNES, LaneGuard, fill_lane_guard_state
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.drive_helpers import get_lat_smooth_seconds
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn_boost import apply_turn_boost
from openpilot.sunnypilot.selfdrive.controls.lib.fm_follow_plan import (FmFollowPlan, TURN_FOLLOW_EVP, TURN_FOLLOW_FM, TURN_FOLLOW_TRACKER,
                                                                        read_turn_follow_mode)
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_gain import LaneTurnGain, plan_curvature
from openpilot.sunnypilot.selfdrive.controls.lib.fm_queue_straight import FmQueueStraight
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn_start import FmTurnStart
from openpilot.sunnypilot.selfdrive.controls.lib.fm_junction_turn import FmJunctionTurn
from openpilot.sunnypilot.selfdrive.controls.lib.fm_keep_right import FmKeepRight
from openpilot.sunnypilot.selfdrive.controls.lib.fm_low_speed_steering import SMOOTH_PARAM, read_toggle, smooth_scale_from_model
from openpilot.sunnypilot.selfdrive.controls.lib.fm_lat_delay import ACTION_T_OFFSET as FM_ACTION_T_OFFSET, \
  extra_from_model as fm_lat_delay_extra_from_model, model_lat_delay as fm_model_lat_delay
from openpilot.sunnypilot.selfdrive.controls.lib.fm_lat_predictive import FmLatPredictive, slope_from_model as fm_plan_slope
from openpilot.sunnypilot.selfdrive.controls.lib.fm_soft_stop_fb import PARAM as FM_SOFT_FB_PARAM, BrakeFeedback, Lead
from openpilot.sunnypilot.modeld_v2.fm_lane_borrow import borrowed_model_v2
from openpilot.sunnypilot.selfdrive.controls.lib.fm_lane_guard_ultrasonic import PARAM as FM_LG_US_PARAM, UltrasonicObjects

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = custom.ModelDataV2SP.TurnDirection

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
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance', 'modelDataV2SP', 'fmCarState',
                                   'fmTurnPlan'] + self.sm_services_ext,
                                  poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'] + self.pm_services_ext)

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.desired_curvature = 0.0
    # FM Pilot turn features (FM c6f282951), all off by default
    self.fm_follow_plan = FmFollowPlan(self.params)  # Turn Follow = FM Pilot or Tracker
    self.lane_turn_gain = LaneTurnGain()  # EVPilot's turn follower (Turn Follow = EVPilot)
    self.turn_follow_mode = read_turn_follow_mode(self.params)
    self.fm_queue_straight = FmQueueStraight(self.params)  # Keep Steering Straight During a Hold (Queue Guard)
    self.fm_turn_start = FmTurnStart(self.params)  # No Swing-Out at the Start of a Turn
    self.fm_junction_turn = FmJunctionTurn(self.params, self.CP.wheelbase, self.CP.steerRatio)  # Junction Turn
    self.fm_keep_right = FmKeepRight(self.params)  # Keep Right / Parked Car Room
    self.fm_lat_predictive = FmLatPredictive(self.params)  # Predictive Steering Request (off by default)
    self.fm_max_lat_accel = MAX_LATERAL_ACCEL_NO_ROLL  # FM_MaxLateralAccel, read once a second (_fm_update_params)
    # FM Pilot Slow-Speed Steering Smoothing (live in modeld): its share until modeld reports one (modelDataV2SP)
    self.fm_lat_smooth_start = 1.0 if read_toggle(self.params, SMOOTH_PARAM) else 0.0
    # EVPilot's Lane Guard (LaneGuardEnabled, off by default) + FM Pilot's Watch the Side Sensors (Rivian)
    self.lane_guard = LaneGuard(TUNES.get(self.CP.brand, STOCK))
    self.lane_guard_enabled = self.left_hand_traffic = self.fm_lane_guard_us = False
    self.fm_lane_guard_objects = UltrasonicObjects()
    self.read_lane_guard_params()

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

  def update(self):
    self.sm.update(15)
    if self.sm.updated["extrinsicsCalibration"]:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated["deviceMotion"]:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

  def _fm_update_params(self) -> None:
    # FM Pilot Max Sideways Acceleration (FM_MaxLateralAccel; 3.0 = openpilot's, unchanged): clip_curvature's lateral cap
    self.fm_max_lat_accel = max_lat_accel_from_param(self.params.get(FM_MAX_LAT_ACCEL_PARAM, return_default=True))
    # FM Pilot longitudinal options in longcontrol.py, Rivian only, off by default
    if self.CP.brand == 'rivian':
      self.LoC.soft_stop = self.params.get_bool("FM_SoftFinalStop")  # Soft Final Stop
      self.LoC.fm_soft_fb_active = self.params.get_bool(FM_SOFT_FB_PARAM)  # its feedback candidate (hidden, off)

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

    if self.sm.frame % int(1. / DT_CTRL) == 0:
      self._fm_update_params()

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
      self.turn_follow_mode = read_turn_follow_mode(self.params)  # FM Pilot Turn Follow picker
      self.read_lane_guard_params()
    turn_sign = 0
    if self.sm.valid['lateralManeuverPlan']:
      new_desired_curvature = self.sm['lateralManeuverPlan'].desiredCurvature if CC.latActive else self.curvature
      self.fm_lat_predictive.reset(float(model_v2.action.desiredCurvature))  # not in use here: fresh when the model is back
    else:
      # FM Pilot Follow the Plan in Turns (Turn Follow = FM Pilot, FM_TurnFollowPlan 1, off by default): the model's request
      # kept near its own plan's curve 1 s ahead during a blinker turn under 20 mph. Tracker (FM_TurnFollowPlan 3, off by
      # default), same class: the request held within -10 %/+0 % of the plan's curve 0.5 s ahead (averaged over 6 model
      # frames) during the turn desire. Off: the request passes through untouched.
      ltd = self.sm['modelDataV2SP'].laneTurnDirection if self.sm.seen['modelDataV2SP'] else TurnDirection.none
      turn_sign = 1 if ltd == TurnDirection.turnRight else (-1 if ltd == TurnDirection.turnLeft else 0)
      lead = self.sm['radarState'].leadOne if self.sm.seen['radarState'] else None
      # Turn Follow: one follower at a time, even across a picker switch mid-turn: FM Pilot's (or Tracker) waits until
      # EVPilot's has blended out, and EVPilot's (below) until FM Pilot's / Tracker is at zero
      fm_allowed = self.turn_follow_mode in (TURN_FOLLOW_FM, TURN_FOLLOW_TRACKER) and self.lane_turn_gain.blend <= 0.0
      model_request = model_v2.action.desiredCurvature  # (FM's Smooth the Turn Request, not ported, filtered it here)
      # FM Pilot Predictive Steering Request (FM_LatPredictive, off by default): between model frames (20 Hz) the request
      # advances along the model's own curvature forecast, and each new action is filtered against it, instead of a
      # 50 ms staircase (fm_lat_predictive.py). Everything below still applies to it. Off: model_request is untouched.
      fm_new_model = bool(self.sm.updated['modelV2'])
      fm_slope = None
      if fm_new_model:  # the plan's curvature rate at the action's horizon (the lateral delay modeld gave the model)
        fm_action_t = fm_model_lat_delay(self.sm['modelDataV2SP'], self.sm.seen['modelDataV2SP'],
                                         self.sm["lateralDelay"].lateralDelay) + FM_ACTION_T_OFFSET
        fm_slope = fm_plan_slope(model_v2, fm_action_t)
      # (time since the modelV2 is counted in controlsd frames, so a replay gives the same request; at a crawl the plan's
      # rate is scaled by the share of modeld's low-speed smoothing not in use, and dropped when stopped)
      model_request = self.fm_lat_predictive.update(
        model_request, fm_new_model, fm_slope, CS.vEgo, CC.latActive,
        smooth_scale_from_model(self.sm['modelDataV2SP'], self.sm.seen['modelDataV2SP'], self.fm_lat_smooth_start))
      model_curvature = self.fm_follow_plan.update(model_request, turn_sign, CS.vEgo, CC.latActive,
                                                   model_v2.meta.laneChangeState != LaneChangeState.off, model_v2, lead,
                                                   CS.steeringAngleDeg, allowed=fm_allowed)
      new_desired_curvature = model_curvature if CC.latActive else self.curvature
    # FM Pilot Borrow a Missing Lane Line (FM_BlendfulBorrowLine, off by default): while modeld borrows a line from
    # Rivian's camera, Lane Centering sees modelV2 with that line in place (two lines: One-Line Mode has nothing to do)
    lc_model = model_v2
    if self.lane_centering.enabled:
      lc_model = borrowed_model_v2(model_v2, self.sm['modelDataV2SP'],
                                   bool(self.sm.seen['modelDataV2SP'] and self.sm.alive['modelDataV2SP']))
    new_desired_curvature = self.lane_centering.update(new_desired_curvature, lc_model, CS.vEgo,
                                                       bool(CS.leftBlinker or CS.rightBlinker), CC.latActive,
                                                       bool(self.sm.all_checks(['modelV2'])), CS.steeringPressed)
    # FM Pilot Keep Right / Parked Car Room (FM_KeepRight / FM_ParkedCarRoom, off by default): on unmarked two-way streets
    # the truck kept about a third of the way across from the right edge (his own rule), moved left for a parked car
    # Rivian's camera sees; Blendful's road-centre push is taken out while it acts (fm_keep_right.py)
    tp = self.sm['fmTurnPlan'] if self.sm.seen['fmTurnPlan'] else None
    map_ok = bool(tp is not None and time.monotonic() - self.sm.recv_time['fmTurnPlan'] < 1.0 and tp.mapValid
                  and not tp.oneWay and tp.lanes <= 1)
    fc = self.sm['fmCarState'] if self.sm.seen['fmCarState'] else None
    objects = [(o.distance, o.lateral, o.speed) for o in fc.rivianObjects] if fc is not None and fc.rivianObjectsFresh else None
    bf_k = float(self.sm['modelDataV2SP'].blendfulCurvature) if self.sm.seen['modelDataV2SP'] else 0.0
    new_desired_curvature = self.fm_keep_right.update(
      new_desired_curvature, model_v2, map_ok, bf_k, objects, CS.vEgo, bool(CS.leftBlinker or CS.rightBlinker),
      turn_sign != 0 or self.fm_junction_turn.state == 2, bool(CS.steeringPressed),
      CC.latActive and not self.sm.valid['lateralManeuverPlan'])
    # EVPilot's Lane Guard (LaneGuardEnabled, off by default), with FM Pilot's Watch the Side Sensors
    # (FM_LaneGuardUltrasonics, Rivian, off by default): a gentle push away from a lane line, road edge or something beside
    # the body that the model's plan comes too close to. After the centering, so it sees what the centering already adds
    # (AP Lane Centering's correction, or Blendful's, logged by modeld): a line push the same way only adds what goes
    # beyond it; edge and side-sensor pushes are kept in full (lane_guard.centering_cut). As in EVPilot, not with a
    # lateralManeuverPlan. Off, it adds exactly nothing.
    objects = (None, None)
    if self.fm_lane_guard_us:
      objects = self.fm_lane_guard_objects.update(self.sm['fmCarState'], self.sm.seen['fmCarState'] and self.sm.alive['fmCarState'])
    else:
      self.fm_lane_guard_objects.reset()
    centering = self.lane_centering.correction
    if self.sm.seen['modelDataV2SP'] and self.sm.alive['modelDataV2SP']:
      centering += float(self.sm['modelDataV2SP'].blendfulCurvature) - self.fm_keep_right.blendful_removed
    centering += self.fm_keep_right.added
    lane_guard_curvature = self.lane_guard.update(CS.vEgo, model_v2, self.lane_guard_enabled and CC.latActive,
                                                  CS.leftBlinker or CS.rightBlinker, self.left_hand_traffic,
                                                  driver_steering=CS.steeringPressed, objects=objects, centering=centering)
    if lane_guard_curvature != 0.0 and CC.latActive and not self.sm.valid['lateralManeuverPlan']:
      new_desired_curvature += lane_guard_curvature
    if CC.latActive:
      # EVPilot's turn follower (lane_turn_gain.py), only with Turn Follow = EVPilot (FM_TurnFollowPlan 2, off by default):
      # FM Pilot's follower / Tracker above is then off, so they never stack. Switched off mid-turn it blends out over 0.5 s.
      evp_follow = (self.turn_follow_mode == TURN_FOLLOW_EVP and not self.sm.valid['lateralManeuverPlan']
                    and self.fm_follow_plan.amount <= 0.0)
      lane_turn_direction = self.sm['modelDataV2SP'].laneTurnDirection if self.sm.alive['modelDataV2SP'] else None
      plan_k = plan_curvature(list(model_v2.orientationRate.t), list(model_v2.orientationRate.z), list(model_v2.velocity.x))
      new_desired_curvature = self.lane_turn_gain.update(new_desired_curvature, CS.vEgo, lane_turn_direction, evp_follow, plan_k)
    else:
      self.lane_turn_gain.reset()
    # FM Pilot Turn Boost (FM_TurnBoostScale, 100 % = unchanged): the share of the model's turn head the slider removes,
    # taken out after the turn followers (Tracker, FM Pilot's, EVPilot's) so none of them adds it back (fm_turn_boost.py)
    md_sp_ok = bool(self.sm.seen['modelDataV2SP'] and self.sm.alive['modelDataV2SP'])
    new_desired_curvature = apply_turn_boost(new_desired_curvature, float(self.sm['modelDataV2SP'].fmTurnBoost),
                                             float(self.sm['modelDataV2SP'].fmTurnBoostScale),
                                             md_sp_ok and bool(self.sm['modelDataV2SP'].fmTurnBoostAvailable),
                                             CC.latActive and not self.sm.valid['lateralManeuverPlan'])
    new_desired_curvature = self.rivian_offtrack.update(new_desired_curvature, CC.latActive)
    # FM Pilot Keep Steering Straight During a Hold (FM_TurnQueueStraight, off by default): after off-tracking
    side = int(self.sm['modelDataV2SP'].fmQueueStraight) if self.sm.seen['modelDataV2SP'] else 0
    new_desired_curvature = self.fm_queue_straight.update(new_desired_curvature, side, CC.latActive, self.curvature)
    # FM Pilot No Swing-Out at the Start of a Turn (FM_TurnNoSwingOut, off by default): steering away from a slow
    # blinker turn held to the approach's own steering until the turn is under way (fm_turn_start.py)
    new_desired_curvature = self.fm_turn_start.update(new_desired_curvature, turn_sign, CS.vEgo, CC.latActive,
                                                      model_v2.meta.laneChangeState != LaneChangeState.off,
                                                      CS.steeringAngleDeg,
                                                      blinker=(1 if CS.rightBlinker else 0) - (1 if CS.leftBlinker else 0),
                                                      junction_near=self.fm_junction_turn.state in (1, 2))
    # FM Pilot Junction Turn (FM_JunctionTurn, off by default): the request toward a junction turn raised to the turn's
    # geometric curve (Junction Geometry's radius, shaped by heading turned), never lowered (fm_junction_turn.py)
    jt_seen = bool(self.sm.seen['fmTurnPlan'])
    dm = self.sm['deviceMotion']
    new_desired_curvature = self.fm_junction_turn.update(
      new_desired_curvature, self.sm['fmTurnPlan'].junction if jt_seen else None,
      time.monotonic() - self.sm.recv_time['fmTurnPlan'] if jt_seen else math.inf,
      float(dm.angularVelocityDevice.z) if self.sm.seen['deviceMotion'] and dm.angularVelocityDevice.valid else None,
      CS.vEgo, CC.latActive and not self.sm.valid['lateralManeuverPlan'],
      queue_hold=bool(md_sp_ok and (self.sm['modelDataV2SP'].fmQueueHold or self.sm['modelDataV2SP'].fmQueueStraight != 0)),
      blinker=int(CS.rightBlinker) - int(CS.leftBlinker),
      steering_pressed=bool(CS.steeringPressed), steering_torque=float(CS.steeringTorque))
    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll,
                                                               self.fm_max_lat_accel)
    # FM Pilot: the crawl smoothing's delay compensation at the share modeld used this frame (FM_AngleLowSpeedSmoothing is
    # live; fm_low_speed_steering.py), the setting read at start until modeld has reported it
    smooth_scale = smooth_scale_from_model(self.sm['modelDataV2SP'], self.sm.seen['modelDataV2SP'], self.fm_lat_smooth_start)
    lat_delay = self.sm["lateralDelay"].lateralDelay + get_lat_smooth_seconds(CS.vEgo, self.CP.lateralSmoothSeconds * smooth_scale)
    # FM Pilot Extra Lateral Delay (FM_LatDelayExtra, 0 = off by default): the extra modeld gave the model this frame, so
    # both use the same delay (fm_lat_delay.py); 0 leaves lat_delay untouched
    if fm_lat_delay_extra := fm_lat_delay_extra_from_model(self.sm['modelDataV2SP'], self.sm.seen['modelDataV2SP']):
      lat_delay += fm_lat_delay_extra

    actuators.curvature = self.desired_curvature
    steer, lateral_output, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                     self.steer_limited_by_safety, self.desired_curvature,
                                                     self.calibrated_pose, curvature_limited, lat_delay)
    actuators.torque = float(steer)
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
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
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
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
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

  def read_lane_guard_params(self):
    self.lane_guard_enabled = self.params.get_bool("LaneGuardEnabled")
    self.left_hand_traffic = self.params.get_bool("IsRhdDetected")  # a right-hand drive car most likely drives on the left
    self.fm_lane_guard_us = self.CP.brand == 'rivian' and self.params.get_bool(FM_LG_US_PARAM)

  def state_control_ext(self, sm):
    CC_SP = super().state_control_ext(sm)
    fill_lane_guard_state(CC_SP.laneGuard, self.lane_guard_enabled, self.lane_guard.status)  # EVPilot's Lane Guard
    CC_SP.fmTurnStartCut = float(self.fm_turn_start.cut)  # FM Pilot No Swing-Out at the Start of a Turn (0 when off)
    jt = CC_SP.init('fmJunctionTurn')  # FM Pilot Junction Turn
    jt.state, jt.added, jt.target = int(self.fm_junction_turn.state), float(self.fm_junction_turn.added), float(self.fm_junction_turn.target)
    jt.psi, jt.psiTotal, jt.radius = float(self.fm_junction_turn.psi), float(self.fm_junction_turn.psi_total), float(self.fm_junction_turn.radius)
    jt.aLatCap = float(self.fm_junction_turn.a_lat_cap)
    jt.radiusScale, jt.endShare = float(self.fm_junction_turn.radius_scale_in_use), float(self.fm_junction_turn.end_share)
    jt.handBack = float(self.fm_junction_turn.handback)
    d_in = self.fm_junction_turn.d_in
    jt.turnInDistance = float(d_in) if self.fm_junction_turn.state in (1, 2) and math.isfinite(d_in) else 0.0
    jt.entryByDistance = bool(self.fm_junction_turn.entry_by_distance)
    self.fm_lat_predictive.fill(CC_SP.init('fmLatPredictive'))  # FM Pilot Predictive Steering Request
    CC_SP.fmMaxLateralAccel = float(self.fm_max_lat_accel)  # FM Pilot Max Sideways Acceleration in force (3.0 = openpilot's)
    kr = CC_SP.init('fmKeepRight')  # FM Pilot Keep Right / Parked Car Room
    k = self.fm_keep_right
    kr.active, kr.reason, kr.width, kr.dNow, kr.dTarget = bool(k.active), int(k.reason), float(k.width), float(k.d_now), float(k.d_star)
    kr.added, kr.blendfulRemoved, kr.room, kr.objDist, kr.objLat = float(k.added), float(k.blendful_removed), bool(k.room), float(k.obj_dist), float(k.obj_lat)
    self.LoC.fm_soft_fb.fill(CC_SP.fmSoftStopFb, self.LoC.fm_soft_fb_active)  # FM Pilot Soft Final Stop feedback candidate
    return CC_SP

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      t_step = time.monotonic()
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      self.get_params_sp(self.sm)
      self.run_ext(self.sm, self.pm)
      step_ms = (time.monotonic() - t_step) * 1000.
      if step_ms > 40.:
        cloudlog.event("controlsd slow step", step_ms=step_ms, error=True)
      rk.monitor_time()


# FM Pilot: on the Rivian, controlsd runs on core 6 (FM Pilot 9e7d62115, from DeliciousDairy's AdventurePilot-Dev-Tweaking
# 4ccd0867 "controls: isolate Rivian command generation from the CAN deadline core"). card (FIFO 54), selfdrived and
# controlsd (FIFO 53) share core 4; on the Rivian card alone takes ~54 % of it, the core sits at ~100 % and controlsd ran
# 54-63 Hz instead of 100 (Dec 16, 2026 logs; 57-74 Hz on Dec 3-4), so the steering request moved in uneven steps. Core 6
# carries only plannerd / radard (FIFO 51) and camerad (~20 %). Same priority; card and selfdrived stay on core 4; other
# brands are unchanged.
# Dec 19, 2026: moved from core 6 to core 7. Core 6 (isolcpus) also takes the camera IRQs, and the camera request
# manager's per-CPU work runs there in SCHED_OTHER kworkers (kworker/6:*H) that every FIFO task on the core preempts.
# With controlsd there (FIFO 53, 100 Hz) Crumbly drives got one ISP bubble per drive ("camera N IFE sync failed after
# 60 ms" -> both road cameras requeued, ~270 ms without frames -> ~9 s of modeldLagging): 0000019c, 000001a8, 000001ac,
# 000001ae, 000001af. Crumbly drives with controlsd on core 4 (Nov 30 - Dec 9, ~3.6 h) had none. Core 7 (isolcpus,
# modeld FIFO 54 + dmonitoringmodeld FIFO 5, ~16-30 % busy) has no camera work; modeld keeps priority over controlsd.
CONTROLS_CORE = 4
RIVIAN_CONTROLS_CORE = 7


def controls_core(brand: str) -> int:
  return RIVIAN_CONTROLS_CORE if brand == 'rivian' else CONTROLS_CORE


def main():
  config_realtime_process(CONTROLS_CORE, Priority.CTRL_HIGH)
  controls = Controls()
  if (core := controls_core(controls.CP.brand)) != CONTROLS_CORE:
    config_realtime_process(core, Priority.CTRL_HIGH)  # the brand is known once CarParams are read
  controls.run()


if __name__ == "__main__":
  main()
