"""
The turn modes in controlsd. StarPilot Turn Assist: the curvature ramps (T2) on the requested curvature, and when the torque assist (T1)
may act. EVP Follow Path: its curvature on the request (evp_turn.py).

Ported from StarPilot via FM Pilot's StarPilot port 546ad3b68: selfdrive/controls/controlsd.py state_control. Its Model Turn
Assist never ran on the Rivian and is left out.

Copyright (c) 2018, Comma.ai, Inc.
Copyright (c) 2026, firestar5683 and StarPilot contributors
SPDX-License-Identifier: MIT
"""
import math
import time

from opendbc.car import structs
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.sunnypilot import read_setting
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.evp_turn import EvpFollowPath, plan_curvature, turn_sign
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.finish_turn import FinishTurn
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.helpers import CURVATURE_HOLD_CONFIRM_MIN, rolling_lat_active
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.prefs import (FollowPathPreference, TurnDesire, TurnDesirePreference, TurnMode,
                                                                          TurnModePreference)
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.torque_turn_assist import create_turn_assist
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.turn_unlock import TurnUnlock

ROLLING_SPEED = 0.1 * CV.MPH_TO_MS
GearShifter = structs.CarState.GearShifter


class TurnAssistControl:
  """Every frame: update_curvature() on the request, then prepare() just before the torque controller runs. FM_TurnMode 1 (StarPilot Turn
  Assist) turns both on; the ramps need a FM_TurnDesire (on StarPilot: its Automatic Turn Initiation). FM_TurnMode 2 (EVP Follow Path)
  only moves the request. Does nothing on a car the assist doesn't support.

  Curvature is positive right. Turn Assist's state runs in the other modes too, so switching over finds it as StarPilot would."""

  def __init__(self, cp, params):
    get = lambda key: read_setting(params, key)  # noqa: E731
    self.torque_assist = create_turn_assist(cp)
    self.mode_preference = TurnModePreference(get, cp)
    self.source_preference = TurnDesirePreference(get, cp)
    self.path_preference = FollowPathPreference(get)
    self.mode = TurnMode.OFF
    self.rolling_speed = max(ROLLING_SPEED, cp.minSteerSpeed)
    self.unlock = TurnUnlock()
    self.follow_path = EvpFollowPath()
    self.finish_turn = FinishTurn()
    self.enabled = False
    self.hint_enabled = False
    self.admitted = False  # T1: a turn from a crawl, not the rolling kind
    self.direction = 0  # of the turn signal
    self.added = 0.0  # for logs
    self.followed = 0.0  # for logs
    self.finished = 0.0  # for logs: also what it would have added

  def update_curvature(self, sm, lat_active: bool, measured: float, requested: float) -> float:
    """requested: the model's or the maneuver plan's, before anything else changes it."""
    if self.torque_assist is None:
      return requested
    cs, model, plan = sm['carState'], sm['modelV2'], sm['longitudinalPlan']
    unlock = self.unlock
    steering = lat_active  # also at a stop, with the angle harness
    lat_active = rolling_lat_active(lat_active, cs)
    signaling = bool(cs.leftBlinker or cs.rightBlinker)
    lane_change = model.meta.laneChangeState != log.LaneChangeState.off
    now_ns = time.monotonic_ns()
    maneuver = lane_change or self.follow_path.blend > 0.0
    self.mode = self.mode_preference.sample(now_ns, signaling=signaling, maneuver_active=maneuver)
    self.path_preference.sample(now_ns, signaling=signaling or maneuver)
    self.enabled = self.mode == TurnMode.STARPILOT
    self.hint_enabled = automatic = self.source_preference.sample(now_ns, signaling=signaling, maneuver_active=maneuver) != TurnDesire.OFF

    self.direction = direction = int(cs.rightBlinker) - int(cs.leftBlinker)
    valid = bool(cs.canValid and not cs.canTimeout and sm.all_checks(['carState']) and not cs.steerFaultTemporary and
                 not cs.steerFaultPermanent and cs.gearShifter in (GearShifter.drive, GearShifter.low))
    if not valid:
      unlock.reset()
    driver_confirmed = bool(direction and not cs.standstill and cs.steeringPressed and cs.steeringTorque * direction < 0 and
                            measured * direction > CURVATURE_HOLD_CONFIRM_MIN)
    unlocked = unlock.sample(cs, valid=valid, driver_confirmed=driver_confirmed, lateral_active=lat_active, curvature=measured)
    resuming = unlock.slow_turn or unlock.measured_turn
    ready = unlock.permits(unlocked=unlocked or resuming, automatic=automatic,
                           lateral_ready=lat_active and not cs.steeringPressed and sm.all_checks(['modelV2', 'longitudinalPlan']),
                           stopping=model.action.shouldStop or plan.shouldStop, driver_braking=cs.brakePressed,
                           blindspot=cs.leftBlindspot if direction < 0 else cs.rightBlindspot)
    ramps = bool(automatic and self.enabled and math.isfinite(cs.vEgo) and cs.vEgo > self.rolling_speed and not sm.valid['lateralManeuverPlan'])

    curvature = requested
    if unlock.departure:
      curvature = unlock.departure_curvature(cs, model, curvature, admitted=bool(ready and unlocked and ramps))
    if resuming or unlock.resume_count:
      # only on the model's own request: not on top of the departure ramp
      curvature = unlock.resume_curvature(cs, model, curvature, admitted=bool(ready and ramps and curvature == model.action.desiredCurvature))
    self.admitted = bool(ready and unlocked and not unlock.rolling_turn)
    self.added = curvature - requested
    return self.follow_planned_path(sm, steering, measured, curvature)

  def follow_planned_path(self, sm, lat_active: bool, measured: float, requested: float) -> float:
    """EVPilot's lines in controlsd. The trigger is modeld's (TurnIntent.followed_turn): with Lane Turn Desire EVPilot's own. As there it has
    no stop check of its own, and lateral counts as on at a stop. Then FM_FinishTurn."""
    self.followed = self.finished = 0.0
    if self.mode != TurnMode.EVP_FOLLOW_PATH or not lat_active:
      self.follow_path.reset()
      self.finish_turn.reset()
      return requested
    if sm.alive['modelDataV2SP'] and sm['modelDataV2SP'].fmWheelHeld:  # FM_HoldWheelAtStop: the driver put the wheel there
      self.follow_path.reset()
      self.finish_turn.reset()
      return requested
    model = sm['modelV2']
    direction = sm['modelDataV2SP'].fmTurnDirection if sm.alive['modelDataV2SP'] else None
    plan_k = plan_curvature(list(model.orientationRate.t), list(model.orientationRate.z), list(model.velocity.x))
    cs, settings, active, finish = sm['carState'], self.path_preference.settings, not sm.valid['lateralManeuverPlan'], self.finish_turn
    heading = math.degrees(model.orientation.z[-1]) if len(model.orientation.z) and sm.all_checks(['modelV2']) else None
    finish.watch(turn_sign(direction) if active else 0.0, cs.vEgo, measured, heading, model.frameId)
    curvature = self.follow_path.update(requested, cs.vEgo, direction, active, plan_k, smooth_end=settings.smooth_end,
                                        exit_counts=finish.exit_counts or not settings.finish_turn)
    self.followed = curvature - requested
    self.finished = finish.update(curvature, cs.vEgo, cs.steeringTorque, cs.brakePressed)
    return curvature + self.finished if self.finish_steers else curvature

  @property
  def finish_steers(self) -> bool:
    return self.path_preference.settings.finish_turn and self.finish_turn.direction > 0.0

  def prepare(self, lac, desired_curvature: float) -> None:
    """desired_curvature: the final request, as the torque controller gets it."""
    if self.torque_assist is None:
      return
    lac.turn_assist = self.torque_assist if self.enabled else None
    lac.turn_assist_maneuver = self.admitted and self.direction * desired_curvature > 0.0
    lac.turn_assist_torque = 0.0

  def log_fields(self, lac) -> dict:
    """carControlSP, after the torque controller ran. What Turn Assist does is 0 while it is off; the settings as adopted tell off from idle."""
    fields = {'fmTurnMode': int(self.mode), 'fmTurnAssistOn': self.enabled, 'fmTurnHintOn': self.hint_enabled}
    if self.mode == TurnMode.EVP_FOLLOW_PATH:
      finish = self.finish_turn
      fields.update(fmFollowPathCurvature=float(self.followed), fmFinishTurn=int(finish.state(self.finish_steers)),
                    fmFinishTurnCurvature=float(self.finished), fmTurnTurned=float(finish.turned), fmTurnPlanned=float(finish.planned),
                    fmTurnTotal=float(finish.total))
    if self.enabled:
      fields.update(fmTurnTorque=float(lac.turn_assist_torque), fmTurnCurvature=float(self.added), fmTurnUnlock=self.unlock.state)
    return fields
