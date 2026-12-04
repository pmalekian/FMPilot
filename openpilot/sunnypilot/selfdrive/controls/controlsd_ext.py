"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log, custom

from opendbc.car import structs
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.livedelay.helpers import get_lat_delay
from openpilot.sunnypilot.modeld_v2.modeld_base import ModelStateBase
from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral
from openpilot.sunnypilot.selfdrive.controls.lib.lane_centering import LaneCenteringController
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0
from openpilot.sunnypilot.selfdrive.controls.lib.rivian_offtrack import RivianOfftrack
from openpilot.sunnypilot.selfdrive.controls.lib.fm_lateral import FmLateral
from openpilot.sunnypilot.selfdrive.controls.lib.fm_queue_straight import FmQueueStraight


class ControlsExt(ModelStateBase):
  def __init__(self, CP: structs.CarParams, params: Params):
    ModelStateBase.__init__(self)
    self.CP = CP
    self.params = params
    self._param_update_time: float = 0.0
    self.blinker_pause_lateral = BlinkerPauseLateral()
    self.lane_centering = LaneCenteringController(params)
    self.rivian_offtrack = RivianOfftrack(CP, params)
    self.fm_lateral = FmLateral(CP, params)  # FM Pilot: Turn Assist and Lane Guard
    self.fm_queue_straight = FmQueueStraight(params)  # FM Pilot: Keep Steering Straight During a Hold

    cloudlog.info("controlsd_ext is waiting for CarParamsSP")
    self.CP_SP = messaging.log_from_bytes(params.get("CarParamsSP", block=True), custom.CarParamsSP)
    cloudlog.info("controlsd_ext got CarParamsSP")

    self.sm_services_ext = ['radarState', 'selfdriveStateSP']
    self.pm_services_ext = ['carControlSP', 'fmControls']

  def initialize_lateral_control(self, lac, CI, dt):
    enforce_torque_control = self.params.get_bool("EnforceTorqueControl")
    torque_versions = self.params.get("TorqueControlTune")
    if not enforce_torque_control:
      if self.CP.lateralTuning.which() == 'torque':
        return LatControlTorqueV0(self.CP, self.CP_SP, CI, dt)  # FIXME-SP: revert when upstream fixes tuning issues with v1
      return lac

    if torque_versions == 0.0:  # v0
      return LatControlTorqueV0(self.CP, self.CP_SP, CI, dt)
    else:
      return lac

  def get_params_sp(self, sm: messaging.SubMaster) -> None:
    if time.monotonic() - self._param_update_time > PARAMS_UPDATE_PERIOD:
      self.blinker_pause_lateral.get_params()
      self.lane_centering.get_params()
      self.rivian_offtrack.get_params()

      if self.CP.lateralTuning.which() == 'torque':
        self.lat_delay = get_lat_delay(self.params, sm["lateralDelay"].lateralDelay)

      self._param_update_time = time.monotonic()

  def get_lat_active(self, sm: messaging.SubMaster) -> bool:
    if self.blinker_pause_lateral.update(sm['carState']):
      return False

    ss_sp = sm['selfdriveStateSP']
    if ss_sp.mads.available:
      return bool(ss_sp.mads.active)

    # MADS not available, use stock state to engage
    return bool(sm['selfdriveState'].active)

  @staticmethod
  def get_lead_data(_lead, src: log.RadarState.LeadData) -> None:
    _lead.dRel = src.dRel
    _lead.yRel = src.yRel
    _lead.vRel = src.vRel
    _lead.aRel = src.deprecated.aRel
    _lead.vLead = src.vLead
    _lead.dPath = src.deprecated.dPath
    _lead.vLat = src.deprecated.vLat
    _lead.vLeadK = src.vLeadK
    _lead.aLeadK = src.aLeadK
    _lead.fcw = src.deprecated.fcw
    _lead.status = src.present
    _lead.aLeadTau = src.aLeadTau
    _lead.modelProb = src.modelProb
    _lead.radar = src.radar
    _lead.radarTrackId = src.radarTrackId

  def state_control_ext(self, sm: messaging.SubMaster) -> custom.CarControlSP:
    CC_SP = custom.CarControlSP.new_message()

    self.get_lead_data(CC_SP.leadOne, sm['radarState'].leadOne)
    self.get_lead_data(CC_SP.leadTwo, sm['radarState'].leadTwo)

    # MADS state
    mads_src = sm['selfdriveStateSP'].mads
    CC_SP.mads.state = mads_src.state
    CC_SP.mads.enabled = mads_src.enabled
    CC_SP.mads.active = mads_src.active
    CC_SP.mads.available = mads_src.available

    # ICBM state
    icbm_src = sm['selfdriveStateSP'].intelligentCruiseButtonManagement
    CC_SP.intelligentCruiseButtonManagement.state = icbm_src.state
    CC_SP.intelligentCruiseButtonManagement.sendButton = icbm_src.sendButton
    CC_SP.intelligentCruiseButtonManagement.vTarget = icbm_src.vTarget

    # Lane centering, for the on-screen indicator only
    CC_SP.laneCentering.active = bool(self.lane_centering.active)
    CC_SP.laneCentering.holding = bool(self.lane_centering.holding)
    CC_SP.laneCentering.correction = float(self.lane_centering.correction)
    CC_SP.laneCentering.offset = float(self.lane_centering.center_error)
    CC_SP.laneCentering.clipped = bool(self.lane_centering.clipped)
    CC_SP.laneCentering.singleLine = bool(self.lane_centering.single_line)
    CC_SP.laneCentering.lineSide = int(self.lane_centering.line_side)

    return CC_SP

  @staticmethod
  def publish_ext(CC_SP: custom.CarControlSP, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    cc_sp_send = messaging.new_message('carControlSP')
    cc_sp_send.valid = sm['carState'].canValid
    cc_sp_send.carControlSP = CC_SP

    pm.send('carControlSP', cc_sp_send)

  def fm_controls_ext(self, sm: messaging.SubMaster):
    """FM Pilot's own controls message (fmControls, cereal/custom.capnp): Turn Assist, Release Guard and the low-speed
    parts. Fields are only written when they aren't at their default (0 / False): the message is fresh, so the
    logged values are the same and a step with nothing to report costs almost nothing."""
    msg = messaging.new_message('fmControls')
    msg.valid = sm['carState'].canValid
    fm = msg.fmControls

    # Turn Assist: what each part added to the request this frame and why Turn Hold let go
    turn_assist = getattr(getattr(self, 'fm_lateral', None), 'turn_assist', None)
    if turn_assist is not None:
      turn_assist.fill_log(fm.turnAssist)

    guard = getattr(getattr(self, 'LaC', None), 'fm_release_guard', None)
    straight = getattr(self, 'fm_queue_straight', None)
    if straight is not None and (straight.active or straight.cut):
      fm.queueStraightActive = bool(straight.active)
      fm.queueStraightCut = float(straight.cut)

    if guard is not None and (guard.active or guard.amount or guard.cut or guard.limit):
      release_guard = fm.releaseGuard
      release_guard.active = bool(guard.active)
      release_guard.amount = float(guard.amount * guard.enabled)
      release_guard.cut = float(guard.cut)
      release_guard.limit = float(guard.limit)

    # Low-Speed Steering Feedforward and Low-Speed Correction Strength (on the torque controllers only)
    lac = getattr(self, 'LaC', None)
    low_ff = getattr(lac, 'fm_low_speed_ff', None)
    if low_ff is not None and (feedforward := float(getattr(low_ff, 'last', 0.0))):
      fm.lowSpeed.feedforward = feedforward
    low_gain = getattr(lac, 'fm_low_speed', None)
    if low_gain is not None and low_gain.available:
      fm.lowSpeed.gainScale = low_gain.factor(float(sm['carState'].vEgo))
    else:
      fm.lowSpeed.gainScale = 1.0
    return msg

  def run_ext(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    CC_SP = self.state_control_ext(sm)
    self.publish_ext(CC_SP, sm, pm)
    pm.send('fmControls', self.fm_controls_ext(sm))
