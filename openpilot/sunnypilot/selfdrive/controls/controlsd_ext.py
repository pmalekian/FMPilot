"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log, custom

from opendbc.car import structs
from opendbc.car.rivian.steer_tune import controller_headroom
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.livedelay.helpers import get_lat_delay
from openpilot.sunnypilot.modeld_v2.modeld_base import ModelStateBase
from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.controller import LatControlTorqueStarPilot
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.values import SurfaceValues
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.controls import TurnAssistControl
from openpilot.sunnypilot.selfdrive.controls.lib.lane_centering import LaneCenteringController
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0
from openpilot.sunnypilot.selfdrive.controls.lib.rivian_offtrack import RivianOfftrack

STARPILOT_TUNED = 1  # FM_SteerController. Any other value is the stock AdventurePilot controller


class ControlsExt(ModelStateBase):
  def __init__(self, CP: structs.CarParams, params: Params):
    ModelStateBase.__init__(self)
    self.CP = CP
    self.params = params
    self._param_update_time: float = 0.0
    self.blinker_pause_lateral = BlinkerPauseLateral()
    self.lane_centering = LaneCenteringController(params)
    self.rivian_offtrack = RivianOfftrack(CP, params)
    self.lat_active = False
    self._lead_frame = -1
    self._leads: tuple[dict, dict] = ({}, {})

    cloudlog.info("controlsd_ext is waiting for CarParamsSP")
    self.CP_SP = messaging.log_from_bytes(params.get("CarParamsSP", block=True), custom.CarParamsSP)
    cloudlog.info("controlsd_ext got CarParamsSP")

    self.sm_services_ext = ['radarState', 'selfdriveStateSP', 'modelDataV2SP']
    self.pm_services_ext = ['carControlSP']

  def initialize_lateral_control(self, lac, CI, dt):
    # The names are carControlSP.fmSteerController's
    self.fm_steer_controller = 'stock'
    if self.CP.lateralTuning.which() == 'torque':
      if self.CP.brand == 'rivian' and self.params.get("FM_SteerController", return_default=True) == STARPILOT_TUNED:
        self.fm_steer_controller = 'starPilot'
        lac = LatControlTorqueStarPilot(self.CP, self.CP_SP, CI, dt, headroom=controller_headroom(self.CP, self.CP_SP))
      elif self.params.get("TorqueControlTune") == 0.0:
        self.fm_steer_controller = 'stockV0'
        lac = LatControlTorqueV0(self.CP, self.CP_SP, CI, dt)

    self.fm_values_status = self.apply_steer_values(lac)
    self.turn_assist = TurnAssistControl(self.CP, self.params)
    return lac

  def apply_steer_values(self, lac) -> str:
    """FM Pilot: gives the saved steering values to the controller, once per drive. Returns carControlSP.fmValuesStatus."""
    if not self.params.get_bool("FM_SteerValuesApply"):
      return 'off'
    # They act inside the StarPilot law and AP's v1 law. V0 has no place for them, and NNLC and the jerk-aware controller replace what they
    # change in the v1 law; the StarPilot controller runs neither.
    if not isinstance(lac, LatControlTorque) or (self.fm_steer_controller == 'stock' and lac.extension.replaces_torque):
      return 'notSupported'
    lac.values, status = SurfaceValues.from_params(lambda key: self.params.get(key, return_default=True), self.CP)
    return status

  def get_params_sp(self, sm: messaging.SubMaster) -> None:
    if time.monotonic() - self._param_update_time > PARAMS_UPDATE_PERIOD:
      self.blinker_pause_lateral.get_params()
      self.lane_centering.get_params()
      self.rivian_offtrack.get_params()
      self.LoC.crawl_guard = self.params.get_bool("FM_CrawlGuard")
      if self.CP.brand == 'rivian' and hasattr(self.LaC, 'wobble_damping'):  # AP's two laws; NNLC and the jerk-aware controller replace what it damps
        self.LaC.wobble_damping.enabled = not self.LaC.extension.replaces_torque and self.params.get_bool("FM_WobbleDamping")

      if self.CP.lateralTuning.which() == 'torque':
        self.lat_delay = get_lat_delay(self.params, sm["lateralDelay"].lateralDelay)

      self._param_update_time = time.monotonic()

  def get_lat_active(self, sm: messaging.SubMaster) -> bool:
    self.lat_active = self._get_lat_active(sm)
    return self.lat_active

  def _get_lat_active(self, sm: messaging.SubMaster) -> bool:
    if self.blinker_pause_lateral.update(sm['carState']):
      return False

    ss_sp = sm['selfdriveStateSP']
    if ss_sp.mads.available:
      return bool(ss_sp.mads.active)

    # MADS not available, use stock state to engage
    return bool(sm['selfdriveState'].active)

  @staticmethod
  def get_lead_data(src: log.RadarState.LeadData) -> dict:
    return {
      'dRel': src.dRel,
      'yRel': src.yRel,
      'vRel': src.vRel,
      'aRel': src.deprecated.aRel,
      'vLead': src.vLead,
      'dPath': src.deprecated.dPath,
      'vLat': src.deprecated.vLat,
      'vLeadK': src.vLeadK,
      'aLeadK': src.aLeadK,
      'fcw': src.deprecated.fcw,
      'status': src.present,
      'aLeadTau': src.aLeadTau,
      'modelProb': src.modelProb,
      'radar': src.radar,
      'radarTrackId': src.radarTrackId,
    }

  def state_control_ext(self, sm: messaging.SubMaster) -> custom.CarControlSP:
    if sm.recv_frame['radarState'] != self._lead_frame:
      self._lead_frame = sm.recv_frame['radarState']
      self._leads = (self.get_lead_data(sm['radarState'].leadOne), self.get_lead_data(sm['radarState'].leadTwo))

    # MADS state
    mads_src = sm['selfdriveStateSP'].mads
    mads = {
      'state': mads_src.state,
      'enabled': mads_src.enabled,
      'active': mads_src.active,
      'available': mads_src.available,
    }

    # ICBM state
    icbm_src = sm['selfdriveStateSP'].intelligentCruiseButtonManagement
    icbm = {
      'state': icbm_src.state,
      'sendButton': icbm_src.sendButton,
      'vTarget': icbm_src.vTarget,
    }

    # Lane centering, for the on-screen indicator only
    lane_centering = {
      'active': bool(self.lane_centering.active),
      'holding': bool(self.lane_centering.holding),
      'correction': float(self.lane_centering.correction),
      'offset': float(self.lane_centering.center_error),
      'clipped': bool(self.lane_centering.clipped),
      'singleLine': bool(self.lane_centering.single_line),
      'lineSide': int(self.lane_centering.line_side),
    }

    return custom.CarControlSP.new_message(leadOne=self._leads[0], leadTwo=self._leads[1], mads=mads,
                                           intelligentCruiseButtonManagement=icbm, laneCentering=lane_centering,
                                           fmCrawlGuard=self.LoC.crawl_guard_acted, **self.fm_steering_log())

  def fm_steering_log(self) -> dict:
    """FM Pilot's steering fields of carControlSP for this frame, after LaC.update. For logs only."""
    return {
      'fmSteerController': self.fm_steer_controller,
      'fmValuesStatus': self.fm_values_status,
      'fmValuesActive': self.fm_values_status == 'applied' and self.LaC.fm_values_active,
      'fmTorqueHeadroom': float(self.LaC.steer_max),
      'fmWobbleDamping': self.LaC.wobble_damping.weight if hasattr(self.LaC, 'wobble_damping') else 0.0,
      **self.turn_assist.log_fields(self.LaC),
    }

  @staticmethod
  def publish_ext(CC_SP: custom.CarControlSP, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    cc_sp_send = messaging.new_message('carControlSP')
    cc_sp_send.valid = sm['carState'].canValid
    cc_sp_send.carControlSP = CC_SP

    pm.send('carControlSP', cc_sp_send)

  def run_ext(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    CC_SP = self.state_control_ext(sm)
    self.publish_ext(CC_SP, sm, pm)
