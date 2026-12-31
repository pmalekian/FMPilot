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
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.livedelay.helpers import get_lat_delay
from openpilot.sunnypilot.modeld_v2.modeld_base import ModelStateBase
from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral
from openpilot.sunnypilot.selfdrive.controls.lib.fm_low_speed import LowSpeedSettings
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.controller import LatControlTorqueStarPilot
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.live_settings import APPLY_KEY, CONTROLLER_KEY, SavedSettings, ValuesRamp
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.values import SurfaceValues
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.controls import TurnAssistControl
from openpilot.sunnypilot.selfdrive.controls.lib.lane_centering import LaneCenteringController
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0
from openpilot.sunnypilot.selfdrive.controls.lib.rivian_offtrack import RivianOfftrack

STARPILOT_TUNED = 1  # FM_SteerController. Any other value is the stock AdventurePilot controller
SWITCH_IDLE_TIME = 0.5  # s without steering before a controller picked while driving takes over


class ControlsExt(ModelStateBase):
  def __init__(self, CP: structs.CarParams, params: Params):
    ModelStateBase.__init__(self)
    self.CP = CP
    self.params = params
    self._param_update_time: float = 0.0
    self.blinker_pause_lateral = BlinkerPauseLateral()
    self.lane_centering = LaneCenteringController(params)
    self.rivian_offtrack = RivianOfftrack(CP, params)
    self.low_speed = LowSpeedSettings(CP, params, DT_CTRL)
    self.steering_idle_time = 0.0
    self.lat_active = False
    self._lead_frame = -1
    self._leads: tuple[dict, dict] = ({}, {})

    cloudlog.info("controlsd_ext is waiting for CarParamsSP")
    self.CP_SP = messaging.log_from_bytes(params.get("CarParamsSP", block=True), custom.CarParamsSP)
    cloudlog.info("controlsd_ext got CarParamsSP")

    self.sm_services_ext = ['radarState', 'selfdriveStateSP', 'modelDataV2SP']
    self.pm_services_ext = ['carControlSP']

  def initialize_lateral_control(self, lac, CI, dt):
    self.steering_settings = SavedSettings(self.params) if self.CP.lateralTuning.which() == 'torque' else None
    self.v0_tune = self.params.get("TorqueControlTune") == 0.0  # for the drive
    lac = self.create_torque_controller(lac, CI, dt)
    self.turn_assist = TurnAssistControl(self.CP, self.params)
    return lac

  def _wanted_controller(self) -> str:
    """FM Pilot: the names are carControlSP.fmSteerController's."""
    if self.CP.brand == 'rivian' and self.steering_settings is not None and self.steering_settings.get(CONTROLLER_KEY) == STARPILOT_TUNED:
      return 'starPilot'
    return 'stockV0' if self.v0_tune and self.CP.lateralTuning.which() == 'torque' else 'stock'

  def create_torque_controller(self, stock, CI, dt):
    """stock: a LatControl for the stock controller, None to make one."""
    self.fm_steer_controller = self._wanted_controller()
    if self.fm_steer_controller == 'starPilot':
      lac = LatControlTorqueStarPilot(self.CP, self.CP_SP, CI, dt, headroom=controller_headroom(self.CP, self.CP_SP))
    elif self.fm_steer_controller == 'stockV0':
      lac = LatControlTorqueV0(self.CP, self.CP_SP, CI, dt)
    else:
      lac = LatControlTorque(self.CP, self.CP_SP, CI, dt) if stock is None else stock
    values, self.fm_values_status = self.saved_steer_values(lac)
    self.values_ramp = ValuesRamp(values, dt)
    if isinstance(lac, LatControlTorque):
      lac.values = values
    return lac

  def update_live_steering(self, lac, CI, lat_active: bool, v_ego: float, curvature: float):
    """FM Pilot: the steering settings that can change while driving, every frame. Returns the lateral controller to go on with: a new one only
    once openpilot hasn't steered for half a second."""
    self.low_speed.update()
    if self.steering_settings is None:
      return lac
    changed = self.steering_settings.update()
    self.steering_idle_time = 0.0 if lat_active else self.steering_idle_time + DT_CTRL
    if self._wanted_controller() != self.fm_steer_controller and self.steering_idle_time > SWITCH_IDLE_TIME:
      old, lac = lac, self.create_torque_controller(None, CI, lac.dt)
      lac.continue_from(old.torque_params, v_ego, curvature)
      self._param_update_time = 0.0  # wobble damping is an attribute of the controller: read it now
      cloudlog.warning(f"FM Pilot: steering controller {self.fm_steer_controller}, saved values {self.fm_values_status}")
    elif changed:
      values, self.fm_values_status = self.saved_steer_values(lac)
      self.values_ramp.aim(values)
      cloudlog.warning(f"FM Pilot: saved steering values {self.fm_values_status}")
    if isinstance(lac, LatControlTorque):
      lac.values = self.values_ramp.update()
    return lac

  def saved_steer_values(self, lac) -> tuple[SurfaceValues | None, str]:
    """FM Pilot: the saved steering values for this controller, and carControlSP.fmValuesStatus."""
    if self.steering_settings is None:
      return None, 'notSupported' if self.params.get_bool(APPLY_KEY) else 'off'
    if not self.steering_settings.get(APPLY_KEY):
      return None, 'off'
    # They act inside the StarPilot law and AP's v1 law. V0 has no place for them, and NNLC and the jerk-aware controller replace what they
    # change in the v1 law; the StarPilot controller runs neither.
    if not isinstance(lac, LatControlTorque) or (self.fm_steer_controller == 'stock' and lac.extension.replaces_torque):
      return None, 'notSupported'
    return SurfaceValues.from_params(self.steering_settings.get, self.CP)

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
