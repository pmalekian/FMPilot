"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
from enum import StrEnum

from opendbc.car import Bus, structs
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.rivian.values import DBC
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.sunnypilot.car.rivian.values import RivianFlagsSP

ButtonType = structs.CarState.ButtonEvent.Type

MAX_SET_SPEED = 85 * CV.MPH_TO_MS
MIN_SET_SPEED = 20 * CV.MPH_TO_MS
TSR_SPEED_MAX = 252        # ACM_tsrSpdDisClsMain: 1-252 a limit in cluster units, 0 none shown, 253 unlimited, 254/255 reserved/invalid
TSR_SPEED_UNLIMITED = 253


class CarStateExt:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP

    self.set_speed = 10
    self.increase_button = False
    self.decrease_button = False
    self.distance_button = 0
    self.increase_counter = 0
    self.decrease_counter = 0
    self.stalk = 0
    self.lkas_pending = False
    self.speed_limit = 0.  # m/s, last posted limit from the ACM's sign recognition

  def update_stalk(self, ret: structs.CarState, cp: CANParser) -> list[structs.CarState.ButtonEvent]:
    # VDM_UserAdasRequest: 0 idle, 1 UP_1 (MADS toggle), 2 UP_2 (full pull, cancels)
    req, prev = int(cp.vl["VDM_AdasSts"]["VDM_UserAdasRequest"]), self.stalk
    self.stalk = req
    events = []
    # UP_1 is sent a frame late, so passing through it on the way to UP_2 is not a toggle
    if self.lkas_pending and req != 2:
      events.append(structs.CarState.ButtonEvent(pressed=True, type=ButtonType.lkas))
    # in Disengage mode UP_1 with ACC on only cancels the ACC (card sets alternativeExperience after this is built)
    acc_cancel = ret.cruiseState.enabled and self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE
    self.lkas_pending = req == 1 and prev not in (1, 2) and not acc_cancel
    # UP_2 as altButton2, so car_specific disengages MADS and blocks the cruise engage
    if (req == 2) != (prev == 2):
      events.append(structs.CarState.ButtonEvent(pressed=req == 2, type=ButtonType.altButton2))
    return events

  def update_speed_limit(self, ret: structs.CarState, cp_adas: CANParser) -> float:
    """posted limit from ACM_tsrCmd (0x370, bus 1), m/s. The ACM shows a sign for ~20 s and then sends 0, so hold the
    last one until the next sign; clear it in park and on 'unlimited'. 0 = no limit."""
    tsr = cp_adas.vl["ACM_tsrCmd"]
    value = int(tsr["ACM_tsrSpdDisClsMain"])
    if 1 <= value <= TSR_SPEED_MAX:
      metric = cp_adas.vl["Cluster"]["Cluster_Unit"] == 0
      self.speed_limit = value * (CV.KPH_TO_MS if metric else CV.MPH_TO_MS)
    elif value == TSR_SPEED_UNLIMITED or ret.gearShifter == structs.CarState.GearShifter.park:
      self.speed_limit = 0.
    return self.speed_limit

  def apply_set_speed(self, speed: float, cruise_enabled: bool) -> None:
    """a speed limit change the driver didn't deny (carcontroller, from longitudinalPlanSP.speedLimit.follow)"""
    if cruise_enabled and speed > 0:
      self.set_speed = max(MIN_SET_SPEED, min(speed, MAX_SET_SPEED))

  def update_longitudinal_upgrade(self, ret: structs.CarState, can_parsers: dict[StrEnum, CANParser]) -> None:
    cp_park = can_parsers[Bus.alt]
    cp_adas = can_parsers[Bus.adas]
    cp = can_parsers[Bus.pt]

    prev_increase_button = self.increase_button
    prev_decrease_button = self.decrease_button

    if self.CP.openpilotLongitudinalControl:
      # distance scroll wheel
      right_scroll = cp_park.vl["WheelButtons_Fwd"]["RightButton_Scroll"]
      if right_scroll != 255:
        if self.distance_button != right_scroll:
          ret.buttonEvents = [structs.CarState.ButtonEvent(pressed=False, type=ButtonType.gapAdjustCruise)]
        self.distance_button = right_scroll

      # button logic for set-speed
      self.increase_button = cp_park.vl["WheelButtons_Fwd"]["RightButton_RightClick"] == 2
      self.decrease_button = cp_park.vl["WheelButtons_Fwd"]["RightButton_LeftClick"] == 2

      self.increase_counter = self.increase_counter + 1 if self.increase_button else 0
      self.decrease_counter = self.decrease_counter + 1 if self.decrease_button else 0

      metric = cp_adas.vl["Cluster"]["Cluster_Unit"] == 0
      conversion = CV.KPH_TO_MS if metric else CV.MPH_TO_MS
      long_press_step = 10.0 if metric else 5.0
      set_speed_converted = self.set_speed * (CV.MS_TO_KPH if metric else CV.MS_TO_MPH)

      if self.increase_button:
        if self.increase_counter % 66 == 0:
          self.set_speed = (int(math.ceil((set_speed_converted + 1) / long_press_step)) * long_press_step) * conversion
        elif not prev_increase_button:
          self.set_speed += conversion

      if self.decrease_button:
        if self.decrease_counter % 66 == 0:
          self.set_speed = (int(math.floor((set_speed_converted - 1) / long_press_step)) * long_press_step) * conversion
        elif not prev_decrease_button:
          self.set_speed -= conversion

      if not ret.cruiseState.enabled:
        self.set_speed = ret.vEgoCluster

      # VDM_UserAdasRequest: 0=IDLE, 1=UP_1, 2=UP_2, 3=DOWN_1, 4=DOWN_2
      stalk_down = int(cp.vl["VDM_AdasSts"]["VDM_UserAdasRequest"]) in (3, 4)
      if stalk_down:
        # Mimic Rivian ACC: stalk down sets speed to current speed (never decreases)
        self.set_speed = max(self.set_speed, ret.vEgoCluster)

      self.set_speed = max(MIN_SET_SPEED, min(self.set_speed, MAX_SET_SPEED))
      ret.cruiseState.speed = self.set_speed

    if self.CP_SP.flags & RivianFlagsSP.LONGITUDINAL_HARNESS_UPGRADE:
      ret.leftBlindspot = cp_park.vl["BSM_BlindSpotIndicator_Fwd"]["BSM_BlindSpotIndicator_Left"] != 0
      ret.rightBlindspot = cp_park.vl["BSM_BlindSpotIndicator_Fwd"]["BSM_BlindSpotIndicator_Right"] != 0

  def update_ext(self, ret: structs.CarState, can_parsers: dict[StrEnum, CANParser]) -> None:
    if self.CP_SP.flags & RivianFlagsSP.LONGITUDINAL_HARNESS_UPGRADE:
      self.update_longitudinal_upgrade(ret, can_parsers)

    if self.CP_SP.flags & RivianFlagsSP.ENHANCED_MADS and (events := self.update_stalk(ret, can_parsers[Bus.pt])):
      ret.buttonEvents = [*(e.to_dict() for e in ret.buttonEvents), *events]  # copied, a capnp list is wiped on reassign

  @staticmethod
  def get_parser(CP, CP_SP) -> dict[StrEnum, CANParser]:
    messages = {}

    if CP_SP.flags & RivianFlagsSP.LONGITUDINAL_HARNESS_UPGRADE:
      messages[Bus.alt] = CANParser(DBC[CP.carFingerprint][Bus.alt], [], 1)

    return messages
