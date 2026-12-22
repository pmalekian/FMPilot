import copy
from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import CarStateBase
from opendbc.car.rivian.set_speed import SetSpeed
from opendbc.car.rivian.values import DBC, GEAR_MAP, RivianFlags, angle_mode, base_gen1
from opendbc.car.common.conversions import Conversions as CV

GearShifter = structs.CarState.GearShifter

# FM Pilot (dual-intercept angle harness): the stock ACM's ACM_Status on the front-object network, as the red panda
# receives it from the ACM side (bus 6). Its ACM_Unkown1 is often 1 there (always 0 on primary), so the copy we send on
# front-object keeps that field (FM Pilot 3b31a1afa).
FRONT_OBJECT_ACM_BUS = 6
FRONT_OBJECT_STALE_NS = 50_000_000  # older than this (e.g. the red panda is gone): the field falls back to 0
FRONT_OBJECT_PARSER = Bus.chassis
REFUSED_BUS = 192  # bus 0 + 0xC0: frames the panda refused to send
REFUSED_PARSER = Bus.main
# the truck's park-assist network (steering wheel buttons, blind spot), 20 Hz. Both copies are optional: the longitudinal
# kit forwards it to bus 1 with 0x1000 added to the address (what AdventurePilot reads), and the dual-intercept harness's
# red panda taps it on bus 5. The first fresh one is used
PARK_ASSIST_DBC = "rivian_park_assist_can"
PARK_ASSIST_FWD_PARSER, PARK_ASSIST_FWD_BUS = Bus.alt, 1
PARK_ASSIST_TAP_PARSER, PARK_ASSIST_TAP_BUS = Bus.body, 5
PARK_ASSIST_MESSAGES = ("WheelButtons", "BSM_BlindSpotIndicator")
PARK_ASSIST_STALE_NS = 250_000_000
# angle modes: a latched ToiFlt counts as a temporary fault only after this long (AdventurePilot carstate.py)
TOI_FAULT_FRAMES = 30


class OptionalParser(CANParser):
  """A parser that never makes CAN invalid: the front-object and park-assist networks need extra hardware."""
  @property
  def can_valid(self) -> bool:
    return True

  @property
  def bus_timeout(self) -> bool:
    return False


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.set_speed = SetSpeed()
    self.cancel_request = False
    self.toi_fault = self.toi_active = self.toi_unavailable = False
    self.base_gen1 = base_gen1(CP)
    self.angle_mode = angle_mode(CP)
    # FM Pilot angle modes: the rack's angle channel and hands signals (angle_steer.py)
    self.eac_status = 0
    self.eac_error = 0
    self.hands_on_level = 0
    self.wheel_touch = False
    self.acm_unknown1_fo = 0
    self.toi_fault_frames = 0
    self.torque_refused = False
    # FM Pilot stalk steering (AdventurePilot's Rivian Enhanced MADS): a stalk-up click from idle toggles steering
    self.stalk_steering = bool(CP.flags & RivianFlags.STALK_STEERING)
    self.stalk_prev = 0
    self.stalk_state = None  # None, 'pending' (one-frame lookahead), 'lkas' or 'cancel' (held)

    self.acm_lka_hba_cmd: dict | None = None
    self.sccm_wheel_touch: dict | None = None
    self.vdm_adas_status: list[dict] | None = None

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    cp_adas = can_parsers[Bus.adas]
    ret = structs.CarState()

    # Vehicle speed
    ret.vEgoRaw = cp.vl["ESP_Status"]["ESP_Vehicle_Speed"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = abs(ret.vEgoRaw) < 0.01
    metric = cp_adas.vl["Cluster"]["Cluster_Unit"] == 0
    ret.vEgoCluster = cp_adas.vl["Cluster"]["Cluster_VehicleSpeed"] * (CV.KPH_TO_MS if metric else CV.MPH_TO_MS)

    # Gas pedal
    ret.gasPressed = cp.vl["VDM_PropStatus"]["VDM_AcceleratorPedalPosition"] > 0

    # Brake pedal
    ret.brakePressed = cp.vl["iBESP2"]["iBESP2_BrakePedalApplied"] == 1

    # Steering wheel
    ret.steeringAngleDeg = cp.vl["EPAS_AdasStatus"]["EPAS_InternalSas"]
    ret.steeringRateDeg = cp.vl["EPAS_AdasStatus"]["EPAS_SteeringAngleSpeed"]
    ret.steeringTorque = cp.vl["EPAS_SystemStatus"]["EPAS_TorsionBarTorque"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > 1.0, 5)

    ret.steerFaultTemporary = cp.vl["EPAS_AdasStatus"]["EPAS_EacErrorCode"] != 0 or cp.vl["EPAS_SystemStatus"]["H_CAN_EPSS_ToiFlt"] != 0

    if self.base_gen1:
      self.toi_fault = cp.vl["EPAS_SystemStatus"]["H_CAN_EPSS_ToiFlt"] != 0
      self.toi_active = cp.vl["EPAS_SystemStatus"]["H_CAN_EPSS_ToiActive"] != 0
      self.toi_unavailable = cp.vl["EPAS_SystemStatus"]["H_CAN_EPS_ToiUnavailable"] != 0
      # FM Pilot: EPAS_EacErrorCode is about the angle channel (3 / 9 when the wheel moves fast, 12 hands on). The rack
      # keeps applying torque through it, as on AdventurePilot, so it isn't a steering fault (angle_steer.py handles it)
      ret.steerFaultTemporary = self.toi_fault

    if self.angle_mode:
      # FM Pilot angle modes (AdventurePilot's mapping): the angle channel reports its own state. Its errors are
      # the hand-over's business (angle_steer.py), not a fault; a latched ToiFlt must persist before it is one.
      self.eac_status = int(cp.vl["EPAS_AdasStatus"]["EPAS_EacStatus"])
      self.eac_error = int(cp.vl["EPAS_AdasStatus"]["EPAS_EacErrorCode"])
      self.hands_on_level = int(cp.vl["EPAS_SystemStatus"]["EPAS_HandsOnLevel"])
      self.wheel_touch = bool(cp.vl["SCCM_WheelTouch"]["SCCM_WheelTouch_HandsOn"])
      self.toi_fault_frames = self.toi_fault_frames + 1 if self.toi_fault else 0
      ret.steerFaultTemporary = self.toi_fault_frames >= TOI_FAULT_FRAMES
      ret.steerFaultPermanent = self.eac_status == 4

    # Cruise state
    ret.cruiseState.enabled = cp_cam.vl["ACM_Status"]["ACM_FeatureStatus"] == 1
    # the truck's set speed isn't on these buses: kept from the driver's controls (set_speed.py)
    ret.cruiseState.speed = -1
    if self.CP.openpilotLongitudinalControl:
      wheel = self._park_assist(can_parsers, "WheelButtons")
      buttons = None if wheel is None else (wheel["RightButton_RightClick"] == 2, wheel["RightButton_LeftClick"] == 2)
      ret.cruiseState.speed = self.set_speed.update(ret.cruiseState.enabled, ret.vEgoCluster, metric, buttons,
                                                    int(cp.vl["VDM_AdasSts"]["VDM_UserAdasRequest"]) in (3, 4))
    ret.cruiseState.available = True  # cp.vl["VDM_AdasSts"]["VDM_AdasInterfaceStatus"] == 1
    ret.cruiseState.standstill = cp.vl["VDM_AdasSts"]["VDM_AdasVehicleHoldStatus"] == 1

    # ACM_Status->ACM_FaultSupervisorState normally 1, appears to go to 3 when either:
    # 1. car in park/not in drive (normal)
    # 2. something (message from another ECU) ACM relies on is faulty
    #  * ACM_FaultStatus will stay 0 since ACM itself isn't faulted
    # TODO: ACM_FaultStatus hasn't been seen high yet, but log anyway
    ret.accFaulted = (cp_cam.vl["ACM_Status"]["ACM_FaultStatus"] == 1 or
                      # VDM_AdasFaultStatus=Brk_Intv is the default for some reason
                      # VDM_AdasFaultStatus=Cntr_Fault isn't fully understood, but we've seen it in the wild
                      # VDM_AdasFaultStatus=Imps_Cmd was seen when sending it rapidly changing ACC enable commands, or when ACC command drops out
                      cp.vl["VDM_AdasSts"]["VDM_AdasFaultStatus"] in (2, 3))  # 2=Cntr_Fault, 3=Imps_Cmd

    # Gear
    ret.gearShifter = GEAR_MAP.get(int(cp.vl["VDM_PropStatus"]["VDM_Prndl_Status"]), GearShifter.unknown)

    # Doors and seatbelt
    # GEN2 has no CAN signal for these, but stock ACC already handles disengaging
    # door locks prevent opening while driving
    # on standstill, stock ACC disengages when a door is opened or seatbelt is unbuckled
    if not (self.CP.flags & RivianFlags.GEN2):
      ret.doorOpen = any(cp_adas.vl["IndicatorLights"][door] != 2 for door in ("RearDriverDoor", "FrontPassengerDoor", "DriverDoor", "RearPassengerDoor"))
      ret.seatbeltUnlatched = cp.vl["RCM_Status"]["RCM_Status_IND_WARN_BELT_DRIVER"] != 0

    # Blinkers
    ret.leftBlinker = cp_adas.vl["IndicatorLights"]["TurnLightLeft"] in (1, 2)
    ret.rightBlinker = cp_adas.vl["IndicatorLights"]["TurnLightRight"] in (1, 2)

    # Blind spot (AdventurePilot carstate_ext.py): 1 object detected, 2 the truck is warning because that side signals.
    # Without a fresh copy both read False, as before
    blind_spot = self._park_assist(can_parsers, "BSM_BlindSpotIndicator")
    if blind_spot is not None:
      ret.leftBlindspot = blind_spot["BSM_BlindSpotIndicator_Left"] != 0
      ret.rightBlindspot = blind_spot["BSM_BlindSpotIndicator_Right"] != 0

    # AEB
    ret.stockAeb = cp_cam.vl["ACM_AebRequest"]["ACM_EnableRequest"] != 0

    # AE32 is finalized only for the exact GEN1 owner. Availability cannot
    # arm it; it records the actual ACM standby/ACC states, matching native.
    if self.base_gen1 and self.CP.alternativeExperience == 32:
      feature = int(cp_cam.vl["ACM_Status"]["ACM_FeatureStatus"])
      ret.cruiseState.available = feature in (0, 1)
      ret.accFaulted |= feature >= 4
      # The panda's AOL grant drops on these (rivian_stock_aol.h toi_ok): report the pause so the latch survives it and
      # steering comes back by itself. An angle-channel error doesn't drop it (eps_ok)
      ret.steerFaultTemporary |= self.toi_fault or self.toi_unavailable
      ret.steerFaultPermanent = cp.vl["EPAS_AdasStatus"]["EPAS_EacStatus"] == 4
      # UP_1 is the same factual cancel request emitted by riviancan. Do not
      # invent MAIN/LKAS or SET/RES events from availability/cruise changes.
      if self.stalk_steering:
        ret.buttonEvents = self._stalk_events(int(cp.vl["VDM_AdasSts"]["VDM_UserAdasRequest"]), ret.cruiseState.enabled)
      else:
        cancel = cp.vl["VDM_AdasSts"]["VDM_UserAdasRequest"] == 1
        if cancel != self.cancel_request:
          ret.buttonEvents = [structs.CarState.ButtonEvent(type=structs.CarState.ButtonEvent.Type.cancel, pressed=cancel)]
        self.cancel_request = cancel

    # Messages needed by carcontroller
    cp_refused = can_parsers.get(REFUSED_PARSER)
    self.torque_refused = cp_refused is not None and len(cp_refused.vl_all["ACM_lkaHbaCmd"]["ACM_lkaStrToqReq"]) > 0
    cp_fo = can_parsers.get(FRONT_OBJECT_PARSER)
    self.acm_unknown1_fo = 0
    if cp_fo is not None:
      seen = cp_fo.ts_nanos["ACM_Status"]["ACM_Unkown1"]
      if seen > 0 and cp_fo._last_update_nanos - seen < FRONT_OBJECT_STALE_NS:
        self.acm_unknown1_fo = int(cp_fo.vl["ACM_Status"]["ACM_Unkown1"])
    self.acm_lka_hba_cmd = copy.copy(cp_cam.vl["ACM_lkaHbaCmd"])
    if not (self.CP.flags & RivianFlags.GEN2):
      self.sccm_wheel_touch = copy.copy(cp.vl["SCCM_WheelTouch"])
    # This message can lag and send two messages at once, make sure we forward all of them
    adas_status_msgs = cp.vl_all["VDM_AdasSts"]
    self.vdm_adas_status = [dict(zip(adas_status_msgs, vals, strict=True)) for vals in zip(*adas_status_msgs.values(), strict=True)]

    return ret

  @staticmethod
  def _park_assist(can_parsers, message: str) -> dict | None:
    """A park-assist message from the first bus that has a fresh copy, None without one."""
    for slot, name in ((PARK_ASSIST_FWD_PARSER, f"{message}_Fwd"), (PARK_ASSIST_TAP_PARSER, message)):
      parser = can_parsers.get(slot)
      if parser is not None:
        seen = max(parser.ts_nanos[name].values())
        if seen > 0 and parser._last_update_nanos - seen < PARK_ASSIST_STALE_NS:
          return parser.vl[name]
    return None

  def _stalk_events(self, request: int, cruise_engaged: bool) -> list:
    """FM Pilot stalk steering (AdventurePilot carstate_ext.py update_stalk_controls). VDM_UserAdasRequest: 0 idle,
    1 UP_1, 2 UP_2, 3 DOWN_1, 4 DOWN_2. A stalk-up click (UP_1, not UP_2's release) with cruise engaged is the cancel,
    as before; with cruise not engaged it is a steering toggle (lkas), emitted one frame late so that passing UP_1 on
    the way to UP_2 toggles nothing. The panda grants the lateral session on the same click (rivian_stock_aol.h)."""
    Type = structs.CarState.ButtonEvent.Type
    events = []
    if self.stalk_state == 'pending':
      self.stalk_state = None
      if request != 2:
        events.append(structs.CarState.ButtonEvent(type=Type.lkas, pressed=True))
        self.stalk_state = 'lkas'
    if request == 1 and self.stalk_prev not in (1, 2):
      if cruise_engaged:
        events.append(structs.CarState.ButtonEvent(type=Type.cancel, pressed=True))
        self.stalk_state = 'cancel'
      else:
        self.stalk_state = 'pending'
    elif request != 1 and self.stalk_state in ('lkas', 'cancel'):
      events.append(structs.CarState.ButtonEvent(type=Type.lkas if self.stalk_state == 'lkas' else Type.cancel, pressed=False))
      self.stalk_state = None
    self.stalk_prev = request
    return events

  @staticmethod
  def get_can_parsers(CP):
    parsers = {
      # torque frames the panda refused, echoed on bus 192 (torque_guard.py)
      REFUSED_PARSER: OptionalParser(DBC[CP.carFingerprint][Bus.pt], [("ACM_lkaHbaCmd", float("nan"))], REFUSED_BUS),
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.adas: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 1),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
    if not (CP.flags & RivianFlags.GEN2):
      parsers[PARK_ASSIST_FWD_PARSER] = OptionalParser(PARK_ASSIST_DBC, [(f"{m}_Fwd", float("nan")) for m in PARK_ASSIST_MESSAGES],
                                                       PARK_ASSIST_FWD_BUS)
    if CP.flags & RivianFlags.DUAL_INTERCEPT:
      parsers[PARK_ASSIST_TAP_PARSER] = OptionalParser(PARK_ASSIST_DBC, [(m, float("nan")) for m in PARK_ASSIST_MESSAGES],
                                                       PARK_ASSIST_TAP_BUS)
      parsers[FRONT_OBJECT_PARSER] = OptionalParser(DBC[CP.carFingerprint][Bus.pt], [("ACM_Status", float("nan"))], FRONT_OBJECT_ACM_BUS)
    return parsers
