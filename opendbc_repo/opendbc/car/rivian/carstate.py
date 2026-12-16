import copy
from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import CarStateBase, V_CRUISE_MAX
from opendbc.car.rivian.torque_rt import refused_torque_parser
from opendbc.car.rivian.values import DBC, GEAR_MAP, RivianFlags
from opendbc.car.common.conversions import Conversions as CV
from opendbc.sunnypilot.car.rivian.carstate_ext import CarStateExt
from opendbc.sunnypilot.car.rivian.speed_limit import CameraSpeedLimit
from opendbc.car.carlog import carlog
from opendbc.car.rivian.fm_front_objects import FrontObjectList

GearShifter = structs.CarState.GearShifter

# EPAS torque-overlay fault (ToiFlt) held this long while the angle channel is not steering: the EPAS is ignoring our
# torque requests. Debounced so a single-frame glitch does not drop lateral, and so a latch the controller clears
# (within a few frames) does not flash the warning.
TOI_FAULT_FRAMES = 30  # 0.3 s at 100 Hz

# FM Pilot: the stock ACM's ACM_Status on the front-object network, as the dual-intercept harness's red panda receives it
# from the ACM side (bus 6). Its ACM_Unkown1 is often 1 there (always 0 on primary; route 0000010e--df3403a37f), so the
# copy sent on front-object keeps that field.
FRONT_OBJECT_ACM_BUS = 6
FRONT_OBJECT_STALE_NS = 50_000_000  # older than this (e.g. the red panda is gone): the field falls back to 0
# its parser's slot: AP uses Bus.pt/adas/cam, Bus.main (refused torque, bus 192) and Bus.alt (park-assist, carstate_ext)
FRONT_OBJECT_PARSER = Bus.chassis
# FM Pilot (Rivian sensor logging, from FM Pilot c6f282951): the park-assist ultrasonics on the red panda's park-assist
# tap (bus 5), dual-intercept harness only
PARK_ASSIST_TAP_BUS = 5
PARK_ASSIST_PARSER = Bus.body
PARK_ASSIST_STALE_NS = 100_000_000  # 50 Hz: older than this (the red panda gone) reads as no data
# FM Pilot: Rivian's windshield camera lane lines on the red panda's front-object tap (bus 4, camera side), checked
# with the frames' AUTOSAR E2E CRC and counter (rivian_front_object.dbc). The object list (7 more 64-byte frames at
# 33 Hz) is taken raw from the same parser's updates and decoded once per whole cycle (FrontCameraParser,
# fm_front_objects.py). Dual-intercept harness only.
FRONT_CAMERA_BUS = 4
FRONT_CAMERA_PARSER = Bus.party
FRONT_CAMERA_DBC = "rivian_front_object"
FRONT_CAMERA_STALE_NS = 150_000_000  # 33 Hz: older than this (the red panda gone, or frames failing the CRC) = no data
FRONT_CAMERA_MSGS = {"FO_LaneLines": "FO_LaneLeftDetected", "FO_LaneOuter": "FO_OuterLeftDetected"}
# FM Pilot Soft Final Stop feedback (logged in fmCarState): the VDM's friction-brake request and hold phase (0x152
# VDM_OutputSignals, 100 Hz) and the ESP's applied friction torque (0x208 ESP_Status, 50 Hz) on the primary bus, read in
# their own parser so a missing frame never makes CAN invalid (the checksum is still checked, a bad frame is dropped;
# this DBC sets up no counters). Any Rivian. Its slot: FM Pilot used Bus.main, which AP uses for the refused-torque echo.
BRAKE_FEEDBACK_PARSER = Bus.loopback
BRAKE_FEEDBACK_MSGS = {"VDM_OutputSignals": "VDM_LfcRequestType", "ESP_Status": "ESP_BrkTrq"}
BRAKE_FEEDBACK_STALE_NS = 100_000_000  # older than this = not fresh
# all 12 sensors, Frankie's Dec 3 map (laser + blanking each by hand)
PARK_SIGNALS = {"PAM_FrontLeft": ("PAM_FrontLeftSide", "PAM_FrontLeftCorner", "PAM_FrontLeftMiddle"),
                "PAM_FrontRight": ("PAM_FrontRightMiddle", "PAM_FrontRightCorner", "PAM_FrontRightSide"),
                "PAM_RearLeft": ("PAM_RearLeftMiddle", "PAM_RearLeftCorner", "PAM_RearLeftSide"),
                "PAM_RearRight": ("PAM_RearRightSide", "PAM_RearRightCorner", "PAM_RearRightMiddle")}

# EVPilot (a84cb5f49): the driver ends ACC with the brake, the stalk (any position off idle), or by leaving Drive, a door
# or the seatbelt. On CAN the brake shows 19-30 ms before the ACM leaves ACC, so 0.5 s of look-back covers it.
ACM_SELF_EXIT_LOOKBACK_FRAMES = 50
ACM_SELF_EXIT_MIN_SPEED = 1.  # m/s, not at standstill, where the ACM has its own hold timeouts


class OptionalParser(CANParser):
  """A parser that never makes CAN invalid: the front-object network is only there with the red panda."""
  @property
  def can_valid(self) -> bool:
    return True

  @property
  def bus_timeout(self) -> bool:
    return False


class FrontCameraParser(OptionalParser):
  """The front-camera parser (lane lines); also hands the object list's raw frames to front_objects, which decodes a
  whole cycle once instead of the parser decoding every frame. The reader runs in card at 100 Hz with the red panda
  whatever the settings, so it is fail-safe: an error is logged once, the list reads None and the reader starts afresh."""
  def __init__(self, dbc_name, messages, bus):
    super().__init__(dbc_name, messages, bus)
    self.front_objects = FrontObjectList()
    self.front_objects_failed = False  # an error was logged (once per card run)

  def update(self, strings, sendcan: bool = False):
    if strings and not isinstance(strings[0], list | tuple):
      strings = [strings]
    try:
      self.front_objects.collect(strings, self.bus)
    except Exception:
      self._objects_failed()
    return super().update(strings, sendcan)

  def objects(self):
    """The camera's last whole object cycle (fm_front_objects.FrontObjectList.update), None without one or on an error."""
    try:
      return self.front_objects.update()
    except Exception:
      self._objects_failed()
      return None

  def _objects_failed(self) -> None:
    if not self.front_objects_failed:
      self.front_objects_failed = True
      carlog.exception("FM Pilot: Rivian camera object list failed, starting it afresh (logged once)")
    self.front_objects = FrontObjectList()


class CarState(CarStateBase, CarStateExt):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    CarStateExt.__init__(self, CP, CP_SP)
    self.last_speed = V_CRUISE_MAX

    self.acm_lka_hba_cmd: dict | None = None
    self.sccm_wheel_touch: dict | None = None
    self.vdm_adas_status: list[dict] | None = None
    self.hands_on_level = 0
    self.eac_status = 0
    self.eac_error_code = 0
    self.toi_fault_frames = 0
    # not 0 while the ACM is not ready to take ACC (e.g. the first ~60 s after the truck wakes), see carcontroller
    self.acm_fault_supervisor_state = 0
    # EPAS torque-overlay fault as reported this frame; the controller releases the TOI request to clear it
    self.toi_fault = False
    # the panda refused a torque frame this update (its echo comes back on bus 192)
    self.torque_tx_refused = False
    # EPAS taking torque (ToiActive); the controller releases the TOI request when it stops without a ToiFlt
    self.toi_active = False
    # set by the controller: the EPAS has been ignoring our torque and releasing the request did not bring it back
    self.toi_dropout_warn = False
    # FM Pilot: the stock ACM's ACM_Unkown1 on front-object (bus 6), 0 when not fresh
    self.acm_unknown1_fo = 0
    # FM Pilot (fmCarState, selfdrive/car/fm_car_state.py): the red panda's Rivian sensors, dual-intercept harness only.
    # Ultrasonic distances in m by signal name (5.1 = nothing), fresh messages only; None without data
    self.park_sensors: dict | None = None
    # Rivian's camera lane lines, {message: {signal: value}} for the fresh ones (FRONT_CAMERA_MSGS)
    self.front_camera: dict = {}
    # Rivian's camera object list, the last whole cycle (fm_front_objects.py); None when not fresh
    self.front_objects = None
    # FM Pilot Soft Final Stop feedback: 0x152 + 0x208 signals by name while both are fresh, else None
    self.brake_feedback: dict | None = None
    # the speed limit the truck's camera shows on the dash, held through blanks (see speed_limit.py)
    self.camera_speed_limit = CameraSpeedLimit()
    # EVPilot: the stock ACM leaving ACC on its own (see carFaultedNonCritical below)
    self.cruise_enabled_prev = False
    self.frames_since_driver_exit_input = ACM_SELF_EXIT_LOOKBACK_FRAMES

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    cp_adas = can_parsers[Bus.adas]
    cp_refused = can_parsers[Bus.main]
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    # Vehicle speed
    ret.vEgoRaw = cp.vl["ESP_Status"]["ESP_Vehicle_Speed"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = abs(ret.vEgoRaw) < 0.01
    conversion = CV.KPH_TO_MS if cp_adas.vl["Cluster"]["Cluster_Unit"] == 0 else CV.MPH_TO_MS
    ret.vEgoCluster = cp_adas.vl["Cluster"]["Cluster_VehicleSpeed"] * conversion

    # Gas pedal
    ret.gasPressed = cp.vl["VDM_PropStatus"]["VDM_AcceleratorPedalPosition"] > 0

    # Brake pedal
    ret.brakePressed = cp.vl["iBESP2"]["iBESP2_BrakePedalApplied"] == 1

    # Steering wheel
    ret.steeringAngleDeg = cp.vl["EPAS_AdasStatus"]["EPAS_InternalSas"]
    ret.steeringRateDeg = cp.vl["EPAS_AdasStatus"]["EPAS_SteeringAngleSpeed"]
    ret.steeringTorque = cp.vl["EPAS_SystemStatus"]["EPAS_TorsionBarTorque"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > 1.0, 5)

    # EPAS_HandsOnLevel: 1 = normal/hands-on; any other value is a car-reported hands-off fault
    hands_on_level = cp.vl["EPAS_SystemStatus"]["EPAS_HandsOnLevel"]
    self.toi_fault = cp.vl["EPAS_SystemStatus"]["H_CAN_EPSS_ToiFlt"] != 0
    # Report a latched ToiFlt only once it persists, and with the angle harness not while the angle channel is steering
    # (the torque overlay is not in use then). It was silent on the harness before: the EPAS ignored every torque
    # request for ~20 s with no alert (route 4440a486580ed7c6/00000112 seg 15-16).
    toi_fault = self.toi_fault
    if self.CP.flags & RivianFlags.ANGLE_HARNESS:
      toi_fault = toi_fault and cp.vl["EPAS_AdasStatus"]["EPAS_EacStatus"] != 2
    self.toi_fault_frames = self.toi_fault_frames + 1 if toi_fault else 0
    toi_fault_persists = self.toi_fault_frames > TOI_FAULT_FRAMES or self.toi_dropout_warn
    self.toi_active = cp.vl["EPAS_SystemStatus"]["H_CAN_EPSS_ToiActive"] != 0
    ret.steerFaultTemporary = toi_fault_persists or hands_on_level != 1

    if self.CP.flags & RivianFlags.ANGLE_HARNESS:
      # angle-harness EAC fault semantics (xnor rx-dev): the stock ACM shows EAC errors while
      # inactive, so only fault while the EAC is actively steering. Gated on the harness flag
      # pending validation that stock trucks never report EacStatus 4 / error 12.
      eac_status = cp.vl["EPAS_AdasStatus"]["EPAS_EacStatus"]
      ret.steerFaultPermanent = eac_status == 4
      ret.steerFaultTemporary = (eac_status == 2 and cp.vl["EPAS_AdasStatus"]["EPAS_EacErrorCode"] != 0) or toi_fault_persists
      # EPAS reports a dedicated error when the driver overrides the angle steering request
      ret.steeringDisengage = eac_status == 2 and cp.vl["EPAS_AdasStatus"]["EPAS_EacErrorCode"] == 12  # EPAS_Hands_On_Detn_Err

    # Cruise state
    ret.cruiseState.enabled = cp_cam.vl["ACM_Status"]["ACM_FeatureStatus"] == 1
    # TODO: find cruise set speed on CAN
    ret.cruiseState.speed = self.last_speed * CV.KPH_TO_MS
    if not self.CP.openpilotLongitudinalControl:
      ret.cruiseState.speed = -1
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

    # Blindspot
    # ret.leftBlindspot = False
    # ret.rightBlindspot = False

    # AEB
    ret.stockAeb = cp_cam.vl["ACM_AebRequest"]["ACM_EnableRequest"] != 0

    # EVPilot (a84cb5f49): the stock ACM sometimes leaves ACC on its own while cruising, with no fault flag on CAN
    # (camera/radar condition, an internal check). The truck shows its own message; flag it so openpilot can say why it
    # disengaged. carFaultedNonCritical: set for one frame, on the frame cruise ends with no driver input in the look-back.
    stalk_used = any(int(r) != 0 for r in cp.vl_all["VDM_AdasSts"]["VDM_UserAdasRequest"])
    driver_exit_input = (ret.brakePressed or stalk_used or ret.gearShifter != GearShifter.drive or
                         ret.doorOpen or ret.seatbeltUnlatched)
    self.frames_since_driver_exit_input = 0 if driver_exit_input else \
      min(self.frames_since_driver_exit_input + 1, ACM_SELF_EXIT_LOOKBACK_FRAMES)
    ret.carFaultedNonCritical = (self.cruise_enabled_prev and not ret.cruiseState.enabled and not ret.accFaulted and
                                 ret.vEgo > ACM_SELF_EXIT_MIN_SPEED and
                                 self.frames_since_driver_exit_input >= ACM_SELF_EXIT_LOOKBACK_FRAMES)
    self.cruise_enabled_prev = ret.cruiseState.enabled

    # Messages needed by carcontroller
    self.acm_fault_supervisor_state = int(cp_cam.vl["ACM_Status"]["ACM_FaultSupervisorState"])
    cp_fo = can_parsers.get(FRONT_OBJECT_PARSER)
    self.acm_unknown1_fo = 0
    if cp_fo is not None:
      seen = cp_fo.ts_nanos["ACM_Status"]["ACM_Unkown1"]
      if seen > 0 and cp_fo._last_update_nanos - seen < FRONT_OBJECT_STALE_NS:
        self.acm_unknown1_fo = int(cp_fo.vl["ACM_Status"]["ACM_Unkown1"])
    cp_pa = can_parsers.get(PARK_ASSIST_PARSER)
    self.park_sensors = None
    if cp_pa is not None:
      sensors = {}
      for msg, sigs in PARK_SIGNALS.items():
        seen = cp_pa.ts_nanos[msg][sigs[0]]
        if seen > 0 and cp_pa._last_update_nanos - seen < PARK_ASSIST_STALE_NS:
          sensors.update({k: float(cp_pa.vl[msg][k]) for k in sigs})
      self.park_sensors = sensors or None
    cp_fc = can_parsers.get(FRONT_CAMERA_PARSER)
    self.front_camera = {}
    self.front_objects = None
    if cp_fc is not None:
      for msg, sig in FRONT_CAMERA_MSGS.items():
        seen = cp_fc.ts_nanos[msg][sig]
        if seen > 0 and cp_fc._last_update_nanos - seen < FRONT_CAMERA_STALE_NS:
          self.front_camera[msg] = copy.copy(cp_fc.vl[msg])
      self.front_objects = cp_fc.objects() if isinstance(cp_fc, FrontCameraParser) else None
    cp_bf = can_parsers.get(BRAKE_FEEDBACK_PARSER)
    self.brake_feedback = None
    if cp_bf is not None:
      seen = [cp_bf.ts_nanos[msg][sig] for msg, sig in BRAKE_FEEDBACK_MSGS.items()]
      if all(ts > 0 and cp_bf._last_update_nanos - ts < BRAKE_FEEDBACK_STALE_NS for ts in seen):
        self.brake_feedback = {**cp_bf.vl["VDM_OutputSignals"], **cp_bf.vl["ESP_Status"]}
    self.acm_lka_hba_cmd = copy.copy(cp_cam.vl["ACM_lkaHbaCmd"])
    if not (self.CP.flags & RivianFlags.GEN2):
      self.sccm_wheel_touch = copy.copy(cp.vl["SCCM_WheelTouch"])
    # This message can lag and send two messages at once, make sure we forward all of them
    adas_status_msgs = cp.vl_all["VDM_AdasSts"]
    self.vdm_adas_status = [dict(zip(adas_status_msgs, vals, strict=True)) for vals in zip(*adas_status_msgs.values(), strict=True)]
    self.eac_error_code = int(cp.vl["EPAS_AdasStatus"]["EPAS_EacErrorCode"])
    self.eac_status = int(cp.vl["EPAS_AdasStatus"]["EPAS_EacStatus"])
    self.hands_on_level = int(cp.vl["EPAS_SystemStatus"]["EPAS_HandsOnLevel"])
    self.torque_tx_refused = len(cp_refused.vl_all["ACM_lkaHbaCmd"]["ACM_lkaStrToqReq"]) > 0

    # Speed limit read by the truck's camera, the "car" source for the speed limit settings
    tsr = cp_adas.vl["ACM_tsrCmd"]
    ret_sp.speedLimit = self.camera_speed_limit.update(tsr["ACM_tsrSpdDisClsMain"], tsr["ACM_tsrStatus"], conversion, ret.vEgo,
                                                       ret.gearShifter == GearShifter.park, ret.steeringAngleDeg)

    CarStateExt.update_ext(self, ret, can_parsers)

    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    parsers = {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      # ACM_tsrCmd (camera speed limit) is optional: NaN frequency, so a truck that does not send it keeps canValid
      Bus.adas: CANParser(DBC[CP.carFingerprint][Bus.pt], [("ACM_tsrCmd", float('nan'))], 1),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
      Bus.main: refused_torque_parser(DBC[CP.carFingerprint][Bus.pt]),
      **CarStateExt.get_parser(CP, CP_SP),
      # FM Pilot: the brakes' stop feedback for fmCarState (never affects canValid)
      BRAKE_FEEDBACK_PARSER: OptionalParser(DBC[CP.carFingerprint][Bus.pt], [(m, float("nan")) for m in BRAKE_FEEDBACK_MSGS], 0),
    }
    if CP.flags & RivianFlags.DUAL_INTERCEPT:
      parsers[FRONT_OBJECT_PARSER] = OptionalParser(DBC[CP.carFingerprint][Bus.pt], [("ACM_Status", float("nan"))], FRONT_OBJECT_ACM_BUS)
      # FM Pilot: the red panda's Rivian sensors for fmCarState (never affect canValid)
      parsers[PARK_ASSIST_PARSER] = OptionalParser(DBC[CP.carFingerprint][Bus.alt], [(m, float("nan")) for m in PARK_SIGNALS],
                                                   PARK_ASSIST_TAP_BUS)
      parsers[FRONT_CAMERA_PARSER] = FrontCameraParser(FRONT_CAMERA_DBC, [(m, float("nan")) for m in FRONT_CAMERA_MSGS],
                                                       FRONT_CAMERA_BUS)
    return parsers
