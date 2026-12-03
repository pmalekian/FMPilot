import copy
from opendbc.can import CANParser
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.interfaces import CarStateBase, V_CRUISE_MAX
from opendbc.car.rivian.torque_rt import refused_torque_parser
from opendbc.car.rivian.values import DBC, GEAR_MAP, RivianFlags
from opendbc.car.common.conversions import Conversions as CV
from opendbc.sunnypilot.car.rivian.carstate_ext import CarStateExt
from opendbc.car.rivian.fm_merge_watch import MergeWatch

GearShifter = structs.CarState.GearShifter

# FM Pilot angle steering: the stock ACM's ACM_Status on the front-object network, as the red panda receives it from the
# ACM side (bus 6). It differs from the primary copy (ACM_Unkown1 is often 1 there, always 0 on primary; route
# 0000010e--df3403a37f), so the copy we send on front-object starts from this one.
FRONT_OBJECT_ACM_BUS = 6
FRONT_OBJECT_STALE_NS = 50_000_000  # older than this (e.g. the red panda is gone): use the primary copy's fields
# its parser's slot: Bus.alt is the longitudinal kit's park-assist parser (carstate_ext), so not that one
FRONT_OBJECT_PARSER = Bus.chassis
# FM Pilot: Rivian's windshield camera lane lines on the front-object network, camera side (bus 4, CAN FD)
FRONT_CAMERA_BUS = 4
FRONT_CAMERA_PARSER = Bus.party
FRONT_CAMERA_DBC = "rivian_front_object"
FRONT_CAMERA_STALE_NS = 150_000_000  # 33 Hz
FRONT_CAMERA_MSGS = {"FO_LaneLines": "FO_LaneLeftDetected", "FO_LaneOuter": "FO_OuterLeftDetected",
                     **{f"FO_Objects{i}": f"FO_Obj{2 * i}Dist" for i in range(7)}}
# FM Pilot Curb Guard: the front park-assist ultrasonics on the red panda's park-assist tap (bus 5)
PARK_ASSIST_TAP_BUS = 5
PARK_ASSIST_PARSER = Bus.body
PARK_ASSIST_STALE_NS = 100_000_000  # 50 Hz: older than this (the red panda gone) reads as no data
# all 12 sensors, Frankie's Dec 3 map (laser + blanking each by hand; Dec 2 had the front corner and middle swapped)
PARK_SIGNALS = {"PAM_FrontLeft": ("PAM_FrontLeftSide", "PAM_FrontLeftCorner", "PAM_FrontLeftMiddle"),
                "PAM_FrontRight": ("PAM_FrontRightMiddle", "PAM_FrontRightCorner", "PAM_FrontRightSide"),
                "PAM_RearLeft": ("PAM_RearLeftMiddle", "PAM_RearLeftCorner", "PAM_RearLeftSide"),
                "PAM_RearRight": ("PAM_RearRightSide", "PAM_RearRightCorner", "PAM_RearRightMiddle")}


class OptionalParser(CANParser):
  """A parser that never makes CAN invalid: the front-object network is only there with the red panda, and losing it
  must fall back to torque steering, not end openpilot's control with a CAN error."""
  @property
  def can_valid(self) -> bool:
    return True

  @property
  def bus_timeout(self) -> bool:
    return False

# EPAS torque-overlay fault (ToiFlt) held this long: the EPAS is ignoring our torque requests. Debounced so a
# single-frame glitch does not drop lateral, and so a latch the controller clears (within a few frames) does not
# flash the warning.
TOI_FAULT_FRAMES = 30  # 0.3 s at 100 Hz


class CarState(CarStateBase, CarStateExt):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    CarStateExt.__init__(self, CP, CP_SP)
    self.last_speed = V_CRUISE_MAX

    self.acm_lka_hba_cmd: dict | None = None
    self.sccm_wheel_touch: dict | None = None
    self.vdm_adas_status: list[dict] | None = None
    # the panda refused a torque frame this update (its echo comes back on bus 192)
    self.torque_tx_refused = False
    # EPAS torque-overlay fault as reported this frame; the controller releases the TOI request to clear it
    self.toi_fault = False
    self.toi_fault_frames = 0
    # EPAS taking torque (ToiActive); the controller releases the TOI request when it stops without a ToiFlt
    self.toi_active = False
    # set by the controller: the EPAS has been ignoring our torque and releasing the request did not bring it back
    self.toi_dropout_warn = False
    # not 0 while the ACM is not ready to take ACC (e.g. the first ~60 s after the truck wakes), see carcontroller
    self.acm_fault_supervisor_state = 0
    # FM Pilot angle steering (fm-dev-sync-a, from AdventurePilot dev-a): the EPAS's external angle control state
    self.hands_on_level = 0
    self.eac_status = 0      # EPAS_EacStatus: 1 ready, 2 steering on angle, 4 permanent fault
    self.eac_error_code = 0
    self.acm_status: dict | None = None  # the stock ACM's ACM_Status (bus 2), copied into the one we send
    self.acm_status_fo: dict | None = None  # its front-object copy (bus 6), None when not fresh
    # FM Pilot Curb Guard: ultrasonic distances in m by signal name (5.1 = nothing), only the fresh messages' sensors;
    # None when none is fresh
    self.park_sensors: dict | None = None
    # FM Pilot: Rivian's camera lane lines, {message: {signal: value}} for the fresh ones (FRONT_CAMERA_MSGS)
    self.front_camera: dict = {}
    # FM Pilot Merge Watch: a car close ahead drifting into the lane, from the camera's object list
    self.merge_watch = MergeWatch()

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
    angle_harness = bool(self.CP.flags & RivianFlags.ANGLE_HARNESS)
    eac_status = int(cp.vl["EPAS_AdasStatus"]["EPAS_EacStatus"])
    eac_error_code = int(cp.vl["EPAS_AdasStatus"]["EPAS_EacErrorCode"])
    # with the angle harness, a ToiFlt doesn't count while the angle channel steers (the torque overlay isn't in use)
    toi_fault = self.toi_fault and not (angle_harness and eac_status == 2)
    self.toi_fault_frames = self.toi_fault_frames + 1 if toi_fault else 0
    self.toi_active = cp.vl["EPAS_SystemStatus"]["H_CAN_EPSS_ToiActive"] != 0
    toi_fault_persists = self.toi_fault_frames > TOI_FAULT_FRAMES or self.toi_dropout_warn
    ret.steerFaultTemporary = toi_fault_persists or hands_on_level != 1

    if angle_harness:
      # AdventurePilot dev-a (from xnor's rx-dev): the stock ACM shows EAC errors while inactive, so an EAC error only
      # counts while the EAC is steering; EacStatus 4 is permanent
      ret.steerFaultPermanent = eac_status == 4
      # EPAS_HandsOnLevel above 1 is the driver's hand here (the controller hands over to torque on it), not a fault
      ret.steerFaultTemporary = (eac_status == 2 and eac_error_code != 0) or toi_fault_persists
      # the EPAS reports this error when the driver overrides the angle request
      ret.steeringDisengage = eac_status == 2 and eac_error_code == 12  # EPAS_Hands_On_Detn_Err
    self.eac_status = eac_status
    self.eac_error_code = eac_error_code
    self.hands_on_level = int(hands_on_level)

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

    # Messages needed by carcontroller
    self.acm_fault_supervisor_state = int(cp_cam.vl["ACM_Status"]["ACM_FaultSupervisorState"])
    self.acm_lka_hba_cmd = copy.copy(cp_cam.vl["ACM_lkaHbaCmd"])
    self.acm_status = copy.copy(cp_cam.vl["ACM_Status"])
    cp_fo = can_parsers.get(FRONT_OBJECT_PARSER)
    self.acm_status_fo = None
    if cp_fo is not None:
      seen = cp_fo.ts_nanos["ACM_Status"]["ACM_FeatureStatus"]
      if seen > 0 and cp_fo._last_update_nanos - seen < FRONT_OBJECT_STALE_NS:
        self.acm_status_fo = copy.copy(cp_fo.vl["ACM_Status"])
    cp_fc = can_parsers.get(FRONT_CAMERA_PARSER)
    self.front_camera = {}
    if cp_fc is not None:
      for msg, sig in FRONT_CAMERA_MSGS.items():
        seen = cp_fc.ts_nanos[msg][sig]
        if seen > 0 and cp_fc._last_update_nanos - seen < FRONT_CAMERA_STALE_NS:
          self.front_camera[msg] = copy.copy(cp_fc.vl[msg])
      objs = []
      for i in range(7):
        m = self.front_camera.get(f"FO_Objects{i}")
        if m is None:
          continue
        for k in (2 * i, 2 * i + 1):
          d = m[f"FO_Obj{k}Dist"]
          if d > 0.5:
            objs.append((d, m[f"FO_Obj{k}Lat"], m[f"FO_Obj{k}Speed"], m[f"FO_Obj{k}LatSpeed"]))
      self.merge_watch.update(objs, ret.vEgo, ret.steeringAngleDeg, DT_CTRL)
    cp_pa = can_parsers.get(PARK_ASSIST_PARSER)
    self.park_sensors = None
    if cp_pa is not None:
      sensors = {}
      for msg, sigs in PARK_SIGNALS.items():
        seen = cp_pa.ts_nanos[msg][sigs[0]]
        if seen > 0 and cp_pa._last_update_nanos - seen < PARK_ASSIST_STALE_NS:
          sensors.update({k: float(cp_pa.vl[msg][k]) for k in sigs})
      self.park_sensors = sensors or None
    if not (self.CP.flags & RivianFlags.GEN2):
      self.sccm_wheel_touch = copy.copy(cp.vl["SCCM_WheelTouch"])
    # This message can lag and send two messages at once, make sure we forward all of them
    adas_status_msgs = cp.vl_all["VDM_AdasSts"]
    self.vdm_adas_status = [dict(zip(adas_status_msgs, vals, strict=True)) for vals in zip(*adas_status_msgs.values(), strict=True)]
    self.torque_tx_refused = len(cp_refused.vl_all["ACM_lkaHbaCmd"]["ACM_lkaStrToqReq"]) > 0

    CarStateExt.update_ext(self, ret, can_parsers)

    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    parsers = {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.adas: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 1),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
      Bus.main: refused_torque_parser(DBC[CP.carFingerprint][Bus.pt]),
      **CarStateExt.get_parser(CP, CP_SP),
    }
    if CP.flags & RivianFlags.ANGLE_HARNESS:
      parsers[FRONT_OBJECT_PARSER] = OptionalParser(DBC[CP.carFingerprint][Bus.pt], [("ACM_Status", float("nan"))], FRONT_OBJECT_ACM_BUS)
      parsers[FRONT_CAMERA_PARSER] = OptionalParser(FRONT_CAMERA_DBC, [(m, float("nan")) for m in FRONT_CAMERA_MSGS],
                                                    FRONT_CAMERA_BUS)
      parsers[PARK_ASSIST_PARSER] = OptionalParser(DBC[CP.carFingerprint][Bus.alt], [(m, float("nan")) for m in PARK_SIGNALS],
                                                   PARK_ASSIST_TAP_BUS)
    return parsers
