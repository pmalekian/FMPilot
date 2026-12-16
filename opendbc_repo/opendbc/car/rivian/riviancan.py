from opendbc.car.crc import CRC8J1850


def create_lka_steering(packer, frame, acm_lka_hba_cmd, apply_torque, enabled, active, mads):
  # forward auto high beam and speed limit status and nothing else
  values = {s: acm_lka_hba_cmd[s] for s in (
    "ACM_hbaSysState",
    "ACM_hbaLamp",
    "ACM_hbaOnOffState",
    "ACM_slifOnOffState",
  )}

  values |= {
    "ACM_lkaHbaCmd_Counter": frame % 15,  # 0-14 counter (15 states), so % 15 is correct despite the 4-bit field
    "ACM_lkaStrToqReq": apply_torque,
    # TOI request from ext_controller: high only in cooperative-torque mode, blipped
    # low at high angle so the EPAS does not latch ToiFlt
    "ACM_lkaActToi": active,

    "ACM_lkaLaneRecogState": 3 if mads.lka_icon_states else 0,
    "ACM_lkaSymbolState": 3 if mads.lka_icon_states else 0,

    # static values
    "ACM_lkaElkRequest": 0,
    "ACM_ldwlkaOnOffState": 2,  # 2=LKAS+LDW on
    "ACM_elkOnOffState": 1,  # 1=LKAS on
    # TODO: what are these used for?
    "ACM_ldwWarnTypeState": 2,  # always 2
    "ACM_ldwWarnTimingState": 1,  # always 1
    #"ACM_lkaHandsoffDisplayWarning": 1,  # TODO: we can send this when openpilot wants you to pay attention
  }

  return packer.make_can_msg("ACM_lkaHbaCmd", 0, values)


def create_angle_steering(packer, frame, angle, active, bus=0):
  values = {
    "ACM_SteeringControl_Counter": frame % 15,
    "ACM_SteeringAngleRequest": angle,
    "ACM_EacEnabled": active,
    "ACM_HapticRequired": 0
  }

  return packer.make_can_msg("ACM_SteeringControl", bus, values)


def create_acm_status(packer, frame, feature_status, bus=0, unknown1=0):
  # FM Pilot: bus 4 is the dual-intercept harness's front-object copy, it keeps the stock ACM's ACM_Unkown1 there
  values = {
    "ACM_Status_Counter": frame % 15,
    "ACM_FeatureStatus": feature_status,
    "ACM_FaultStatus": 0,
    "ACM_FaultSupervisorState": 0,
    "ACM_Unkown1": unknown1,
  }

  return packer.make_can_msg("ACM_Status", bus, values)


def create_wheel_touch(packer, sccm_wheel_touch, enabled):
  values = {s: sccm_wheel_touch[s] for s in (
    "SCCM_WheelTouch_Counter",
    "SCCM_WheelTouch_HandsOn",
    "SCCM_WheelTouch_Calibration",
    "SCCM_WheelTouch_CapacitiveValue",
    "SCCM_WheelTouch_ResistiveValue",
  )}

  # When only using ACC without lateral, the ACM warns the driver to hold the steering wheel on engagement
  # Tell the ACM that the user is holding the wheel to avoid this warning
  if enabled:
    values["SCCM_WheelTouch_HandsOn"] = 1
    values["SCCM_WheelTouch_CapacitiveValue"] = 100  # only need to send this value, but both are set for consistency

  return packer.make_can_msg("SCCM_WheelTouch", 2, values)


def create_longitudinal(packer, frame, accel, enabled):
  values = {
    "ACM_longitudinalRequest_Counter": frame % 15,  # 0-14 counter (15 states), so % 15 is correct despite the 4-bit field
    "ACM_AccelerationRequest": accel,
    "ACM_PrndRequest": 0,
    "ACM_longInterfaceEnable": 1 if enabled else 0,
    "ACM_VehicleHoldRequest": 0,
  }

  return packer.make_can_msg("ACM_longitudinalRequest", 0, values)


def create_adas_status(packer, vdm_adas_status, interface_status, block_engage=False, cancel_request=False):
  values = {s: vdm_adas_status[s] for s in (
    "VDM_AdasStatus_Counter",
    "VDM_AdasDecelLimit",
    "VDM_AdasDriverAccelPriorityStatus",
    "VDM_AdasFaultStatus",
    "VDM_AdasAccelLimit",
    "VDM_AdasDriverModeStatus",
    "VDM_AdasUnkown1",
    "VDM_AdasInterfaceStatus",
    "VDM_AdasVehicleHoldStatus",
    "VDM_UserAdasRequest",
  )}

  # VDM_UserAdasRequest: 0=IDLE, 1=UP_1, 2=UP_2, 3=DOWN_1, 4=DOWN_2. DOWN_1/DOWN_2 turn stock ACC on: hide them from
  # the ACM while openpilot would refuse to engage. UP_1/UP_2 (cancel) always pass through.
  if block_engage and values["VDM_UserAdasRequest"] in (3, 4):
    values["VDM_UserAdasRequest"] = 0

  if interface_status is not None:
    # with openpilot long the ACM only leaves ACC cleanly when it also sees the driver's cancel (UP_1)
    if interface_status == 1 and cancel_request:
      values["VDM_UserAdasRequest"] = 1
    values["VDM_AdasInterfaceStatus"] = interface_status

  return packer.make_can_msg("VDM_AdasSts", 2, values)


# FM Pilot: CRC-32/AUTOSAR (poly 0xF4ACFB13 reflected, init and xorout 0xFFFFFFFF) for the front-object network's
# AUTOSAR E2E Profile 4 header (rivian_front_object.dbc): bytes 4-7 the data ID (= the CAN ID), bytes 8-11 the CRC,
# big-endian, over bytes 0-7 and 12-63.
def _crc32_autosar_table() -> list[int]:
  table = []
  for i in range(256):
    c = i
    for _ in range(8):
      c = (c >> 1) ^ 0xC8DF352F if c & 1 else c >> 1
    table.append(c)
  return table


CRC32_AUTOSAR = _crc32_autosar_table()


def crc32_autosar(data: bytes | bytearray) -> int:
  crc = 0xFFFFFFFF
  for byte in data:
    crc = CRC32_AUTOSAR[(crc ^ byte) & 0xFF] ^ (crc >> 8)
  return crc ^ 0xFFFFFFFF


def rivian_e2e_crc(address: int, sig, d: bytearray) -> int:
  crc = crc32_autosar(bytes(d[0:8]) + bytes(d[12:64]))
  # a frame whose data ID isn't its own CAN ID fails too
  if int.from_bytes(d[4:8], "big") != address:
    crc ^= 0xFFFFFFFF
  return crc


def rivian_checksum(address: int, sig, d: bytearray) -> int:
  # CRC-8 with the little-endian CAN address prepended to the payload.
  crc = 0
  for byte in address.to_bytes(2, "little") + d[1:]:
    crc = CRC8J1850[crc ^ byte]
  return crc
