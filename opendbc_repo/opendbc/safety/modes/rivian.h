#pragma once

#include "opendbc/safety/declarations.h"

// FM Pilot (fm-evp-lead): EVPilot's Rivian safety, plus one mode for the dual-intercept angle harness's external red
// panda on the front-object network. With SECONDARY_TX that panda may send nothing but the matching copies of
// ACM_SteeringControl (0x110) and ACM_Status (0x100), with the angle inside the absolute range. No check there depends
// on that panda's own state, so the two streams can't diverge: a frame the internal panda refuses never reaches the
// EPAS on the primary network, and the EPAS doesn't act on an angle that only one network carries. The internal
// panda's rules (every config without SECONDARY_TX) are EVPilot's, unchanged. From FM Pilot fm-dev-sync-a
// (15e7eeec), after AdventurePilot's archived unified-4h (Jul 2026, MIT).
#define RIVIAN_MAX_ANGLE_CAN 5000  // 500 deg, the EPAS's own limit at low speed
static bool rivian_secondary_tx = false;

static uint8_t rivian_get_counter(const CANPacket_t *msg) {
  // Signal: ESP_Status_Counter, VDM_PropStatus_Counter, VDM_AdasSts_Counter
  return msg->data[1] & 0xFU;
}

static uint32_t rivian_get_checksum(const CANPacket_t *msg) {
  return msg->data[0];
}

static uint8_t _rivian_compute_checksum(const CANPacket_t *msg, uint8_t poly, uint8_t xor_output) {
  int len = GET_LEN(msg);

  uint8_t crc = 0;
  // Skip the checksum byte
  for (int i = 1; i < len; i++) {
    crc = crc8_update(crc, msg->data[i], poly);
  }
  return crc ^ xor_output;
}

static uint32_t rivian_compute_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == 0x208U) {
    chksum = _rivian_compute_checksum(msg, 0x1D, 0xB1);
  }
  if (msg->addr == 0x150U) {
    chksum = _rivian_compute_checksum(msg, 0x1D, 0x9A);
  }
  if (msg->addr == 0x380U) {
    chksum = _rivian_compute_checksum(msg, 0x1D, 0x1E);
  }
  if (msg->addr == 0x38FU) {
    chksum = _rivian_compute_checksum(msg, 0x1D, 0x37);
  }
  if (msg->addr == 0x100U) {
    chksum = _rivian_compute_checksum(msg, 0x1D, 0x5F);
  }
  if (msg->addr == 0x162U) {
    chksum = _rivian_compute_checksum(msg, 0x1D, 0xD1);
  }
  return chksum;
}

static bool rivian_get_quality_flag_valid(const CANPacket_t *msg) {
  bool valid = false;
  if (msg->addr == 0x208U) {
    valid = ((msg->data[3] >> 3) & 0x3U) == 0x1U;  // ESP_Vehicle_Speed_Q
  }
  if (msg->addr == 0x150U) {
    valid = (msg->data[1] >> 6) == 0x1U;  // VDM_VehicleSpeedQ
  }
  if (msg->addr == 0x38FU) {
    valid = ((msg->data[2] >> 5) & 0x3U) == 0x1U;  // iBESP2_BrakePedalApplied_Q
  }
  return valid;
}

static void rivian_rx_hook(const CANPacket_t *msg) {
  // Vehicle speed
  if (msg_matches(msg, 0x208U, 0U)) {
    float speed = ((msg->data[6] << 8) | msg->data[7]) * 0.01;
    vehicle_moving = speed > 0.0;
    UPDATE_VEHICLE_SPEED(speed * KPH_TO_MS);
  }

  // Gas pressed and second speed source for variable torque limit
  if (msg_matches(msg, 0x150U, 0U)) {
    gas_pressed = msg->data[3] | (msg->data[4] & 0xC0U);

    // Disable controls if speeds from VDM and ESP ECUs are too far apart.
    float vdm_speed = ((msg->data[5] << 8) | msg->data[6]) * 0.01 * KPH_TO_MS;
    speed_mismatch_check(vdm_speed);
  }

  // Driver torque
  if (msg_matches(msg, 0x380U, 0U)) {
    int torque_driver_new = (((msg->data[2] << 4) | (msg->data[3] >> 4))) - 2050U;
    update_sample(&torque_driver, torque_driver_new);
  }

  // Measured steering angle from EPAS (EPAS_AdasStatus)
  if (msg_matches(msg, 0x390U, 0U)) {
    // EPAS_InternalSas: 47|14@0+ (0.1,-819.2) deg
    // Stored as degrees * 10 to match angle_deg_to_can
    int angle_meas_new = ((msg->data[5] << 6) | (msg->data[6] >> 2)) - 8192U;
    update_sample(&angle_meas, angle_meas_new);
  }

  // VDM_AdasSts, only checked with enhanced MADS: a stalk click up (UP_1) toggles MADS. With ACC engaged
  // openpilot reads UP_1 as a cancel, so it is not a MADS press there or the two MADS states desync.
  if (msg_matches(msg, 0x162U, 0U)) {
    const bool up_1 = (msg->data[7] & 0x7U) == 1U;
    mads_button_press = (up_1 && !cruise_engaged_prev) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
  }

  // Brake pressed
  if (msg_matches(msg, 0x38fU, 0U)) {
    brake_pressed = (msg->data[2] >> 7) & 1U;
  }

  // Cruise state
  if (msg_matches(msg, 0x100U, 2U)) {
    const int feature_status = msg->data[2] >> 5U;
    pcm_cruise_check(feature_status == 1);
  }
}

static bool rivian_tx_hook(const CANPacket_t *msg) {
  const AngleSteeringLimits RIVIAN_ANGLE_STEERING_LIMITS = {
    .max_angle = 5000,  // 500 deg
    .angle_deg_to_can = 10,
    .frequency = 100U,
  };

  const AngleSteeringParams RIVIAN_ANGLE_STEERING_PARAMS = {
    .slip_factor = -0.00048616876264612327,
    .steer_ratio = 15.2,
    .wheelbase = 3.45,
  };

  const TorqueSteeringLimits RIVIAN_STEERING_LIMITS = {
    .max_torque = 350,
    .dynamic_max_torque = true,
    .max_torque_lookup = {
      {9., 17., 17.},
      {350, 250, 250},
    },
    .max_rate_up = 3,
    .max_rate_down = 5,
    .max_rt_delta = 125,
    .driver_torque_multiplier = 2,
    .driver_torque_allowance = 100,
    .type = TorqueDriverLimited,

    .min_valid_request_frames = 89,
    .max_invalid_request_frames = 2,
    .min_valid_request_rt_interval = 810000,  // 810ms, a ~10% buffer on cutting every 90 frames
    .has_steer_req_tolerance = true,
  };

  const LongitudinalLimits RIVIAN_LONG_LIMITS = {
    .max_accel = 200,
    .min_accel = -350,
    .inactive_accel = 0,
  };

  bool tx = true;

  // Angle steering control
  if (msg_matches(msg, 0x110U, 0U)) {
    int desired_angle = ((msg->data[2] << 7) | (msg->data[3] >> 1)) - 16384U;
    bool lka_active = GET_BIT(msg, 12U);

    if (rivian_secondary_tx) {
      // the external panda's copy: inside the absolute range only, the internal panda checks the original
      tx = (desired_angle <= RIVIAN_MAX_ANGLE_CAN) && (desired_angle >= -RIVIAN_MAX_ANGLE_CAN);
    } else if (steer_angle_cmd_checks_vm(desired_angle, lka_active, RIVIAN_ANGLE_STEERING_LIMITS, RIVIAN_ANGLE_STEERING_PARAMS)) {
      tx = false;
    }
  }

  // Torque steering control (cooperative override)
  if (msg_matches(msg, 0x120U, 0U)) {
    int desired_torque = ((msg->data[2] << 3U) | (msg->data[3] >> 5U)) - 1024U;
    bool steer_req = (msg->data[3] >> 4) & 1U;

    if (steer_torque_cmd_checks(desired_torque, steer_req, RIVIAN_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // Longitudinal control
  if (msg_matches(msg, 0x160U, 0U)) {
    int raw_accel = ((msg->data[2] << 3) | (msg->data[3] >> 5)) - 1024U;
    if (longitudinal_accel_checks(raw_accel, RIVIAN_LONG_LIMITS)) {
      tx = false;
    }
  }

  return tx;
}

static safety_config rivian_init(uint16_t param) {
  // SCCM_WheelTouch: for hiding hold wheel alert
  // VDM_AdasSts: for canceling stock ACC
  // 0x100 = ACM_Status, 0x110 = ACM_SteeringControl, 0x120 = ACM_lkaHbaCmd, 0x321 = SCCM_WheelTouch, 0x162 = VDM_AdasSts
  static const CanMsg RIVIAN_TX_MSGS[] = {
    {0x100, 0, 8, .check_relay = true},
    {0x110, 0, 8, .check_relay = true},
    {0x120, 0, 8, .check_relay = true},
    {0x321, 2, 7, .check_relay = true},
    {0x162, 2, 8, .check_relay = true},
  };
  // 0x160 = ACM_longitudinalRequest, 0x162 = VDM_AdasSts
  static const CanMsg RIVIAN_LONG_TX_MSGS[] = {
    {0x100, 0, 8, .check_relay = true},
    {0x110, 0, 8, .check_relay = true},
    {0x120, 0, 8, .check_relay = true},
    {0x321, 2, 7, .check_relay = true},
    {0x160, 0, 5, .check_relay = true},
    {0x162, 2, 8, .check_relay = true},
  };

  static RxCheck rivian_rx_checks[] = {
    {.msg = {{0x208, 0, 8, 50U, .max_counter = 14U}, { 0 }, { 0 }}},   // ESP_Status (speed)
    {.msg = {{0x150, 0, 7, 50U, .max_counter = 14U}, { 0 }, { 0 }}},   // VDM_PropStatus (gas pedal & 2nd speed)
    {.msg = {{0x38f, 0, 6, 50U, .max_counter = 14U}, { 0 }, { 0 }}},   // iBESP2 (brakes)
    {.msg = {{0x380, 0, 5, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // EPAS_SystemStatus (driver torque)
    {.msg = {{0x390, 0, 7, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // EPAS_AdasStatus (measured angle)
    {.msg = {{0x100, 2, 8, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // ACM_Status (cruise state)
    {.msg = {{0x162, 0, 8, 50U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // VDM_AdasSts (stalk), enhanced MADS only
  };

  // FM Pilot: the external panda on the front-object network sends the matching copies only
  static const CanMsg RIVIAN_SECONDARY_TX_MSGS[] = {
    {0x100, 0, 8, .check_relay = true},
    {0x110, 0, 8, .check_relay = true},
  };
  // the stock ACM's own ACM_Status there, from the module side. It only shows the network is there (its checksum and
  // counter aren't checked: the copy there may differ)
  static RxCheck rivian_secondary_rx_checks[] = {
    {.msg = {{0x100, 2, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };
  const uint16_t FLAG_RIVIAN_SECONDARY_TX = 2;
  rivian_secondary_tx = GET_FLAG(param, FLAG_RIVIAN_SECONDARY_TX);
  if (rivian_secondary_tx) {
    return BUILD_SAFETY_CFG(rivian_secondary_rx_checks, RIVIAN_SECONDARY_TX_MSGS);
  }

  bool rivian_longitudinal = false;

  #ifdef ALLOW_DEBUG
    const int FLAG_RIVIAN_LONG_CONTROL = 1;
    rivian_longitudinal = GET_FLAG(param, FLAG_RIVIAN_LONG_CONTROL);
  #endif

  // FIXME: cppcheck thinks that rivian_longitudinal is always false. This is not true
  // if ALLOW_DEBUG is defined but cppcheck is run without ALLOW_DEBUG
  // cppcheck-suppress knownConditionTrueFalse
  safety_config ret = rivian_longitudinal ? BUILD_SAFETY_CFG(rivian_rx_checks, RIVIAN_LONG_TX_MSGS) : \
                                            BUILD_SAFETY_CFG(rivian_rx_checks, RIVIAN_TX_MSGS);
  const uint16_t RIVIAN_PARAM_SP_ENHANCED_MADS = 1;
  if (!GET_FLAG(current_safety_param_sp, RIVIAN_PARAM_SP_ENHANCED_MADS)) {
    ret.rx_checks_len -= 1;  // no stalk check
  }
  return ret;
}

const safety_hooks rivian_hooks = {
  .init = rivian_init,
  .rx = rivian_rx_hook,
  .tx = rivian_tx_hook,
  .get_counter = rivian_get_counter,
  .get_checksum = rivian_get_checksum,
  .compute_checksum = rivian_compute_checksum,
  .get_quality_flag_valid = rivian_get_quality_flag_valid,
};
