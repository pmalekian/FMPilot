#ifndef SAFETY_MODES_RIVIAN_H
#define SAFETY_MODES_RIVIAN_H

#include "opendbc/safety/declarations.h"

// FM Pilot angle steering (fm-dev-sync-a), for the dual-intercept harness: the EPAS takes external angle commands only
// with matching ACM_SteeringControl (0x110) and ACM_Status (0x100) on both the primary-actuator network (internal
// panda, bus 0) and the front-object network (the external red panda, its bus 0). Both flags are read once at init and
// are off for every torque-only config, which then behaves exactly as before.
//
// ANGLE_CONTROL (internal panda): 0x110 and 0x100 may also be sent. 0x110 gets the full angle checks: lateral accel
// and jerk on a vehicle model, the real-time rate, controls allowed, and close to the measured angle while not steering.
//
// SECONDARY_TX (external panda): it may send nothing but 0x110 and 0x100, the matching copies, with the angle inside
// the absolute range. No check here depends on this panda's own state (desired_angle_last, its own speed or angle
// readings), so the two streams can't diverge: a frame the internal panda refuses never reaches the EPAS on the primary
// network, and the EPAS doesn't act on an angle that only one network carries. Adapted from AdventurePilot's archived
// unified-4h (Jul 2026, MIT) and AP dev-a-src's angle checks (AdventurePilotDev, MIT).
// Both live in safety_setup, so the redundant copies cover them.
#define RIVIAN_MAX_ANGLE_CAN 5000  // 500 deg, the EPAS's own limit at low speed

static uint8_t rivian_get_counter(const CANPacket_t *msg) {
  // Signal: ESP_Status_Counter, VDM_PropStatus_Counter, VDM_AdasStatus_Counter
  return msg->data[1] & 0xFU;
}

static uint32_t rivian_get_checksum(const CANPacket_t *msg) {
  return msg->data[0];
}

static uint8_t rivian_checksum(const CANPacket_t *msg, uint8_t poly, uint8_t xor_output) {
  uint32_t len = GET_LEN(msg);

  uint8_t crc = 0;
  // Skip the checksum byte
  for (uint32_t i = 1U; i < len; i++) {
    crc = crc8_update(crc, msg->data[i], poly);
  }
  return crc ^ xor_output;
}

static uint32_t rivian_compute_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == 0x208U) {
    chksum = rivian_checksum(msg, 0x1D, 0xB1);
  }
  if (msg->addr == 0x150U) {
    chksum = rivian_checksum(msg, 0x1D, 0x9A);
  }
  if (msg->addr == 0x162U) {
    chksum = rivian_checksum(msg, 0x1D, 0xD1);
  }
  if (msg->addr == 0x380U) {
    chksum = rivian_checksum(msg, 0x1D, 0x1E);
  }
  if (msg->addr == 0x38FU) {
    chksum = rivian_checksum(msg, 0x1D, 0x37);
  }
  if (msg->addr == 0x100U) {
    chksum = rivian_checksum(msg, 0x1D, 0x5F);
  }
  return chksum;
}

// "Use enhanced Rivian MADS" setting. Off, MADS here is stock: no stalk MADS toggle.
// FM Pilot "Max Torque", read once per drive from the safety param. Off (385, stock AP), the steering limits are AP's.
// Above 385, the low-speed limit is safety_setup.rivian_high_torque_cap (385 + 15 * level, 400-580) and torque may rise 5 per frame
// instead of 3 below RIVIAN_FAST_RAMP_MAX_SPEED. The envelope's shape is from AP 5270cbba (Uncle-Tony, MIT).
// The car code ramps faster only below 25 mph (11.2 m/s); the margin covers speed sensor differences. The 250 ms
// real-time limit (125) is unchanged, so the most torque can build in 250 ms is unchanged.
#define RIVIAN_FAST_RAMP_MAX_SPEED 12.5  // m/s, about 28 mph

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
    float speed = (float)GET_BYTES_BE(msg, 6, 2) * 0.01f;
    safety.vehicle_moving = speed > 0.0f;
    UPDATE_VEHICLE_SPEED(speed * KPH_TO_MS);
  }

  // Gas pressed and second speed source for variable torque limit
  if (msg_matches(msg, 0x150U, 0U)) {
    safety.gas_pressed = (msg->data[3] | (msg->data[4] & 0xC0U)) != 0U;

    // Disable controls if speeds from VDM and ESP ECUs are too far apart.
    float vdm_speed = (float)GET_BYTES_BE(msg, 5, 2) * 0.01f * KPH_TO_MS;
    speed_mismatch_check(vdm_speed);
  }

  // VDM_AdasSts: stalk position: used to manage MADS lateral state
  if (msg_matches(msg, 0x162U, 0U) && safety_setup.rivian_enhanced_mads) {
    const uint8_t user_adas_request = msg->data[7] & 0x7U;

    // UP_1 (value 1) is the MADS toggle gesture. Drive mads_button_press so
    // the panda MADS state machine can grant controls_allowed_lateral for Mode B
    // without requiring ACC to be active.
    // Only count it when stock ACC is NOT engaged: with ACC active python treats UP_1
    // as cancel-only (no MADS toggle), so counting it here desyncs the two MADS state
    // machines (panda-ON/python-OFF), and once the heartbeat-mismatch exit fires, the
    // next real engage can be revoked mid-stream: the rejected 0x110 frames put
    // counter gaps on the bus and the EPAS faults with AngleControlCntr (route
    // c17ea97dc5472650/00000006 seg 3). While ACC is engaged, lateral is already
    // granted via op_controls_allowed, so no capability is lost.
    safety.mads_button_press = ((user_adas_request == 1U) && !safety.cruise_engaged_prev) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;

    // UP_2 (value 2, past detent): do not force-disengage here. Python suppresses
    // pcmEnable via altButton2 to prevent unintended MADS engagement from disengaged.
    // Forcing mads_exit_controls() would clear controls_allowed_lateral while Python
    // MADS stays active, causing a lateral mismatch and immediate red screen.

  }

  // Driver torque
  if (msg_matches(msg, 0x380U, 0U)) {
    int torque_driver_new = from_offset(GET_BYTES_BE(msg, 2, 2) >> 4, 2050);
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // Measured steering angle (EPAS_AdasStatus.EPAS_InternalSas: 47|14@0+ (0.1,-819.2) deg), for the angle checks
  if (msg_matches(msg, 0x390U, 0U)) {
    int angle_meas_new = (((int)msg->data[5] << 6) | ((int)msg->data[6] >> 2)) - 8192;
    update_sample(&safety.angle_meas, angle_meas_new);
  }

  // Brake pressed
  if (msg_matches(msg, 0x38fU, 0U)) {
    safety.brake_pressed = GET_BIT(msg, 23U);
  }

  // Cruise state. safety.h runs mads_state_update() on every RX, so controls_allowed_lateral
  // follows this message without anything here.
  // acc_main_on is left false: lateral is not tied to ACC state, allowing Mode B
  // (MADS active without ACC) to work correctly for Keep Active / Pause modes.
  if (msg_matches(msg, 0x100U, 2U)) {
    const uint8_t feature_status = msg->data[2] >> 5U;
    pcm_cruise_check(feature_status == 1U);
  }
}

static bool rivian_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits RIVIAN_STEERING_LIMITS = {
    .max_torque = 385,
    .dynamic_max_torque = true,
    // 3-point envelope around the carcontroller's 4-point lookup
    // ([9,13,25,27]->[385,350,295,275]). Safety must permit anything the software
    // may send: this curve sits >= software at every speed (verified 9-27 m/s).
    .max_torque_lookup = {
      {9., 25., 27.},
      {385, 295, 275},
    },
    .max_rate_up = 3,
    .max_rate_down = 5,
    .max_rt_delta = 125,
    .driver_torque_multiplier = 2,
    .driver_torque_allowance = 100,
    .type = TorqueDriverLimited,
    // 2-frame blip: openpilot sends torque=0 and steer_req=0; panda holds last torque for rate limit
    .min_valid_request_frames = 89,
    .max_invalid_request_frames = 2,
    .min_valid_request_rt_interval = 810000,  // 810ms min between blips
    .has_steer_req_tolerance = true,
  };

  // FM Pilot "Max Torque": same limits with a higher low-speed envelope and the faster ramp. Envelope around the car
  // code's high lookup ([9,17,25,27]->[cap,332,295,275]): sits >= it at every speed (cap at 9 m/s, (cap+295)/2 >= 340
  // at 17, 295 at 25, 275 from 27) and >= AP's curve above. Real-time limit and driver-torque rules are unchanged.
  // highest recent vehicle speed, so a speed rising past the limit gets the normal ramp right away
  const bool fast_ramp = vehicle_speed_ms(safety.vehicle_speed.max) < RIVIAN_FAST_RAMP_MAX_SPEED;
  const TorqueSteeringLimits RIVIAN_STEERING_LIMITS_HIGH = {
    .max_torque = safety_setup.rivian_high_torque_cap,
    .dynamic_max_torque = true,
    .max_torque_lookup = {
      {9., 25., 27.},
      {(float)safety_setup.rivian_high_torque_cap, 295, 275},
    },
    .max_rate_up = fast_ramp ? 5 : 3,
    .max_rate_down = 5,
    .max_rt_delta = 125,
    .driver_torque_multiplier = 2,
    .driver_torque_allowance = 100,
    .type = TorqueDriverLimited,
    .min_valid_request_frames = 89,
    .max_invalid_request_frames = 2,
    .min_valid_request_rt_interval = 810000,
    .has_steer_req_tolerance = true,
  };

  const AngleSteeringLimits RIVIAN_ANGLE_STEERING_LIMITS = {
    .max_angle = RIVIAN_MAX_ANGLE_CAN,
    .angle_deg_to_can = 10,
    .frequency = 100U,
  };

  // matches the car code's safety vehicle model (CarInterface's RIVIAN_R1 defaults, no VIN)
  const AngleSteeringParams RIVIAN_ANGLE_STEERING_PARAMS = {
    .slip_factor = -0.0005445721739802007,
    .steer_ratio = 15.2,
    .wheelbase = 3.08,
  };

  const LongitudinalLimits RIVIAN_LONG_LIMITS = {
    .max_accel = 200,
    .min_accel = -350,
    .inactive_accel = 0,
  };

  bool tx = true;

  // Angle steering: ACM_SteeringAngleRequest 23|15@0+ (0.1,-1638.4), ACM_EacEnabled 13|2@0+ (enabled = bit 12)
  if (msg_matches(msg, 0x110U, 0U)) {
    const int desired_angle = (((int)msg->data[2] << 7) | ((int)msg->data[3] >> 1)) - 16384;
    const bool eac_enabled = GET_BIT(msg, 12U);
    const bool in_range = (desired_angle <= RIVIAN_MAX_ANGLE_CAN) && (desired_angle >= -RIVIAN_MAX_ANGLE_CAN);
    if (safety_setup.rivian_secondary_tx) {
      tx = in_range;
    } else {
      // the vehicle-model checks have no absolute cap (at crawl the lateral accel limit is past the EPAS's 500 deg)
      const bool violation = steer_angle_cmd_checks_vm(desired_angle, eac_enabled, RIVIAN_ANGLE_STEERING_LIMITS, RIVIAN_ANGLE_STEERING_PARAMS);
      tx = in_range && !violation;
    }
  }

  // Torque steering control
  if (msg_matches(msg, 0x120U, 0U)) {
    int desired_torque = from_offset(GET_BYTES_BE(msg, 2, 2) >> 5U, 1024);
    bool steer_req = GET_BIT(msg, 28U);

    const TorqueSteeringLimits limits = safety_setup.rivian_high_torque ? RIVIAN_STEERING_LIMITS_HIGH : RIVIAN_STEERING_LIMITS;
    if (steer_torque_cmd_checks(desired_torque, steer_req, limits)) {
      tx = false;
    }
  }

  // Longitudinal control
  if (msg_matches(msg, 0x160U, 0U)) {
    int raw_accel = from_offset(GET_BYTES_BE(msg, 2, 2) >> 5U, 1024);
    if (longitudinal_accel_checks(raw_accel, RIVIAN_LONG_LIMITS)) {
      tx = false;
    }
  }

  return tx;
}

static safety_config rivian_init(uint16_t param) {
  // SCCM_WheelTouch: for hiding hold wheel alert
  // VDM_AdasSts: for canceling stock ACC
  // 0x120 = ACM_lkaHbaCmd, 0x321 = SCCM_WheelTouch, 0x162 = VDM_AdasSts
  static const CanMsg RIVIAN_TX_MSGS[] = {
    {0x120, 0, 8, .check_relay = true},
    {0x321, 2, 7, .check_relay = true},
    {0x162, 2, 8, .check_relay = true},
  };
  // FM Pilot angle steering: 0x100 = ACM_Status, 0x110 = ACM_SteeringControl
  static const CanMsg RIVIAN_ANGLE_TX_MSGS[] = {
    {0x100, 0, 8, .check_relay = true},
    {0x110, 0, 8, .check_relay = true},
    {0x120, 0, 8, .check_relay = true},
    {0x321, 2, 7, .check_relay = true},
    {0x162, 2, 8, .check_relay = true},
  };
  // the external panda: the matching copies only
  static const CanMsg RIVIAN_SECONDARY_TX_MSGS[] = {
    {0x100, 0, 8, .check_relay = true},
    {0x110, 0, 8, .check_relay = true},
  };
#ifdef ALLOW_DEBUG
  // 0x160 = ACM_longitudinalRequest, 0x162 = VDM_AdasSts (forwarded to the ACM so openpilot can hide ACC engage requests it would refuse)
  static const CanMsg RIVIAN_LONG_TX_MSGS[] = {
    {0x120, 0, 8, .check_relay = true},
    {0x321, 2, 7, .check_relay = true},
    {0x160, 0, 5, .check_relay = true},
    {0x162, 2, 8, .check_relay = true},
  };
  static const CanMsg RIVIAN_ANGLE_LONG_TX_MSGS[] = {
    {0x100, 0, 8, .check_relay = true},
    {0x110, 0, 8, .check_relay = true},
    {0x120, 0, 8, .check_relay = true},
    {0x321, 2, 7, .check_relay = true},
    {0x160, 0, 5, .check_relay = true},
    {0x162, 2, 8, .check_relay = true},
  };
#endif

  static const RxCheck rivian_rx_checks[] = {
    {.msg = {{0x162, 0, 8, 50U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // VDM_AdasSts (stalk)
    {.msg = {{0x208, 0, 8, 50U, .max_counter = 14U}, { 0 }, { 0 }}},   // ESP_Status (speed)
    {.msg = {{0x150, 0, 7, 50U, .max_counter = 14U}, { 0 }, { 0 }}},   // VDM_PropStatus (gas pedal & 2nd speed)
    {.msg = {{0x38f, 0, 6, 50U, .max_counter = 14U}, { 0 }, { 0 }}},   // iBESP2 (brakes)
    {.msg = {{0x380, 0, 5, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // EPAS_SystemStatus (driver torque)
    {.msg = {{0x100, 2, 8, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // ACM_Status (cruise state)
  };

  // angle steering also needs the measured angle (its checksum and counter aren't checked, as on AP)
  static const RxCheck rivian_angle_rx_checks[] = {
    {.msg = {{0x162, 0, 8, 50U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // VDM_AdasSts (stalk)
    {.msg = {{0x208, 0, 8, 50U, .max_counter = 14U}, { 0 }, { 0 }}},   // ESP_Status (speed)
    {.msg = {{0x150, 0, 7, 50U, .max_counter = 14U}, { 0 }, { 0 }}},   // VDM_PropStatus (gas pedal & 2nd speed)
    {.msg = {{0x38f, 0, 6, 50U, .max_counter = 14U}, { 0 }, { 0 }}},   // iBESP2 (brakes)
    {.msg = {{0x380, 0, 5, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // EPAS_SystemStatus (driver torque)
    {.msg = {{0x100, 2, 8, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // ACM_Status (cruise state)
    {.msg = {{0x390, 0, 7, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // EPAS_AdasStatus (angle)
  };

  // the external panda on the front-object network: the stock ACM's own ACM_Status there, from the module side. It
  // only shows the network is there (its checksum and counter aren't checked: the copy there may differ)
  static const RxCheck rivian_secondary_rx_checks[] = {
    {.msg = {{0x100, 2, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  const uint16_t FLAG_RIVIAN_SECONDARY_TX = 2U;
  const uint16_t FLAG_RIVIAN_ANGLE_CONTROL = 4U;
  safety_setup.rivian_secondary_tx = GET_FLAG(param, FLAG_RIVIAN_SECONDARY_TX);
  safety_setup.rivian_angle_control = GET_FLAG(param, FLAG_RIVIAN_ANGLE_CONTROL) && !safety_setup.rivian_secondary_tx;

  safety_config ret = BUILD_SAFETY_CFG(rivian_rx_checks, RIVIAN_TX_MSGS);
  if (safety_setup.rivian_secondary_tx) {
    ret = BUILD_SAFETY_CFG(rivian_secondary_rx_checks, RIVIAN_SECONDARY_TX_MSGS);
  } else if (safety_setup.rivian_angle_control) {
    ret = BUILD_SAFETY_CFG(rivian_angle_rx_checks, RIVIAN_ANGLE_TX_MSGS);
  } else {
  }

  const uint16_t RIVIAN_PARAM_SP_ENHANCED_MADS = 1;
  safety_setup.rivian_enhanced_mads = GET_FLAG(safety_setup.current_safety_param_sp, RIVIAN_PARAM_SP_ENHANCED_MADS);
  // FM Pilot "Max Torque": bit 1 says it is above 385; level 1-13 in bits 2-5 means 385 + 15 * level (400-580).
  // Anything else keeps AP's limits.
  const uint16_t RIVIAN_PARAM_SP_HIGH_TORQUE = 2;
  const uint16_t rivian_torque_level = (safety_setup.current_safety_param_sp >> 2U) & 0xFU;
  safety_setup.rivian_high_torque = GET_FLAG(safety_setup.current_safety_param_sp, RIVIAN_PARAM_SP_HIGH_TORQUE) &&
                       (rivian_torque_level >= 1U) && (rivian_torque_level <= 13U);
  safety_setup.rivian_high_torque_cap = safety_setup.rivian_high_torque ? (385 + (15 * (int)rivian_torque_level)) : 385;
  #ifdef ALLOW_DEBUG
    const uint16_t FLAG_RIVIAN_LONG_CONTROL = 1U;
    if (GET_FLAG(param, FLAG_RIVIAN_LONG_CONTROL) && !safety_setup.rivian_secondary_tx) {
      ret = safety_setup.rivian_angle_control ? BUILD_SAFETY_CFG(rivian_angle_rx_checks, RIVIAN_ANGLE_LONG_TX_MSGS) :
                                   BUILD_SAFETY_CFG(rivian_rx_checks, RIVIAN_LONG_TX_MSGS);
    }
  #endif

  return ret;
}

static const safety_hooks rivian_hooks = {
  .init = rivian_init,
  .rx = rivian_rx_hook,
  .tx = rivian_tx_hook,
  .get_counter = rivian_get_counter,
  .get_checksum = rivian_get_checksum,
  .compute_checksum = rivian_compute_checksum,
  .get_quality_flag_valid = rivian_get_quality_flag_valid,
};

#endif  // SAFETY_MODES_RIVIAN_H
