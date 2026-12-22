#ifndef SAFETY_MODES_RIVIAN_H
#define SAFETY_MODES_RIVIAN_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/rivian_stock_aol.h"

// FM Pilot (dual-intercept angle harness; opendbc car/rivian/values.py RivianSafetyFlags). Param bits:
//   1 LONG_CONTROL (StarPilot), 2 SECONDARY_TX (the red panda's mirror config), 32 ANGLE_CONTROL, 64/128 torque tune,
//   256 stalk steering (AOL grant on a stalk-up click, rivian_stock_aol.h).
//   (4 stays StarPilot's refused foreign angle-bridge word.)
#define RIVIAN_FLAG_SECONDARY_TX 2U
#define RIVIAN_FLAG_ANGLE_CONTROL 32U
#define RIVIAN_FLAG_STALK_STEERING 256U
#define RIVIAN_FM_SAFETY_MASK 0x1E0U
#define RIVIAN_TUNE_SHIFT 6U
#define RIVIAN_MAX_ANGLE_CAN 5000  // 500 deg, the EPAS's own limit at low speed
#define RIVIAN_FAST_RAMP_MAX_SPEED 12.5f  // m/s, FM Max: torque may build faster below this (car code: 25 mph)
static bool rivian_secondary_tx = false;
static bool rivian_angle_control = false;
static uint8_t rivian_torque_tune = 0U;
// Past 90 deg of wheel the EPAS locks torque out unless the request is released for 2 frames about every 0.9 s. Such a
// release (torque 0, request 0) keeps the torque memory, so torque resumes where it was (AdventurePilot lateral.h, here
// bounded: at most 2 frames, and at least 80 requested frames since the last one).
#define RIVIAN_BLIP_FRAMES 2U
#define RIVIAN_BLIP_MIN_VALID_FRAMES 80U
static uint32_t rivian_blip_frames = 0U;
static uint32_t rivian_blip_valid_frames = 0U;

static uint8_t rivian_get_counter(const CANPacket_t *msg) {
  // Signal: ESP_Status_Counter, VDM_PropStatus_Counter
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
  if (msg->addr == 0x162U) {
    chksum = _rivian_compute_checksum(msg, 0x1D, 0xD1);  // FM Pilot stalk steering (AdventurePilot rivian.h)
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
  if (msg->addr == 0x390U) {
    chksum = crc8_update(0U, 0x90U, 0x1DU);
    chksum = crc8_update(chksum, 0x03U, 0x1DU);
    const int len = GET_LEN(msg);
    for (int i = 1; i < len; i++) {
      chksum = crc8_update(chksum, msg->data[i], 0x1DU);
    }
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

  // FM Pilot angle steering: measured angle (EPAS_InternalSas, 0.1 deg, offset -819.2) for the angle checks
  if (msg_matches(msg, 0x390U, 0U)) {
    int angle_meas_new = ((msg->data[5] << 6) | (msg->data[6] >> 2)) - 8192;
    update_sample(&angle_meas, angle_meas_new);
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
  rivian_aol_observe(msg);
}

static bool rivian_tx_hook(const CANPacket_t *msg) {
  // Rivian utilizes more torque at low speed to maintain the same lateral accel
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
  };

  // FM Pilot torque tunes (car/rivian/values.py TORQUE_TUNES). Each 3-point envelope sits at or above the car code's
  // 4-point curve at every speed. AdventurePilot's stock and extended limits from AdventurePilot rivian.h; FM Max from
  // FM Pilot fm-dev-sync-a (Max Torque 580: the cap under 20 mph back to AdventurePilot's curve by 25 m/s, faster ramp
  // below 12.5 m/s by the highest recent speed, so a speed rising past it gets the normal ramp right away).
  const TorqueSteeringLimits RIVIAN_AP_STEERING_LIMITS = {
    .max_torque = 385,
    .dynamic_max_torque = true,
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
  };
  const TorqueSteeringLimits RIVIAN_AP_EXTENDED_STEERING_LIMITS = {
    .max_torque = 440,
    .dynamic_max_torque = true,
    .max_torque_lookup = {
      {13., 25., 27.},
      {440, 325, 305},
    },
    .max_rate_up = 4,
    .max_rate_down = 7,
    .max_rt_delta = 125,
    .driver_torque_multiplier = 2,
    .driver_torque_allowance = 100,
    .type = TorqueDriverLimited,
  };
  const bool rivian_fast_ramp = (vehicle_speed.max / VEHICLE_SPEED_FACTOR) < RIVIAN_FAST_RAMP_MAX_SPEED;
  const TorqueSteeringLimits RIVIAN_FM_MAX_STEERING_LIMITS = {
    .max_torque = 580,
    .dynamic_max_torque = true,
    .max_torque_lookup = {
      {9., 25., 27.},
      {580, 295, 275},
    },
    .max_rate_up = rivian_fast_ramp ? 5 : 3,
    .max_rate_down = 5,
    .max_rt_delta = 125,
    .driver_torque_multiplier = 2,
    .driver_torque_allowance = 100,
    .type = TorqueDriverLimited,
  };

  // FM Pilot angle steering (AdventurePilot rivian.h): the vehicle model's lateral accel / jerk limits
  const AngleSteeringLimits RIVIAN_ANGLE_STEERING_LIMITS = {
    .max_angle = RIVIAN_MAX_ANGLE_CAN,
    .angle_deg_to_can = 10,
    .frequency = 100U,
  };
  const AngleSteeringParams RIVIAN_ANGLE_STEERING_PARAMS = {
    .slip_factor = -0.0005445721739802007,
    .steer_ratio = 15.2,
    .wheelbase = 3.08,
  };

  const LongitudinalLimits RIVIAN_LONG_LIMITS = {
    .max_accel = 350,
    .min_accel = -350,
    .inactive_accel = 0,
  };

  bool tx = true;

  // FM Pilot angle steering control (internal panda), and the red panda's front-object copy
  if (msg_matches(msg, 0x110U, 0U)) {
    int desired_angle = ((msg->data[2] << 7) | (msg->data[3] >> 1)) - 16384;
    bool eac_enabled = ((msg->data[1] >> 4) & 0x3U) != 0U;  // ACM_EacEnabled; anything but None counts as steering
    if (rivian_secondary_tx) {
      // the copy: inside the absolute range only, the internal panda checks the original
      tx = (desired_angle <= RIVIAN_MAX_ANGLE_CAN) && (desired_angle >= -RIVIAN_MAX_ANGLE_CAN);
    } else if (steer_angle_cmd_checks_vm(desired_angle, eac_enabled, RIVIAN_ANGLE_STEERING_LIMITS, RIVIAN_ANGLE_STEERING_PARAMS)) {
      tx = false;
    } else if (eac_enabled && rivian_aol_angle_blocked()) {
      tx = false;  // the rack reports an angle error: no external angle until it clears (the torque overlay stays)
    } else {
    }
  }

  // Steering control
  if (msg_matches(msg, 0x120U, 0U)) {
    int desired_torque = ((msg->data[2] << 3U) | (msg->data[3] >> 5U)) - 1024U;
    bool steer_req = (msg->data[3] >> 4) & 1U;

    bool blip = false;
    if ((desired_torque == 0) && !steer_req && lateral_controls_allowed()) {
      blip = (rivian_blip_frames < RIVIAN_BLIP_FRAMES) &&
             ((rivian_blip_frames != 0U) || (rivian_blip_valid_frames >= RIVIAN_BLIP_MIN_VALID_FRAMES));
      rivian_blip_frames = blip ? (rivian_blip_frames + 1U) : RIVIAN_BLIP_FRAMES;
      rivian_blip_valid_frames = 0U;
    } else {
      rivian_blip_frames = 0U;
      rivian_blip_valid_frames = steer_req ? SAFETY_MIN(rivian_blip_valid_frames + 1U, RIVIAN_BLIP_MIN_VALID_FRAMES) : 0U;
    }

    bool violation;
    if (blip) {
      violation = false;  // zero torque with the request off: nothing to check, and the memory stays
    } else if (rivian_torque_tune == 1U) {
      violation = steer_torque_cmd_checks(desired_torque, steer_req, RIVIAN_AP_STEERING_LIMITS);
    } else if (rivian_torque_tune == 2U) {
      violation = steer_torque_cmd_checks(desired_torque, steer_req, RIVIAN_AP_EXTENDED_STEERING_LIMITS);
    } else if (rivian_torque_tune == 3U) {
      violation = steer_torque_cmd_checks(desired_torque, steer_req, RIVIAN_FM_MAX_STEERING_LIMITS);
    } else {
      violation = steer_torque_cmd_checks(desired_torque, steer_req, RIVIAN_STEERING_LIMITS);
    }
    if (violation) {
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
  // 0x120 = ACM_lkaHbaCmd, 0x321 = SCCM_WheelTouch, 0x162 = VDM_AdasSts
  static const CanMsg RIVIAN_TX_MSGS[] = {
    {0x120, 0, 8, .check_relay = true},
    {0x321, 2, 7, .check_relay = true},
    {0x162, 2, 8, .check_relay = true},
  };
  // FM Pilot angle steering: 0x100 = ACM_Status and 0x110 = ACM_SteeringControl replace the stock ACM's, which the
  // harness cuts (AdventurePilot rivian.h). Never without the flag: check_relay would block the stock ACM's own copies
  // from forwarding bus 2 -> 0 while nothing replaces them.
  static const CanMsg RIVIAN_ANGLE_TX_MSGS[] = {
    {0x100, 0, 8, .check_relay = true},
    {0x110, 0, 8, .check_relay = true},
    {0x120, 0, 8, .check_relay = true},
    {0x321, 2, 7, .check_relay = true},
    {0x162, 2, 8, .check_relay = true},
  };
  // 0x160 = ACM_longitudinalRequest
#ifdef ALLOW_DEBUG
  static const CanMsg RIVIAN_LONG_TX_MSGS[] = {
    {0x120, 0, 8, .check_relay = true},
    {0x321, 2, 7, .check_relay = true},
    {0x160, 0, 5, .check_relay = true},
    {0x162, 2, 8, .check_relay = true},  // to cancel or hide ACC presses under openpilot long (AdventurePilot rivian.h)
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
  // FM Pilot: the red panda on the front-object network sends the matching copies only (FM Pilot 5aa329397)
  static const CanMsg RIVIAN_SECONDARY_TX_MSGS[] = {
    {0x100, 0, 8, .check_relay = true},
    {0x110, 0, 8, .check_relay = true},
  };

  static const RxCheck rivian_rx_descriptors[] = {
    {.msg = {{0x208, 0, 8, 50U, .max_counter = 14U}, { 0 }, { 0 }}},   // ESP_Status (speed)
    {.msg = {{0x150, 0, 7, 50U, .max_counter = 14U}, { 0 }, { 0 }}},   // VDM_PropStatus (gas pedal & 2nd speed)
    {.msg = {{0x38f, 0, 6, 50U, .max_counter = 14U}, { 0 }, { 0 }}},   // iBESP2 (brakes)
    {.msg = {{0x380, 0, 5, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // EPAS_SystemStatus (driver torque)
    {.msg = {{0x100, 2, 8, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // ACM_Status (cruise state)
    {.msg = {{0x390, 0, 7, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // EPAS angle fault/status
    // FM Pilot stalk steering: VDM_AdasSts (stalk) from the vehicle side (AdventurePilot rivian.h)
    {.msg = {{0x162, 0, 8, 50U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };
  // the stock ACM's own ACM_Status on the front-object network, from the module side. It only shows the network is
  // there (its checksum and counter aren't checked: the copy there may differ)
  static const RxCheck rivian_secondary_rx_checks[] = {
    {.msg = {{0x100, 2, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  // H7 DTCM is constrained. AXI SRAM is NOLOAD, so initialize every row from
  // the immutable checked catalog on each mode entry, including its status.
#if defined(STM32H7)
  static RxCheck rivian_rx_checks[7] __attribute__((section(".axisram")));
#else
  static RxCheck rivian_rx_checks[7];
#endif
  for (unsigned int i = 0U; i < 7U; i++) {
    rivian_rx_checks[i] = rivian_rx_descriptors[i];
  }

  rivian_blip_frames = 0U;
  rivian_blip_valid_frames = 0U;
  rivian_secondary_tx = GET_FLAG(param, RIVIAN_FLAG_SECONDARY_TX);
  rivian_angle_control = GET_FLAG(param, RIVIAN_FLAG_ANGLE_CONTROL) && !rivian_secondary_tx;
  rivian_torque_tune = rivian_secondary_tx ? 0U : (uint8_t)((param >> RIVIAN_TUNE_SHIFT) & 3U);
  // StarPilot's own checks see the param without FM Pilot's bits
  const uint16_t stock_param = param & (uint16_t)(~RIVIAN_FM_SAFETY_MASK);

  bool aol_param_supported = (stock_param == 0U) && !rivian_secondary_tx;
  safety_config ret = rivian_angle_control ? BUILD_SAFETY_CFG(rivian_rx_checks, RIVIAN_ANGLE_TX_MSGS)
                                           : BUILD_SAFETY_CFG(rivian_rx_checks, RIVIAN_TX_MSGS);
  rivian_aol_reset();
#ifdef ALLOW_DEBUG
  const bool rivian_longitudinal = GET_FLAG(stock_param, 1U) && !rivian_secondary_tx;
  rivian_aol_longitudinal = rivian_longitudinal;
  aol_param_supported |= (stock_param == 1U) && !rivian_secondary_tx;
  if (rivian_longitudinal) {
    ret = rivian_angle_control ? BUILD_SAFETY_CFG(rivian_rx_checks, RIVIAN_ANGLE_LONG_TX_MSGS)
                               : BUILD_SAFETY_CFG(rivian_rx_checks, RIVIAN_LONG_TX_MSGS);
  }
#endif
  rivian_aol_enabled = ((unsigned int)alternative_experience == 32U) && aol_param_supported;
  rivian_aol_stalk = rivian_aol_enabled && GET_FLAG(param, RIVIAN_FLAG_STALK_STEERING);
  if (rivian_aol_enabled) {
    static const AolSafetyPolicy policy = {
      .reset = rivian_aol_reset,
      .host_request = rivian_aol_request,
      .request_mask = rivian_aol_request_mask,
      .permission_mask = rivian_aol_permission,
      .rx_invalid = rivian_aol_clear,
    };
    aol_policy = &policy;
  }
  // Ordinary upstream RX catalog remains exactly five rows; 0x390 joins for AOL or angle, then 0x162 for stalk steering
  // (FM Pilot: the stalk row is last, so without 0x390 the AOL can't be on and neither row is used).
  if (rivian_aol_stalk) {
    ret.rx_checks_len = 7;
  } else if (rivian_aol_enabled || rivian_angle_control) {
    ret.rx_checks_len = 6;
  } else {
    ret.rx_checks_len = 5;
  }
  if (((unsigned int)alternative_experience == 32U) && !rivian_aol_enabled) {
    ret.tx_msgs = NULL;
    ret.tx_msgs_len = 0;
  }
  // FM Pilot: the red panda's config replaces whatever the other flags picked: only the two copies, no torque, no
  // longitudinal, no AOL
  if (rivian_secondary_tx) {
    ret = BUILD_SAFETY_CFG(rivian_secondary_rx_checks, RIVIAN_SECONDARY_TX_MSGS);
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

#endif  // SAFETY_MODES_RIVIAN_H
