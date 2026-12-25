#pragma once

// A normal stock engagement grants one GEN1 torque session. Standby is
// availability only; host requests cannot manufacture a physical grant.
static bool rivian_aol_enabled = false;
static bool rivian_aol_longitudinal = false;
static bool rivian_aol_token = false;
static bool rivian_aol_session = false;
static bool rivian_aol_requested = false;
static bool rivian_aol_pending = false;
static bool rivian_aol_drive = false;
static bool rivian_aol_eps_ok = false;
static bool rivian_aol_toi_ok = false;
// FM Pilot: an EPAS_EacErrorCode is about the angle channel only. The rack keeps applying the torque overlay through it
// (AdventurePilot drives Dec 17-20: 36 of 36 errors), so it withdraws the external angle (0x110), not the torque.
// A refused 0x110 is a counter gap that latches the EPAS, so openpilot gets a few frames to stop asking first.
#define RIVIAN_AOL_EAC_ERROR_GRACE_US 100000U
static bool rivian_aol_eac_error = false;
static uint32_t rivian_aol_eac_error_ts = 0U;
static uint8_t rivian_aol_feature = 0U;
static uint32_t rivian_aol_grant_ts = 0U;
// FM Pilot stalk steering (AdventurePilot's Rivian Enhanced MADS): the driver's stalk-up click from idle is a physical
// grant too. VDM_AdasSts (0x162) comes from the vehicle side and is RX-checked (checksum, counter) when this is on.
static bool rivian_aol_stalk = false;
static uint8_t rivian_aol_stalk_prev = 0U;

static void rivian_aol_clear(void) {
  rivian_aol_token = false;
  rivian_aol_pending = false;
  rivian_aol_session = false;
}

static void rivian_aol_reset(void) {
  rivian_aol_clear();
  rivian_aol_enabled = false;
  rivian_aol_longitudinal = false;
  rivian_aol_requested = false;
  rivian_aol_drive = false;
  rivian_aol_eps_ok = false;
  rivian_aol_toi_ok = false;
  rivian_aol_eac_error = false;
  rivian_aol_eac_error_ts = 0U;
  rivian_aol_feature = 0U;
  rivian_aol_grant_ts = 0U;
  rivian_aol_stalk = false;
  rivian_aol_stalk_prev = 0U;
}

static bool rivian_aol_angle_blocked(void) {
  return rivian_aol_eac_error &&
    (safety_get_ts_elapsed(microsecond_timer_get(), rivian_aol_eac_error_ts) > RIVIAN_AOL_EAC_ERROR_GRACE_US);
}

static void rivian_aol_request(uint8_t mask) {
  rivian_aol_requested |= mask != 0U;
}

static uint8_t rivian_aol_request_mask(void) {
  const uint32_t now = microsecond_timer_get();
  const uint32_t grant_age = safety_get_ts_elapsed(now, rivian_aol_grant_ts);
  const bool request_expired = rivian_aol_requested &&
    (safety_get_ts_elapsed(now, aol_host_request_ts) > AOL_HOST_REQUEST_TIMEOUT_US);
  const bool pending_expired = rivian_aol_pending && (grant_age > AOL_HOST_REQUEST_TIMEOUT_US);
  uint8_t request = 0U;
  if (relay_malfunction || safety_rx_checks_invalid || !aol_rx_healthy() || request_expired || pending_expired ||
      (rivian_aol_session && !heartbeat_engaged)) {
    rivian_aol_clear();
  } else if (heartbeat_engaged) {
    // Pending activation needs a strictly later host request, inside the
    // original physical grant deadline. Neither observation renews that grant.
    const bool joined = !rivian_aol_pending || ((aol_host_axis_mask != 0U) &&
      (safety_get_ts_elapsed(now, aol_host_request_ts) < grant_age));
    if (joined) {
      rivian_aol_pending = false;
      rivian_aol_session = rivian_aol_token;
      request = aol_host_axis_mask;
    }
  } else {
  }
  return request;
}

static uint8_t rivian_aol_permission(void) {
  const uint8_t request = rivian_aol_request_mask();
  uint8_t permission = 0U;
  if (acc_main_on && rivian_aol_drive && rivian_aol_eps_ok && rivian_aol_toi_ok) {
    if (rivian_aol_token && !rivian_aol_pending) {
      permission = request & 1U;
    }
    if (rivian_aol_longitudinal && controls_allowed && !brake_pressed && !gas_pressed) {
      permission |= request & 2U;
    }
  }
  return permission;
}

static void rivian_aol_observe(const CANPacket_t *msg) {
  if (rivian_aol_enabled) {
    if (msg_matches(msg, 0x150U, 0U)) {
      const uint8_t gear = msg->data[2] & 0xFU;
      rivian_aol_drive = gear == 4U;
      if ((gear == 0U) || (gear == 1U)) {
        rivian_aol_clear();
      }
    }
    if (msg_matches(msg, 0x380U, 0U)) {
      rivian_aol_toi_ok = (msg->data[4] & 0x28U) == 0U;
    }
    if (msg_matches(msg, 0x390U, 0U)) {
      const uint8_t state = (msg->data[4] >> 1U) & 7U;
      const bool error = (msg->data[4] >> 4U) != 0U;
      if (error && !rivian_aol_eac_error) {
        rivian_aol_eac_error_ts = microsecond_timer_get();
      }
      rivian_aol_eac_error = error;
      rivian_aol_eps_ok = state <= 3U;
      if (state == 4U) {
        rivian_aol_clear();
      }
    }
    // FM Pilot stalk steering: a stalk-up click (UP_1 from idle or down, not UP_2's release) with stock cruise not
    // engaged grants one lateral session like an ordinary engagement does. With cruise engaged the click is the
    // cancel and grants nothing. openpilot asks for the session on the same click (carstate one frame later).
    if (rivian_aol_stalk && msg_matches(msg, 0x162U, 0U)) {
      const uint8_t request = msg->data[7] & 0x7U;
      if ((request == 1U) && (rivian_aol_stalk_prev != 1U) && (rivian_aol_stalk_prev != 2U) &&
          (rivian_aol_feature != 1U) && acc_main_on && rivian_aol_drive && rivian_aol_eps_ok && rivian_aol_toi_ok &&
          !rivian_aol_session) {
        rivian_aol_token = true;
        rivian_aol_pending = true;
        rivian_aol_grant_ts = microsecond_timer_get();
      }
      rivian_aol_stalk_prev = request;
    }
    if (msg_matches(msg, 0x100U, 2U)) {
      const uint8_t feature = msg->data[2] >> 5U;
      if ((feature == 1U) && (rivian_aol_feature != 1U) && controls_allowed && rivian_aol_drive &&
          !brake_pressed && rivian_aol_eps_ok && rivian_aol_toi_ok && !rivian_aol_session) {
        // FM Pilot: the gas may be pressed. It is the same physical engagement (stock ACC engages and controls_allowed
        // sets with it), and without a grant here the whole engagement had no steering. Longitudinal still needs it
        // released (rivian_aol_permission).
        // Engaging cruise while already steering keeps the running session. A new pending grant would drop
        // lateral until the next host request, and the refused 0x110 frames in between fault the EPAS (EacErrorCode 7).
        rivian_aol_token = true;
        rivian_aol_pending = true;
        rivian_aol_grant_ts = microsecond_timer_get();
      }
      rivian_aol_feature = feature;
      acc_main_on = (feature == 0U) || (feature == 1U);
      if (!acc_main_on) {
        rivian_aol_clear();
      }
    }
  }
}
