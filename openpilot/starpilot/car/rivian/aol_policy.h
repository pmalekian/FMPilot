#pragma once

#include "openpilot/selfdrive/pandad/aol_protocol.h"

// FM Pilot: the dual-intercept harness's bits (4 angle control, 8/16 torque tune; opendbc rivian values.py
// FM_SAFETY_MASK) don't change the AOL profile. The red panda's own config (SECONDARY_TX) never gets AOL.
inline constexpr uint16_t RIVIAN_FM_SAFETY_MASK = 0x1CU;

inline bool rivian_aol_param(uint16_t param) {
  const uint16_t stock = param & static_cast<uint16_t>(~RIVIAN_FM_SAFETY_MASK);
  return (stock == 0U) || (stock == 1U);
}

// Native capability is additionally required. RELEASE param1 advertises none.
inline constexpr AolSafetyProfile RIVIAN_AOL_PROFILE{33U, rivian_aol_param, true};
