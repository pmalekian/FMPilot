"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from enum import IntFlag, IntEnum
import math


class RivianFlagsSP(IntFlag):
  LONGITUDINAL_HARNESS_UPGRADE = 1
  ENHANCED_MADS = 2
  # FM Pilot Torque Limit, FM Max Torque above 385 this drive: the panda allows the higher low-speed limit, and the car
  # code uses it with the faster ramp and without AP's 95% cap past 90 degrees. Only set when the panda supports it
  # (MAX_TORQUE_PANDA_SUPPORT)
  HIGH_TORQUE_PANDA = 4
  # FM Pilot Torque Limit = EVPilot: EVPilot's torque curve (CarControllerParams.STEER_MAX_LOOKUP_EVP) this drive
  EVP_TORQUE_LIMIT = 8


class RivianSafetyFlagsSP:
  ENHANCED_MADS = 1
  HIGH_TORQUE = 2  # FM Pilot Max Torque above 385 this drive
  # FM Pilot "Max Torque": the drive's low-speed limit as a level in bits 2-5 (see max_torque_level); the panda decodes
  # the same levels and uses them only with HIGH_TORQUE. This is the sunnypilot safety param (CarParamsSP.safetyParam,
  # the panda's current_safety_param_sp), a separate word from CarParams.safetyConfigs[].safetyParam, where bit 1 is
  # RivianSafetyFlags.SECONDARY_TX (the red panda's config): the two can't collide.
  TORQUE_LEVEL_SHIFT = 2
  TORQUE_LEVEL_MASK = 0xF


class TorqueLimitMode(IntEnum):
  """FM Pilot "Torque Limit" (FM_TorqueLimitMode), read once at onroad start."""
  ADVENTUREPILOT = 0  # AP's STEER_MAX_LOOKUP (default)
  EVPILOT = 1         # EVPilot's [9, 17] -> [350, 250], inside AP's panda envelope
  FM_MAX_TORQUE = 2   # FM Pilot's Max Torque slider (FM_CustomMaxTorque); above 385 needs MAX_TORQUE_PANDA_SUPPORT


# FM Pilot "Max Torque" slider: 385 to 580 in steps of 15. 385 is AP's stock limit (level 0, nothing changes); level n
# (1-13) is 385 + 15 n. The high curve's shape and the panda envelope's shape are from AP 5270cbba (Uncle-Tony, MIT).
# From FM Pilot fm-dev-sync-a (values.py, Frankie Malekian).
MAX_TORQUE_MIN = 385
MAX_TORQUE_MAX = 580
MAX_TORQUE_STEP = 15
MAX_TORQUE_DEFAULT = 385
MAX_TORQUE_LEVELS = (MAX_TORQUE_MAX - MAX_TORQUE_MIN) // MAX_TORQUE_STEP  # 13

# Whether this build's panda safety (safety/modes/rivian.h) enforces the Max Torque levels. False: the panda allows
# 385 at most, as AdventurePilot's, so Max Torque never sets HIGH_TORQUE_PANDA or the safety bits and drives exactly as
# AdventurePilot. The panda change that enforces the levels flips this together with rivian.h, never alone.
MAX_TORQUE_PANDA_SUPPORT = False


def max_torque_grid(value) -> int:
  """Any value -> the nearest slider step, clamped to 385-580. Unreadable values -> 385 (stock)."""
  try:
    v = float(value)
  except (TypeError, ValueError):
    v = MAX_TORQUE_DEFAULT
  if not math.isfinite(v):
    v = MAX_TORQUE_DEFAULT
  v = min(max(v, MAX_TORQUE_MIN), MAX_TORQUE_MAX)
  return MAX_TORQUE_MIN + MAX_TORQUE_STEP * int(round((v - MAX_TORQUE_MIN) / MAX_TORQUE_STEP))


def max_torque_level(value) -> int:
  """Slider value -> level 0-13 (0 = 385, stock)."""
  return (max_torque_grid(value) - MAX_TORQUE_MIN) // MAX_TORQUE_STEP


def high_torque_cap(safety_param: int) -> int:
  """The low-speed torque limit the panda enforces for this drive's sunnypilot safety param: 385 unless HIGH_TORQUE is
  set with a level 1-13 (a Max Torque panda reads it the same way)."""
  if not safety_param & RivianSafetyFlagsSP.HIGH_TORQUE:
    return MAX_TORQUE_MIN
  level = (safety_param >> RivianSafetyFlagsSP.TORQUE_LEVEL_SHIFT) & RivianSafetyFlagsSP.TORQUE_LEVEL_MASK
  if 1 <= level <= MAX_TORQUE_LEVELS:
    return MAX_TORQUE_MIN + MAX_TORQUE_STEP * level
  return MAX_TORQUE_MIN


def torque_limit_mode(value) -> TorqueLimitMode:
  try:
    return TorqueLimitMode(int(value))
  except (TypeError, ValueError):
    return TorqueLimitMode.ADVENTUREPILOT
