"""
The 30 editable steering values: names, bounds, defaults and labels. Pure data.

Ported for FM Pilot from StarPilot (openpilot/starpilot/flm/canonical_surface_adapter.py, NAMES and RAW_DOMAINS).
Defaults are the values from Frankie's StarPilot tune export of Dec 29, 2026.

Copyright (c) 2018, Comma.ai, Inc.
Copyright (c) 2026, firestar5683 and StarPilot contributors
SPDX-License-Identifier: MIT

Units: the params and the settings rows hold percent, the controllers use fractions ("internal": 0.5 % = 0.005).

Sides: StarPilot picks the "_left" value when the lateral accel setpoint is >= 0, and positive is to the right, so the
stored "_left" values act on right turns and the "_right" values on left turns. The stored names are kept so exports
still match; the labels name the turn that is really affected.
"""
import math
from dataclasses import dataclass

PARAM_PREFIX = "FM_SteerVal_"
DISPLAY_SCALE = 100.0  # internal fraction x this = percent
STEP_PERCENT = 0.25


@dataclass(frozen=True)
class SteerValue:
  name: str  # StarPilot's stored name
  lower: float  # internal
  upper: float  # internal
  default_percent: float
  label: str
  group: str
  # the limit that counts also depends on speed or torque and is checked per frame where the value is used;
  # lower and upper are only the outer limits
  dynamic_bound: bool = False
  note: str = ""  # for the settings rows: where the value stops acting, or what else it does

  @property
  def param_key(self) -> str:
    return PARAM_PREFIX + self.name

  @property
  def percent_range(self) -> tuple[float, float]:
    """Lowest and highest percent a settings row can offer: the bounds, brought in to a whole number of steps."""
    steps_per_unit = DISPLAY_SCALE / STEP_PERCENT
    return (math.ceil(self.lower * steps_per_unit - 1e-6) * STEP_PERCENT,
            math.floor(self.upper * steps_per_unit + 1e-6) * STEP_PERCENT)


GROUP_TURN = "Turn strength"
GROUP_CENTER = "Near center"
GROUP_DEADBAND = "Center deadband"
GROUP_FRICTION = "Friction threshold"
GROUP_LOW_SPEED = "Low speed"
GROUP_CURVES = "Curves"
GROUPS = (GROUP_TURN, GROUP_CENTER, GROUP_DEADBAND, GROUP_FRICTION, GROUP_LOW_SPEED, GROUP_CURVES)

# The highest deadband that still acts is about 1 % at 11 mph, 5 % at 34 mph and 11 % at 78 mph
DEADBAND_NOTE = "One set too high turns off all five at that speed. Less fits at lower speed, and over 11% never acts."
ANGLE_ASSIST_NOTE = "Any value above 0% can hold torque to 100% below about 17 mph, which takes away part of FM Max's extra torque."

# In StarPilot's order. The curve speeds are percent changes of a speed, limited by the range StarPilot allows for that speed.
VALUES: tuple[SteerValue, ...] = (
  SteerValue("ff_gain_left", -0.25, 0.25, 0.0, "Overall strength, right turns", GROUP_TURN),
  SteerValue("ff_gain_right", -0.25, 0.25, 0.0, "Overall strength, left turns", GROUP_TURN),
  SteerValue("turn_in_boost_left", -0.10, 0.25, 0.5, "Turn-in boost, right turns", GROUP_TURN),
  SteerValue("turn_in_boost_right", -0.10, 0.25, 0.5, "Turn-in boost, left turns", GROUP_TURN),
  SteerValue("unwind_taper_left", 0.0, 0.25, 0.5, "Unwind reduction, right turns", GROUP_TURN),
  SteerValue("unwind_taper_right", 0.0, 0.25, 0.5, "Unwind reduction, left turns", GROUP_TURN),
  SteerValue("center_taper_max", 0.0, 0.18, 0.5, "Softer near center, from 40 mph", GROUP_CENTER),
  SteerValue("highway_center_taper_max", 0.0, 0.18, 0.5, "Softer near center, from 55 mph", GROUP_CENTER),
  # percent of the friction accel despite the names, interpolated between 0, 5, 10, 15 and 25 m/s
  SteerValue("center_deadband_crawl_deg", 0.0, 0.25, 0.0, "Deadband at a stop", GROUP_DEADBAND, True, DEADBAND_NOTE),
  SteerValue("center_deadband_low_deg", 0.0, 0.25, 0.0, "Deadband at 11 mph", GROUP_DEADBAND, True, DEADBAND_NOTE),
  SteerValue("center_deadband_mid_deg", 0.0, 0.25, 0.5, "Deadband at 22 mph", GROUP_DEADBAND, True, DEADBAND_NOTE),
  SteerValue("center_deadband_fast_deg", 0.0, 0.25, 0.5, "Deadband at 34 mph", GROUP_DEADBAND, True, DEADBAND_NOTE),
  SteerValue("center_deadband_highway_deg", 0.0, 0.25, 0.5, "Deadband at 56 mph and up", GROUP_DEADBAND, True, DEADBAND_NOTE),
  SteerValue("turn_in_threshold_reduction_left", 0.0, 0.25, 0.0, "Turn-in reduction, right turns", GROUP_FRICTION),
  SteerValue("turn_in_threshold_reduction_right", 0.0, 0.25, 0.0, "Turn-in reduction, left turns", GROUP_FRICTION),
  SteerValue("unwind_threshold_increase_left", 0.0, 0.25, 0.0, "Unwind increase, right turns", GROUP_FRICTION),
  SteerValue("unwind_threshold_increase_right", 0.0, 0.25, 0.0, "Unwind increase, left turns", GROUP_FRICTION),
  SteerValue("crawl_turn_in_ff_boost_left", 0.0, 0.25, 0.0, "Crawl turn-in boost, right turns", GROUP_LOW_SPEED),
  SteerValue("crawl_turn_in_ff_boost_right", 0.0, 0.25, 0.0, "Crawl turn-in boost, left turns", GROUP_LOW_SPEED),
  SteerValue("low_speed_angle_assist_max_torque", 0.0, 0.25, 0.0, "Wheel angle assist", GROUP_LOW_SPEED, True, ANGLE_ASSIST_NOTE),
  SteerValue("curvy_speed_min", -0.25, 0.25, 0.0, "Unwind cut: lowest speed", GROUP_CURVES),  # of 7.2 m/s
  SteerValue("curvy_speed_max", -0.25, 25.0 / 21.5 - 1, 0.0, "Unwind cut: highest speed", GROUP_CURVES),  # of 21.5 m/s
  SteerValue("curvy_turn_in_trim_speed_min", -0.25, 0.25, 0.0, "Turn-in cut: lowest speed", GROUP_CURVES),  # of 11.5 m/s
  SteerValue("curvy_turn_in_trim_speed_max", -0.25, 25.0 / 20.5 - 1, 0.0, "Turn-in cut: highest speed", GROUP_CURVES),  # of 20.5 m/s
  SteerValue("curvy_turn_in_trim_left", 0.0, 0.20, 0.0, "Turn-in cut, right turns", GROUP_CURVES),
  SteerValue("curvy_turn_in_trim_right", 0.0, 0.20, 0.0, "Turn-in cut, left turns", GROUP_CURVES),
  SteerValue("curvy_unwind_floor_relief_left", 0.0, 0.25, 0.0, "Unwind cut, right turns", GROUP_CURVES),
  SteerValue("curvy_unwind_floor_relief_right", 0.0, 0.25, 0.0, "Unwind cut, left turns", GROUP_CURVES),
  SteerValue("curvy_unwind_extra_reduction_left", 0.0, 0.25, 0.0, "Extra unwind cut, right turns", GROUP_CURVES),
  SteerValue("curvy_unwind_extra_reduction_right", 0.0, 0.25, 0.0, "Extra unwind cut, left turns", GROUP_CURVES),
)

NAMES = tuple(v.name for v in VALUES)
PARAM_KEYS = tuple(v.param_key for v in VALUES)
BY_NAME = {v.name: v for v in VALUES}

# In StarPilot's export but always 0 there and never editable, so they have no param.
FIXED_NAMES = (
  "friction_threshold_crawl",
  "friction_threshold_low",
  "friction_threshold_mid",
  "friction_threshold_fast",
  "friction_threshold_highway",
)


def to_internal(percent: float) -> float:
  return float(percent) / DISPLAY_SCALE


def clamp(name: str, internal: float) -> float:
  """Hold a value to its outer limits. Raises KeyError for an unknown name and ValueError for NaN or infinity."""
  value = BY_NAME[name]
  if not math.isfinite(internal):
    raise ValueError(f"{name} is not finite")
  return min(max(float(internal), value.lower), value.upper)
