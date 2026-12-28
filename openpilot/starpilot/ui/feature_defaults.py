"""Default values and numeric bounds for saved driving settings."""

from openpilot.selfdrive.car.cruise import LOW_SPEED_CRUISE_ON_SET
from openpilot.starpilot.curve_speed.preferences import GENTLE_KEY, MASTER_KEY as CURVE_MASTER_KEY, NO_LEAD_KEY as CURVE_NO_LEAD_KEY
from openpilot.starpilot.lateral.blendful import MIN_SPEED as BLENDFUL_MIN_SPEED, MIN_SPEED_LOWEST as BLENDFUL_MIN_SPEED_LOWEST
from openpilot.starpilot.lateral.blendful_runtime import KEY as BLENDFUL_KEY, MIN_SPEED_KEY as BLENDFUL_MIN_SPEED_KEY
from openpilot.starpilot.lateral.lane_centering import MAX_MIN_SPEED, MIN_SPEED, STRENGTH_MAX
from openpilot.starpilot.lateral.turn_hint_preferences import ON_SIGNAL_KEY as TURN_HINT_ON_SIGNAL_KEY, REPEAT_KEY as TURN_HINT_REPEAT_KEY
from openpilot.starpilot.longitudinal.downhill_coast import KEY as DOWNHILL_KEY, SURPLUS_KEY, MAX_SURPLUS_MPH
from openpilot.starpilot.longitudinal.encouragement import BOOST_KEYS, BOOST_STRENGTH_KEYS, MAX_BOOST_PERCENT, KEY as NUDGE_KEY
from openpilot.starpilot.longitudinal.lead_approach_runtime import KEY as LEAD_APPROACH_KEY
from openpilot.starpilot.longitudinal.lead_sensitivity import KEY as LEAD_SENSITIVITY_KEY
from openpilot.starpilot.longitudinal.lead_takeoff_preferences import KEY as LEAD_TAKEOFF_KEY
from openpilot.starpilot.longitudinal.planner_selection import KEY as PLANNER_SELECTION_KEY
from openpilot.starpilot.speed_limits.runtime_settings import WHEEL_OVERRIDE_KEY

AGGRESSIVE_COOLING_KEY = "AggressiveCoolingEnabled"
AGGRESSIVE_COOLING_DESCRIPTION = ("Runs the fan sooner and harder to keep the comma 10-16 °C (18-29 °F) cooler on hot days, " +
                                  "at the cost of more fan noise. Applies next drive.")
BOOL_DEFAULTS = {
  "VolkswagenMuteClusterTakeover": False,
  "GMPedalLongitudinal": False, "ForceStops": True, "AlwaysAllowUploads": False, "TurnAssist": True,
  "DriveModeProfiles": False, "DriveModeAcceleration": True, "DriveModeDeceleration": True,
  "SubaruAvhStartup": False,
  "SubaruStopStartOff": False,
  "ToyotaDashDistanceSync": False,
  "ToyotaEnhancedBsm": False,
  "ToyotaFarRadarLead": False,
  "EarlyRadarLead": False,
  "SubaruSNG": False,
  "SubaruRedneckCruise": False,
  "RedneckCruise": False,
  "ReverseCruise": False, "ToyotaAutoHold": False, "SNGHack": False, "JeepBrakeHold": False, "VoltSNG": False, "GMAutoHold": False, "VoltOnePedalMode": False,
  "RemapCancelToDistance": False, "LongPitch": True, "DisableOpenpilotLongitudinal": False,
  "SpeedLimitController": False, "ShowSpeedLimits": True,
  "SLCOnEngage": False,
  WHEEL_OVERRIDE_KEY: False,
  "PauseLateralOnSignal": False,
  "LaneCentering": False, "LaneCenteringPauseOnSignal": True, "LaneCenteringMinSpeedEnabled": False,
  BLENDFUL_KEY: False,
  "CustomPersonalities": False, PLANNER_SELECTION_KEY: True,
  LEAD_APPROACH_KEY: False,
  LEAD_TAKEOFF_KEY: False,
  LEAD_SENSITIVITY_KEY: False,
  TURN_HINT_ON_SIGNAL_KEY: True, TURN_HINT_REPEAT_KEY: False,
  DOWNHILL_KEY: False,
  NUDGE_KEY: True,
  LOW_SPEED_CRUISE_ON_SET: False,
  "DisengageOnAccelerator": False,
  AGGRESSIVE_COOLING_KEY: False,
  CURVE_MASTER_KEY: False, CURVE_NO_LEAD_KEY: False, GENTLE_KEY: True,
  "ShowCSCStatus": False,
  "ForceAutoTuneOff": False, "AlwaysOnLateral": True, "NostalgiaMode": False,
}
FLOAT_SPECS = {
  **dict.fromkeys((*BOOST_STRENGTH_KEYS.values(), BOOST_KEYS["traffic"]), (0.0, MAX_BOOST_PERCENT, 5.0, "%")),
  SURPLUS_KEY: (0, MAX_SURPLUS_MPH, 1, "mph"),
  "ForceStopDistanceOffset": (-20, 20, 1, "ft"),
  "LaneCenteringMinSpeedMps": (MIN_SPEED, MAX_MIN_SPEED, 1.0, "m/s"),
  BLENDFUL_MIN_SPEED_KEY: (BLENDFUL_MIN_SPEED_LOWEST, BLENDFUL_MIN_SPEED, 0.1, "m/s"),
  "LaneCenterOffset": (-0.3, 0.3, 0.01, "m"),
  "LaneCenteringE2EAuthority": (0.0, 1.0, 0.05, "fraction"),
  "LaneCenteringStrength": (0.5, STRENGTH_MAX, 0.015, "fraction"),
  **{f"{name}{suffix}": (0.5, 3.0, 0.05, "s")
     for name in ("Aggressive", "Standard", "Relaxed") for suffix in ("Follow", "FollowHigh")},
  **{f"{name}{suffix}": (25.0, 200.0, 5.0, "%")
     for name in ("Aggressive", "Standard", "Relaxed")
     for suffix in ("JerkAcceleration", "JerkDeceleration", "JerkDanger", "JerkSpeedDecrease", "JerkSpeed")},
}
