"""FM Pilot: Rivian steering mode and torque tune.

Both are read once, when a drive starts (car fingerprinting), and stay fixed for that drive: openpilot's steering
type (angle or torque) and the panda's safety limits are chosen at startup. A change takes effect at the next drive.

Steering mode (needs FM Pilot's dual-intercept angle harness for the two angle modes; without it the truck drives
in stock torque whatever this says):
  0 Stock torque            StarPilot's own Rivian torque steering
  1 Torque + angle          openpilot runs its torque controller; the car code steers by angle and hands over to
                            that torque (driver on the wheel, rack not ready) and back
  2 Angle + torque fallback openpilot runs its angle controller; the car code adds its own torque fallback for the
                            hand-overs

Stalk up engages steering (AdventurePilot's Rivian Enhanced MADS, with StarPilot's Always On Lateral): with cruise not
engaged, a stalk-up click turns steering on or off by itself; with cruise engaged it stays the cancel.
  0 Off, 1 On

Torque tune (the torque limits for every mode's torque steering; the panda enforces the same limits):
  0 StarPilot               StarPilot stock: 350 -> 250 by 38 mph, ramp 3 / 5
  1 AdventurePilot          AdventurePilot stock: 385 / 350 / 295 / 275, ramp 3 / 5
  2 AdventurePilot extended AdventurePilot's extended ceiling: 440 / 420 / 325 / 305, ramp 4 / 7, torque filter
  3 FM Max (580)            FM Pilot Max Torque at 580: 580 under 20 mph back to AdventurePilot's curve by 38 mph,
                            ramp 5 under 25 mph, Headroom
"""
from openpilot.starpilot.saved_source import read_saved

STEER_MODE_KEY = "RivianSteerMode"
TORQUE_TUNE_KEY = "RivianTorqueTune"

STEER_MODE_TORQUE = 0
STEER_MODE_TORQUE_ANGLE = 1
STEER_MODE_ANGLE = 2
STEER_MODES = {
  STEER_MODE_TORQUE: "Stock torque",
  STEER_MODE_TORQUE_ANGLE: "Torque + angle",
  STEER_MODE_ANGLE: "Angle + torque fallback",
}

TUNE_STARPILOT = 0
TUNE_AP = 1
TUNE_AP_EXTENDED = 2
TUNE_FM_MAX = 3
TORQUE_TUNES = {
  TUNE_STARPILOT: "StarPilot",
  TUNE_AP: "AdventurePilot",
  TUNE_AP_EXTENDED: "AdventurePilot extended",
  TUNE_FM_MAX: "FM Max (580)",
}

STALK_STEERING_KEY = "RivianStalkSteering"
STALK_STEERING_CHOICES = {0: "Off", 1: "On"}

DEFAULT_STEER_MODE = STEER_MODE_TORQUE
DEFAULT_TORQUE_TUNE = TUNE_STARPILOT
DEFAULT_STALK_STEERING = 1  # on: Frankie's choice (Dec 21), it's how he drives AdventurePilot


def _read_choice(params, key: str, choices: dict[int, str], default: int) -> int:
  raw, readable = read_saved(params, key, 8)
  if not readable or raw is None:
    return default
  try:
    value = int(raw.decode("ascii").strip())
  except (UnicodeDecodeError, ValueError):
    return default
  return value if value in choices else default


def read_stalk_steering(params) -> bool:
  return bool(_read_choice(params, STALK_STEERING_KEY, STALK_STEERING_CHOICES, DEFAULT_STALK_STEERING))


def read(params) -> tuple[int, int]:
  """(steering mode, torque tune) as saved; anything missing, unreadable or unknown reads as the default."""
  return (_read_choice(params, STEER_MODE_KEY, STEER_MODES, DEFAULT_STEER_MODE),
          _read_choice(params, TORQUE_TUNE_KEY, TORQUE_TUNES, DEFAULT_TORQUE_TUNE))
