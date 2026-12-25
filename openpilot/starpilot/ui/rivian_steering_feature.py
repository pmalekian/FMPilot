"""FM Pilot: Rivian steering mode, torque tune and stalk steering on the vehicle settings page (comma and Galaxy).

Both are read once when a drive starts (car.rivian.steering_settings.read), so a change applies at the next drive.
Saved as the ASCII digit of the choice; labels come from steering_settings.
"""
from openpilot.starpilot.car.rivian import steering_settings
from openpilot.starpilot.saved_document import commit_exact
from openpilot.starpilot.saved_source import read_saved
from openpilot.starpilot.ui.feature_settings_state import FeatureRow

MAX_BYTES = 8
TIMING = " Applies at the next drive."
# key: (label, choices, default, purpose)
SETTINGS = {
  steering_settings.STEER_MODE_KEY: (
    "Steering Mode", steering_settings.STEER_MODES, steering_settings.DEFAULT_STEER_MODE,
    "Stock torque is StarPilot's Rivian steering. The two angle modes steer by angle and need FM Pilot's " +
    "dual-intercept angle harness; without it the truck uses stock torque."),
  steering_settings.TORQUE_TUNE_KEY: (
    "Steering Torque Tune", steering_settings.TORQUE_TUNES, steering_settings.DEFAULT_TORQUE_TUNE,
    "Torque limits for torque steering in every steering mode. The panda enforces the same limits."),
  steering_settings.STALK_STEERING_KEY: (
    "Stalk Up Engages Steering", steering_settings.STALK_STEERING_CHOICES, steering_settings.DEFAULT_STALK_STEERING,
    "With Always On Lateral and cruise not engaged, a stalk-up click turns steering on or off by itself. With " +
    "cruise engaged the stalk up stays the cancel."),
}
KEYS = frozenset(SETTINGS)


def read_choice(params, key):
  """(value, raw, readable, valid). Missing reads as the default; only the exact digit of a known choice is valid."""
  _, choices, default, _ = SETTINGS[key]
  raw, readable = read_saved(params, key, MAX_BYTES)
  codes = {str(code).encode("ascii"): code for code in choices}
  valid = readable and (raw is None or raw in codes)
  return (codes[raw] if valid and raw is not None else default), raw, readable, valid


class RivianSteeringFeature:
  def __init__(self, owner):
    self.owner = owner

  def capability(self):
    cp = self.owner.vehicle_params()
    try:
      if cp is None or cp.brand != "rivian" or cp.notCar:
        return None
      return (str(cp.carFingerprint), str(cp.brand))
    except (AttributeError, TypeError, ValueError):
      return None

  def rows(self, parked):
    capability = self.capability()
    if capability is None:
      return ()
    allowed = parked and self.owner.authority("parked_preferences")
    rows = []
    for key, (label, choices, default, purpose) in SETTINGS.items():
      value, raw, readable, valid = read_choice(self.owner.params, key)
      reason = (purpose + TIMING if valid else
                f"Restore {choices[default]} to repair this saved choice." if readable else "Saved choice cannot be read.")
      rows.append(FeatureRow(key, label, choices[value] if valid else "Invalid saved choice", raw,
                             choices=tuple(choices.values()), available=allowed and readable, capability=capability,
                             repair_value="" if valid else choices[default], default_value=choices[default], reason=reason))
    return tuple(rows)

  def apply(self, request):
    setting = SETTINGS.get(request.key)
    if (setting is None or request.dependencies or request.related_source is not None or request.display_unit or
        request.direction):
      return False
    _, choices, default, _ = setting
    value = next((code for code, label in choices.items() if label == request.value), None)
    if value is None:
      return False
    owner = self.owner

    def authorized():
      capability = self.capability()
      _, raw, readable, valid = read_choice(owner.params, request.key)
      return (owner.authority("parked_preferences") and bool(request.vehicle_fingerprint) and
              owner.vehicle_fingerprint() == request.vehicle_fingerprint and capability is not None and
              capability == request.capability and readable and raw == request.expected and (valid or value == default))

    result = commit_exact(owner.params, key=request.key, max_bytes=MAX_BYTES, raw=str(value).encode("ascii"),
                          expected=request.expected, authorized=authorized, temp_prefix=".rivian-steering-")
    return result.committed and result.verified
