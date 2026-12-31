"""
FM Pilot: the steering controller and the saved steering values as settings that can change while driving.
"""
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot import value_table
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.values import SurfaceValues

CONTROLLER_KEY = "FM_SteerController"
APPLY_KEY = "FM_SteerValuesApply"
KEYS = (CONTROLLER_KEY, APPLY_KEY) + value_table.PARAM_KEYS
FRAMES_PER_KEY = 5  # one setting at a time, to keep the reads out of controlsd's 10 ms: all of them every 1.6 s
RAMP_TIME = 1.0  # s, from the values before to the new ones


class SavedSettings:
  """The settings as last read."""
  def __init__(self, params):
    self.params = params
    self.saved = {key: self._read(key) for key in KEYS}
    self.frame = 0

  def _read(self, key):
    return self.params.get(key, return_default=True)

  def get(self, key):
    return self.saved[key]

  def update(self) -> bool:
    """Once per frame. True when a setting changed."""
    self.frame += 1
    if self.frame % FRAMES_PER_KEY:
      return False
    key = KEYS[self.frame // FRAMES_PER_KEY % len(KEYS)]
    value = self._read(key)
    changed = value != self.saved[key]
    self.saved[key] = value
    return changed


class ValuesRamp:
  """Brings new values in over a second, so the torque doesn't step. No values counts as all 0, which changes nothing."""
  def __init__(self, values: SurfaceValues | None, dt: float):
    self.step = dt / RAMP_TIME
    self.jump(values)

  def jump(self, values: SurfaceValues | None) -> None:
    self.start = self.target = values
    self.weight = 1.0

  def aim(self, values: SurfaceValues | None) -> None:
    if values != self.target:
      self.start, self.target, self.weight = self.current(), values, 0.0

  def current(self) -> SurfaceValues | None:
    return self.target if self.weight >= 1.0 else SurfaceValues.between(self.start, self.target, self.weight)

  def update(self) -> SurfaceValues | None:
    if self.weight < 1.0:
      self.weight = min(self.weight + self.step, 1.0)
    return self.current()
