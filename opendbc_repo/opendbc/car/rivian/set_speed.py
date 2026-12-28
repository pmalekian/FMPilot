"""The driver's cruise set speed under openpilot longitudinal (base GEN1).

The truck keeps its own set speed off the buses openpilot reads, so it is kept here from the same controls the driver
uses: it follows the cluster speed until cruise engages, the right steering wheel button's right / left click steps it
(held: to the next multiple of 5 mph or 10 km/h), and a stalk-down tap raises it to the present speed, as the truck does.

From AdventurePilot (opendbc/sunnypilot/car/rivian/carstate_ext.py update_longitudinal_upgrade, AdventurePilotDev/
AdventurePilot dev-a-src; short press on release by Geomglot), without its button offset and resume settings. FM Pilot:
the buttons are optional and freshness checked. Without them (no longitudinal kit and no red panda, or the network went
quiet) the set speed stays what it was, and the stalk still raises it; it is never a constant.
"""
from opendbc.car.common.conversions import Conversions as CV

MIN_SET_SPEED = 20 * CV.MPH_TO_MS
MAX_SET_SPEED = 85 * CV.MPH_TO_MS
LONG_PRESS_FRAMES = 66  # 100 Hz frames; a held button repeats at this rate


class SetSpeed:
  def __init__(self):
    self.speed = MIN_SET_SPEED
    self.held_frames = {1: 0, -1: 0}
    self.held_long = {1: False, -1: False}
    self.stalk_down_prev = False
    self.cruise_enabled_prev = False

  def _step(self, direction: int, long_press: bool, metric: bool) -> None:
    unit = CV.KPH_TO_MS if metric else CV.MPH_TO_MS
    shown = round(self.speed / unit)
    if long_press:
      grid = 10 if metric else 5
      shown = (shown // grid + 1) * grid if direction > 0 else (-(-shown // grid) - 1) * grid
    else:
      shown += direction
    self.speed = shown * unit

  def update(self, cruise_enabled: bool, v_cluster: float, metric: bool, buttons: tuple[bool, bool] | None, stalk_down: bool) -> float:
    """buttons: (increase, decrease) held, or None while no fresh wheel button message is there."""
    for direction, pressed in zip((1, -1), buttons if buttons is not None else (False, False), strict=True):
      if pressed:
        self.held_frames[direction] += 1
        if not cruise_enabled:
          self.held_long[direction] = True  # pressed before cruise engaged: its release is no step
        if self.held_frames[direction] % LONG_PRESS_FRAMES == 0:
          self.held_long[direction] = True
          self._step(direction, True, metric)
      else:
        # a short press acts on release; a press whose release was never seen (the source went quiet) does nothing
        if self.held_frames[direction] and not self.held_long[direction] and buttons is not None:
          self._step(direction, False, metric)
        self.held_frames[direction] = 0
        self.held_long[direction] = False

    if not cruise_enabled or not self.cruise_enabled_prev:
      self.speed = v_cluster
    elif stalk_down and not self.stalk_down_prev:
      self.speed = max(self.speed, v_cluster)
    self.stalk_down_prev = stalk_down
    self.cruise_enabled_prev = cruise_enabled

    self.speed = max(MIN_SET_SPEED, min(self.speed, MAX_SET_SPEED))
    return self.speed
