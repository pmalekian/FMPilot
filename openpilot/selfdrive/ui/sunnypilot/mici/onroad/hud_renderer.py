"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import raylib_nb as rl

from openpilot.selfdrive.ui.mici.onroad.hud_renderer import HudRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad.blind_spot_indicators import BlindSpotIndicators
from openpilot.selfdrive.ui.sunnypilot.onroad.lateral_mode import lateral_mode
from openpilot.selfdrive.ui.sunnypilot.onroad.park_sensors import ParkSensorsIcon
from openpilot.selfdrive.ui.sunnypilot.onroad.park_test_mode import ParkTestPanel
from openpilot.selfdrive.ui.ui_state import ui_state


class HudRendererSP(HudRenderer):
  def __init__(self):
    super().__init__()
    self.blind_spot_indicators = BlindSpotIndicators()
    self.park_sensors = ParkSensorsIcon()  # FM Pilot Park Sensors icon (FM_ParkSensorsUI)
    self.park_test = ParkTestPanel()  # FM Pilot Park Sensors Test Mode (FM_ParkSensorsUI = 2)
    self._sp_engaged: bool = False

  def _update_state(self) -> None:
    super()._update_state()
    self.blind_spot_indicators.update()
    self.park_sensors.update()
    lateral_mode.update()
    self.wheel_tint = lateral_mode.wheel_tint

    sp_engaged = ui_state.engaged
    if sp_engaged != self._sp_engaged:
      self._chestnut_fade_time = rl.get_time() if sp_engaged else 0
    self._sp_engaged = sp_engaged

  def _render(self, rect: rl.Rectangle) -> None:
    if ui_state.fm_park_test_mode:  # FM Pilot: the raw sensor readings replace the HUD (state above still updates)
      self.park_test.render(rect)
      return
    super()._render(rect)
    self.blind_spot_indicators.render(rect)
    self.park_sensors.render(rect)
