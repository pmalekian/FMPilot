"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
from collections.abc import Callable
import raylib_nb as rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot import value_table
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import ListItemSP, LineSeparatorSP
from openpilot.system.ui.sunnypilot.widgets.option_control import OptionControlSP
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.network import NavButton
from openpilot.system.ui.widgets.scroller_tici import Scroller

SCALE = 100  # the control counts in hundredths of a percent, the param holds percent


class SteerValueControl(OptionControlSP):
  """- / + control for one saved steering value. Shows a stored value past its limits at the limit, as it is applied."""

  def __init__(self, value: value_table.SteerValue):
    self._default_percent = value.default_percent
    lowest, highest = value.percent_range
    super().__init__(value.param_key, round(lowest * SCALE), round(highest * SCALE), round(value_table.STEP_PERCENT * SCALE),
                     enabled=ui_state.is_offroad, label_width=420, use_float_scaling=True, label_callback=self._label)

  def _read_param(self) -> None:
    percent = self.params.get(self.param_key, return_default=True)
    if percent is None or not math.isfinite(percent):
      percent = self._default_percent
    self.current_value = min(max(round(percent * SCALE), self.min_value), self.max_value)

  def _label(self, value: int) -> str:
    text = f"{value / SCALE:g}%"
    return f"{text} {tr('(default)')}" if value == round(self._default_percent * SCALE) else text


class FMSteerValuesSettingsLayout(Widget):
  """The saved steering values (FM_SteerVal_*), one row for each entry of fm_starpilot/value_table.py."""

  def __init__(self, back_btn_callback: Callable):
    super().__init__()
    self._back_button = NavButton(tr("Back"))
    self._back_button.set_click_callback(back_btn_callback)

    items = self._initialize_items()
    self._scroller = Scroller(items, line_separator=False, spacing=0)

  def _initialize_items(self):
    self._intro = ListItemSP(
      title=lambda: tr("Saved Steering Values"),
      description=lambda: tr("Fine adjustments, in percent, applied on top of the selected steering controller. 0% changes nothing. " +
                             "Turn the vehicle off to change them. They take effect on the next drive."),
    )
    items = [self._intro]
    for group in value_table.GROUPS:
      items.append(LineSeparatorSP(40))
      items += [self._value_item(value) for value in value_table.VALUES if value.group == group]
    return items

  @staticmethod
  def _value_item(value: value_table.SteerValue) -> ListItemSP:
    def description() -> str:
      lowest, highest = value.percent_range
      text = tr("Default {}%, from {}% to {}%.").format(*(f"{v:g}" for v in (value.default_percent, lowest, highest)))
      if value.dynamic_bound:
        text += " " + tr("The highest value that can act also depends on the driving situation.")
      return text

    # labels repeat between groups, so the group is part of the title
    return ListItemSP(title=lambda: f"{tr(value.group)}: {tr(value.label)}", description=description,
                      action_item=SteerValueControl(value), inline=False)

  def _render(self, rect):
    self._back_button.set_position(self._rect.x, self._rect.y + 20)
    self._back_button.render()
    content_rect = rl.Rectangle(rect.x, rect.y + self._back_button.rect.height + 40, rect.width, rect.height - self._back_button.rect.height - 40)
    self._scroller.render(content_rect)

  def show_event(self):
    self._scroller.show_event()
    self._intro.show_description(True)
