"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

FM Pilot: param rows for the comma 4 that show the stored value again each time their panel opens, fall back to the
param's default when it is missing or unusable, and work for FLOAT params. The stock rows (ui/mici/widgets/button.py)
read a missing param as off, and the multi-option one uses the value as a list index.

Attribute names carry a _row_ prefix: the stock buttons already use _label, _param, _params and _options.
"""
import math
import time
from collections.abc import Callable
from typing import Any

import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.selfdrive.ui.mici.widgets.button import COMPLICATION_GREY, LABEL_COLOR, BigButton, BigMultiToggle, BigParamControl
from openpilot.selfdrive.ui.mici.widgets.dialog import BigDialogBase
from openpilot.sunnypilot import read_setting
from openpilot.system.ui.lib.application import FontWeight, TextAlignment, TextAlignmentVertical, gui_app
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import UnifiedLabel

MAX_PILLS = 3  # as many as fit the height of a button
STEP_BUTTON_SIZE = 120
REPEAT_DELAY = 0.5  # seconds held before repeating
REPEAT_INTERVAL = 0.1  # seconds
DETAIL_FONT_SIZE = 24


class ParamToggleRow(BigParamControl):
  """A BOOL param. Missing or garbled = the param's default, which get_bool does not know."""

  def __init__(self, text: str, param: str, *, description: str = ""):
    super().__init__(text, param, description=description)
    self.refresh()

  @property
  def checked(self) -> bool:
    return self._checked

  def refresh(self):
    self.set_checked(bool(read_setting(self.params, self.param)))

  def show_event(self):
    super().show_event()
    self.refresh()


class DetailText(BigButton):
  """A button with small text under its value, computed by `row_detail` from the stored settings each time the row refreshes."""

  def __init__(self, *args, detail: Callable[[], str] | None = None, **kwargs):
    self._row_detail_source = detail
    self._row_detail_label = UnifiedLabel("", DETAIL_FONT_SIZE, FontWeight.ROMAN, COMPLICATION_GREY, alignment_vertical=TextAlignmentVertical.BOTTOM)
    super().__init__(*args, **kwargs)

  @property
  def row_detail(self) -> str:
    return self._row_detail_label.text

  def refresh_detail(self):
    if self._row_detail_source is not None:
      self._row_detail_label.set_text(self._row_detail_source())

  def _draw_subtitle(self, rect: rl.Rectangle):
    if self.row_detail:
      self._row_detail_label.render(rect)
      rect = rl.Rectangle(rect.x, rect.y, rect.width, rect.height - self._row_detail_label.get_content_height(int(rect.width)))
    super()._draw_subtitle(rect)


class ParamChoiceRow(DetailText, BigMultiToggle):
  """A param of any type stepped through (stored value, label) choices, one per tap. Any other stored value shows as the default."""

  def __init__(self, text: str, param: str, choices: tuple[tuple[Any, str], ...], default: Any, *, detail: Callable[[], str] | None = None,
               description: str = ""):
    super().__init__(text, [label for _, label in choices], detail=detail, description=description)
    self._row_params = Params()
    self._row_param = param
    self._row_values = [value for value, _ in choices]
    self._row_default = self._row_values.index(default)
    self._sub_label.set_font_size(32)  # so a choice like "stock AdventurePilot" fits on one line
    self.refresh()

  def _get_label_font_size(self):
    return 40

  @property
  def choice(self) -> Any:
    """The stored value the row shows."""
    return self._row_values[self._options.index(self.value)]

  def refresh(self):
    stored = self._row_params.get(self._row_param, return_default=True)
    self.set_value(self._options[self._row_values.index(stored) if stored in self._row_values else self._row_default])
    self.refresh_detail()

  def show_event(self):
    super().show_event()
    self.refresh()

  def _handle_mouse_release(self, mouse_pos):
    super()._handle_mouse_release(mouse_pos)
    self._row_params.put(self._row_param, self.choice, block=True)
    self.refresh_detail()

  def _draw_content(self, btn_y: float):
    if len(self._options) <= MAX_PILLS:
      super()._draw_content(btn_y)
    else:
      BigButton._draw_content(self, btn_y)


class StepButton(Widget):
  """Round - or + button. One step per tap, repeating while held."""

  def __init__(self, sign: int, callback: Callable[[int], None]):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, STEP_BUTTON_SIZE, STEP_BUTTON_SIZE))
    self._sign = sign
    self._callback = callback
    self._repeat_at: float | None = None
    self._repeated = False
    self._txt_bg = gui_app.texture("icons_mici/buttons/button_circle.png", STEP_BUTTON_SIZE, STEP_BUTTON_SIZE)
    self._txt_pressed_bg = gui_app.texture("icons_mici/buttons/button_circle_pressed.png", STEP_BUTTON_SIZE, STEP_BUTTON_SIZE)
    self._txt_disabled_bg = gui_app.texture("icons_mici/buttons/button_circle_disabled.png", STEP_BUTTON_SIZE, STEP_BUTTON_SIZE)

  def _handle_mouse_press(self, mouse_pos):
    super()._handle_mouse_press(mouse_pos)
    self._repeat_at = time.monotonic() + REPEAT_DELAY
    self._repeated = False

  def _handle_mouse_release(self, mouse_pos):
    super()._handle_mouse_release(mouse_pos)
    self._repeat_at = None
    if not self._repeated:
      self._callback(self._sign)

  def _process_mouse_events(self):
    super()._process_mouse_events()
    if not self.is_pressed:
      self._repeat_at = None
    elif self._repeat_at is not None and time.monotonic() >= self._repeat_at:
      self._repeat_at = time.monotonic() + REPEAT_INTERVAL
      self._repeated = True
      self._callback(self._sign)

  def _render(self, _):
    bg = self._txt_disabled_bg if not self.enabled else self._txt_pressed_bg if self.is_pressed else self._txt_bg
    rl.draw_texture_ex(bg, rl.Vector2(self._rect.x, self._rect.y), 0, 1.0, rl.WHITE)

    color = LABEL_COLOR if self.enabled else rl.Color(255, 255, 255, int(255 * 0.35))
    x, y = self._rect.x + self._rect.width / 2, self._rect.y + self._rect.height / 2
    rl.draw_rectangle_rec(rl.Rectangle(x - 20, y - 3, 40, 6), color)
    if self._sign > 0:
      rl.draw_rectangle_rec(rl.Rectangle(x - 3, y - 20, 6, 40), color)


class NumberRow(DetailText):
  """An INT or FLOAT param (the type of `default`). Tapping it opens the - / + editor. `show` gives the text for a value,
  `on_change` runs after each step."""

  def __init__(self, text: str, param: str, value_range: tuple[float, float], step: float, default: float, *, title: str,
               show: Callable[[Any], str], detail: Callable[[], str] | None = None, on_change: Callable[[], None] | None = None, description: str = ""):
    super().__init__(text, "", detail=detail, description=description)
    self._row_params = Params()
    self._row_param = param
    self._row_range = value_range
    self._row_step = step
    self._row_default = default
    self._row_show = show
    self._row_on_change = on_change
    self.set_click_callback(lambda: gui_app.push_widget(NumberEditor(self, title)))
    self.refresh()

  def _get_label_font_size(self):
    return 36  # two lines of label and the value

  @property
  def number(self) -> Any:
    """The stored value within the range, or the default if it is missing or not a number."""
    stored = self._row_params.get(self._row_param, return_default=True)
    if not isinstance(stored, type(self._row_default)) or not math.isfinite(stored):
      return self._row_default
    return min(max(stored, self._row_range[0]), self._row_range[1])

  def can_step(self, sign: int) -> bool:
    return self._row_shown > self._row_range[0] if sign < 0 else self._row_shown < self._row_range[1]

  def adjust(self, sign: int):
    """One step down or up, onto a whole number of steps."""
    steps = self.number / self._row_step
    steps = math.floor(steps + 1) if sign > 0 else math.ceil(steps - 1)
    number = type(self._row_default)(min(max(steps * self._row_step, self._row_range[0]), self._row_range[1]))
    self._row_params.put(self._row_param, number, block=True)
    self.refresh()
    if self._row_on_change is not None:
      self._row_on_change()

  def refresh(self):
    self._row_shown = self.number
    self.set_value(self._row_show(self._row_shown))
    self.refresh_detail()

  def show_event(self):
    super().show_event()
    self.refresh()


class PercentRow(NumberRow):
  """A FLOAT param in percent, two decimals."""

  def __init__(self, text: str, param: str, percent_range: tuple[float, float], step: float, default: float,
               *, title: str, description: str = ""):
    super().__init__(text, param, percent_range, step, float(default), title=title, show=lambda percent: f"{percent:.2f} %", description=description)


class NumberEditor(BigDialogBase):
  def __init__(self, row: NumberRow, title: str):
    super().__init__()
    self._row = row
    self._title = title
    self._value_label = self._child(UnifiedLabel("", 54, FontWeight.BOLD, LABEL_COLOR, alignment=TextAlignment.CENTER,
                                                 alignment_vertical=TextAlignmentVertical.MIDDLE))
    self._title_label = self._child(UnifiedLabel(title, 30, FontWeight.ROMAN, COMPLICATION_GREY, alignment=TextAlignment.CENTER))
    self._minus = self._child(StepButton(-1, row.adjust))
    self._plus = self._child(StepButton(1, row.adjust))
    for button, sign in ((self._minus, -1), (self._plus, 1)):
      button.set_enabled(lambda s=sign: self.enabled and not self.is_dismissing and row.enabled and row.can_step(s))

  def _render(self, _):
    button_y = self._rect.y + 36
    self._minus.set_position(self._rect.x + 20, button_y)
    self._minus.render()
    self._plus.set_position(self._rect.x + self._rect.width - 20 - STEP_BUTTON_SIZE, button_y)
    self._plus.render()

    margin = 20 + STEP_BUTTON_SIZE
    self._value_label.set_text(self._row.value)
    self._value_label.render(rl.Rectangle(self._rect.x + margin, button_y, self._rect.width - 2 * margin, STEP_BUTTON_SIZE))
    self._title_label.set_text(f"{self._title}\n{self._row.row_detail}" if self._row.row_detail else self._title)
    self._title_label.render(rl.Rectangle(self._rect.x + 20, self._rect.y + 168, self._rect.width - 40, self._rect.height - 168))
