"""EVPilot's "Set Speed: Always Show" (AlwaysShowSetSpeed) chip on the comma 4 (EVPilot 6ffee3602 / a0b81f19c).

Off by default: nothing is drawn and the HUD is AP's. On: once the big MAX has faded, a compact chip stays while engaged
and no alert covers the top. The HUD is built without a window and the raylib draw calls are recorded, not run.
"""
from types import SimpleNamespace

import pytest

pytest.importorskip("raylib_nb")

import raylib_nb as rl

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.mici.onroad import hud_renderer as hud_mod
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import CHIP_MARGIN, HudRenderer
from openpilot.selfdrive.ui.ui_state import ui_state


@pytest.fixture
def draws(monkeypatch):
  calls = []
  monkeypatch.setattr(hud_mod.rl, "draw_rectangle_rounded", lambda rect, *a: calls.append(("box", rect)))
  monkeypatch.setattr(hud_mod.rl, "draw_text_ex", lambda font, text, *a: calls.append(("text", text)))
  monkeypatch.setattr(hud_mod, "measure_text_cached", lambda font, text, size: rl.Vector2(size * len(text) * 0.6, size))
  monkeypatch.setattr(ui_state, "is_metric", False)
  return calls


def _hud(max_alpha=0.0, engaged=True, top_icons=True, cruise_set=True):
  hud = HudRenderer.__new__(HudRenderer)
  hud.is_cruise_set = cruise_set
  hud.set_speed = 88.5  # km/h: 55 mph
  hud.set_speed_tint = None
  hud._can_draw_top_icons = top_icons
  hud._set_speed_alpha = max_alpha
  hud._chip_alpha_filter = FirstOrderFilter(0.0, 0.1, 0.05)
  hud._chip_inset = 0.0
  hud._font_display = hud._font_semi_bold = None
  hud._status = SimpleNamespace(weight=lambda status: 0.0 if engaged else 1.0)
  return hud


def _settle(hud, frames=60):
  rect = rl.Rectangle(0, 0, 536, 240)
  for _ in range(frames):
    hud._draw_set_speed_chip(rect)


def test_off_by_default_draws_nothing(draws, monkeypatch):
  monkeypatch.setattr(ui_state, "always_show_set_speed", False)
  _settle(_hud())
  assert draws == []


def test_on_shows_the_set_speed_once_max_faded(draws, monkeypatch):
  monkeypatch.setattr(ui_state, "always_show_set_speed", True)
  _settle(_hud())
  assert ("text", "55") in draws and ("text", "MAX") in draws


@pytest.mark.parametrize("kw", [{"max_alpha": 1.0}, {"engaged": False}, {"top_icons": False}, {"cruise_set": False}])
def test_hidden_while_max_shows_disengaged_under_alerts_or_no_cruise(draws, monkeypatch, kw):
  monkeypatch.setattr(ui_state, "always_show_set_speed", True)
  _settle(_hud(**kw))
  assert draws == []


def test_inset_keeps_it_right_of_the_icon_column(draws, monkeypatch):
  monkeypatch.setattr(ui_state, "always_show_set_speed", True)
  hud = _hud()
  hud.set_chip_inset(92)
  _settle(hud)
  box = next(rect for kind, rect in draws if kind == "box")
  assert box.x == 92 + CHIP_MARGIN
