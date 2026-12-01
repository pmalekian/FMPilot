"""FM Pilot angle steering (fm-dev-sync-a): the comma 4 wheel icon is drawn in the angle/torque colour and a tap on it
flips the angle/torque request. Renders for real (raylib_nb), because a wrong argument type there only shows up as a
crash on the first tap in the truck (AdventurePilot's version passed MousePos straight to check_collision_point_rec)."""
import pytest

rl = pytest.importorskip("raylib_nb")

from opendbc.car import structs
from opendbc.car.rivian.values import RivianFlags
from openpilot.system.ui.lib.application import gui_app, MousePos
from openpilot.selfdrive.ui.ui_state import ui_state


class DictParams(dict):
  def get_bool(self, k):
    return bool(self.get(k, False))

  def put_bool(self, k, v):
    self[k] = v


@pytest.fixture(scope="module")
def hud():
  gui_app.init_window("wheel tap test")
  from openpilot.selfdrive.ui.sunnypilot.mici.onroad.hud_renderer import HudRendererSP
  cp = structs.CarParams()
  cp.brand = "rivian"
  cp.flags = int(RivianFlags.ANGLE_HARNESS)
  ui_state.CP = cp
  h = HudRendererSP()
  yield h
  gui_app.close()


def _draw(hud, tint):
  from openpilot.selfdrive.ui.sunnypilot.onroad import lateral_mode as lm
  hud.wheel_tint = tint
  rl.begin_drawing()
  hud._draw_steering_wheel(rl.Rectangle(0, 0, 536, 240))
  rl.end_drawing()
  return lm


def test_wheel_draws_in_both_colours(hud):
  from openpilot.selfdrive.ui.sunnypilot.onroad.lateral_mode import ANGLE_COLOR, TORQUE_COLOR
  for tint in (None, ANGLE_COLOR, TORQUE_COLOR):
    _draw(hud, tint)
    assert hud._wheel_hit_rect is not None


def test_tap_flips_the_request(hud, monkeypatch):
  _draw(hud, None)
  monkeypatch.setattr(hud, "_params", DictParams(RivianEnableAngleSteering=True))
  monkeypatch.setattr(hud, "_torque_toggle_ctx", lambda: True)
  r = hud._wheel_hit_rect
  on = MousePos(r.x + r.width / 2, r.y + r.height / 2)
  off = MousePos(r.x + r.width + 50, r.y)

  hud.wheel_press(on)
  hud.wheel_release(on)
  assert hud._params.get_bool("RivianForceTorqueSteerReq")
  assert hud.angle_tap_consumed()
  assert not hud.angle_tap_consumed()  # once per tap

  # pressed on the wheel, released elsewhere: not a tap
  hud.wheel_press(on)
  hud.wheel_release(off)
  assert hud._params.get_bool("RivianForceTorqueSteerReq")
  assert not hud.angle_tap_consumed()


def test_no_tap_when_not_allowed(hud, monkeypatch):
  _draw(hud, None)
  monkeypatch.setattr(hud, "_params", DictParams(RivianEnableAngleSteering=True))
  monkeypatch.setattr(hud, "_torque_toggle_ctx", lambda: False)
  r = hud._wheel_hit_rect
  on = MousePos(r.x + r.width / 2, r.y + r.height / 2)
  hud.wheel_press(on)
  hud.wheel_release(on)
  assert not hud._params.get_bool("RivianForceTorqueSteerReq")
  assert not hud.angle_tap_consumed()


def test_road_view_passes_touches_to_the_wheel(hud, monkeypatch):
  """the wheel is drawn in the road view's side panel, outside the HUD widget's own rect: the road view must hand
  every press/release to it, and skip its go-home click when the tap was the wheel's"""
  from types import SimpleNamespace
  from openpilot.selfdrive.ui.mici.onroad.augmented_road_view import AugmentedRoadView
  _draw(hud, None)
  monkeypatch.setattr(hud, "_params", DictParams(RivianEnableAngleSteering=True))
  monkeypatch.setattr(hud, "_torque_toggle_ctx", lambda: True)
  went_home = []
  view = object.__new__(AugmentedRoadView)
  view._hud_renderer = hud
  view._bookmark_icon = SimpleNamespace(interacting=lambda: False)
  view._click_delay = None
  view._click_callback = lambda: went_home.append(True)
  r = hud._wheel_hit_rect
  on = MousePos(r.x + r.width / 2, r.y + r.height / 2)
  AugmentedRoadView._handle_mouse_press(view, on)
  AugmentedRoadView._handle_mouse_release(view, on)
  assert hud._params.get_bool("RivianForceTorqueSteerReq")
  assert went_home == []
  elsewhere = MousePos(r.x + r.width + 200, r.y)
  AugmentedRoadView._handle_mouse_press(view, elsewhere)
  AugmentedRoadView._handle_mouse_release(view, elsewhere)
  assert went_home == [True]
