"""FM Pilot: the onroad wheel shows what steers in the Rivian angle modes (green angle, blue torque)."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import pytest

from opendbc.car.rivian.values import RivianFlags
from openpilot.starpilot.ui.appearance_preferences import OnroadAppearance
from openpilot.starpilot.ui.onroad_compact_widgets import CompactHudRenderer
from openpilot.starpilot.ui.onroad_state import OnroadState, SpeedLimitObservation
from openpilot.starpilot.ui.raylib import rl
from openpilot.starpilot.ui.rivian_wheel_tint import ANGLE_RGB, TORQUE_RGB, RivianWheelTint
from openpilot.starpilot.ui.runtime_snapshot import RuntimeSnapshotAdapter
from openpilot.starpilot.ui.shell import ShellMode
from openpilot.starpilot.ui.tests.test_runtime_snapshot import NOW, vehicle_ui

MS = 1_000_000


def out(torque):
  return NS(actuatorsOutput=NS(torqueOutputCan=torque, torque=0.0))


@pytest.mark.parametrize('flag', [RivianFlags.STEER_TORQUE_ANGLE, RivianFlags.STEER_ANGLE])
def test_color_follows_the_channel_without_flicker(flag):
  cp, tint = NS(brand='rivian', flags=int(flag)), RivianWheelTint()
  assert tint.update(cp, True, out(0), NOW) == ANGLE_RGB
  assert tint.update(cp, True, out(-40), NOW + 10 * MS) == TORQUE_RGB
  assert tint.update(cp, True, out(0), NOW + 100 * MS) == TORQUE_RGB  # a zero crossing
  assert tint.update(cp, True, out(0), NOW + 200 * MS) == ANGLE_RGB
  # steering off, or a stale carOutput: no color, and no memory of the old one
  tint.update(cp, True, out(40), NOW + 210 * MS)
  assert tint.update(cp, True, None, NOW + 220 * MS) is None
  assert tint.update(cp, True, out(0), NOW + 230 * MS) == ANGLE_RGB
  assert tint.update(cp, False, out(40), NOW + 240 * MS) is None


def test_no_color_in_stock_torque_or_on_other_cars():
  tint = RivianWheelTint()
  assert tint.update(None, True, out(5), NOW) is None
  assert tint.update(NS(brand='rivian', flags=int(RivianFlags.DUAL_INTERCEPT)), True, out(5), NOW) is None
  assert tint.update(NS(brand='honda', flags=int(RivianFlags.STEER_ANGLE)), True, out(5), NOW) is None


@pytest.mark.parametrize('flags,torque,rgb', [(RivianFlags.STEER_TORQUE_ANGLE, 0, ANGLE_RGB), (RivianFlags.STEER_TORQUE_ANGLE, 90, TORQUE_RGB),
                                              (RivianFlags.STEER_ANGLE, 0, ANGLE_RGB), (0, 90, (255, 255, 255))])
def test_wheel_drawn_from_the_live_messages(flags, torque, rgb, tmp_path):
  # carControl has latActive without longActive: steering only
  ui = vehicle_ui(tmp_path, brand='rivian', carFingerprint='RIVIAN_R1', flags=int(flags))
  ui.sm.put('carOutput', out(torque))
  state = RuntimeSnapshotAdapter(ui).build(ShellMode.ONROAD, now_ns=NOW).onroad
  assert state.lateral_active
  hud = CompactHudRenderer(Mock(), Path('/unused'))
  hud._wheel = Mock()
  with patch.object(rl, 'draw_texture_pro') as draw:
    hud.render_steering_wheel(state)
  assert tuple(getattr(draw.call_args.args[-1], key) for key in 'rgb') == rgb


def test_brake_lamp_option_stays_on_top():
  state = OnroadState(True, True, 10, None, SpeedLimitObservation(), lateral_active=True, wheel_tint=ANGLE_RGB, brake_lights=True)
  hud = CompactHudRenderer(Mock(), Path('/unused'))
  hud._wheel = Mock()
  with patch.object(rl, 'draw_texture_pro') as draw:
    hud.render_steering_wheel(state)
    assert tuple(getattr(draw.call_args.args[-1], key) for key in 'rgb') == ANGLE_RGB
    hud.render_steering_wheel(replace(state, appearance=OnroadAppearance(wheel_brake_lights=True)))
    assert tuple(getattr(draw.call_args.args[-1], key) for key in 'rgb') == (255, 0, 0)
