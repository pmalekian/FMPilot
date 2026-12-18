"""FM Pilot "Minimal Cam" navigation view (FM_NavView 3): a head-up card and lane strip on the full camera."""
import itertools
import time
from types import SimpleNamespace
from unittest.mock import patch

import raylib_nb as rl

from openpilot.selfdrive.ui.mici.onroad import navigation
from openpilot.selfdrive.ui.mici.onroad.navigation import (CAMERA_VIEW, HUD_CARD, LANE_CELL, LANE_STRIP_MAX_WIDTH, MINI_PANEL_WIDTH, MINIMAL_CAM_VIEW,
                                                           PANEL_WIDTH, NavigationPanel, chevrons_shown, hud_layout, lane_arrows)
from openpilot.selfdrive.ui.ui_state import ui_state

RECT = rl.Rectangle(0, 0, 536, 240)


def lane(directions, active=False, active_direction='none'):
  return SimpleNamespace(directions=list(directions), active=active, activeDirection=active_direction)


# navInstruction.lanes as logged on Dec 17 (I-290 drive): the off ramp to I 290 East at 745 m, and I 355 North at 206 m
I290_EXIT = [lane(['straight']), lane(['straight']), lane(['straight']), lane(['right'], True, 'right'), lane(['right'], True, 'right')]
I355_NORTH = [lane(['straight']), lane(['straight']), lane(['right'], True, 'right')]


def instruction(lanes=(), distance=745., text='I 290 East'):
  return SimpleNamespace(maneuverType='off ramp', maneuverModifier='right', maneuverDistance=distance, maneuverPrimaryText=text,
                         timeRemaining=3954., lanes=list(lanes))


def test_other_views_unchanged(monkeypatch):
  for view, width in ((0, PANEL_WIDTH), (1, MINI_PANEL_WIDTH), (CAMERA_VIEW, 0), (MINIMAL_CAM_VIEW, 0)):
    monkeypatch.setattr(ui_state, 'fm_nav_view', view)
    assert NavigationPanel.width() == width
  assert (CAMERA_VIEW, MINIMAL_CAM_VIEW) == (2, 3)
  # the road markings belong to the Camera view: the augmented road view passes "is the Camera view" here
  assert chevrons_shown(True, True) and not chevrons_shown(False, True)


def test_card_without_lane_data():
  card, cells = hud_layout(RECT, [])
  assert cells == []
  assert (card.width, card.height) == HUD_CARD
  assert card.x + card.width / 2 == RECT.width / 2
  # right of the icon column and the set speed chip, above the horizon (100 px) where a lead shows
  assert card.x >= 178 and card.y + card.height <= 72


def test_lane_strip_from_logged_lanes():
  for lanes, active in ((I290_EXIT, [False, False, False, True, True]), (I355_NORTH, [False, False, True])):
    card, cells = hud_layout(RECT, lanes)
    assert len(cells) == len(lanes)
    assert [a for _, a, _ in cells] == active
    assert [arrows for _, _, arrows in cells] == [['right'] if a else ['straight'] for a in active]
    xs = [cell.x for cell, _, _ in cells]
    assert all(b - a == LANE_CELL[0] for a, b in itertools.pairwise(xs))  # left to right, side by side
    assert xs[0] + LANE_CELL[0] * len(lanes) / 2 == RECT.width / 2
    assert all(cell.y >= card.y + card.height and cell.y + cell.height <= 104 for cell, _, _ in cells)


def test_lane_arrows():
  assert lane_arrows(lane(['straight', 'right'])) == (False, ['straight', 'right'])  # a lane not to use shows all its arrows
  assert lane_arrows(lane(['straight', 'slightRight'], True, 'slightRight')) == (True, ['slight right'])
  assert lane_arrows(lane(['left', 'straight'], True)) == (True, ['left', 'straight'])  # no active direction given
  assert lane_arrows(lane(['none'])) == (False, ['straight'])
  assert lane_arrows(lane([], True, 'slightLeft')) == (True, ['slight left'])


def test_many_lanes_fit():
  _, cells = hud_layout(RECT, [lane(['straight'])] * 12)
  assert len(cells) == 12
  assert cells[-1][0].x + cells[-1][0].width - cells[0][0].x <= LANE_STRIP_MAX_WIDTH + 1e-6
  assert cells[0][0].x >= 92


def test_draw_hud(monkeypatch):
  """What is drawn, without fonts: the arrow, distance and road name, then one arrow per lane."""
  panel = object.__new__(NavigationPanel)
  panel._accent, panel._muted = rl.Color(155, 230, 185, 255), rl.Color(162, 175, 185, 255)
  monkeypatch.setattr(ui_state, 'is_metric', False)
  for lanes in ((), I290_EXIT):
    with patch.object(navigation, 'gui_label') as label, patch.object(navigation, 'draw_maneuver') as arrow, \
         patch.object(navigation.rl, 'draw_rectangle_rounded') as box, patch.object(navigation.rl, 'draw_line_ex') as line:
      panel.draw_hud(RECT, instruction(lanes))
    assert [c.args[1] for c in label.call_args_list] == ['0.5 mi', 'I 290 East']
    assert arrow.call_args_list[0].args[2:5] == (1.25, 'off ramp', 'right')
    assert arrow.call_count == 1 + len(lanes)
    assert box.call_count == (2 if lanes else 1)
    assert bool(line.call_count) == bool(lanes)
    if lanes:
      colors = [c.args[5] for c in arrow.call_args_list[1:]]
      assert [(c.r, c.g, c.b) == (72, 235, 132) for c in colors] == [False, False, False, True, True]
      assert [c.args[4] for c in arrow.call_args_list[1:]] == ['straight'] * 3 + ['right'] * 2


def test_hud_uses_the_camera_chip_gating(monkeypatch):
  """The card shows what camera_instruction() returns: a route, a fresh instruction and a GPS fix."""
  panel = object.__new__(NavigationPanel)
  monkeypatch.setattr(ui_state, 'fm_park_test_mode', False)
  monkeypatch.setattr(ui_state, 'fm_nav_view', MINIMAL_CAM_VIEW)
  sm = ui_state.sm
  monkeypatch.setitem(sm.data, 'navInstruction', instruction(I355_NORTH, 206., 'I 355 North'))
  monkeypatch.setitem(sm.data, 'gpsLocation', SimpleNamespace(hasFix=True))
  monkeypatch.setitem(sm.data, 'carState', SimpleNamespace(vEgo=0.))
  monkeypatch.setitem(sm.valid, 'gpsLocationExternal', False)
  for key in ('gpsLocation', 'navInstruction'):
    monkeypatch.setitem(sm.valid, key, True)
    monkeypatch.setitem(sm.alive, key, True)
    monkeypatch.setitem(sm.recv_time, key, time.monotonic())
    monkeypatch.setitem(sm.recv_frame, key, ui_state._started_frame + 1)
  nav = panel.camera_instruction()
  assert nav.maneuverPrimaryText == 'I 355 North' and len(nav.lanes) == 3
  for data, key, value in ((sm.valid, 'navInstruction', False), (sm.recv_time, 'navInstruction', time.monotonic() - 30), (sm.recv_time, 'gpsLocation', 0)):
    with patch.dict(data, {key: value}):
      assert panel.camera_instruction() is None


# ---- lanes from the Junction Geometry log (Mapbox intersections or OSM turn:lanes) when navd's banner has none

def junction(arrows='left|through|through;right', active=0b100, valid=0b100, distance=200., turn=90., source='navOsm'):
  return SimpleNamespace(valid=True, laneArrows=arrows, lanesActive=active, lanesValid=valid, distance=distance,
                         turnAngle=turn, source=source)


def turn_instruction(modifier='right', distance=206.):
  return SimpleNamespace(maneuverType='turn', maneuverModifier=modifier, maneuverDistance=distance, maneuverPrimaryText='Elm St',
                         timeRemaining=600., lanes=[])


def test_junction_lanes_from_osm_turn_lanes():
  lanes = navigation.junction_lanes(junction(), turn_instruction())
  assert [ln.active for ln in lanes] == [False, False, True]
  assert [lane_arrows(ln) for ln in lanes] == [(False, ['left']), (False, ['straight']), (True, ['right'])]
  left = navigation.junction_lanes(junction('left|left|through', 0b11, 0b11, turn=-90.), turn_instruction('left'))
  assert [lane_arrows(ln) for ln in left] == [(True, ['left']), (True, ['left']), (False, ['straight'])]
  # an unmarked lane draws as straight; Mapbox spellings ("slight right") work too
  assert lane_arrows(navigation.junction_lanes(junction('through|', 0b10, 0b10), turn_instruction())[1]) == (True, ['straight'])
  assert lane_arrows(navigation.junction_lanes(junction('straight|slight right', 0b10, 0b10, turn=30.),
                                               turn_instruction('slight right'))[1]) == (True, ['slight right'])


def test_junction_lanes_only_for_the_same_maneuver():
  assert navigation.junction_lanes(junction(distance=400.), turn_instruction()) == []        # another junction
  assert navigation.junction_lanes(junction(turn=-90.), turn_instruction('right')) == []     # the other side
  assert navigation.junction_lanes(junction(source='osm'), turn_instruction()) == []         # blinker-only, not the route
  assert navigation.junction_lanes(junction(arrows=''), turn_instruction()) == []
  assert navigation.junction_lanes(None, turn_instruction()) == []


def test_camera_instruction_fills_lanes_from_the_junction_log(monkeypatch):
  panel = object.__new__(NavigationPanel)
  monkeypatch.setattr(ui_state, 'fm_park_test_mode', False)
  sm = ui_state.sm
  monkeypatch.setitem(sm.data, 'navInstruction', turn_instruction())
  monkeypatch.setitem(sm.data, 'gpsLocation', SimpleNamespace(hasFix=True))
  monkeypatch.setitem(sm.data, 'carState', SimpleNamespace(vEgo=0.))
  monkeypatch.setitem(sm.data, 'fmTurnPlan', SimpleNamespace(junction=junction()))
  monkeypatch.setitem(sm.valid, 'gpsLocationExternal', False)
  for key in ('gpsLocation', 'navInstruction'):
    monkeypatch.setitem(sm.valid, key, True)
    monkeypatch.setitem(sm.alive, key, True)
    monkeypatch.setitem(sm.recv_time, key, time.monotonic())
    monkeypatch.setitem(sm.recv_frame, key, ui_state._started_frame + 1)
  monkeypatch.setitem(sm.seen, 'fmTurnPlan', True)
  monkeypatch.setitem(sm.recv_time, 'fmTurnPlan', time.monotonic())
  assert [ln.active for ln in panel.camera_instruction().lanes] == [False, False, True]
  monkeypatch.setitem(sm.recv_time, 'fmTurnPlan', time.monotonic() - 5)      # stale log: no strip
  assert panel.camera_instruction().lanes == []
  monkeypatch.setitem(sm.recv_time, 'fmTurnPlan', time.monotonic())
  monkeypatch.setitem(sm.data, 'navInstruction', instruction(I355_NORTH, 206., 'I 355 North'))   # Mapbox banner lanes win
  assert len(panel.camera_instruction().lanes) == 3
