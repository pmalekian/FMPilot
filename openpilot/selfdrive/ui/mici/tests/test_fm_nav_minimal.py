"""FM Pilot: the Minimal navigation view's maneuver arrows."""
from openpilot.selfdrive.ui.mici.onroad.navigation import ARROWS, maneuver_shape


def test_maneuver_shapes():
  assert maneuver_shape('turn', 'right') == (ARROWS['right'], False)
  assert maneuver_shape('turn', 'left') == (ARROWS['right'], True)
  assert maneuver_shape('turn', 'slight left') == (ARROWS['slight right'], True)
  assert maneuver_shape('turn', 'sharp right') == (ARROWS['sharp right'], False)
  assert maneuver_shape('turn', 'uturn') == (ARROWS['uturn'], False)  # a left U-turn
  assert maneuver_shape('continue', 'straight') == (ARROWS['straight'], False)
  assert maneuver_shape('depart', '') == (ARROWS['straight'], False)
  assert maneuver_shape('arrive', 'right') == ([], False)  # the destination pin


def test_map_is_the_default(monkeypatch):
  # AdventurePilot port: FM_NavView defaults to Map, which keeps the 261 px map panel exactly as before
  from unittest.mock import patch
  from openpilot.common.params import Params
  from openpilot.selfdrive.ui.mici.onroad.navigation import MINI_PANEL_WIDTH, PANEL_WIDTH, NavigationPanel
  from openpilot.selfdrive.ui.ui_state import ui_state
  assert Params().get_default_value('FM_NavView') == 0
  assert not Params().get_default_value('FM_NavChevrons')
  monkeypatch.setattr(ui_state, 'fm_nav_view', 0)
  monkeypatch.setattr(ui_state, 'fm_nav_chevrons', False)
  real = ui_state.params
  for value, width in ((None, PANEL_WIDTH), (0, PANEL_WIDTH), (1, MINI_PANEL_WIDTH), (2, 0), (3, 0), (99, PANEL_WIDTH)):
    def get(k, return_default=False, v=value):
      if k == 'FM_NavView':
        return real.get_default_value(k) if v is None and return_default else v
      return real.get(k, return_default=return_default)
    with patch.object(ui_state, 'params') as params:  # reads only; nothing is written
      params.get.side_effect = get
      params.get_bool.side_effect = lambda k: True if k == 'FM_NavChevrons' else real.get_bool(k)
      ui_state.update_params()
    assert ui_state.fm_nav_view == (value or 0)
    assert NavigationPanel.width() == width
    assert ui_state.fm_nav_chevrons
