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
