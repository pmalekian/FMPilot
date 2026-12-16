"""FM Pilot Park Sensors Test Mode (park_test_mode.py). Ported from FM Pilot c6f282951."""
from openpilot.cereal import log
from openpilot.selfdrive.ui.onroad.alert_renderer import Alert
from openpilot.selfdrive.ui.sunnypilot.onroad.park_test_mode import (FRONT_ROWS, NAMES, REAR_ROWS, ZONE_COLOR, angle_text, cell_color,
                                                                     cell_text, layout, park_test_alert)
from openpilot.selfdrive.ui.sunnypilot.onroad.park_sensors import ZONE_AMBER, ZONE_ORANGE, ZONE_RED
import raylib_nb as rl

AlertStatus = log.SelfdriveState.AlertStatus


def alert(event, status=AlertStatus.normal):
  return Alert(text1="x", status=status, alert_type=f"{event}/warning")


def test_alerts_pass_through_when_off():
  a = alert("laneTurnRight")
  assert park_test_alert(a, False) is a
  assert park_test_alert(None, True) is None


def test_test_mode_hides_normal_alerts_like_the_turn_alert():
  assert park_test_alert(alert("laneTurnLeft"), True) is None
  assert park_test_alert(alert("laneTurnRight"), True) is None
  assert park_test_alert(alert("preLaneChangeLeft"), True) is None


def test_test_mode_keeps_driver_monitoring_and_above_normal():
  for event in ("driverDistracted1", "driverDistracted2", "driverDistracted3", "driverUnresponsive1", "tooDistracted"):
    a = alert(event)
    assert park_test_alert(a, True) is a
  for status in (AlertStatus.userPrompt, AlertStatus.critical):
    a = alert("steerTempUnavailable", status)
    assert park_test_alert(a, True) is a


def test_cell_text():
  assert cell_text(5.1) == "--" and cell_text(0.0) == "0!" and cell_text(1.624) == "1.62" and cell_text(0.4) == "0.40"


def test_cell_color_follows_the_sliders():
  assert cell_color(5.1, 1.6, 0.9) == ZONE_COLOR[0] and cell_color(0.0, 1.6, 0.9) == ZONE_COLOR[0]
  assert cell_color(1.5, 1.6, 0.9) == ZONE_COLOR[ZONE_AMBER]
  assert cell_color(1.0, 1.6, 0.9) == ZONE_COLOR[ZONE_ORANGE]
  assert cell_color(0.5, 1.6, 0.9) == ZONE_COLOR[ZONE_RED]
  assert cell_color(1.5, 1.0, 0.5) == ZONE_COLOR[0]


def test_angle_text():
  assert angle_text(0.2) == "0°" and angle_text(14.4) == "14° L" and angle_text(-14.0) == "14° R"


def test_layout_fits_the_comma_4_camera_view():
  rect = rl.Rectangle(72, 0, 464, 240)  # 536 x 240 less the 72 px side panel
  cells, front, rear = layout(rect)
  assert len(cells) == len(NAMES) == 12
  for c in cells:
    assert c.x >= rect.x and c.y >= rect.y and c.x + c.width <= rect.x + rect.width and c.y + c.height <= rect.y + rect.height
    assert c.width > 90 and c.height > 50  # room for "0.00" at the value size
  for i, a in enumerate(cells):  # no overlaps
    for b in cells[i + 1:]:
      assert a.x + a.width <= b.x or b.x + b.width <= a.x or a.y + a.height <= b.y or b.y + b.height <= a.y
  # truck seen from above: front block left, rear right; driver column left; rows side, corner, middle
  for rows, block in ((FRONT_ROWS, front), (REAR_ROWS, rear)):
    for r, (d, p) in enumerate(rows):
      assert block.x <= cells[d].x < cells[p].x < block.x + block.width
      assert NAMES[d][1] == "D" and NAMES[p][1] == "P" and NAMES[d][2] == NAMES[p][2] == "SCM"[r]
