"""
FM Pilot: Park Sensors Test Mode (FM_ParkSensorsUI = 2, off by default, Dec 2026).

For trying the 12 Rivian ultrasonics in a parking lot, a driveway or slow streets: the driving screen's camera view
shows every sensor's live reading in meters, laid out like the truck seen from above, front block on the left, rear on
the right, driver side the left column of each, rows side / corner / middle:

     FRONT        5 mph  14° R        REAR
   FDS 1.62   FPS 0.40   |   RDS  --    RPS 0.66
   FDC  --    FPC 2.10   |   RDC  --    RPC 2.42
   FDM  --    FPM  --    |   RDM  --    RPM  --

"--" = nothing seen, "0!" = a raw 0 (blocked or faulted sensor). Values are the newest frame, unsmoothed
(fmCarState.parkSensorsRaw), at any speed or gear, colored by Curb Guard's sliders like the Park Sensors icon (amber
within Slow From, orange from halfway, red inside Hold At). Meanwhile the HUD (speed, set speed, torque bar, icons),
lead marks, the Blendful line and readout and the normal-status alerts (the "Turning Left/Right" alert among them) are
hidden; driver-monitoring alerts and every alert above normal status (take control, steering prompts) still show, sounds
are untouched, and the side panel stays. Display only: nothing here touches steering, speed or driver monitoring.
FM original (Frankie Malekian), ported from FM Pilot c6f282951 (fm-evp-tt).
"""
import raylib_nb as rl

from openpilot.cereal import log
from openpilot.selfdrive.ui.sunnypilot.onroad.park_sensors import N_SENSORS, ZONE_AMBER, ZONE_NONE, ZONE_ORANGE, ZONE_RED, zone_of
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

NAMES = ("FDS", "FDC", "FDM", "FPM", "FPC", "FPS", "RDS", "RDC", "RDM", "RPM", "RPC", "RPS")
# (left column, right column) per row, side / corner / middle; driver side on the left
FRONT_ROWS = ((0, 5), (1, 4), (2, 3))
REAR_ROWS = ((6, 11), (7, 10), (8, 9))
NONE_M = 5.09  # at or past this: nothing seen (Rivian sends 5.1)
ZERO_M = 0.01  # under this: a raw 0

MARGIN, GAP, BLOCK_GAP, HEADER_H = 10, 4, 8, 28
LABEL_SIZE, VALUE_SIZE, HEADER_SIZE = 18, 36, 22
# alerts Test Mode always keeps: driver monitoring by event, and anything above normal status (take control, steering
# prompts, controls unresponsive) by status
DM_EVENTS = frozenset({"driverDistracted1", "driverDistracted2", "driverDistracted3", "driverUnresponsive1",
                       "driverUnresponsive2", "driverUnresponsive3", "tooDistracted"})
NORMAL = log.SelfdriveState.AlertStatus.normal
WHITE = (255, 255, 255)
ZONE_COLOR = {ZONE_NONE: WHITE, ZONE_AMBER: (245, 183, 0), ZONE_ORANGE: (255, 122, 26), ZONE_RED: (255, 59, 48)}


def park_test_alert(alert, test_mode: bool):
  """The alert to show: in Test Mode only driver-monitoring alerts and alerts above normal status; otherwise as is."""
  if not test_mode or alert is None:
    return alert
  if alert.status != NORMAL or alert.alert_type.split("/")[0] in DM_EVENTS:
    return alert
  return None


def cell_text(dist_m: float) -> str:
  if dist_m >= NONE_M:
    return "--"
  if dist_m < ZERO_M:
    return "0!"
  return f"{dist_m:.2f}"


def cell_color(dist_m: float, slow_m: float, hold_m: float) -> tuple[int, int, int]:
  if dist_m >= NONE_M or dist_m < ZERO_M:
    return WHITE
  return ZONE_COLOR[zone_of(dist_m, slow_m, hold_m)]


def angle_text(angle_deg: float) -> str:
  """Steering wheel angle; openpilot's sign is positive left."""
  if abs(angle_deg) < 0.5:
    return "0°"
  return f"{abs(angle_deg):.0f}° {'L' if angle_deg > 0 else 'R'}"


def layout(rect: rl.Rectangle) -> tuple[list[rl.Rectangle], rl.Rectangle, rl.Rectangle]:
  """Cell rectangles in sensor order, and the front and rear block rectangles (the header row sits above them)."""
  top = rect.y + MARGIN + HEADER_H
  block_w = (rect.width - 2 * MARGIN - BLOCK_GAP) / 2
  block_h = rect.height - 2 * MARGIN - HEADER_H
  front = rl.Rectangle(rect.x + MARGIN, top, block_w, block_h)
  rear = rl.Rectangle(front.x + block_w + BLOCK_GAP, top, block_w, block_h)
  cells: list[rl.Rectangle | None] = [None] * N_SENSORS
  for block, rows in ((front, FRONT_ROWS), (rear, REAR_ROWS)):
    cell_w = (block.width - 3 * GAP) / 2
    cell_h = (block.height - 4 * GAP) / 3
    for r, pair in enumerate(rows):
      for c, idx in enumerate(pair):
        cells[idx] = rl.Rectangle(block.x + GAP + c * (cell_w + GAP), block.y + GAP + r * (cell_h + GAP), cell_w, cell_h)
  return cells, front, rear  # type: ignore[return-value]


class ParkTestPanel:
  def __init__(self):
    self._font_bold = gui_app.font(FontWeight.BOLD)
    self._font = gui_app.font(FontWeight.SEMI_BOLD)

  def _text(self, font, text: str, size: float, x: float, y: float, color, center: bool = False) -> None:
    if center:
      x -= measure_text_cached(font, text, int(size)).x / 2
    rl.draw_text_ex(font, text, rl.Vector2(x, y), size, 0, rl.Color(*color, 255))

  def render(self, rect: rl.Rectangle) -> None:
    sm = ui_state.sm
    fm, CS = sm['fmCarState'], sm['carState']
    raw = list(fm.parkSensorsRaw) if sm.alive['fmCarState'] and fm.parkFresh else []
    if len(raw) != N_SENSORS and sm.alive['fmCarState'] and fm.parkFresh:
      raw = list(fm.parkSensors)  # an older card without the raw list
    slow_m, hold_m = ui_state.fm_curb_slow_m, ui_state.fm_curb_hold_m
    cells, front, rear = layout(rect)

    # header: block titles and the speed and wheel angle between them
    hy = rect.y + MARGIN
    self._text(self._font, "FRONT", HEADER_SIZE, front.x + 6, hy, (200, 200, 200))
    rear_w = measure_text_cached(self._font, "REAR", HEADER_SIZE).x
    self._text(self._font, "REAR", HEADER_SIZE, rear.x + rear.width - 6 - rear_w, hy, (200, 200, 200))
    speed = CS.vEgo * (3.6 if ui_state.is_metric else 2.237)
    unit = "km/h" if ui_state.is_metric else "mph"
    status = f"{speed:.0f} {unit}  {angle_text(CS.steeringAngleDeg)}" if len(raw) == N_SENSORS else "no sensor data"
    self._text(self._font_bold, status, HEADER_SIZE, rect.x + rect.width / 2, hy, WHITE, center=True)

    for block in (front, rear):
      rl.draw_rectangle_rounded(block, 0.12, 8, rl.Color(0, 0, 0, 150))
    for idx, cell in enumerate(cells):
      d = raw[idx] if len(raw) == N_SENSORS else 5.1
      text = cell_text(d)
      self._text(self._font, NAMES[idx], LABEL_SIZE, cell.x + 6, cell.y + 2, (170, 170, 170))
      size = VALUE_SIZE
      width = measure_text_cached(self._font_bold, "0.00", size).x
      if width > cell.width - 10:  # keep the widest value inside its cell
        size = max(16, int(size * (cell.width - 10) / width))
      vy = cell.y + LABEL_SIZE + max(0.0, (cell.height - LABEL_SIZE - size) / 2)
      self._text(self._font_bold, text, size, cell.x + cell.width / 2, vy, cell_color(d, slow_m, hold_m), center=True)
