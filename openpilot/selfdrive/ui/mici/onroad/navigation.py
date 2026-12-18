import itertools
import math
import time
from types import SimpleNamespace

import numpy as np
import raylib_nb as rl

from msgq.visionipc import VisionIpcClient
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.constants import CV
from openpilot.selfdrive.navigation.helpers import latest_gps_source
from openpilot.selfdrive.navigation.renderer import EGO, ROUTE_INTENSITY, SIZE
from openpilot.selfdrive.ui.onroad.cameraview import CONNECTION_RETRY_INTERVAL
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, TextAlignment, TextAlignmentVertical, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import UnifiedLabel, gui_label

PANEL_WIDTH = 261
MINI_PANEL_WIDTH = 132  # FM Pilot "Minimal" navigation view (FM_NavView 1): just the next turn's arrow and distance
CAMERA_VIEW = 2
MINIMAL_CAM_VIEW = 3  # FM Pilot "Minimal Cam" (FM_NavView 3): the full camera with a head-up card, no road markings
FULL_CAMERA_VIEWS = (CAMERA_VIEW, MINIMAL_CAM_VIEW)
STALE_SECONDS = 3
# navd sends an instruction a second, and none while it waits for a new route (1 to 9 s on the Dec 17 drives)
CAMERA_STALE_SECONDS = 6
PAST_MANEUVER = 10  # m past the maneuver point until navd moves on to the next step (its MANEUVER_TRANSITION_THRESHOLD)
MARKER_MARGIN = 18  # pixels kept below the ego so its marker stays visible

# Recolor the model's grayscale frame for people: dim the white roads and make the grey route pop. Only the route's
# exact level (and its neighbors) is recolored, so antialiased road edges passing through that grey stay grey.
MAP_COLORS = np.repeat(np.round(np.arange(256) * 0.45).astype(np.uint8)[:, None], 3, axis=1)
MAP_COLORS[ROUTE_INTENSITY - 1:ROUTE_INTENSITY + 2] = (72, 235, 132)


def format_distance(meters: float) -> str:
  """m / ft under 1000 m / 300 m, km / mi beyond."""
  if ui_state.is_metric:
    return f'{round(meters / 10) * 10} m' if meters < 1000 else f'{meters / 1000:.1f} km'
  return f'{round(meters * CV.METER_TO_FOOT / 50) * 50} ft' if meters < 300 else f'{meters * CV.METER_TO_MILE:.1f} mi'


# FM Pilot original (FM fm-sync/evp-rivian-route-tt 1961139f8), ported onto AdventurePilot's comma 4 UI unchanged.
# FM: the next maneuver's arrow as stroked polylines on a grid around (0, 0), y down, for a right turn (mirrored for left)
ARROWS = {
  'straight': [[(0, 18), (0, -15)], [(-9, -6), (0, -15), (9, -6)]],
  'right': [[(-9, 18), (-9, -2), (-3, -9), (11, -9)], [(4, -16), (11, -9), (4, -2)]],
  'slight right': [[(-5, 18), (-5, 3), (9, -11)], [(0, -12), (9, -11), (8, -2)]],
  'sharp right': [[(-8, -16), (-8, 6), (8, 16)], [(0, 17), (8, 16), (9, 7)]],
  'uturn': [[(7, 18), (7, -5), (3, -12), (-3, -12), (-7, -5), (-7, 9)], [(-14, 2), (-7, 9), (0, 2)]],
}


def maneuver_shape(maneuver_type: str, modifier: str) -> tuple[list, bool]:
  """(polylines, mirrored) for navInstruction's maneuverType / maneuverModifier (Mapbox's words)."""
  if maneuver_type == 'arrive':
    return [], False
  left = 'left' in modifier
  if 'uturn' in modifier:
    return ARROWS['uturn'], 'right' in modifier  # drawn as a left U-turn (Mapbox's plain "uturn"); mirrored for a right one
  for key in ('sharp', 'slight'):
    if key in modifier:
      return ARROWS[f'{key} right'], left
  if 'left' in modifier or 'right' in modifier:
    return ARROWS['right'], left
  return ARROWS['straight'], False


def draw_maneuver(cx: float, cy: float, scale: float, maneuver_type: str, modifier: str, color, width: float):
  shape, mirror = maneuver_shape(maneuver_type, modifier)
  if not shape:  # arriving: a destination pin
    tip = rl.Vector2(cx, cy + 17 * scale)
    for i in range(9):  # the point under the head, filled with strokes (raylib_nb has no filled triangle)
      rl.draw_line_ex(tip, rl.Vector2(cx + (i - 4) * 2.2 * scale, cy + 1 * scale), 2.5 * scale, color)
    rl.draw_circle_v(rl.Vector2(cx, cy - 4 * scale), 10 * scale, color)
    rl.draw_circle_v(rl.Vector2(cx, cy - 4 * scale), 4 * scale, rl.Color(7, 13, 18, 255))
    return
  for line in shape:
    pts = [rl.Vector2(cx + (-px if mirror else px) * scale, cy + py * scale) for px, py in line]
    for a, b in itertools.pairwise(pts):
      rl.draw_line_ex(a, b, width, color)
    for pt in pts:
      rl.draw_circle_v(pt, width / 2, color)


# FM Pilot "Minimal Cam": a head-up card at the top of the camera, right of the icon column and the set speed chip
HUD_CARD = (176, 64)  # px
HUD_TOP = 6
LANE_CELL = (26, 28)  # px per lane in the strip under the card
LANE_GAP = 4
LANE_STRIP_MAX_WIDTH = 240
LANE_MODIFIERS = {'straight': 'straight', 'left': 'left', 'right': 'right', 'slightLeft': 'slight left', 'slightRight': 'slight right'}


def lane_arrows(lane) -> tuple[bool, list[str]]:
  """(usable for the maneuver, arrows to draw) for one of navInstruction's lanes: a usable lane shows the arrow
  to follow, the others every direction painted on them."""
  active = bool(lane.active)
  directions = [str(d) for d in lane.directions]
  if active and str(lane.activeDirection) in LANE_MODIFIERS:
    directions = [str(lane.activeDirection)]
  arrows = list(dict.fromkeys(LANE_MODIFIERS[d] for d in directions if d in LANE_MODIFIERS))
  return active, arrows or ['straight']


# OSM turn:lanes / Mapbox indications -> navInstruction lane directions (FM Junction Geometry lanes)
ARROW_DIRECTION = {'left': 'left', 'sharp_left': 'left', 'slight_left': 'slightLeft', 'through': 'straight',
                   'straight': 'straight', 'right': 'right', 'sharp_right': 'right', 'slight_right': 'slightRight',
                   'reverse': 'left', 'uturn': 'left', 'merge_to_left': 'slightLeft', 'merge_to_right': 'slightRight'}
MODIFIER_DIRECTION = {'left': 'left', 'sharp left': 'left', 'slight left': 'slightLeft', 'right': 'right',
                      'sharp right': 'right', 'slight right': 'slightRight', 'straight': 'straight', 'uturn': 'left'}
JUNCTION_MATCH_M = 50.0      # the junction log's distance must agree with navd's maneuver distance this well
JUNCTION_MAX_AGE = 1.5       # s


def junction_lanes(junction, nav) -> list:
  """Lanes for the strip from fmTurnPlan.junction (FM_TurnJunction) when navd's banner has none: Mapbox's
  intersection lanes or OSM turn:lanes for the route's next maneuver (most suburban junctions have no Mapbox lane
  data). Same shape as navInstruction's lanes; active = recommended (Mapbox) or usable for the turn (OSM)."""
  if junction is None or not junction.valid or not junction.laneArrows or junction.source not in ('nav', 'navOsm'):
    return []
  if not math.isfinite(nav.maneuverDistance) or abs(junction.distance - nav.maneuverDistance) > JUNCTION_MATCH_M:
    return []
  turn = MODIFIER_DIRECTION.get(str(nav.maneuverModifier), '')
  side = 'left' if 'eft' in turn else ('right' if 'ight' in turn else '')
  if side and (junction.turnAngle > 0) != (side == 'right'):
    return []   # the log is about another junction
  mask = junction.lanesActive or junction.lanesValid
  lanes = []
  for i, text in enumerate(str(junction.laneArrows).split('|')):
    arrows = [a.strip().replace(' ', '_') for a in text.split(';') if a.strip()]
    directions = list(dict.fromkeys(ARROW_DIRECTION[a] for a in arrows if a in ARROW_DIRECTION))
    active = bool(mask >> i & 1) if i < 32 else False
    active_dir = turn if turn in directions else next((d for d in directions if side and side in d.lower()), 'none')
    lanes.append(SimpleNamespace(directions=directions, active=active, activeDirection=active_dir if active else 'none'))
  return lanes


def hud_layout(rect, lanes) -> tuple[rl.Rectangle, list[tuple[rl.Rectangle, bool, list[str]]]]:
  """The card and one cell per lane, leftmost lane first, centered under it. No cells without lane data."""
  cx = rect.x + rect.width / 2
  card = rl.Rectangle(cx - HUD_CARD[0] / 2, rect.y + HUD_TOP, *HUD_CARD)
  lanes = list(lanes)
  if not lanes:
    return card, []
  width = min(LANE_CELL[0], LANE_STRIP_MAX_WIDTH / len(lanes))
  x, y = cx - width * len(lanes) / 2, card.y + card.height + LANE_GAP
  return card, [(rl.Rectangle(x + i * width, y, width, LANE_CELL[1]), *lane_arrows(lane)) for i, lane in enumerate(lanes)]


def chevrons_shown(camera_nav: bool, chevrons_on: bool) -> bool:
  """FM Pilot: the AR chevrons and turn marker (FM_NavChevrons) draw only in the Camera navigation view."""
  return camera_nav and chevrons_on


class NavigationPanel(Widget):
  """Turn instructions around the map frames mapsd publishes for the model."""

  def __init__(self):
    super().__init__()
    self._client = VisionIpcClient('mapsd', VisionStreamType.VISION_STREAM_MAP, True)
    self._last_connect = 0.0
    self._frame_time = 0.0
    self._texture = None
    self._eta_label = UnifiedLabel('', 34, FontWeight.BOLD, rl.WHITE, scroll=True)
    self._accent = rl.Color(155, 230, 185, 255)
    self._muted = rl.Color(162, 175, 185, 255)

  def _update_state(self):
    if not self._client.is_connected():
      if rl.get_time() - self._last_connect < CONNECTION_RETRY_INTERVAL:
        return
      self._last_connect = rl.get_time()
      if not self._client.connect(False) or not self._client.num_buffers:
        return
      self._unload_texture()
      self._texture = rl.load_texture_from_image(rl.Image(None, SIZE, SIZE, 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8))
    frame = self._client.recv(timeout_ms=0)
    if frame is not None and self._texture is not None:
      gray = np.frombuffer(frame.data, dtype=np.uint8, count=SIZE * SIZE)
      rl.update_texture(self._texture, MAP_COLORS[gray])
      # Without a usable map, mapsd publishes black frames with a zero timestamp.
      self._frame_time = rl.get_time() if self._client.timestamp_sof else 0.0

  @property
  def routing(self):
    return ui_state.sm.valid['navInstruction'] and ui_state.sm.alive['navInstruction']

  @property
  def map_ready(self):
    return self._texture is not None and 0 <= rl.get_time() - self._frame_time < STALE_SECONDS

  def _draw_status(self, rect):
    """What the map is waiting on, in place of the map."""
    statuses = (
      ('GPS fix', latest_gps_source(ui_state.sm) is not None),
      ('Route', self.routing),
      ('Map frames', self.map_ready),
    )
    for i, (name, ok) in enumerate(statuses):
      gui_label(rl.Rectangle(rect.x + 10, rect.y + 12 + i * 28, rect.width - 20, 26), f'{name}: {"yes" if ok else "no"}', 22,
                self._accent if ok else self._muted, FontWeight.MEDIUM, alignment_vertical=TextAlignmentVertical.TOP)

  @staticmethod
  def width() -> int:
    if ui_state.fm_nav_view in FULL_CAMERA_VIEWS:
      return 0
    return MINI_PANEL_WIDTH if ui_state.fm_nav_view == 1 else PANEL_WIDTH

  def camera_instruction(self):
    """The instruction for the camera overlays, its distance carried forward at the car's speed since navd sent it.
    navd can keep publishing the last position while GPS is lost."""
    sm = ui_state.sm
    if not self.routing or not ui_state.received_since_started('navInstruction') or ui_state.fm_park_test_mode:
      return None
    age = time.monotonic() - sm.recv_time['navInstruction']
    if not 0 <= age < CAMERA_STALE_SECONDS or latest_gps_source(sm) is None:
      return None
    nav = sm['navInstruction']
    if not math.isfinite(nav.maneuverDistance) or nav.maneuverDistance < -PAST_MANEUVER:
      return None
    if not nav.maneuverModifier and nav.maneuverType not in ('continue', 'depart', 'arrive'):
      return None
    distance = nav.maneuverDistance - max(0., sm['carState'].vEgo) * age
    if distance < -PAST_MANEUVER:
      return None
    lanes = list(nav.lanes)
    if not lanes and sm.seen['fmTurnPlan'] and 0 <= time.monotonic() - sm.recv_time['fmTurnPlan'] < JUNCTION_MAX_AGE:
      lanes = junction_lanes(sm['fmTurnPlan'].junction, nav)
    return SimpleNamespace(maneuverType=nav.maneuverType, maneuverModifier=nav.maneuverModifier, maneuverDistance=distance,
                           maneuverPrimaryText=nav.maneuverPrimaryText, timeRemaining=nav.timeRemaining, lanes=lanes)

  def draw_camera(self, rect, nav):
    """An overlay on the full camera. No map subscriber updates or touch target."""
    text = format_distance(max(0, nav.maneuverDistance))
    w = max(64, math.ceil(measure_text_cached(gui_app.font(FontWeight.BOLD), text, 17).x) + 14)
    cx, y = rect.x + rect.width / 2, rect.y + 7
    rl.draw_rectangle_rounded(rl.Rectangle(cx - w / 2, y, w, 57), 0.42, 8, rl.Color(5, 16, 22, 189))
    draw_maneuver(cx, y + 18, 0.73, nav.maneuverType, nav.maneuverModifier, self._accent, 4)
    gui_label(rl.Rectangle(cx - w / 2, y + 32, w, 21), text, 17, rl.WHITE, FontWeight.BOLD, alignment=TextAlignment.CENTER)

  def draw_hud(self, rect, nav):
    """FM Pilot "Minimal Cam": the next maneuver as a head-up card on the full camera, with the lanes to use under it
    when the route has lane data. Shown and hidden like the Camera view's chip."""
    card, lanes = hud_layout(rect, nav.lanes)
    panel = rl.Color(5, 16, 22, 189)
    rl.draw_rectangle_rounded(card, 0.3, 8, panel)
    draw_maneuver(card.x + 32, card.y + 25, 1.25, nav.maneuverType, nav.maneuverModifier, self._accent, 6)
    gui_label(rl.Rectangle(card.x + 62, card.y + 3, card.width - 68, 42), format_distance(max(0, nav.maneuverDistance)), 34, rl.WHITE,
              FontWeight.BOLD)
    if nav.maneuverPrimaryText:
      gui_label(rl.Rectangle(card.x + 12, card.y + 44, card.width - 24, 18), nav.maneuverPrimaryText, 16, self._muted, FontWeight.MEDIUM)
    if not lanes:
      return
    first, last = lanes[0][0], lanes[-1][0]
    rl.draw_rectangle_rounded(rl.Rectangle(first.x - 4, first.y, last.x + last.width - first.x + 8, first.height), 0.3, 8, panel)
    for i, (cell, active, arrows) in enumerate(lanes):
      if i:  # a dashed lane line
        for y in range(3, int(cell.height) - 3, 7):
          rl.draw_line_ex(rl.Vector2(cell.x, cell.y + y), rl.Vector2(cell.x, cell.y + y + 4), 1.5, rl.Color(255, 255, 255, 120))
      color = rl.Color(72, 235, 132, 255) if active else rl.Color(140, 150, 158, 210)
      for modifier in arrows:
        draw_maneuver(cell.x + cell.width / 2, cell.y + cell.height / 2, min(0.55, cell.width / 47), 'turn', modifier, color, 2.5)

  def _render_minimal(self, rect):
    """FM: the next turn's arrow in the middle, its distance underneath, the trip's minutes small at the bottom."""
    x, y, w = rect.x, rect.y, rect.width
    rl.draw_rectangle_rec(rect, rl.Color(7, 13, 18, 255))
    if not self.routing:
      for i, line in enumerate(('Waiting', 'for route')):
        gui_label(rl.Rectangle(x + 4, y + 72 + i * 30, w - 8, 30), line, 24, rl.WHITE, FontWeight.BOLD,
                  alignment=TextAlignment.CENTER, alignment_vertical=TextAlignmentVertical.TOP)
      gps = latest_gps_source(ui_state.sm) is not None
      gui_label(rl.Rectangle(x + 8, y + 140, w - 16, 26), 'GPS ok' if gps else 'No GPS fix', 20, self._accent if gps else self._muted,
                FontWeight.MEDIUM, alignment=TextAlignment.CENTER, alignment_vertical=TextAlignmentVertical.TOP)
      return
    instruction = ui_state.sm['navInstruction']
    draw_maneuver(x + w / 2, y + 74, 2.6, instruction.maneuverType, instruction.maneuverModifier, self._accent, 11)
    gui_label(rl.Rectangle(x + 4, y + 132, w - 8, 46), format_distance(max(0, instruction.maneuverDistance)), 40, rl.WHITE,
              FontWeight.BOLD, alignment=TextAlignment.CENTER, alignment_vertical=TextAlignmentVertical.TOP)
    minutes = max(1, round(max(0, instruction.timeRemaining) / 60))
    gui_label(rl.Rectangle(x + 4, y + rect.height - 44, w - 8, 30), f'{minutes} min', 24, self._muted, FontWeight.MEDIUM,
              alignment=TextAlignment.CENTER, alignment_vertical=TextAlignmentVertical.TOP)

  def _render(self, rect):
    if ui_state.fm_nav_view == 1:
      self._render_minimal(rect)
      return
    x, y = rect.x, rect.y
    rl.draw_rectangle_rec(rect, rl.Color(7, 13, 18, 255))
    instruction = ui_state.sm['navInstruction']
    if self.routing:
      direction = instruction.maneuverModifier
      flip = -1 if 'left' in direction else 1
      # The maneuver arrow on a 1.4x grid, centered in the header's icon box, with round joins for the thick stroke.
      if direction in ('straight', ''):
        shape = [(0, 14), (0, -12), (-6, -5), (0, -12), (6, -5)]
      else:
        shape = [(-flip*9, 14), (-flip*9, -4), (-flip*2, -9), (flip*9, -9), (flip*3, -15), (flip*9, -9), (flip*3, -3)]
      points = [rl.Vector2(x + 31 + 1.4*px, y + 30 + 1.4*py) for px, py in shape]
      for a, b in itertools.pairwise(points):
        rl.draw_line_ex(a, b, 7, self._accent)
      for point in points:
        rl.draw_circle_v(point, 3.5, self._accent)
      gui_label(rl.Rectangle(x+64, y+11, rect.width-72, 40), format_distance(max(0, instruction.maneuverDistance)), 34, rl.WHITE, FontWeight.BOLD,
                alignment_vertical=TextAlignmentVertical.TOP)
    else:
      gui_label(rl.Rectangle(x+12, y+18, rect.width-24, 30), 'Waiting for route', 26, rl.WHITE, FontWeight.BOLD,
                alignment_vertical=TextAlignmentVertical.TOP)
    map_rect = rl.Rectangle(x+8, y+61, rect.width-16, rect.height-111)
    rl.draw_rectangle_rec(map_rect, rl.BLACK)
    if self._texture is not None and self.map_ready:
      # A 1:1 crop of the model's frame, centered horizontally with the ego near the bottom.
      width, height = min(map_rect.width, SIZE), min(map_rect.height, SIZE)
      source = rl.Rectangle((SIZE - width) // 2, min(SIZE - height, max(0, EGO[1] + MARKER_MARGIN - height)), width, height)
      target = rl.Rectangle(map_rect.x + (map_rect.width - width) / 2, map_rect.y + map_rect.height - height, width, height)
      rl.draw_texture_pro(self._texture, source, target, rl.Vector2(0, 0), 0, rl.WHITE)
    else:
      self._draw_status(map_rect)
    if self.routing:
      seconds = max(0, instruction.timeRemaining)
      remaining = max(0, instruction.distanceRemaining)
      self._eta_label.set_text(f'{max(1, round(seconds / 60))} min / {format_distance(remaining)}')
      self._eta_label.render(rl.Rectangle(x+9, y+rect.height-45, rect.width-18, 40))

  def _unload_texture(self):
    if self._texture:
      rl.unload_texture(self._texture)
      self._texture = None

  def close(self):
    self._unload_texture()
