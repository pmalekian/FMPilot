"""
FM Pilot: Rivian's camera lane lines on the driving screen (FM_LaneLinesUI, Dec 2026). Display only: nothing here
changes how the truck drives.

- 0 Stock: nothing drawn here.
- 1 Rivian When Used: what Rivian's camera is driving right now.
  - Borrow a Missing Lane Line (fm_lane_borrow.py, modelDataV2SP.fmBorrow*): the stand-in line Blendful centers on
    (the comma's confident line shifted by Rivian's scaled lane width), yellow, fading in and out with the borrow.
  - Camera Curve Speed (fm_camera_curve.py, longitudinalPlanSP.fmCameraCurve) while it caps or eases the speed in a
    curve: Rivian's two near lines, drawn thicker, with its target speed at their far end.
- 2 Both Always: Rivian's two near lines (fmCarState rivianLeft*/rivianRight*) always, over the comma's, plus the
  above.

Rivian's near lines use the full 0x2a3 polynomial in comma coordinates out to the distance Rivian reports.
This fit is empirical. Old logs without the full coefficients use the original quadratic and frame shift.
Lane lines are yellow, a line Rivian marks as an edge (color none, type 2 or 3: curb, barrier,
grass; our decode, r 0.91 against openpilot's right edge) dark translucent orange. The shape tells what Rivian sees:
two thin parallel lines = double (type 4), dashes = dashed (type 0), one line = solid (others). A side's look changes
only after Rivian has reported the new one for STYLE_HOLD_S (its right-side type flickers). A coasting line (detected
2: predicted, not seen now) is drawn at half strength. Outer lines (offset only, no shape) aren't drawn.

FM original (Frankie Malekian), ported from FM Pilot c6f282951 (fm-evp-tt). On fm-ap-dev-src Borrow a Missing Lane Line
and Camera Curve Speed are ported separately: their parts here draw only once their fields (modelDataV2SP.fmBorrowOn /
fmBorrowSide / fmBorrowWeight / fmBorrowWidth, longitudinalPlanSP.fmCameraCurve) are in the schema (has_fields).
"""
import numpy as np
import raylib_nb as rl

from openpilot.common.constants import CV
from openpilot.selfdrive.car.fm_rivian_lanes import display_coefficients
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.polygon import draw_polygon
from openpilot.system.ui.lib.text_measure import measure_text_cached

MODE_STOCK, MODE_USED, MODE_BOTH = 0, 1, 2
FRAME_SHIFT_M = 0.25        # m, added to Rivian's offsets (its frame sits ~0.25 m left of openpilot's)
STYLE_HOLD_S = 1.0
MIN_RANGE_M = 5.0           # a line seen less far ahead than this isn't drawn
DETECTED_NOW, DETECTED_COASTING = 3, 2
TYPE_DASHED, TYPE_DOUBLE = 0, 4
EDGE_TYPES = (2, 3)
COLOR_NONE = 0
SOLID, DASHED, DOUBLE, EDGE = "solid", "dashed", "double", "edge"
YELLOW = (255, 214, 0)
EDGE_COLOR = (190, 85, 0)
LINE_ALPHA, EDGE_ALPHA = 230, 150
HALF_W = {SOLID: 0.10, DASHED: 0.10, DOUBLE: 0.045, EDGE: 0.13}  # m, half a stroke's width
DOUBLE_SPACING = 0.11       # m, each double stroke's centre from the line's
DASH_ON_M, DASH_OFF_M = 3.0, 6.0
CURVE_THICK = 1.7           # stroke width while Camera Curve Speed uses the lines
CURVE_STATES = (2, 3)       # fmCameraCurve.state: capping, leaving
NO_TARGET = 99.0            # fmCameraCurve.vTarget at or above this: none (100)
LABEL_SIZE = 30
SAMPLE_M = 2.0


def style_of(line_type: int, color: int) -> str:
  if color == COLOR_NONE and line_type in EDGE_TYPES:
    return EDGE
  if line_type == TYPE_DOUBLE:
    return DOUBLE
  if line_type == TYPE_DASHED:
    return DASHED
  return SOLID


def rivian_line_y(coefficients: tuple[float, float, float, float], x: np.ndarray) -> np.ndarray:
  """The projection applies the camera offset once, after evaluating the polynomial."""
  offset, heading, quadratic, cubic = coefficients
  return offset + x * (heading + x * (quadratic + x * cubic))


def dash_spans(x_end: float) -> list[tuple[float, float]]:
  spans, x = [], 0.0
  while x < x_end:
    spans.append((x, min(x + DASH_ON_M, x_end)))
    x += DASH_ON_M + DASH_OFF_M
  return spans


class StyleHold:
  """A side's drawn style: a new one takes over only after it has held STYLE_HOLD_S."""
  def __init__(self):
    self.shown: str | None = None
    self._pending: str | None = None
    self._pending_t = 0.0

  def update(self, style: str, dt: float) -> str:
    if self.shown is None or style == self.shown:
      self.shown, self._pending, self._pending_t = style, None, 0.0
    elif style != self._pending:
      self._pending, self._pending_t = style, dt
    else:
      self._pending_t += dt
      if self._pending_t >= STYLE_HOLD_S - 1e-9:
        self.shown, self._pending, self._pending_t = style, None, 0.0
    return self.shown


def curve_in_use(cc) -> bool:
  return bool(cc.enabled and (cc.active or cc.state in CURVE_STATES))


BORROW_FIELDS = ("fmBorrowOn", "fmBorrowSide", "fmBorrowWeight", "fmBorrowWidth")


def has_fields(msg, *names: str) -> bool:
  """Whether this build's message has these fields (features ported separately may not be there yet)."""
  schema = getattr(msg, "schema", None)
  if schema is None:  # not a capnp message (a stand-in)
    return all(hasattr(msg, n) for n in names)
  fields = schema.fieldnames
  return all(n in fields for n in names)


class RivianLinesRenderer:
  def __init__(self):
    self._holds = {-1: StyleHold(), 1: StyleHold()}
    self._last_t: float | None = None
    self._font = gui_app.font(FontWeight.BOLD)

  def draw(self, r) -> None:
    """r: the onroad ModelRenderer, after it drew its own lane lines (its projection and visibility)."""
    now = rl.get_time()
    dt = 0.05 if self._last_t is None else min(max(now - self._last_t, 0.0), 0.5)
    self._last_t = now
    mode = getattr(ui_state, 'fm_lane_lines_ui', MODE_STOCK)
    if mode not in (MODE_USED, MODE_BOTH) or r._visible < 1e-2:
      return
    lines = r._lane_lines
    if any(lines[i].raw_points.shape[0] < 2 for i in (1, 2)) or r._path.raw_points.shape[0] == 0:
      return
    sm = ui_state.sm
    max_distance = float(np.clip(r._path.raw_points[-1, 0], 10.0, 100.0))
    self._draw_borrow(r, sm['modelDataV2SP'], max_distance)

    lp = sm['longitudinalPlanSP']
    cc = lp.fmCameraCurve if has_fields(lp, 'fmCameraCurve') else None
    curve = cc is not None and curve_in_use(cc)
    fm = sm['fmCarState']
    if not (mode == MODE_BOTH or curve) or not (sm.alive['fmCarState'] and fm.rivianLanesFresh):
      return
    thick = CURVE_THICK if curve else 1.0
    ends = []
    full = getattr(fm, "rivianGeometryValid", False)
    for side, seen, detected, ltype, color, off, head, curv, rng in (
        (-1, fm.rivianLeftSeen, fm.rivianLeftDetected, fm.rivianLeftType, fm.rivianLeftColor, fm.rivianLeftOffset,
         fm.rivianLeftHeading, fm.rivianLeftCurvature, fm.rivianLeftRange),
        (1, fm.rivianRightSeen, fm.rivianRightDetected, fm.rivianRightType, fm.rivianRightColor, fm.rivianRightOffset,
         fm.rivianRightHeading, fm.rivianRightCurvature, fm.rivianRightRange)):
      x_end = min(float(rng), max_distance)
      if not seen or x_end < MIN_RANGE_M:
        continue
      style = self._holds[side].update(style_of(int(ltype), int(color)), dt)
      strength = 0.5 if detected == DETECTED_COASTING else 1.0
      if full:
        coeffs = display_coefficients(fm.rivianLeftGeometry if side < 0 else fm.rivianRightGeometry)
      else:
        coeffs = (off + FRAME_SHIFT_M, head, 0.5 * curv, 0.0)
      self._draw_rivian_line(r, side, style, coeffs, x_end, thick, strength)
      ends.append((x_end, float(rivian_line_y(coeffs, np.array([x_end]))[0]) + r._camera_offset))
    if curve and cc.vTarget < NO_TARGET and len(ends) == 2:
      self._draw_target(r, cc.vTarget, min(e[0] for e in ends), (ends[0][1] + ends[1][1]) / 2)

  @staticmethod
  def _z_at(r, side: int, x: np.ndarray) -> np.ndarray:
    pts = r._lane_lines[1 if side < 0 else 2].raw_points
    return np.interp(x, pts[:, 0], pts[:, 2])

  def _poly(self, r, xyz: np.ndarray, half_w: float, color, alpha: float) -> None:
    max_idx = r._get_path_length_idx(xyz[:, 0], float(xyz[-1, 0]))
    points = r._map_line_to_polygon(xyz.astype(np.float32), half_w, 0.0, max_idx, float(xyz[-1, 0]))
    if points.size:
      draw_polygon(r._rect, points + r._draw_offset(), rl.Color(*color, int(np.clip(alpha, 0, 255))))

  def _draw_rivian_line(self, r, side, style, coeffs, x_end, thick, strength) -> None:
    color, alpha = (EDGE_COLOR, EDGE_ALPHA) if style == EDGE else (YELLOW, LINE_ALPHA)
    alpha *= strength * r._visible
    half_w = HALF_W[style] * thick
    spans = dash_spans(x_end) if style == DASHED else [(0.0, x_end)]
    shifts = (-DOUBLE_SPACING * thick, DOUBLE_SPACING * thick) if style == DOUBLE else (0.0,)
    for x0, x1 in spans:
      x = np.append(np.arange(x0, x1, SAMPLE_M), x1)
      if x.shape[0] < 2:
        continue
      y = rivian_line_y(coeffs, x) + r._camera_offset
      z = self._z_at(r, side, x)
      for dy in shifts:
        self._poly(r, np.stack([x, y + dy, z], axis=1), half_w, color, alpha)

  def _draw_borrow(self, r, md, max_distance: float) -> None:
    if not has_fields(md, *BORROW_FIELDS):
      return
    side, w = int(md.fmBorrowSide), float(md.fmBorrowWeight)
    if not md.fmBorrowOn or side == 0 or w < 0.01 or md.fmBorrowWidth <= 0.0:
      return
    shared = r._lane_lines[2 if side < 0 else 1].raw_points  # the comma's confident line on the other side
    xyz = shared[shared[:, 0] <= max_distance].copy()
    if xyz.shape[0] < 2:
      return
    xyz[:, 1] += -md.fmBorrowWidth if side < 0 else md.fmBorrowWidth
    self._poly(r, xyz, HALF_W[SOLID], YELLOW, LINE_ALPHA * w * r._visible)

  def _draw_target(self, r, v_target: float, x: float, y: float) -> None:
    z = float(self._z_at(r, -1, np.array([x]))[0])
    pt = r._map_to_screen(x, y, z)
    if pt is None:
      return
    speed = v_target * (CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH)
    text = f"{speed:.0f}"
    size = measure_text_cached(self._font, text, LABEL_SIZE)
    off = r._draw_offset()
    px, py = pt[0] + off[0] - size.x / 2, pt[1] + off[1] - size.y - 6
    rl.draw_rectangle_rounded(rl.Rectangle(px - 8, py - 2, size.x + 16, size.y + 4), 0.5, 8, rl.Color(0, 0, 0, 160))
    rl.draw_text_ex(self._font, text, rl.Vector2(px, py), LABEL_SIZE, 0, rl.Color(*YELLOW, 255))
