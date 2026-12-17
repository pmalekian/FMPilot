"""FM Pilot Rivian lane lines on the driving screen (fm_rivian_lines.py). Display only. Ported from FM Pilot c6f282951;
on fm-ap-dev-src Borrow a Missing Lane Line and Camera Curve Speed are separate ports, so their fields come from
stand-ins while this build's schema lacks them (and the real messages without them must draw only Rivian's lines)."""
from types import SimpleNamespace
from unittest import mock

import numpy as np
import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.onroad.model_renderer import ModelPoints, ModelRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad import fm_rivian_lines as frl
from openpilot.selfdrive.ui.ui_state import ui_state

X = np.arange(0.0, 60.0, 2.0)


def line(y):
  return ModelPoints(raw_points=np.stack([X, np.full_like(X, y), np.full_like(X, 1.2)], axis=1).astype(np.float32))


class Stub:
  """The bits of the onroad ModelRenderer the Rivian lines use; polygons are recorded instead of drawn."""
  def __init__(self):
    self._visible = 1.0
    self._camera_offset = 0.0
    self._rect = None
    self._lane_lines = [line(-5.4), line(-1.8), line(1.8), line(5.4)]
    self._path = line(0.0)
    self.polys = []

  _get_path_length_idx = staticmethod(ModelRenderer._get_path_length_idx)

  def _draw_offset(self):
    return np.zeros(2, dtype=np.float32)

  def _map_line_to_polygon(self, xyz, half_w, z_off, max_idx, max_distance):
    self.polys.append((np.array(xyz), half_w))
    return np.zeros((4, 2), dtype=np.float32)

  def _map_to_screen(self, x, y, z):
    return (100.0, 100.0)


def messages(left=(4, 2, 3), right=(2, 0, 3), curve_state=0, v_target=100.0, borrow=None):
  fm = messaging.new_message('fmCarState').fmCarState
  fm.rivianLanesFresh = True
  for prefix, (ltype, color, detected), off in (("rivianLeft", left, -2.1), ("rivianRight", right, 1.5)):
    setattr(fm, prefix + "Seen", detected >= 1)
    setattr(fm, prefix + "Type", ltype)
    setattr(fm, prefix + "Color", color)
    setattr(fm, prefix + "Detected", detected)
    setattr(fm, prefix + "Offset", off)
    setattr(fm, prefix + "Range", 40.0)
  lp = messaging.new_message('longitudinalPlanSP').longitudinalPlanSP
  if not frl.has_fields(lp, 'fmCameraCurve'):
    lp = SimpleNamespace(fmCameraCurve=SimpleNamespace())
  lp.fmCameraCurve.enabled = curve_state != 0
  lp.fmCameraCurve.state = curve_state
  lp.fmCameraCurve.active = curve_state == 2
  lp.fmCameraCurve.vTarget = v_target
  md = messaging.new_message('modelDataV2SP').modelDataV2SP
  if not frl.has_fields(md, *frl.BORROW_FIELDS):
    md = SimpleNamespace(fmBorrowOn=False, fmBorrowSide=0, fmBorrowWeight=0.0, fmBorrowWidth=0.0)
  if borrow:
    md.fmBorrowOn, md.fmBorrowSide, md.fmBorrowWeight, md.fmBorrowWidth = True, borrow[0], borrow[1], 3.4
  sm = {'fmCarState': fm, 'longitudinalPlanSP': lp, 'modelDataV2SP': md}
  return _SM(sm)


class _SM(dict):
  alive = {'fmCarState': True}


@pytest.fixture
def setup():
  r = Stub()
  lines = object.__new__(frl.RivianLinesRenderer)
  lines._holds = {-1: frl.StyleHold(), 1: frl.StyleHold()}
  lines._last_t = None
  colors, targets = [], []
  with mock.patch.object(frl, 'draw_polygon', lambda rect, pts, color: colors.append((color.r, color.g, color.b))), \
       mock.patch.object(frl.RivianLinesRenderer, '_draw_target', lambda self, r_, v, x, y: targets.append((v, x, y))):
    yield r, lines, colors, targets


def run(setup, mode, **kw):
  r, lines, colors, targets = setup
  with mock.patch.object(ui_state, 'fm_lane_lines_ui', mode, create=True), mock.patch.object(ui_state, 'sm', messages(**kw)):
    lines.draw(r)
  return r.polys, colors, targets


def test_style_of():
  assert frl.style_of(4, 2) == frl.DOUBLE and frl.style_of(0, 1) == frl.DASHED and frl.style_of(1, 2) == frl.SOLID
  assert frl.style_of(2, 0) == frl.EDGE and frl.style_of(3, 0) == frl.EDGE and frl.style_of(5, 1) == frl.SOLID


def test_frame_shift_and_shape():
  y = frl.rivian_line_y((-2.0 + frl.FRAME_SHIFT_M, 0.01, 0.001, 0.0), np.array([0.0, 10.0]))
  assert y == pytest.approx([-2.0 + 0.25, -2.0 + 0.25 + 0.1 + 0.1])


def test_dash_spans():
  assert frl.dash_spans(20.0) == [(0.0, 3.0), (9.0, 12.0), (18.0, 20.0)]


def test_style_hold_ignores_a_short_flicker():
  h = frl.StyleHold()
  assert h.update(frl.DASHED, 0.05) == frl.DASHED
  for _ in range(10):
    assert h.update(frl.SOLID, 0.05) == frl.DASHED
  assert h.update(frl.DASHED, 0.05) == frl.DASHED
  for _ in range(19):
    h.update(frl.SOLID, 0.05)
  assert h.update(frl.SOLID, 0.05) == frl.SOLID


def test_stock_draws_nothing(setup):
  polys, colors, _ = run(setup, frl.MODE_STOCK)
  assert polys == [] and colors == []


def test_both_always_draws_double_yellow_and_edge(setup):
  polys, colors, targets = run(setup, frl.MODE_BOTH)
  # left double: two thin yellow strokes either side of the line; right edge: one dark orange stroke
  assert colors == [frl.YELLOW, frl.YELLOW, frl.EDGE_COLOR]
  (l1, w1), (l2, _), (edge, we) = polys
  assert w1 == frl.HALF_W[frl.DOUBLE] and we == frl.HALF_W[frl.EDGE]
  assert l1[0, 1] == pytest.approx(-2.1 + 0.25 - frl.DOUBLE_SPACING) and l2[0, 1] == pytest.approx(-2.1 + 0.25 + frl.DOUBLE_SPACING)
  assert edge[0, 1] == pytest.approx(1.5 + 0.25)
  assert edge[:, 2] == pytest.approx(1.2)  # on the road (the comma line's height)
  assert edge[-1, 0] == pytest.approx(40.0)  # out to Rivian's range
  assert targets == []


def test_dashed_line_is_drawn_in_pieces(setup):
  _, colors, _ = run(setup, frl.MODE_BOTH, left=(0, 1, 3))
  assert len(colors) == len(frl.dash_spans(40.0)) + 1


def test_coasting_line_is_dimmer(setup):
  r, lines, _, _ = setup
  alphas = []
  with mock.patch.object(frl, 'draw_polygon', lambda rect, pts, color: alphas.append(color.a)), \
       mock.patch.object(ui_state, 'fm_lane_lines_ui', frl.MODE_BOTH, create=True), \
       mock.patch.object(ui_state, 'sm', messages(left=(1, 2, 2), right=(1, 1, 3))):
    lines.draw(r)
  assert alphas[0] == pytest.approx(alphas[1] / 2, abs=1)


def test_when_used_draws_nothing_while_rivian_drives_nothing(setup):
  polys, _, _ = run(setup, frl.MODE_USED)
  assert polys == []


def test_when_used_shows_the_lines_while_camera_curve_speed_caps(setup):
  polys, colors, targets = run(setup, frl.MODE_USED, curve_state=2, v_target=24.6)
  assert colors == [frl.YELLOW, frl.YELLOW, frl.EDGE_COLOR]
  assert polys[2][1] == pytest.approx(frl.HALF_W[frl.EDGE] * frl.CURVE_THICK)
  assert len(targets) == 1 and targets[0][0] == pytest.approx(24.6)


def test_no_target_label_without_a_target(setup):
  _, _, targets = run(setup, frl.MODE_USED, curve_state=3, v_target=100.0)
  assert targets == []


@pytest.mark.parametrize("mode", [frl.MODE_USED, frl.MODE_BOTH])
def test_borrowed_line_is_yellow_where_blendful_uses_it(setup, mode):
  polys, colors, _ = run(setup, mode, borrow=(-1, 0.5))  # left missing: the right line shifted 3.4 m left
  assert colors[0] == frl.YELLOW
  assert polys[0][0][:, 1] == pytest.approx(1.8 - 3.4)


def test_hidden_while_lane_lines_are(setup):
  r = setup[0]
  r._visible = 0.0
  polys, colors, _ = run(setup, frl.MODE_BOTH, borrow=(1, 1.0))
  assert polys == [] and colors == []


def test_real_messages_without_the_other_features_fields(setup):
  # this build's own longitudinalPlanSP / modelDataV2SP, whatever fields they have: never an error; Both Always still
  # draws Rivian's two lines, Rivian When Used only what the features present use
  r, lines, colors, _ = setup
  sm = messages()
  sm['longitudinalPlanSP'] = messaging.new_message('longitudinalPlanSP').longitudinalPlanSP
  sm['modelDataV2SP'] = messaging.new_message('modelDataV2SP').modelDataV2SP
  with mock.patch.object(ui_state, 'fm_lane_lines_ui', frl.MODE_BOTH, create=True), mock.patch.object(ui_state, 'sm', sm):
    lines.draw(r)
  assert colors == [frl.YELLOW, frl.YELLOW, frl.EDGE_COLOR]
  r.polys.clear()
  colors.clear()
  with mock.patch.object(ui_state, 'fm_lane_lines_ui', frl.MODE_USED, create=True), mock.patch.object(ui_state, 'sm', sm):
    lines.draw(r)
  assert colors == []


def test_has_fields():
  fm = messaging.new_message('fmCarState').fmCarState
  assert frl.has_fields(fm, 'rivianLeftOffset', 'parkSensors') and not frl.has_fields(fm, 'noSuchField')
  assert frl.has_fields(messaging.new_message('fmCarState').as_reader().fmCarState, 'rivianLeftOffset')
  assert frl.has_fields(SimpleNamespace(a=1), 'a') and not frl.has_fields(SimpleNamespace(a=1), 'b')


def test_full_geometry_projection_and_curve_target(setup):
  r, lines, _, targets = setup
  r._camera_offset = 0.02
  sm = messages(left=(1, 1, 3), right=(1, 1, 3), curve_state=2, v_target=23.)
  fm = sm['fmCarState']
  fm.rivianGeometryValid = True
  for sign, g in [(-1, fm.rivianLeftGeometry), (1, fm.rivianRightGeometry)]:
    g.offset, g.heading, g.quadratic, g.cubic = 997 + sign * 175, 365, 32753 + 100, 32708 + 1200
  with mock.patch.object(ui_state, 'fm_lane_lines_ui', frl.MODE_BOTH, create=True), mock.patch.object(ui_state, 'sm', sm):
    lines.draw(r)
  assert len(r.polys) == 2
  for sign, (poly, _) in zip((-1, 1), r.polys, strict=True):
    x = poly[:, 0].astype(float)
    assert poly[:, 1] == pytest.approx(sign * 175 * 0.0089 + 0.02 + 100 * 1.12e-6 * x**2 + 1200 * 3.7e-9 * x**3)
  assert targets[0] == pytest.approx((23., 40., 0.02 + 100 * 1.12e-6 * 40**2 + 1200 * 3.7e-9 * 40**3))


def test_heading_crosses_legacy_wrap_smoothly():
  g = SimpleNamespace(offset=997, quadratic=32753, cubic=32708)
  for h in (319, 447):
    g.heading = h
    y1 = frl.rivian_line_y(frl.display_coefficients(g), np.array([30.]))
    g.heading += 1
    y2 = frl.rivian_line_y(frl.display_coefficients(g), np.array([30.]))
    assert (y2 - y1)[0] == pytest.approx(0.03)


def test_shadows_never_appear_as_active_control(setup):
  r, lines, _, targets = setup
  sm = messages()
  md = sm['modelDataV2SP'].fmBorrowTrial
  md.valid, md.side, md.width, md.weight = True, 1, 3.2, 1.
  lp = sm['longitudinalPlanSP']
  lp.fmCameraShadowValid = True
  for curve in (lp.fmCameraCurveShadow, lp.fmCameraCurveTrial):
    curve.enabled, curve.active, curve.state = True, True, 2
  with mock.patch.object(ui_state, 'fm_lane_lines_ui', frl.MODE_USED, create=True), mock.patch.object(ui_state, 'sm', sm):
    lines.draw(r)
  assert not r.polys and not targets
