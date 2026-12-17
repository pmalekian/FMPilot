"""FM Pilot camera navigation, including a turn before the model has any turn desire."""
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest
import raylib_nb as rl

from openpilot.cereal import log
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.selfdrive.navigation.route import METERS_PER_DEGREE
from openpilot.selfdrive.ui.mici.onroad.model_renderer import ModelRenderer
from openpilot.selfdrive.ui.mici.onroad.nav_chevrons import TurnRoute, V_SHAPE, ground_markers
from openpilot.selfdrive.ui.mici.onroad.navigation import NavigationPanel, format_distance
from openpilot.selfdrive.ui.ui_state import ui_state


def instruction(direction='right', distance=18.):
  return SimpleNamespace(maneuverType='turn', maneuverModifier=direction, maneuverDistance=distance, maneuverPrimaryText='Main Street',
                         timeRemaining=600., lanes=[])


def test_camera_instruction(monkeypatch):
  panel = object.__new__(NavigationPanel)
  nav = instruction()
  monkeypatch.setattr(ui_state, 'fm_park_test_mode', False)
  sm = ui_state.sm
  monkeypatch.setitem(sm.data, 'navInstruction', nav)
  monkeypatch.setitem(sm.data, 'gpsLocation', SimpleNamespace(hasFix=True))
  monkeypatch.setitem(sm.valid, 'gpsLocationExternal', False)
  for key in ('gpsLocation', 'navInstruction'):
    monkeypatch.setitem(sm.valid, key, True)
    monkeypatch.setitem(sm.recv_time, key, time.monotonic())
    monkeypatch.setitem(sm.recv_frame, key, ui_state._started_frame + 1)
  monkeypatch.setitem(sm.alive, 'navInstruction', True)
  monkeypatch.setitem(sm.data, 'carState', SimpleNamespace(vEgo=0.))
  shown = panel.camera_instruction()
  assert (shown.maneuverType, shown.maneuverModifier, shown.maneuverDistance) == ('turn', 'right', 18.)
  for data, key, value in ((sm.valid, 'navInstruction', False), (sm.alive, 'navInstruction', False),
                           (sm.recv_time, 'navInstruction', 0), (sm.recv_time, 'gpsLocation', 0), (sm.recv_frame, 'navInstruction', 0)):
    with patch.dict(data, {key: value}):
      assert panel.camera_instruction() is None
  for distance in (float('nan'), -11., float('inf')):
    with patch.object(nav, 'maneuverDistance', distance):
      assert panel.camera_instruction() is None
  with patch.object(ui_state, 'fm_park_test_mode', True):
    assert panel.camera_instruction() is None
  with patch.object(ui_state, 'is_metric', False):
    assert format_distance(643.7) == '0.4 mi'
    assert format_distance(15.24) == '50 ft'
  with patch.object(ui_state, 'is_metric', True):
    assert format_distance(643.7) == '640 m'


TRANSFORM = np.array([[268., 445., 0.], [100., 0., 445.], [1., 0., 0.]])


def test_perspective_and_lead_clearance():
  ground = np.array([[0., 0., 1.55], [80., 0., 1.55]])
  markers, foot = ground_markers(ground, TRANSFORM, 240, 80.)
  assert foot is None
  assert len(markers) >= 4
  assert all(np.isclose(m[1, 0], 268) and m[1, 1] < m[0, 1] for m in markers)
  assert np.all(np.diff([np.ptp(m[:, 0]) for m in markers]) < 0)
  assert ground_markers(ground, TRANSFORM, 240, 4., 18.) == ((), None)
  assert ground_markers(ground[:0], TRANSFORM, 240, 80.) == ((), None)
  ground[0, 0] = np.nan
  assert ground_markers(ground, TRANSFORM, 240, 80.) == ((), None)


def test_chevrons_lie_flat_through_turn():
  # Reconstruct the road-plane coordinates. After the bend the longitudinal and cross-road axes swap.
  ground = np.array([[0., 0., 1.55], [14., 0., 1.55], [14., 20., 1.55]])
  marks, foot = ground_markers(ground, TRANSFORM, 240, 40., 18.)
  assert foot is not None
  assert np.ptp(foot[:, 0]) > 5 * np.ptp(foot[:, 1])
  assert np.ptp(marks[-1, :, 1]) < np.ptp(marks[0, :, 1])
  for i, shape in ((0, V_SHAPE), (-1, np.column_stack((-V_SHAPE[:, 1], V_SHAPE[:, 0])))):
    depth = 445. * 1.55 / (marks[i, :, 1] - 100.)
    points = np.column_stack((depth, (marks[i, :, 0] - 268.) * depth / 445.))
    np.testing.assert_allclose(points - points[1], shape - shape[1], atol=1e-4)


def test_lead_hides_tip_before_wings():
  ground = np.array([[0., 0., 1.55], [80., 0., 1.55]])
  limit = 11.9
  marks, foot = ground_markers(ground, TRANSFORM, 240, limit, 18.)
  assert foot is None
  assert len(marks) == 3
  cut = 100 + 445 * 1.55 / limit
  assert np.isclose(marks[-1][:, 1].min(), cut)
  assert np.count_nonzero(np.isclose(marks[-1][:, 1], cut)) == 4
  assert all(np.all(mark[:, 1] >= cut - 1e-4) for mark in marks)


def test_lead_mask_does_not_mutate_prediction():
  renderer = object.__new__(ModelRenderer)
  renderer._rect = rl.Rectangle(0, 0, 536, 240)
  renderer._clip_region = rl.Rectangle(-500, -500, 1536, 1240)
  renderer._car_space_transform = TRANSFORM
  renderer._path_half_width, renderer._path_offset_z = 0.9, 1.55
  renderer._visible = 1.
  lane = np.column_stack((np.arange(81.), np.zeros((81, 2))))
  original = renderer._map_line_to_polygon(lane, 0.9, 1.55, 80, 80., allow_invert=False)
  renderer._path = SimpleNamespace(raw_points=lane, projected_points=original.copy())
  with patch.object(ui_state, 'rainbow_path', False), patch.object(ui_state, 'has_longitudinal_control', False), \
       patch('openpilot.selfdrive.ui.mici.onroad.model_renderer.draw_polygon') as draw:
    renderer._draw_path(20.)
    assert np.isclose(draw.call_args.args[1][:, 1].min(), 100 + 445 * 1.55 / 20)
    renderer._draw_path()
    np.testing.assert_array_equal(draw.call_args.args[1], original)


def test_nearest_lead_uses_camera_coordinates(monkeypatch):
  sm = ui_state.sm
  radar = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=35., yRel=0.), leadTwo=SimpleNamespace(present=True, dRel=20., yRel=0.))
  leads = [SimpleNamespace(prob=p, x=[d], y=[0.]) for p, d in ((0.8, 23.), (0.2, 12.))]
  monkeypatch.setitem(sm.data, 'radarState', radar)
  monkeypatch.setitem(sm.valid, 'radarState', True)
  monkeypatch.setitem(sm.alive, 'radarState', True)
  monkeypatch.setitem(sm.data, 'modelV2', SimpleNamespace(leadsV3=leads))
  monkeypatch.setitem(sm.data, 'longitudinalPlan', SimpleNamespace(longitudinalPlanSource=None))
  assert ModelRenderer._nav_lead_limit(sm) == 20. + RADAR_TO_CAMERA
  sm.alive['radarState'] = False
  assert ModelRenderer._nav_lead_limit(sm) == 23.
  sm.alive['radarState'] = True
  sm['longitudinalPlan'].longitudinalPlanSource = log.LongitudinalPlan.LongitudinalPlanSource.e2e
  assert ModelRenderer._nav_lead_limit(sm) == 23.


def test_flow_slips_under_lead():
  ground = np.array([[0., 0., 1.55], [80., 0., 1.55]])
  limit = 11.9
  cut = 100 + 445. * 1.55 / limit
  initial, _ = ground_markers(ground, TRANSFORM, 240, limit)
  moving, _ = ground_markers(ground, TRANSFORM, 240, limit, phase=0.2)
  assert moving[1][1, 1] < initial[0][1, 1]  # the first fully visible V moves forward
  assert np.isclose(moving[-1][:, 1].min(), cut)
  for phase in np.linspace(0., 1., 21, endpoint=False):
    marks, _ = ground_markers(ground, TRANSFORM, 240, limit, phase=phase)
    assert all(np.all(mark[:, 1] >= cut - 1e-4) for mark in marks)


@pytest.fixture
def route_sm(monkeypatch):
  sm = ui_state.sm
  monkeypatch.setitem(sm.data, 'gpsLocation', SimpleNamespace(hasFix=True, longitude=0., latitude=0.))
  monkeypatch.setitem(sm.valid, 'gpsLocationExternal', False)
  coords = [SimpleNamespace(longitude=x / METERS_PER_DEGREE, latitude=y / METERS_PER_DEGREE) for x, y in ((0, -20), (0, 18), (35, 18))]
  monkeypatch.setitem(sm.data, 'navRoute', SimpleNamespace(coordinates=coords))
  calib = SimpleNamespace(calStatus=log.ExtrinsicsCalibration.Status.calibrated, rpyCalib=[0., 0., 0.])
  monkeypatch.setitem(sm.data, 'extrinsicsCalibration', calib)
  for key in ('gpsLocation', 'navRoute', 'navInstruction', 'modelV2', 'extrinsicsCalibration'):
    monkeypatch.setitem(sm.valid, key, True)
    monkeypatch.setitem(sm.seen, key, True)
    monkeypatch.setitem(sm.alive, key, True)
    monkeypatch.setitem(sm.recv_time, key, time.monotonic())
    monkeypatch.setitem(sm.recv_frame, key, ui_state._started_frame + 1)
  return sm


def test_stale_or_missing_route_hides_turn_marker(route_sm):
  sm, nav, route = route_sm, instruction(), TurnRoute()
  assert route.points(sm, nav) is not None
  with patch.dict(sm.recv_time, {'navRoute': time.monotonic() - 20}):  # navd waiting for a new route
    assert route.points(sm, nav) is not None
  with patch.dict(sm.recv_time, {'navRoute': time.monotonic() - 40}):
    assert route.points(sm, nav) is None
  with patch.dict(sm.valid, {'navRoute': False}):
    assert route.points(sm, nav) is None
  sm.data['navRoute'].coordinates.clear()
  sm.recv_frame['navRoute'] += 1
  assert route.points(sm, nav) is None


def test_turn_stays_planted_between_instructions(route_sm):
  sm, nav, route = route_sm, instruction(), TurnRoute()
  _, before = route.points(sm, nav)
  sm.data['gpsLocation'].latitude += 4. / METERS_PER_DEGREE
  sm.recv_frame['gpsLocation'] += 1
  sm.recv_frame['navRoute'] += 1  # periodic resend of the same coordinates
  _, after = route.points(sm, nav)
  assert np.isclose(before - after, 4.)
  sm.data['gpsLocation'].longitude += 30. / METERS_PER_DEGREE
  sm.recv_frame['gpsLocation'] += 1
  assert route.points(sm, nav) is None


@pytest.mark.parametrize(('modifier', 'sign'), [('right', 1), ('left', -1)])
def test_nav_turn_leaves_straight_model_path_unchanged(route_sm, modifier, sign):
  sm = route_sm
  sm.data['navRoute'].coordinates[-1].longitude *= sign
  renderer = object.__new__(ModelRenderer)
  renderer.nav_instruction = instruction(modifier)
  renderer._turn_route = TurnRoute()
  renderer._path_offset_z = 1.55
  renderer._camera_offset = 0.
  straight = np.array([[205, 220], [256, 115], [280, 115], [331, 220]], dtype=np.float32)
  lane = np.array([[0., 0., 0.], [80., 0., 0.]])
  renderer._path = SimpleNamespace(raw_points=lane.copy(), projected_points=straight.copy())
  ground, distance = renderer._nav_ground(sm)
  assert ground[-1, 1] * sign > 5.
  markers, foot = ground_markers(ground, TRANSFORM, 240, 100., distance)
  assert foot is not None and (foot.mean(axis=0)[0] - 268) * sign > 0
  assert abs(markers[0][1, 0] - 268) < 5
  assert (markers[-1][1, 0] - 268) * sign > 75
  with patch.dict(sm.recv_frame, {'navRoute': ui_state._started_frame}):
    assert renderer._nav_ground(sm) is None
  for nav in (instruction('left' if sign == 1 else 'right'), instruction(modifier, 2.), instruction('uturn')):
    renderer.nav_instruction = nav
    sm.recv_frame['navInstruction'] += 1
    assert renderer._nav_ground(sm) is None
  renderer.nav_instruction = instruction(modifier, 645.)
  ground, distance = renderer._nav_ground(sm)
  assert distance is None and np.all(ground[:, 1] == 0.)
  with patch.dict(sm.alive, {'modelV2': False}):
    assert renderer._nav_ground(sm) is None
  with patch.object(sm['extrinsicsCalibration'], 'calStatus', log.ExtrinsicsCalibration.Status.uncalibrated):
    assert renderer._nav_ground(sm) is None
  np.testing.assert_array_equal(renderer._path.projected_points, straight)
  np.testing.assert_array_equal(renderer._path.raw_points, lane)


def test_chevrons_only_in_camera_view():
  from openpilot.selfdrive.ui.mici.onroad.navigation import chevrons_shown
  assert chevrons_shown(True, True)
  assert not chevrons_shown(False, True)   # Map or Minimal: no AR chevrons / turn marker even with the toggle on
  assert not chevrons_shown(True, False)
  assert not chevrons_shown(False, False)


def test_camera_view_stays_on_narrow_camera():
  from openpilot.selfdrive.ui.mici.onroad.augmented_road_view import NARROW_ROAD_CAM, WIDE_CAM, AugmentedRoadView, road_stream
  # other views: wide below 5 m/s, narrow above 10 m/s, unchanged in between
  assert road_stream(True, 2., NARROW_ROAD_CAM) == WIDE_CAM
  assert road_stream(True, 7., WIDE_CAM) == WIDE_CAM
  assert road_stream(True, 7., NARROW_ROAD_CAM) == NARROW_ROAD_CAM
  assert road_stream(True, 12., WIDE_CAM) == NARROW_ROAD_CAM
  assert road_stream(False, 2., WIDE_CAM) == NARROW_ROAD_CAM
  # Camera navigation view: narrow at every speed, whatever was showing
  for v in (0., 2., 7., 12., 30.):
    for current in (WIDE_CAM, NARROW_ROAD_CAM):
      assert road_stream(True, v, current, lock_narrow=True) == NARROW_ROAD_CAM

  view = SimpleNamespace(stream_type=WIDE_CAM, available_streams={WIDE_CAM, NARROW_ROAD_CAM}, switch_stream=Mock())
  sm = {'carParams': SimpleNamespace(openpilotLongitudinalControl=True), 'carState': SimpleNamespace(vEgo=2.)}
  AugmentedRoadView._switch_stream_if_needed(view, sm)
  view.switch_stream.assert_not_called()
  AugmentedRoadView._switch_stream_if_needed(view, sm, lock_narrow=True)
  view.switch_stream.assert_called_once_with(NARROW_ROAD_CAM)


def test_instruction_survives_a_navd_pause(monkeypatch):
  """navd sends nothing while it waits for a new route. The last instruction carries on at the car's speed."""
  panel = object.__new__(NavigationPanel)
  monkeypatch.setattr(ui_state, 'fm_park_test_mode', False)
  sm = ui_state.sm
  monkeypatch.setitem(sm.data, 'navInstruction', instruction(distance=100.))
  monkeypatch.setitem(sm.data, 'gpsLocation', SimpleNamespace(hasFix=True))
  monkeypatch.setitem(sm.data, 'carState', SimpleNamespace(vEgo=10.))
  monkeypatch.setitem(sm.valid, 'gpsLocationExternal', False)
  for key in ('gpsLocation', 'navInstruction'):
    monkeypatch.setitem(sm.valid, key, True)
    monkeypatch.setitem(sm.alive, key, True)
    monkeypatch.setitem(sm.recv_frame, key, ui_state._started_frame + 1)
  now = time.monotonic()
  monkeypatch.setitem(sm.recv_time, 'gpsLocation', now)
  with patch('openpilot.selfdrive.ui.mici.onroad.navigation.time.monotonic', return_value=now), \
       patch('openpilot.selfdrive.navigation.helpers.time.monotonic', return_value=now):
    for age, expected in ((0., 100.), (0.5, 95.), (4., 60.), (5.9, 41.), (6.5, None), (-1., None)):
      sm.recv_time['navInstruction'] = now - age
      shown = panel.camera_instruction()
      assert shown is None if expected is None else np.isclose(shown.maneuverDistance, expected)
    # through the turn the instruction stays until navd moves on to the next step, 10 m past the maneuver point
    sm.recv_time['navInstruction'] = now - 0.5
    for distance, expected in ((2., -3.), (-4., -9.), (-6., None)):
      sm.data['navInstruction'].maneuverDistance = distance
      shown = panel.camera_instruction()
      assert shown is None if expected is None else np.isclose(shown.maneuverDistance, expected)


def test_road_markings_stay_under_ordinary_alerts():
  from openpilot.selfdrive.ui.mici.onroad.augmented_road_view import guidance_under_alert
  status = log.SelfdriveState.AlertStatus
  assert guidance_under_alert(None)
  assert guidance_under_alert(SimpleNamespace(status=status.normal))  # "Turning Right" at every signalled turn
  assert not guidance_under_alert(SimpleNamespace(status=status.userPrompt))
  assert not guidance_under_alert(SimpleNamespace(status=status.critical))


def turn_ground(distance, exit_leg=20.):
  return np.array([[0., 0., 1.55], [distance, 0., 1.55], [distance, exit_leg, 1.55]])


@pytest.mark.parametrize('transform', [TRANSFORM, np.array([[268., 913., 0.], [100., 0., 913.], [1., 0., 0.]])], ids=['wide', 'narrow'])
def test_chevrons_reach_the_turn_and_go_around_it(transform):
  focal = transform[0, 1]
  for distance in (20., 35., 50., 60.):
    marks, foot = ground_markers(turn_ground(distance), transform, 240, 100., distance)
    assert foot is not None and abs(foot.mean(axis=0)[0] - 268) < 2
    depth = focal * 1.55 / (np.array([m[:, 1].mean() for m in marks]) - 100.)
    assert depth.max() > distance - 1.  # the trail gets to the corner
    assert np.all(np.diff(depth[depth < distance - 2]) > 0)
    beyond = [m for m in marks if m[:, 0].mean() > 268 + 0.02 * focal]
    assert len(beyond) >= 3  # and follows the new road
    assert np.all(np.diff([m[:, 0].mean() for m in beyond]) > 0)
  # without a turn the nine markings are as before
  assert len(ground_markers(np.array([[0., 0., 1.55], [200., 0., 1.55]]), transform, 240, 250.)[0]) == 9


@pytest.mark.parametrize('transform', [TRANSFORM, np.array([[268., 913., 0.], [100., 0., 913.], [1., 0., 0.]])], ids=['wide', 'narrow'])
def test_turn_sign_waits_at_the_bottom_when_the_turn_is_near(transform):
  rows = []
  for distance in (30., 12., 6.5, 6.):
    _, foot = ground_markers(turn_ground(distance), transform, 240, 100., distance)
    assert foot is not None
    x, y = foot.mean(axis=0)
    assert abs(x - 268) < 2 and y <= 186.5
    rows.append(y)
  assert rows[-1] == pytest.approx(186, abs=0.5) and rows[-2] == pytest.approx(186, abs=0.5)  # pinned on the first visible row
  assert rows[0] < 186
  # a lead between the car and the sign still hides it
  assert ground_markers(turn_ground(6.), transform, 240, 3., 6.)[1] is None


def test_turn_found_when_navd_distance_misses_the_corner(route_sm):
  """The fix is 18 m before the corner. navd's distance comes from a straight line and can be several metres off."""
  sm = route_sm
  for distance in (11., 13., 18., 23., 25.):
    route = TurnRoute()
    assert route.points(sm, instruction(distance=distance)) is not None
  assert TurnRoute().points(sm, instruction('left')) is None  # the route goes right
  # a left-hand bend well before a right turn is not a mismatch
  bend = [(-6, -60), (0, -30), (0, 18), (35, 18)]
  sm.data['navRoute'] = SimpleNamespace(coordinates=[SimpleNamespace(longitude=x / METERS_PER_DEGREE, latitude=y / METERS_PER_DEGREE) for x, y in bend])
  sm.recv_frame['navRoute'] += 1
  sm.data['gpsLocation'] = SimpleNamespace(hasFix=True, longitude=-5.4 / METERS_PER_DEGREE, latitude=-57. / METERS_PER_DEGREE)
  assert TurnRoute().points(sm, instruction(distance=27. + 48.)) is None  # out of range
  sm.data['gpsLocation'] = SimpleNamespace(hasFix=True, longitude=-2. / METERS_PER_DEGREE, latitude=-40. / METERS_PER_DEGREE)
  assert TurnRoute().points(sm, instruction(distance=10.2 + 48.)) is not None


def test_turn_approaches_smoothly_between_gps_fixes(route_sm, monkeypatch):
  sm, nav, route = route_sm, instruction(), TurnRoute()
  monkeypatch.setitem(sm.data, 'carState', SimpleNamespace(vEgo=10.))
  now = time.monotonic()
  with patch('openpilot.selfdrive.ui.mici.onroad.nav_chevrons.time.monotonic', return_value=now), \
       patch('openpilot.selfdrive.navigation.helpers.time.monotonic', return_value=now) as clock:
    for key in ('gpsLocation', 'navRoute'):
      sm.recv_time[key] = now
    _, first = route.points(sm, nav)
    clock.return_value = now + 0.05
    with patch('openpilot.selfdrive.ui.mici.onroad.nav_chevrons.time.monotonic', return_value=now + 0.05):
      _, later = route.points(sm, nav)
    assert np.isclose(first - later, 0.5, atol=0.05)
    # no fix for a long time: carry on for half a second at most
    with patch('openpilot.selfdrive.ui.mici.onroad.nav_chevrons.time.monotonic', return_value=now + 1.5):
      clock.return_value = now + 1.5
      _, held = route.points(sm, nav)
    assert np.isclose(first - held, 5., atol=0.3)
