"""FM Pilot: navd following a planned route (route_vias.py)."""
import time
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import numpy as np

from openpilot.selfdrive.navigation.navd import RouteEngine
from openpilot.selfdrive.navigation.route_vias import (AHEAD_M, MAX_VIAS, OFF_ROUTE_M, REFRESH_M, WINDOW_M, RivianRoute, detour_vias,
                                                       decode_polyline, mapbox_query)

M = 1 / 111195.0  # degrees per meter at the equator (Mapbox's Earth radius)


def encode_polyline(points) -> str:
  """(longitude, latitude) points -> Google encoded polyline, precision 5."""
  out, prev = [], (0, 0)
  for lon, lat in points:
    cur = (round(lat * 1e5), round(lon * 1e5))
    for v in (cur[0] - prev[0], cur[1] - prev[1]):
      v = ~(v << 1) if v < 0 else v << 1
      while v >= 0x20:
        out.append(chr((0x20 | (v & 0x1f)) + 63))
        v >>= 5
      out.append(chr(v + 63))
    prev = cur
  return ''.join(out)


def staircase(n_turns: int, leg_m: float):
  """East leg_m, north leg_m, east... with points every 50 m: a route with n_turns turns."""
  pts, x, y = [(0.0, 0.0)], 0.0, 0.0
  for k in range(n_turns + 1):
    for _ in range(int(leg_m / 50)):
      if k % 2 == 0:
        x += 50
      else:
        y += 50
      pts.append((x * M, y * M))
  return pts


class TestRouteVias(unittest.TestCase):
  def test_decode_google_example(self):
    # Google's documented example
    np.testing.assert_allclose(decode_polyline('_p~iF~ps|U_ulLnnqC_mqNvxq`@'), [(-120.2, 38.5), (-120.95, 40.7), (-126.453, 43.252)])
    with self.assertRaises(ValueError):
      decode_polyline('_p~iF~ps|U_')

  def test_vias_mid_stretch_with_bearings(self):
    r = RivianRoute(encode_polyline(staircase(3, 1000)))  # 4 legs of 1 km: E, N, E, N
    vias, s = r.vias_ahead((0, 0))
    self.assertEqual(s, 0)
    # the first stretch counts from AHEAD_M (150 m) ahead of the truck
    np.testing.assert_allclose([v[0] for v in vias], [575, 1500, 2500, 3500], atol=2)
    self.assertEqual([round(v[3]) % 360 for v in vias], [90, 0, 90, 0])  # direction of travel
    self.assertAlmostEqual(vias[1][1] / M, 1000, delta=2)  # second via: middle of the north leg, not at a corner
    self.assertAlmostEqual(vias[1][2] / M, 500, delta=2)

  def test_budget_window_and_progress(self):
    r = RivianRoute(encode_polyline(staircase(60, 600)))  # 36.6 km, 60 turns
    vias, _ = r.vias_ahead((0, 0))
    self.assertLessEqual(len(vias), MAX_VIAS)
    self.assertTrue(all(AHEAD_M < v[0] <= WINDOW_M for v in vias))
    lon, lat, _ = r.pose(12_000)
    later, s = r.vias_ahead((lon, lat))
    self.assertAlmostEqual(s, 12_000, delta=1)
    self.assertTrue(all(v[0] > 12_000 + AHEAD_M for v in later))  # passed ones are gone
    off, _ = r.vias_ahead((lon, lat + (OFF_ROUTE_M + 50) * M))
    self.assertEqual(off, [])  # off the planned route: plain routing

  def test_no_via_next_to_the_truck_or_the_end(self):
    r = RivianRoute(encode_polyline(staircase(1, 200)))  # 400 m, too short for any via
    self.assertEqual(r.vias_ahead((0, 0))[0], [])

  def test_mapbox_query(self):
    vias = [(500.0, 0.001, 0.0, 90.0), (1500.0, 0.002, 0.001, 0.0)]
    path, extra = mapbox_query((0, 0), 85.0, vias, (0.003, 0.002))
    self.assertEqual(path, '0.000000,0.000000;0.001000,0.000000;0.002000,0.001000;0.003000,0.002000')
    self.assertEqual(extra, {'bearings': '85,90;90,45;0,45;', 'waypoints': '0;3', 'radiuses': 'unlimited;30;30;unlimited'})
    path, extra = mapbox_query((0, 0), None, [], (0.003, 0.002))
    self.assertEqual(extra, {'bearings': ';'})


def mapbox_response(steps, status=200):
  response = MagicMock(status_code=status, text='')
  response.json.return_value = {'routes': [{'legs': [{'steps': steps}]}]} if status == 200 else {'message': 'no'}
  return response


STEPS = [{'geometry': {'coordinates': [[0, 0], [0.01, 0]]}, 'distance': 1112, 'duration': 60, 'bannerInstructions': []}]


class TestNavdFollowsPlannedRoute(unittest.TestCase):
  def setUp(self):
    self.route = encode_polyline(staircase(3, 1000))
    self.values = {'NavDestination': {'latitude': 2000 * M, 'longitude': 2000 * M, 'route': self.route}}
    params = MagicMock()
    params.get.side_effect = self.values.get
    sm = MagicMock()
    sm.valid = dict.fromkeys(('gpsLocation', 'gpsLocationExternal'), True)
    sm.logMonoTime = dict.fromkeys(sm.valid, time.monotonic_ns())
    sm.recv_time = dict.fromkeys(sm.valid, time.monotonic())
    sm.__getitem__.return_value = SimpleNamespace(hasFix=True, latitude=0, longitude=0, bearingDeg=90)
    with patch('openpilot.selfdrive.navigation.navd.Api') as api:
      api.return_value.get_token.return_value = 'test-token'
      self.engine = RouteEngine(sm, MagicMock(), params=params)
    self.engine.last_position, self.engine.last_bearing = (0, 0), 90

  def test_route_goes_through_vias(self):
    with patch('requests.get', return_value=mapbox_response(STEPS)) as get:
      self.engine.recompute_route(gps_ok=True)
    self.assertEqual(get.call_count, 1)
    options = get.call_args.kwargs['params']
    self.assertEqual(options['waypoints'], '0;5')
    self.assertEqual(options['radiuses'], 'unlimited;30;30;30;30;unlimited')
    self.assertTrue(options['bearings'].startswith('90,90;90,45;0,45'))
    self.assertEqual(get.call_args.args[0].count(';'), 5)
    self.assertEqual(self.engine.step_idx, 0)

  def test_refused_via_request_falls_back_to_plain_routing(self):
    with patch('requests.get', side_effect=[mapbox_response(None, 422), mapbox_response(STEPS)]) as get:
      self.engine.recompute_route(gps_ok=True)
    self.assertEqual(get.call_count, 2)
    self.assertNotIn('waypoints', get.call_args.kwargs['params'])  # second request: plain, as before
    self.assertEqual(get.call_args.args[0].count(';'), 1)
    self.assertIsNotNone(self.engine.route)
    with patch('requests.get', return_value=mapbox_response(STEPS)) as get:  # not asked again for this route
      self.engine.calculate_route((2000 * M, 2000 * M))
    self.assertNotIn('waypoints', get.call_args.kwargs['params'])

  def test_new_route_with_same_destination_recomputes(self):
    with patch('requests.get', return_value=mapbox_response(STEPS)) as get:
      self.engine.recompute_route(gps_ok=True)
      self.engine.recompute_route(gps_ok=True)
      self.assertEqual(get.call_count, 1)
      self.values['NavDestination'] = {**self.values['NavDestination'], 'route': encode_polyline(staircase(2, 1500))}
      self.engine.recompute_route(gps_ok=True)
      self.assertEqual(get.call_count, 2)

  def test_destination_without_route_is_plain(self):
    del self.values['NavDestination']['route']
    with patch('requests.get', return_value=mapbox_response(STEPS)) as get:
      self.engine.recompute_route(gps_ok=True)
    self.assertNotIn('waypoints', get.call_args.kwargs['params'])

  def test_refresh_after_progress(self):
    long_route = encode_polyline(staircase(40, 1000))  # 41 km
    self.values['NavDestination'] = {'latitude': 20_000 * M, 'longitude': 21_000 * M, 'route': long_route}
    with patch('requests.get', return_value=mapbox_response(STEPS)) as get:
      self.engine.recompute_route(gps_ok=True)
      self.assertEqual(get.call_count, 1)
      lon, lat, _ = self.engine.rivian_route.pose(REFRESH_M - 500)
      self.engine.last_position = (lon, lat)
      self.engine.recompute_hold = 0
      self.engine.step_idx = 0
      with patch.object(self.engine, 'should_recompute', return_value=False):
        self.engine.recompute_route(gps_ok=True)
        self.assertEqual(get.call_count, 1)
        lon, lat, _ = self.engine.rivian_route.pose(REFRESH_M + 500)
        self.engine.last_position = (lon, lat)
        self.engine.recompute_route(gps_ok=True)
        self.engine.recompute_route(gps_ok=True)
    self.assertEqual(get.call_count, 2)
    self.assertAlmostEqual(self.engine.via_progress, REFRESH_M + 500, delta=1)  # vias picked from the new spot


class TestAthenaRoute(unittest.TestCase):
  def test_set_nav_destination_route(self):
    from openpilot.system.athena import athenad
    from openpilot.system.athena.rpc import dispatcher
    with patch.object(athenad, 'Params') as params:
      self.assertEqual(dispatcher['setNavDestination'](latitude=1.0, longitude=2.0, route='_p~iF~ps|U'), {'success': 1})
      params.return_value.put.assert_called_with('NavDestination', {'latitude': 1.0, 'longitude': 2.0, 'route': '_p~iF~ps|U'}, block=True)
      dispatcher['setNavDestination'](latitude=1.0, longitude=2.0)
      params.return_value.put.assert_called_with('NavDestination', {'latitude': 1.0, 'longitude': 2.0}, block=True)
      with self.assertRaises(TypeError):
        dispatcher['setNavDestination'](latitude=1.0, longitude=2.0, route='bad route\n')


class TestNavCoexistence(unittest.TestCase):
  """FM Pilot on AdventurePilot: a destination without a route is routed exactly as before; opview's destination (no
  route) and a destination sent with a route replace each other; a followed route still feeds Turn Slow."""

  def setUp(self):
    self.values = {'NavDestination': {'latitude': 2000 * M, 'longitude': 2000 * M}, 'LanguageSetting': 'main_en'}
    self.params = MagicMock()
    self.params.get.side_effect = self.values.get
    self.params.put.side_effect = lambda k, v, block=False: self.values.__setitem__(k, v)
    self.params.remove.side_effect = lambda k: self.values.pop(k, None)
    sm = MagicMock()
    sm.valid = dict.fromkeys(('gpsLocation', 'gpsLocationExternal'), True)
    sm.logMonoTime = dict.fromkeys(sm.valid, time.monotonic_ns())
    sm.recv_time = dict.fromkeys(sm.valid, time.monotonic())
    sm.__getitem__.return_value = SimpleNamespace(hasFix=True, latitude=0, longitude=0, bearingDeg=90)
    self.pm = MagicMock()
    with patch('openpilot.selfdrive.navigation.navd.Api') as api:
      api.return_value.get_token.return_value = 'test-token'
      self.engine = RouteEngine(sm, self.pm, params=self.params)
    self.engine.last_position, self.engine.last_bearing = (0, 0), 90

  def test_plain_destination_request_unchanged(self):
    # the request AdventurePilot's navd made before this feature, field by field
    with patch('requests.get', return_value=mapbox_response(STEPS)) as get:
      self.engine.recompute_route(gps_ok=True)
      self.engine.recompute_route(gps_ok=True)  # same destination: no second request
    self.assertEqual(get.call_count, 1)
    dest = 2000 * M
    self.assertEqual(get.call_args.args[0], f'https://api.commadotai.com/v1/nav/directions/v5/mapbox/driving-traffic/0,0;{dest},{dest}')
    self.assertEqual(get.call_args.kwargs, {'params': {'access_token': 'test-token', 'geometries': 'geojson', 'overview': 'full',
                                                       'steps': 'true', 'banner_instructions': 'true', 'alternatives': 'false',
                                                       'language': 'en', 'bearings': '90,90;'}, 'timeout': 10})
    self.assertIsNone(self.engine.rivian_route)
    self.assertFalse(self.engine.route_changed)

  def test_opview_destination_replaces_a_planned_route(self):
    from openpilot.system.webrtc.opview_nav import nav_destination, set_nav_destination
    route = encode_polyline(staircase(3, 1000))
    self.values['NavDestination'] = {'latitude': 2000 * M, 'longitude': 2000 * M, 'route': route, 'source': 'rivian', 'name': 'A'}
    self.assertEqual(nav_destination(self.params), {'latitude': 2000 * M, 'longitude': 2000 * M})  # opview reads lat/lon only
    with patch('requests.get', return_value=mapbox_response(STEPS)) as get:
      self.engine.recompute_route(gps_ok=True)
      self.assertIn('waypoints', get.call_args.kwargs['params'])
      self.assertIsNone(set_nav_destination(self.params, {'latitude': 1000 * M, 'longitude': 3000 * M}))
      self.assertNotIn('route', self.values['NavDestination'])
      self.engine.recompute_route(gps_ok=True)
    self.assertEqual(get.call_count, 2)
    self.assertNotIn('waypoints', get.call_args.kwargs['params'])  # opview's destination: plain routing, vias dropped
    self.assertIsNone(self.engine.rivian_route)
    self.values['NavDestination'] = {'latitude': 2000 * M, 'longitude': 2000 * M, 'route': route}
    with patch('requests.get', return_value=mapbox_response(STEPS)) as get:  # a route sent again is followed again
      self.engine.recompute_route(gps_ok=True)
    self.assertIn('waypoints', get.call_args.kwargs['params'])

  def test_followed_route_feeds_turn_slow(self):
    # navd -> navInstruction -> fm_turnd.nav_from -> fm_turn_plan.decide (fmTurnPlan.nav*, which Turn Slow reads)
    from openpilot.sunnypilot.selfdrive import fm_turnd
    from openpilot.sunnypilot.selfdrive.controls.lib import fm_turn_plan as TP
    self.values['NavDestination']['route'] = encode_polyline(staircase(3, 1000))
    steps = [{'geometry': {'coordinates': [[0, 0], [0.005, 0]]}, 'distance': 556, 'duration': 40,
              'bannerInstructions': [{'distanceAlongGeometry': 400, 'primary': {'text': 'Turn left', 'type': 'turn', 'modifier': 'left'}}]},
             {'geometry': {'coordinates': [[0.005, 0], [0.005, 0.005]]}, 'distance': 556, 'duration': 40, 'bannerInstructions': []}]
    with patch('requests.get', return_value=mapbox_response(steps)) as get:
      self.engine.recompute_route(gps_ok=True)
    self.assertIn('waypoints', get.call_args.kwargs['params'])  # the route came through the planned route's vias
    self.engine.send_instruction()
    msg = next(c.args[1] for c in reversed(self.pm.send.call_args_list) if c.args[0] == 'navInstruction')
    self.assertTrue(msg.valid)
    turnd_sm = MagicMock(seen={'navInstruction': True}, valid={'navInstruction': True}, recv_time={'navInstruction': time.monotonic()})
    turnd_sm.__getitem__.side_effect = {'navInstruction': msg.navInstruction}.__getitem__
    nav = fm_turnd.nav_from(turnd_sm, 0.0)
    self.assertEqual((nav['type'], nav['modifier']), ('turn', 'left'))
    self.assertAlmostEqual(nav['distance'], 556, delta=1)
    plan = TP.decide(None, nav, 'left')
    self.assertEqual(plan.nav_side, 'left')
    self.assertAlmostEqual(plan.nav_distance, 556, delta=1)


if __name__ == '__main__':
  unittest.main()


class TestDetourVias(unittest.TestCase):
  """A via snapped to a parallel road (express lanes) sends Mapbox off Rivian's route and back (Dec 18, the Kennedy)."""

  def setUp(self):
    # Rivian: straight east 20 km, a point every 100 m
    self.route = RivianRoute(encode_polyline([(x * 100 * M, 0.0) for x in range(201)]))
    self.vias = [(float(s), s * M, 0.0, 90.0) for s in range(1000, 20000, 1000)]

  def steps(self, detour_from=None, detour_to=None, off_m=400):
    pts = []
    for x in range(0, 20001, 50):
      y = off_m if detour_from is not None and detour_from <= x <= detour_to else 0
      pts.append([x * M, y * M])
    return [{'geometry': {'coordinates': pts}}]

  def test_on_route_keeps_every_via(self):
    self.assertIs(detour_vias(self.route, self.steps(), self.vias), self.vias)

  def test_detour_drops_the_vias_around_it(self):
    kept = detour_vias(self.route, self.steps(5000, 6000), self.vias)
    dropped = sorted({v[0] for v in self.vias} - {v[0] for v in kept})
    self.assertEqual(dropped, [5000.0, 6000.0])     # 4.95-6.05 km off -> vias within 500 m of 4.95..6.05 km
    self.assertEqual(len(kept), len(self.vias) - 2)

  def test_small_offsets_are_not_a_detour(self):
    self.assertIs(detour_vias(self.route, self.steps(5000, 6000, off_m=40), self.vias), self.vias)


class TestNavdDropsDetourVias(TestNavdFollowsPlannedRoute):
  def test_retries_without_the_detour_via(self):
    # Rivian's staircase: east 1 km, north 1 km... Mapbox first goes 400 m off it, then (asked again) follows it
    good = [{'geometry': {'coordinates': [[x * M, 0] for x in range(0, 1001, 50)] + [[1000 * M, y * M] for y in range(50, 1001, 50)]},
             'distance': 2000, 'duration': 120, 'bannerInstructions': []}]
    bad = [{'geometry': {'coordinates': [[x * M, (400 if 300 <= x <= 700 else 0) * M] for x in range(0, 1001, 50)] +
                         [[1000 * M, y * M] for y in range(50, 1001, 50)]}, 'distance': 2800, 'duration': 160, 'bannerInstructions': []}]
    with patch('requests.get', side_effect=[mapbox_response(bad), mapbox_response(good)]) as get:
      self.engine.recompute_route(gps_ok=True)
    self.assertEqual(get.call_count, 2)
    n1 = get.call_args_list[0].args[0].count(';')
    n2 = get.call_args_list[1].args[0].count(';')
    self.assertLess(n2, n1)                                  # fewer vias the second time
    self.assertIs(self.engine.route, good)
