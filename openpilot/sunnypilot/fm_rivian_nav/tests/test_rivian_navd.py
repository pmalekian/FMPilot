"""FM Pilot: fm_rivian_navd (the comma follows the truck's Rivian navigation)."""
import base64
import json
import os
import stat
import struct
import tempfile
import unittest
from unittest.mock import patch

from openpilot.sunnypilot.fm_rivian_nav import rivian_navd, rivian_trip
from openpilot.sunnypilot.fm_rivian_nav.rivian_trip import encode_polyline


def varint(v):
  out = bytearray()
  while v > 127:
    out.append((v & 127) | 128)
    v >>= 7
  out.append(v)
  return bytes(out)


def ld(f, b):
  return varint(f << 3 | 2) + varint(len(b)) + b


def dbl(f, x):
  return varint(f << 3 | 1) + struct.pack('<d', x)


def stop(name, lat, lon, pid=''):
  d = ld(1, dbl(1, lat) + dbl(2, lon)) + ld(4, name.encode())
  if pid:
    d += ld(5, pid.encode())
  return ld(3, ld(1, d))


def trip(stops, route_pts):
  route = b''.join(stops) + ld(10, encode_polyline(route_pts).encode())
  return ld(3, route)


EAST = [(0.0, i * 0.001) for i in range(21)]                    # 0 -> 0.02 lon, along the equator (2.2 km)
NORTH = [(i * 0.001, 0.0) for i in range(21)]                   # a different way: north
A = ('Place A', 0.0, 0.01, 'pidA')
B = ('Place B', 0.0, 0.02, 'pidB')


class FakeParams:
  def __init__(self):
    self.values = {}

  def get(self, k):
    return self.values.get(k)

  def put(self, k, v, block=False):
    self.values[k] = v

  def remove(self, k):
    self.values.pop(k, None)

  def get_bool(self, k):
    return bool(self.values.get(k))


class TestTrip(unittest.TestCase):
  def test_stops_and_route_cut_at_first_stop(self):
    t = trip([stop(*A), stop(*B)], EAST)
    s = rivian_trip.stops(t)
    self.assertEqual([x.name for x in s], ['Place A', 'Place B'])
    route = rivian_trip.route_to_first_stop(t, s[0])
    pts = [(lat, lon) for lon, lat in rivian_trip.decode_polyline(route)]
    self.assertAlmostEqual(pts[-1][1], 0.01, places=5)  # ends at stop A, not at B
    self.assertEqual(rivian_trip.stops(b''), [])

  def test_route_changed(self):
    a, b = encode_polyline(EAST), encode_polyline(EAST[5:])
    self.assertFalse(rivian_trip.route_changed(a, b))   # progress along the same route
    self.assertTrue(rivian_trip.route_changed(a, encode_polyline(NORTH)))
    self.assertTrue(rivian_trip.route_changed('', a))


class TestRivianNav(unittest.TestCase):
  def setUp(self):
    self.p = FakeParams()
    self.nav = rivian_navd.RivianNav(self.p)

  def test_writes_once_then_on_change(self):
    self.nav.on_trip(trip([stop(*A)], EAST))
    d = self.p.values['NavDestination']
    self.assertEqual((d['latitude'], d['longitude'], d['source']), (0.0, 0.01, 'rivian'))
    self.assertTrue(d['route'])
    with patch.object(self.nav, 'write', wraps=self.nav.write) as w:
      self.nav.on_trip(trip([stop(*A)], EAST[3:]))   # just progress: nothing written
      w.assert_not_called()
      self.nav.on_trip(trip([stop(*A)], NORTH + [(0.0, 0.01)]))   # Rivian rerouted
      self.assertEqual(w.call_count, 1)
      self.nav.on_trip(trip([stop(*B)], EAST))       # next stop changed
      self.assertEqual(w.call_count, 2)
    self.assertEqual(self.p.values['NavDestination']['name'], 'Place B')

  def test_end_clears_only_its_own_destination(self):
    self.nav.on_trip(trip([stop(*A)], EAST))
    self.nav.on_trip(b'')
    self.assertNotIn('NavDestination', self.p.values)
    self.nav.on_trip(trip([stop(*A)], EAST))
    self.p.values['NavDestination'] = {'latitude': 1.0, 'longitude': 2.0}  # a Google Maps share replaced it
    self.nav.on_trip(b'')
    self.assertEqual(self.p.values['NavDestination'], {'latitude': 1.0, 'longitude': 2.0})

  def test_reassert_after_offroad_clear(self):
    self.nav.on_trip(trip([stop(*A)], EAST))
    self.p.remove('NavDestination')   # the offroad transition clears it
    self.nav.reassert()
    self.assertEqual(self.p.values['NavDestination']['name'], 'Place A')
    self.nav.on_trip(b'')
    self.nav.reassert()               # navigation over: nothing comes back
    self.assertNotIn('NavDestination', self.p.values)


class FakeWS:
  def __init__(self, frames, stop_after):
    self.frames, self.sent, self.stop_after = list(frames), [], stop_after

  def send(self, s):
    self.sent.append(json.loads(s))

  def recv(self):
    if self.frames:
      return self.frames.pop(0)
    self.stop_after[0] = True
    return None

  def settimeout(self, t):
    pass

  def ping(self):
    pass

  def close(self):
    pass


class TestSocketAndSession(unittest.TestCase):
  def test_subscribe_and_write(self):
    p, done = FakeParams(), [False]
    b64 = base64.b64encode(trip([stop(*A)], EAST)).decode()
    frames = [json.dumps({'type': 'connection_ack'}),
              json.dumps({'type': 'next', 'id': 'x', 'payload': {'data': {'parallaxMessages': {'rvm': rivian_navd.TRIP_INFO, 'payload': b64}}}})]
    ws = FakeWS(frames, done)
    with patch.object(rivian_navd, 'create_connection', return_value=ws):
      rivian_navd.run_socket({'user': 'u-token', 'vehicle': '01-123'}, rivian_navd.RivianNav(p), p, lambda: done[0])
    self.assertEqual(ws.sent[0]['payload']['u-sess'], 'u-token')
    self.assertEqual(ws.sent[1]['payload']['variables'], {'vehicleId': '01-123', 'rvms': [rivian_navd.TRIP_INFO]})
    self.assertEqual(p.values['NavDestination']['name'], 'Place A')

  def test_auth_error(self):
    p, done = FakeParams(), [False]
    frames = [json.dumps({'type': 'error', 'id': 'x', 'payload': [{'extensions': {'code': 'UNAUTHENTICATED'}}]})]
    with patch.object(rivian_navd, 'create_connection', return_value=FakeWS(frames, done)), self.assertRaises(rivian_navd.AuthError):
      rivian_navd.run_socket({'user': 'u', 'vehicle': 'v'}, rivian_navd.RivianNav(p), p, lambda: done[0])

  def test_session_file_private(self):
    with tempfile.TemporaryDirectory() as d, patch.object(rivian_navd, 'SESSION_PATH', os.path.join(d, 'fm', 's.json')):
      self.assertIsNone(rivian_navd.load_session())
      rivian_navd.save_session('tok', 'veh')
      self.assertEqual(rivian_navd.load_session(), {'user': 'tok', 'vehicle': 'veh'})
      self.assertEqual(stat.S_IMODE(os.stat(rivian_navd.SESSION_PATH).st_mode), 0o600)
      rivian_navd.clear_session()
      self.assertIsNone(rivian_navd.load_session())


class TestAthena(unittest.TestCase):
  def test_set_session_validated_and_redacted(self):
    from openpilot.system.athena import athenad
    from openpilot.system.athena.rpc import dispatcher
    self.assertIn('fmSetRivianSession', athenad.REDACTED_METHODS)
    with tempfile.TemporaryDirectory() as d, patch.object(rivian_navd, 'SESSION_PATH', os.path.join(d, 's.json')):
      self.assertEqual(dispatcher['fmSetRivianSession'](userSession='abcDEF0123456789._-token', vehicleId='01-245'), {'success': 1})
      self.assertEqual(rivian_navd.load_session()['vehicle'], '01-245')
      with self.assertRaises(TypeError):
        dispatcher['fmSetRivianSession'](userSession='short', vehicleId='01')
      with self.assertRaises(TypeError):
        dispatcher['fmSetRivianSession'](userSession='abcDEF0123456789token', vehicleId='../../etc')


class TestOffByDefault(unittest.TestCase):
  """AdventurePilot port: the process only runs with FM_RivianNav on, which defaults off; the sign-in never reaches
  Params or the log."""

  def test_process_gate(self):
    from openpilot.system.manager.process_config import fm_rivian_nav, managed_processes
    self.assertIn('fm_rivian_navd', managed_processes)
    for started in (False, True):
      self.assertFalse(fm_rivian_nav(started, FakeParams(), None))
      p = FakeParams()
      p.values['FM_RivianNav'] = True
      self.assertTrue(fm_rivian_nav(started, p, None))

  def test_param_defaults(self):
    from openpilot.common.params import Params
    params = Params()
    self.assertEqual(params.get_default_value('FM_RivianNav'), False)
    self.assertIsNone(params.get_default_value('FM_RivianNavStatus'))

  def test_selfdrived_ignores_it(self):
    import inspect
    from openpilot.selfdrive.selfdrived import selfdrived
    self.assertIn("ignored_processes.add('fm_rivian_navd')", inspect.getsource(selfdrived.SelfdriveD.__init__))

  def test_sign_in_never_in_params_or_log(self):
    p, done = FakeParams(), [False]
    secret, vehicle = 'fake-session-' + 'x' * 20, 'fake-vehicle'
    b64 = base64.b64encode(trip([stop(*A)], EAST)).decode()
    frames = [json.dumps({'type': 'connection_ack'}),
              json.dumps({'type': 'next', 'id': 'x', 'payload': {'data': {'parallaxMessages': {'rvm': rivian_navd.TRIP_INFO, 'payload': b64}}}}),
              json.dumps({'type': 'next', 'id': 'x', 'payload': {'data': {'parallaxMessages': {'rvm': rivian_navd.TRIP_INFO, 'payload': ''}}}})]
    with patch.object(rivian_navd, 'create_connection', return_value=FakeWS(frames, done)), \
         patch.object(rivian_navd, 'cloudlog') as log:
      rivian_navd.run_socket({'user': secret, 'vehicle': vehicle}, rivian_navd.RivianNav(p), p, lambda: done[0])
    logged = repr(log.mock_calls) + repr(p.values)
    self.assertNotIn(secret, logged)
    self.assertNotIn(vehicle, logged)

  def test_athena_call_log_redacted(self):
    from openpilot.system.athena import athenad
    msg = json.dumps({'method': 'fmSetRivianSession', 'params': {'userSession': 'fake-session-' + 'y' * 20, 'vehicleId': 'v1'},
                      'jsonrpc': '2.0', 'id': 1})
    import queue
    import threading
    end = threading.Event()
    recv, send = queue.Queue(), queue.Queue()
    recv.put(msg)

    def push(data, priority):
      send.put(data)
      end.set()
    with tempfile.TemporaryDirectory() as d, patch.object(rivian_navd, 'SESSION_PATH', os.path.join(d, 's.json')), \
         patch.object(athenad, 'recv_queue', recv), patch.object(athenad, 'send_queue_push', push), \
         patch.object(athenad, 'cloudlog') as log:
      athenad.jsonrpc_handler(end)
      self.assertEqual(rivian_navd.load_session()['vehicle'], 'v1')
    self.assertNotIn('fake-session', repr(log.mock_calls))
    self.assertIn('redacted=True', repr(log.mock_calls))


if __name__ == '__main__':
  unittest.main()


def test_every_param_the_process_touches_is_registered():
  """A key that is not in params_keys.h raises UnknownKeyName on the device. The other tests here use fake params, so
  they cannot see that (IsOnroad, a param on the EVPilot line only, ended every Rivian connection on fm-ap-dev-src)."""
  import re
  from pathlib import Path
  from openpilot.common.params import Params
  registered = {k.decode() for k in Params().all_keys()}
  source = (Path(__file__).resolve().parents[1] / "rivian_navd.py").read_text()
  used = set(re.findall(r'params\.(?:get|get_bool|put|put_bool|remove)\(\s*"([A-Za-z0-9_]+)"', source))
  assert used, "no param calls found: the pattern no longer matches the code"
  assert used <= registered, f"not registered: {sorted(used - registered)}"



def test_socket_close_does_not_wait_for_rivian(monkeypatch):
  """on a stop signal the close handshake must not hold the process (the manager waits on it)"""
  import pytest
  from openpilot.sunnypilot.fm_rivian_nav import rivian_navd as RN
  calls = {}

  class FakeWS:
    def send(self, *_a): pass
    def settimeout(self, *_a): pass
    def recv(self): raise KeyboardInterrupt   # SIGINT from the manager while waiting on Rivian
    def ping(self): pass
    def close(self, *a, **kw): calls['close'] = kw

  class P:
    def get_bool(self, _k): return True

  monkeypatch.setattr(RN, "create_connection", lambda *a, **kw: FakeWS())
  with pytest.raises(KeyboardInterrupt):
    RN.run_socket({"user": "u", "vehicle": "v"}, object(), P(), lambda: False)
  assert calls['close'].get('timeout') == 0.2
