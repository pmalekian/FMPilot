"""FM Pilot: mapsd renders only for the Map navigation view."""

from openpilot.selfdrive.navigation import mapsd as M


class FakeSM(dict):
  def __init__(self, route):
    super().__init__()
    coords = [type('C', (), {'longitude': lo, 'latitude': la})() for lo, la in route]
    self['navRoute'] = type('R', (), {'coordinates': coords})()
    self.updated = {'navRoute': True}
    self.logMonoTime = {}


def test_map_shown():
  assert M.map_shown(0)
  assert not M.map_shown(1)
  assert not M.map_shown(2)
  assert M.map_shown(None)  # unreadable: keep today's behaviour


def test_no_render_still_follows_the_route(monkeypatch):
  def boom(*args, **kwargs):
    raise AssertionError("must not build a renderer or fetch tiles without the Map view")
  monkeypatch.setattr(M, "MapRenderer", boom)
  m = M.MapsD()
  image, ts = m.update(FakeSM([(-97.7, 30.2), (-97.71, 30.21), (-97.72, 30.22)]), render=False)
  assert ts == 0 and image.shape == (M.SIZE, M.SIZE) and not image.any()
  assert m.tracker is not None and m.renderer is None and not m.prefetched


def test_render_rate_is_5hz():
  assert 20.0 / M.RENDER_EVERY == 5.0
