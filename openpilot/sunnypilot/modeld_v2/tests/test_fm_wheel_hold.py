"""FM_HoldWheelAtStop: the rule, and through modeld_v2's main loop on the stop of Dec 31, 2026."""
import math

import numpy as np
import pytest

from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.fm_tests import modeld_bench
from openpilot.sunnypilot.modeld_v2.fm_wheel_hold import WheelHold


@pytest.fixture(autouse=True)
def own_params():
  with OpenpilotPrefix():
    yield


def test_rule():
  h = WheelHold()
  assert [h.update(True, True, 0.0, False, 0.01) for _ in range(40)] == [None] * 40  # nobody steers
  assert h.update(True, True, 0.0, True, 0.02) == 0.02 and h.update(True, True, 0.0, False, 0.03) == 0.03
  for _ in range(40):
    last = h.update(True, True, 0.0, False, 0.04)
  assert last == 0.04 and h.update(True, True, 0.1, False, 0.09) == 0.04  # where it was left, not where it goes later
  assert h.update(True, True, 0.31, False, 0.0) is None and h.update(True, True, 0.0, False, 0.0) is None  # moved: over


def test_a_push_that_began_before_the_stop_counts():
  h = WheelHold()
  assert h.update(True, True, 0.5, True, 0.02) is None and h.update(True, True, 0.2, False, 0.03) == 0.03


@pytest.mark.parametrize('kw', [{'enabled': False}, {'lat_active': False}])
def test_off(kw):
  args = {'enabled': True, 'lat_active': True, **kw}
  h = WheelHold()
  assert all(h.update(args['enabled'], args['lat_active'], 0.0, True, 0.02) is None for _ in range(5))


def stop(settings, crawl_hold=True):
  """Turning left up to a stop at 3 s, the driver straightens the wheel from 4 to 5 s, off again at 9 s with a straight plan."""
  n = 240
  t = np.arange(n) / 20
  v = np.interp(t, [0, 3, 9, 12], [3.0, 0.0, 0.0, 6.0])
  wheel = np.interp(t, [0, 3, 4, 5], [60, 140, 140, -6])
  asked = np.where(t < 9, -0.05, 0.0)
  arc = np.maximum(v, 0.8)[:, None] * np.linspace(0, 10, 33)
  x = {'v': v, 'wheel': wheel, 'pressed': (t >= 4) & (t < 5), 'action': asked * np.maximum(v, 1) ** 2, 'plan_x': arc,
       'plan_y': np.clip(asked[:, None] * arc ** 2 / 2, -9, 9)}
  return t, modeld_bench.run(x, {'FM_AngleCrawlHold': crawl_hold, **settings})


@pytest.mark.parametrize('crawl_hold', [True, False])
def test_the_wheel_stays_where_the_driver_left_it(crawl_hold):
  t, off = stop({}, crawl_hold)
  t, on = stop({'FM_HoldWheelAtStop': True}, crawl_hold)
  left = math.radians(6) / 15.2 / 3.08
  waiting = (t > 5.1) & (t < 9)
  assert np.all(off.curvature[waiting] < -0.03) and not any(m.fmWheelHeld for m in off.sp)
  assert np.allclose(on.curvature[waiting], left, atol=1e-5) and all(m.fmWheelHeld for m in np.array(on.sp)[waiting])
  before = t < 4
  assert np.array_equal(on.curvature[before], off.curvature[before])
  # and nothing of the old request is left when it drives off
  moving = t > 9.3
  assert np.abs(on.curvature[moving]).max() < 0.003 and not on.sp[-1].fmWheelHeld


def test_nothing_changes_without_a_hand():
  n = 100
  x = {'v': np.interp(np.arange(n), [0, 40], [3.0, 0.0]), 'wheel': np.full(n, 100.0), 'action': np.full(n, -0.05)}
  a, b = (modeld_bench.run(x, {'FM_HoldWheelAtStop': on}).curvature for on in (False, True))
  assert np.array_equal(a, b)
