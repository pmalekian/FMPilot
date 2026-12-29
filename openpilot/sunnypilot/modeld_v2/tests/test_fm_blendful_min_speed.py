"""Blendful's settable minimum speed and turn release (FM_BlendfulMinSpeed, FM_BlendfulTurnRelease): the StarPilot
port's numbers at every minimum, stock at the default. PLAN 4.6, v3 item 5, 6.2."""
import math
from pathlib import Path

import numpy as np
import pytest

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.modeld_v2.blendful import MIN_SPEED, Blendful, clamp_min_speed, low_speed_release
from openpilot.sunnypilot.modeld_v2.tests.test_blendful import frame

with np.load(Path(__file__).parent / 'fixtures' / 'sp_blendful.vec') as f:
  VECTORS = {k: f[k] for k in f.files}


@pytest.fixture(autouse=True)
def own_params():
  with OpenpilotPrefix():
    yield


def replay(blendful, enabled=True):
  x, out = VECTORS, []
  for i in range(len(x['v'])):
    raw = frame(center=x['center'][i], plan=x['plan'][i], k=x['k'][i], probs=(x['left'][i], x['right'][i]), stds=(x['std'][i],) * 2, width=x['width'][i])
    out.append((blendful.update(raw, float(x['v'][i]), bool(x['active'][i]), float(x['k'][i]), enabled=enabled), blendful.trust))
  return np.array(out)


@pytest.mark.parametrize('min_speed', [5.0, 2.7, 0.6, 0.3])
def test_same_as_the_starpilot_port(min_speed):
  np.testing.assert_allclose(replay(Blendful(min_speed=min_speed)), VECTORS[f'out/{min_speed}'], rtol=0, atol=1e-9)


def test_default_is_stock():
  assert MIN_SPEED == 5.0 and Blendful().min_speed == MIN_SPEED
  assert np.array_equal(replay(Blendful()), replay(Blendful(5.0)))
  assert Params().get('FM_BlendfulMinSpeed', return_default=True) == MIN_SPEED
  assert Params().get('FM_BlendfulTurnRelease', return_default=True) is False


@pytest.mark.parametrize('v,acts', [(0.5, False), (0.59, False), (0.6, True), (0.7, True), (3.0, True)])
def test_boundary_at_0_6(v, acts):
  blendful = Blendful(min_speed=0.6)
  out = [blendful.update(frame(center=0.5), v, True, 0.0) for _ in range(100)]
  assert bool(blendful.trust > 0.9) == bool(out[-1] > 0) == acts


def test_dropping_below_the_minimum_fades():
  blendful = Blendful(min_speed=0.6)
  for _ in range(100):
    blendful.update(frame(center=0.5), 2.0, True, 0.0)
  start = blendful.curvature
  out = [blendful.update(frame(center=0.5), 0.5, True, 0.0) for _ in range(100)]
  assert start > 0 and blendful.trust == 0.0 and abs(out[-1]) < 1e-6
  assert max(-np.diff([start, *out])) <= 0.5 * DT_MDL + 1e-9  # the gentle release, 0.5 m/s^3 at walking pace


def test_minimum_survives_switching_off_and_on():
  """Off resets everything through __init__, which must not bring 5 m/s back."""
  blendful = Blendful(min_speed=0.6)
  for _ in range(60):
    blendful.update(frame(center=0.5), 2.0, True, 0.0)
  assert blendful.update(frame(center=0.5), 2.0, True, 0.0, enabled=False) == 0.0
  assert blendful.min_speed == 0.6 and blendful.trust == 0.0
  for _ in range(60):
    blendful.update(frame(center=0.5), 2.0, True, 0.0)
  assert blendful.trust > 0.5


@pytest.mark.parametrize('asked,used', [(5.0, 5.0), (0.6, 0.6), (0.3, 0.3), (0.1, 0.3), (-2.0, 0.3), (9.0, 5.0),
                                        (math.nan, 5.0), (math.inf, 5.0), (-math.inf, 5.0)])
def test_clamp(asked, used):
  assert clamp_min_speed(asked) == used
  blendful = Blendful()
  blendful.set_min_speed(asked)
  assert blendful.min_speed == used


@pytest.mark.parametrize('bad', [None, 'abc', ''])
def test_unreadable_setting_is_stock(bad):
  assert clamp_min_speed(bad) == MIN_SPEED


def release(v, left=False, right=False, turn=0.0, min_speed=5.0):
  """With FM_BlendfulTurnRelease on, at any minimum (v3 item 5). The leading min_speed argument may go in Stage 2 step 5."""
  import inspect
  args = (v, left, right, turn)
  return low_speed_release(*((min_speed, *args) if 'min_speed' in inspect.signature(low_speed_release).parameters else args))


@pytest.mark.parametrize('min_speed', [0.6, 5.0])
def test_release_rules(min_speed):
  """StarPilot blendful_runtime.py: any signal below 20 mph, and the model's own turn desire above .5 at any speed."""
  slow, fast = 20 * CV.MPH_TO_MS - 0.01, 20 * CV.MPH_TO_MS + 0.01
  for signal in ({'left': True}, {'right': True}, {'left': True, 'right': True}):
    assert release(slow, min_speed=min_speed, **signal) and not release(fast, min_speed=min_speed, **signal)
  for v in (1.0, slow, fast, 30.0):
    assert release(v, turn=0.51, min_speed=min_speed) and not release(v, turn=0.5, min_speed=min_speed)
    assert not release(v, min_speed=min_speed)


def test_acts_whatever_the_steering_mode_and_crawl_hold_swallows_it_below_3():
  """PLAN section 3 and review B2: Blendful never reads the mode. On a straight plan crawl hold replaces the request below
  3 m/s, so 0.6 only shows there with FM_AngleCrawlHold off; on a curved plan, or from 3 m/s, it passes."""
  from openpilot.selfdrive.controls.lib.drive_helpers import CrawlHold
  x = np.linspace(0, 30, 33)
  for speed, hold_speed, curve, passes in ((2.0, 3.0, 0.0, False), (2.0, 0.0, 0.0, True), (3.2, 3.0, 0.0, True), (2.0, 3.0, 0.03, True)):
    blendful, hold, last = Blendful(min_speed=0.6), CrawlHold(), 0.0
    for _ in range(100):
      pull = blendful.update(frame(center=0.5, k=curve), speed, True, curve)
      last = hold.update(curve + pull, last, speed, x, curve * x ** 2 / 2, hold_speed, True)
    assert pull > 1e-3
    assert bool(abs(last - curve - pull) < 1e-6) == passes, (speed, hold_speed, curve, last, pull)
