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
from openpilot.sunnypilot.fm_tests import modeld_bench
from openpilot.sunnypilot.modeld_v2.blendful import MIN_SPEED, Blendful, clamp_min_speed, low_speed_release, model_turn_prob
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


def test_release_rules():
  """StarPilot blendful_runtime.py: any signal below 20 mph, and the model's own turn desire above .5 at any speed."""
  slow, fast = 20 * CV.MPH_TO_MS - 0.01, 20 * CV.MPH_TO_MS + 0.01
  for signal in ((True, False), (False, True), (True, True)):
    assert low_speed_release(slow, *signal, 0.0) and not low_speed_release(fast, *signal, 0.0)
  for v in (1.0, slow, fast, 30.0):
    assert low_speed_release(v, False, False, 0.51) and not low_speed_release(v, False, False, 0.5) and not low_speed_release(v, False, False, 0.0)


def test_the_models_own_turn_prediction():
  state = np.array([[0.2, 0.3, 0.25, 0.05, 0.2, 0, 0, 0]], np.float32)
  assert model_turn_prob({'desire_state': state}) == pytest.approx(0.55) and model_turn_prob({}) == 0.0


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


# --- through modeld_v2's main loop ----------------------------------------------------------------------------------------
# written out for every run: several runs share one store
STOCK = {'FM_AngleCrawlHold': True, 'FM_AngleLowSpeedSmoothing': True, 'FM_BlendfulMinSpeed': 5.0, 'FM_BlendfulTurnRelease': False}
NO_HOLD = {'FM_AngleCrawlHold': False, 'FM_AngleLowSpeedSmoothing': False}


def modeld(settings, v, seconds=8, on_frame=None, **script):
  """A straight road whose lane is 0.5 m to the right. A frame at 20 Hz."""
  n = seconds * 20
  steady = {k: np.broadcast_to(np.asarray(x), (n, *np.shape(x))) for k, x in script.items() if not callable(x)}
  timed = {k: np.array([x(i) for i in range(n)]) for k, x in script.items() if callable(x)}
  r = modeld_bench.run({'v': np.full(n, float(v)), 'lane_center': np.full(n, 0.5), **steady, **timed}, {'Blendful': True, **STOCK, **settings},
                       on_frame=on_frame)
  return r.curvature, np.array([m.blendfulCurvature for m in r.sp]), np.array([m.blendfulTrust for m in r.sp]), [round(m.fmBlendfulMinSpeed, 4) for m in r.sp]


@pytest.mark.parametrize('angle_steering', [True, False], ids=['angle', 'torque_only'])
@pytest.mark.parametrize('v', [1.0, 2.0, 3.2, 4.9])
def test_modeld_at_a_minimum_of_0_6(v, angle_steering):
  mode = {'RivianEnableAngleSteering': angle_steering}
  sent, pull, trust, used = modeld({**mode, **NO_HOLD, 'FM_BlendfulMinSpeed': 0.6}, v)
  assert trust[-1] > 0.9 and pull[-1] > 1e-3 and sent[-1] == pytest.approx(pull[-1], abs=1e-6) and set(used) == {0.6}
  # with crawl hold on, a straight plan below 3 m/s goes out held: Blendful works, and nothing of it reaches the wheel
  held, pull, _, _ = modeld({**mode, 'FM_BlendfulMinSpeed': 0.6}, v)
  assert pull[-1] > 1e-3 and (abs(held[-1]) < 1e-6 if v < 3.0 else held[-1] > 0.9 * pull[-1])
  # and at the stock minimum it does nothing here
  stock, pull, trust, used = modeld({**mode, **NO_HOLD}, v)
  assert not pull.any() and not trust.any() and not stock.any() and set(used) == {5.0}


def test_same_in_both_steering_modes():
  signal = {'left': lambda i: 60 <= i < 100, 'turn_state': lambda i: (0.6, 0.0) if 120 <= i < 140 else (0.0, 0.0)}
  runs = [modeld({'RivianEnableAngleSteering': mode, 'FM_BlendfulMinSpeed': 0.6, 'FM_BlendfulTurnRelease': True}, 6.0, **signal) for mode in (True, False)]
  assert all(np.array_equal(a, b) for a, b in zip(*runs, strict=True))


@pytest.mark.parametrize('min_speed', [0.6, 5.0])
@pytest.mark.parametrize('case,v,turn,lets_go', [('signal', 6.7, 0.0, True), ('signal', 9.2, 0.0, False), ('model', 6.7, 0.6, True), ('model', 20.0, 0.6, True),
                                                 ('model', 20.0, 0.5, False)])
def test_modeld_lets_go_only_with_the_toggle(case, v, turn, lets_go, min_speed):
  """From 4 s on: a signal at 15 or 20.6 mph, or the model's own turn prediction. The minimum has no say in it."""
  now = lambda i: i >= 80  # noqa: E731
  # above 20 mph the signal also starts AdventurePilot's own pre lane change, which lets go by itself: held off by lateral off
  script = {'left': now} if case == 'signal' else {'turn_state': lambda i: (turn, 0.0) if now(i) else (0.0, 0.0)}
  if case == 'signal' and v > 9:
    script['lat'] = False
  for toggle in (True, False):
    _, pull, trust, _ = modeld({**NO_HOLD, 'FM_BlendfulMinSpeed': min_speed, 'FM_BlendfulTurnRelease': toggle}, v, **script)
    assert trust[79] > 0.8
    released = toggle and lets_go
    assert (trust[80] == 0.0) == released and (abs(pull[-1]) < 0.02 * pull[79]) == released


def test_both_settings_are_live():
  def change(i, params):
    if i == 70:
      params.put('FM_BlendfulMinSpeed', 0.6, block=True)
    if i == 190:
      params.put_bool('FM_BlendfulTurnRelease', True, block=True)
  _, _, trust, used = modeld(NO_HOLD, 4.0, seconds=14, on_frame=change, right=True)
  assert set(used[:120]) == {5.0} and set(used[120:]) == {0.6}  # read every 60 frames
  assert not trust[:120].any() and trust[239] > 0.8 and not trust[240:].any()


@pytest.mark.parametrize('stored', ['nan', 'inf', 'abc', '', '9', '-1'])
def test_modeld_with_an_unusable_minimum(stored):
  def junk(i, params):
    if i == 0:
      Path(params.get_param_path('FM_BlendfulMinSpeed')).write_text(stored)
  assert set(modeld(NO_HOLD, 4.0, seconds=1, on_frame=junk)[3]) == {0.3 if stored == '-1' else 5.0}
