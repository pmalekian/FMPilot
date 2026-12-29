"""FM_StarPilotLowSpeedCurvature: StarPilot's 2.5 m/s action floor and creep turn correction, against its own output on 17
crawl turns (tools/gen_sp_low_speed_curvature.py). Off, AdventurePilot's 1.0 m/s floor, untouched. PLAN v3 item 9.

StarPilot has neither AdventurePilot's low-speed smoothing nor its crawl hold: compared with both switches off."""
import os
import shutil
import tempfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.sunnypilot.fm_tests import modeld_bench
from openpilot.sunnypilot.modeld_v2.modeld import ModelState
from openpilot.sunnypilot.modeld_v2.starpilot_curvature import CreepTurn, action_curvature

with np.load(Path(__file__).parent / 'fixtures' / 'sp_low_speed_curvature.vec') as f:
  VECTORS = {k: f[k] for k in f.files}
SCRIPTS = sorted({k.split('/')[0] for k in VECTORS if '/' in k})
OUTPUTS = [str(k) for k in VECTORS['outputs']]
PARITY = {'FM_StarPilotLowSpeedCurvature': True, 'FM_AngleLowSpeedSmoothing': False, 'FM_AngleCrawlHold': False}


@pytest.fixture(autouse=True)
def own_params(monkeypatch):
  folder = tempfile.mkdtemp(prefix='fmtest', dir='/dev/shm' if os.path.isdir('/dev/shm') else None)
  monkeypatch.setenv('PARAMS_ROOT', folder + '/params')
  monkeypatch.delenv('OPENPILOT_PREFIX', raising=False)
  yield
  shutil.rmtree(folder, ignore_errors=True)


def script(name):
  x = {k.split('/')[-1]: v for k, v in VECTORS.items() if k.startswith(name + '/in/')}
  return x, dict(zip(OUTPUTS, VECTORS[name + '/out'].T, strict=True))


def action(on, v, lateral_accel, previous):
  """ModelState.get_action_from_model on a model with the `action` output, no smoothing."""
  state = SimpleNamespace(generation=12, LAT_SMOOTH_SECONDS=0.0, LONG_SMOOTH_SECONDS=0.3, MIN_LAT_CONTROL_SPEED=0.3, PLANPLUS_CONTROL=1.0,
                          mlsim=False, constants=None)
  if on is not None:
    state.starpilot_curvature = on
  output = {'action': np.array([[lateral_accel, 0.0]], np.float32)}
  return ModelState.get_action_from_model(state, output, previous, 0.3, 0.3, v, None, lat_smooth_seconds=0.0)


@pytest.mark.parametrize('name', SCRIPTS)
def test_every_frame_is_starpilots(name):
  x, want = script(name)
  creep, previous, got = CreepTurn(), log.ModelDataV2.Action(), []
  for i in range(len(x['v'])):
    v = float(x['v'][i])
    result, before = action(True, v, x['action'][i], previous), previous.desiredCurvature
    previous = result
    model = log.ModelDataV2.new_message()
    model.action, model.position.x, model.position.y = result, x['plan_x'][i].tolist(), x['plan_y'][i].tolist()
    model.action.shouldStop = bool(x['stop'][i])
    floored = model.action.desiredCurvature
    cs = car.CarState.new_message(vEgo=v, aEgo=float(x['a_ego'][i]), canValid=not x['invalid'][i], standstill=bool(x['standstill'][i]),
                                  steeringPressed=bool(x['pressed'][i]), brakePressed=bool(x['brake'][i]), leftBlinker=bool(x['left'][i]),
                                  rightBlinker=bool(x['right'][i]), gearShifter='reverse' if x['reverse'][i] else 'drive')

    class SM(dict):
      def all_checks(self, services):
        return True
    correction = creep.update(SM(carState=cs, carControl=SimpleNamespace(latActive=bool(x['lat'][i]))), model, v, before, valid=True)
    model.action.desiredCurvature += correction
    got.append((floored, correction, creep.state, model.action.desiredCurvature))
  for k, column in zip(OUTPUTS, np.array(got).T, strict=True):
    np.testing.assert_allclose(column, want[k], rtol=0, atol=1e-9, err_msg=k)


def test_the_scripts_do_exercise_the_correction():
  largest = {name: np.abs(script(name)[1]['correction']).max() for name in SCRIPTS}
  assert sum(v > 0.015 for v in largest.values()) >= 12 and max(largest.values()) <= 0.016 + 1e-9
  assert largest['straight_plan'] == largest['no_request'] == 0.0


def loop(name, settings, **kw):
  x, want = script(name)
  # the script's `standstill`, `invalid`, ... are named like the bench's; its stop request is the model's
  given = {k: x[k] for k in ('v', 'a_ego', 'action', 'left', 'right', 'pressed', 'brake', 'invalid', 'reverse', 'standstill', 'lat', 'plan_x', 'plan_y')}
  return modeld_bench.run({**given, 'model_stop': x['stop']}, settings, **kw), want, x


# main() puts the measured curvature into prev_action while lateral is off; the vectors have no such line
@pytest.mark.parametrize('name', [n for n in SCRIPTS if n != 'hands_brake_lateral'])
def test_modeld_sends_it(name):
  got, want, _ = loop(name, PARITY)
  np.testing.assert_allclose(got.curvature, want['published'], rtol=0, atol=1e-7)
  assert [m.action.desiredCurvature for m in got.driving] == got.curvature.tolist()


def ap_floor(x):
  """AdventurePilot's own curvature with no smoothing: the model's lateral acceleration over max(1, v)^2, held at 0.3 m/s and below."""
  out, last = [], 0.0
  for v, a in zip(x['v'].tolist(), x['action'].tolist(), strict=True):
    last = a / max(1.0, v) ** 2 if v > 0.3 else last
    out.append(last)
  return np.array(out)


@pytest.mark.parametrize('name', ['from_a_stop_left', 'steady_crawl', 'speed_edges'])
def test_off_is_adventurepilots_floor(name):
  got, want, x = loop(name, {**PARITY, 'FM_StarPilotLowSpeedCurvature': False})
  np.testing.assert_allclose(got.curvature, ap_floor(x), rtol=0, atol=1e-7)
  assert np.abs(got.curvature - want['published']).max() > 0.005
  default, _, _ = loop(name, {k: v for k, v in PARITY.items() if k != 'FM_StarPilotLowSpeedCurvature'})
  assert np.array_equal(default.curvature, got.curvature)


@pytest.mark.parametrize('v', [0.31, 0.9, 1.0, 1.7, 2.4999, 2.5, 6.0, 25.0])
def test_floor(v):
  previous = log.ModelDataV2.Action()
  stock = action(None, v, 0.2, previous).desiredCurvature
  assert action(False, v, 0.2, previous).desiredCurvature == stock == pytest.approx(0.2 / max(1.0, v) ** 2, rel=1e-6)
  assert action(True, v, 0.2, previous).desiredCurvature == pytest.approx(0.2 / max(2.5, v) ** 2, rel=1e-6) == pytest.approx(action_curvature(0.2, v), rel=1e-6)
  if v >= 2.5:
    assert action(True, v, 0.2, previous).desiredCurvature == stock


def test_needs_the_models_own_lateral_acceleration():
  """A model without the `action` output gets its curvature from its plan: nothing to divide, nothing to correct."""
  runs = [loop('steady_crawl', {**PARITY, 'FM_StarPilotLowSpeedCurvature': on}, action=False)[0].curvature for on in (True, False)]
  assert np.array_equal(*runs)


def test_rivian_only():
  other = lambda CP: setattr(CP, 'brand', 'hyundai')  # noqa: E731
  runs = [loop('steady_crawl', {**PARITY, 'FM_StarPilotLowSpeedCurvature': on}, change_cp=other)[0].curvature for on in (True, False)]
  assert np.array_equal(*runs)


@pytest.mark.parametrize('angle_steering', [True, False])
def test_same_in_both_steering_modes(angle_steering):
  got, want, _ = loop('from_a_stop_right', {**PARITY, 'RivianEnableAngleSteering': angle_steering})
  np.testing.assert_allclose(got.curvature, want['published'], rtol=0, atol=1e-7)


def test_with_adventurepilots_smoothing_and_hold_on():
  """Not StarPilot's any more, but sane: the correction stays within its bound on top of the smoothed request, and a held
  straight plan gets none."""
  on, _, _ = loop('steady_crawl', {'FM_StarPilotLowSpeedCurvature': True})
  off, _, x = loop('steady_crawl', {'FM_StarPilotLowSpeedCurvature': False})
  assert np.isfinite(on.curvature).all() and np.abs(on.curvature).max() <= np.abs(x['action'] / 2.5 ** 2).max() + 0.016
  assert np.abs(on.curvature).max() < np.abs(off.curvature).max()
  straight, _, _ = loop('straight_plan', {'FM_StarPilotLowSpeedCurvature': True})
  assert np.abs(straight.curvature).max() < 1e-4
