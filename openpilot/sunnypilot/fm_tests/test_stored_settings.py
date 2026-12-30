"""Garbled stored settings, and the log fields that show which settings are in use while they change."""
from pathlib import Path

import numpy as np
import pytest

from openpilot.common.params import Params
from openpilot.sunnypilot import read_setting
from openpilot.sunnypilot.fm_tests import modeld_bench, truck
from openpilot.sunnypilot.fm_tests.controls_bench import ControlsBench
from openpilot.sunnypilot.fm_tests.test_closed_loop import own_params  # noqa: F401
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.prefs import read_settings

ON_BY_DEFAULT = ('FM_AngleCrawlHold', 'FM_TurnHintOnSignal', 'FM_SetSpeedAssistEngageGrace')
GARBLED = (None, b'', b'x', b'2', b'\x00', b'true?', b'\xff\xfe', b'01')


def store(key, value):
  params = Params()
  if value is None:
    params.remove(key)
  else:
    Path(params.get_param_path(key)).write_bytes(value)


@pytest.mark.parametrize('stored,on', [*((v, True) for v in GARBLED), (b'1', True), (b'0', False)])
def test_on_by_default_goes_off_only_with_a_stored_0(stored, on):
  truck.write_settings({})
  for key in ON_BY_DEFAULT:
    store(key, stored)
    assert read_setting(Params(), key) is on, key
  CP = truck.build_car()[0]
  assert CP.lateralCrawlHoldSpeed == (pytest.approx(3.0) if on else 0.0) and CP.lateralSmoothSeconds == pytest.approx(0.4)
  assert read_settings(lambda key: read_setting(Params(), key)).on_signal is on


@pytest.mark.parametrize('stored', GARBLED)
def test_off_by_default_stays_off(stored):
  truck.write_settings({})
  for key in ('FM_AngleTorqueOverlap', 'FM_AssistYield', 'FM_TurnStopCheck', 'FM_WobbleDamping', 'FM_SetSpeedAssist', 'FM_CrawlGuard', 'FM_BlendfulTurnRelease',
              'FM_TorqueSmoothingNotLimit',
              'FM_SteerValuesApply', 'FM_StarPilotLowSpeedCurvature'):
    store(key, stored)
    assert not read_setting(Params(), key), key


# --- what is in use -------------------------------------------------------------------------------------------------------
def test_controlsd_logs_turn_assist_as_adopted():
  """A change waits for no signal; the two settings are logged apart."""
  bench, seen = ControlsBench(settings={'FM_TurnMode': 0, 'FM_TurnDesire': 0}), []
  params = Params()
  for i in range(1400):
    if i == 200:
      params.put('FM_TurnMode', 1, block=True)
    if i == 700:
      params.put('FM_TurnDesire', 1, block=True)
    if i == 1150:
      params.put('FM_TurnMode', 2, block=True)
    bench.step(v=12.0, left=200 <= i < 500)
    sent = bench.logged()
    seen.append((sent.fmTurnAssistOn, sent.fmTurnHintOn))
  assist, hint = np.array(seen).T
  assert not assist[:500].any() and assist[620:1150].all() and not assist[1270:].any()
  assert not hint[:700].any() and hint[820:].all()


def model_run(settings, on_frame=None, **script):
  n = 400
  full = {'v': np.full(n, 6.0), 'lane_center': np.full(n, 0.5), **{k: np.array([f(i) for i in range(n)]) for k, f in script.items()}}
  off = {'Blendful': False, 'FM_BlendfulTurnRelease': False, 'FM_StarPilotLowSpeedCurvature': False, 'FM_BlendfulMinSpeed': 5.0}
  sp = modeld_bench.run(full, {**off, **settings}, on_frame=on_frame).sp
  return {k: np.array([getattr(m, k) for m in sp]) for k in ('fmBlendfulTurnRelease', 'fmBlendfulLetGo', 'fmLowSpeedCurvature', 'fmCreepCorrection')}


def test_modeld_logs_nothing_with_everything_off():
  x = model_run({}, left=lambda i: 100 <= i < 200)
  assert not any(v.any() for v in x.values())


def test_modeld_logs_settings_as_they_change():
  def change(i, params):
    if i == 100:
      params.put_bool('FM_BlendfulTurnRelease', True, block=True)
      params.put_bool('FM_StarPilotLowSpeedCurvature', True, block=True)
    if i == 250:
      params.put_bool('FM_BlendfulTurnRelease', False, block=True)
      params.put_bool('FM_StarPilotLowSpeedCurvature', False, block=True)
  x = model_run({'Blendful': True}, change, left=lambda i: 200 <= i < 230)
  for k in ('fmBlendfulTurnRelease', 'fmLowSpeedCurvature'):
    assert not x[k][:100].any() and x[k][165:250].all() and not x[k][315:].any(), k
  assert x['fmBlendfulLetGo'][200:230].all() and not x['fmBlendfulLetGo'][:200].any() and not x['fmBlendfulLetGo'][230:].any()


def test_release_is_logged_only_when_it_changes_something():
  """On, but Blendful itself off or below its minimum: nothing let go."""
  signal = {'left': lambda i: i >= 100}
  x = model_run({'Blendful': False, 'FM_BlendfulTurnRelease': True}, **signal)
  assert not x['fmBlendfulTurnRelease'].any() and not x['fmBlendfulLetGo'].any()
  x = model_run({'Blendful': True, 'FM_BlendfulTurnRelease': True}, **signal, v=lambda i: 4.0)
  assert x['fmBlendfulTurnRelease'].all() and not x['fmBlendfulLetGo'].any()


def test_creep_correction_is_what_was_added():
  """On StarPilot's own crawl turn: the logged correction is the difference it makes to the published curvature."""
  from openpilot.sunnypilot.modeld_v2.tests import test_fm_starpilot_low_speed_curvature as T
  for name in T.SCRIPTS:
    x, _ = T.script(name)
    r = modeld_bench.run(x, T.PARITY)
    correction = np.array([m.fmCreepCorrection for m in r.sp])
    if correction.any():
      assert np.abs(correction).max() <= 0.016 + 1e-6 and all(m.fmLowSpeedCurvature for m in r.sp)
      assert not np.array([m.fmCreepCorrection for m in modeld_bench.run(x, {**T.PARITY, 'FM_StarPilotLowSpeedCurvature': False}).sp]).any()
      return
  raise AssertionError('no script with a correction')
