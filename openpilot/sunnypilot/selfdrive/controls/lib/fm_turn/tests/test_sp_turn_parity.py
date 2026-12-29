"""Turn Assist and the turn hint: the ported classes match StarPilot 546ad3b68 frame by frame on scripted drives
(scenario.py, tools/gen_sp_turn.py). PLAN 4.5 and 6.2."""
import json
import time
import types
from pathlib import Path

import numpy as np
import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.rivian.values import CAR
from opendbc.car.structs import car
from opendbc.car.vehicle_model import VehicleModel
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.prefs import TurnInitiationPreference
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.torque_turn_assist import TorqueTurnAssist
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.turn_intent import TurnIntent
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.turn_unlock import TurnUnlock
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.tests import scenario as S

with np.load(Path(__file__).parent / 'fixtures' / 'sp_turn.vec') as f:
  VECTORS = {k: f[k] for k in f.files}
SAME, SEEN = json.loads(str(VECTORS['same'])), json.loads(str(VECTORS['seen']))
TOL = 1e-6


@pytest.fixture(autouse=True)
def own_params():
  with OpenpilotPrefix():
    yield


def car_params(gen2=False):
  fp = gen_empty_fingerprint()
  fp[4][0x100] = 8  # the dual-intercept harness: its flag must not hide the Gen 1 truck
  if not gen2:
    fp[0][0x321] = 7
  return interfaces[CAR.RIVIAN_R1].get_params(CAR.RIVIAN_R1, fp, [], False, False, False).as_reader()


def modules(monkeypatch, on_signal, repeat, automatic, CP=None):
  params, CP = Params(), CP or car_params()
  for key, value in (('FM_TurnHintOnSignal', on_signal), ('FM_TurnHintRepeat', repeat), ('FM_TurnHint', automatic)):
    params.put_bool(key, value, block=True)
  get = lambda key: params.get(key, return_default=True)  # noqa: E731
  intent, preference = TurnIntent(get, CP), TurnInitiationPreference(get)

  def clock(now_ns):
    monkeypatch.setattr(time, 'monotonic_ns', lambda: now_ns)
    monkeypatch.setattr(time, 'clock_gettime_ns', lambda _: now_ns + S.BOOT_OFFSET_NS)
  return types.SimpleNamespace(
    intent=intent, unlock=TurnUnlock(), assist=TorqueTurnAssist(CP), vm=VehicleModel(CP), clock=clock,
    observe=lambda intent, sm, model, **timing: intent.observe(sm, model, valid=True, supported=True, **timing),
    gear=car.CarState.new_message(gearShifter='drive').gearShifter,
    lane_state=lambda changing: log.LaneChangeState.laneChangeStarting if changing else log.LaneChangeState.off,
    automatic=lambda now_ns, signaling, maneuver: preference.sample(now_ns, signaling=signaling, maneuver_active=maneuver))


@pytest.mark.parametrize('setting', S.SETTINGS)
@pytest.mark.parametrize('name', S.NAMES)
def test_frame_by_frame(monkeypatch, name, setting):
  got = S.run(S.script(name), modules(monkeypatch, *S.SETTINGS[setting]))
  for k, v in got.items():
    key = f'{name}/{setting}/{k}'
    want = VECTORS[SAME.get(key, key)]
    bad = np.flatnonzero(~(np.abs(v - want) <= TOL + 1.2e-7 * np.abs(want.astype(float))))
    assert bad.size == 0, f'{k}: {bad.size} frames differ, first {bad[0]}: {v[bad[0]]} != {want[bad[0]]}'


def test_the_scripts_exercise_every_part():
  """What the vectors prove depends on this: hints, repeats, held-off hints, both ramps, both torque parts."""
  hints = lambda name, setting: SEEN[f'{name}/{setting}']['hints']  # noqa: E731
  for side in ('', 'right_'):
    assert hints(side + 'stop_then_turn', 'on_signal') >= 1 and hints(side + 'stop_then_turn', 'manual') == 0
    assert hints(side + 'long_wait', 'repeat') >= 3 > hints(side + 'long_wait', 'on_signal') == 1
    assert hints(side + 'signal_without_turn', 'on_signal') >= 1 and hints(side + 'signal_without_turn', 'forecast') == 0
    assert hints(side + 'model_leans_the_other_way', 'on_signal') == 1 and hints(side + 'model_leans_the_other_way', 'forecast') == 0
    for name in ('rolling_turn', 'pause_in_turn'):
      assert SEEN[f'{side}{name}/on_signal']['ramp'] > 0.002, name
    assert SEEN[f'{side}stop_then_turn/on_signal']['assist'] > 0.05
    assert SEEN[f'{side}driver_confirms/manual']['assist'] > 0.05  # T1 without the hint: the driver starts the turn
    assert SEEN[f'{side}driver_confirms/on_signal']['driver_limit'] > 0.05


def test_torque_assist_over_its_range():
  CP = car_params()
  assist, vm, cs = TorqueTurnAssist(CP), VehicleModel(CP), car.CarState.new_message(gearShifter='drive', canValid=True)
  for v, curvature, angle, output, want in VECTORS['apply_grid'].tolist():
    cs.vEgo, cs.steeringAngleDeg = v, angle
    got = assist.apply(cs, vm, types.SimpleNamespace(roll=0.01, angleOffsetDeg=0.5), curvature, output, 1.5)
    assert got == pytest.approx(want, abs=TOL), (v, curvature, angle, output)


def test_gen2_waits_for_the_forecast(monkeypatch):
  """The bare-signal hint and the repeat are for the Gen 1 trucks they were tuned on; StarPilot's own rule elsewhere."""
  got = S.run(S.script('model_leans_the_other_way'), modules(monkeypatch, True, True, True, CP=car_params(gen2=True)))
  assert not got['desire'].any()


def test_setting_on_waits_for_no_signal_and_off_acts_during_one():
  """PLAN section 2: FM_TurnHint on is adopted only with no signal and no maneuver, off at once (its next 1 Hz read)."""
  params, second = Params(), 1_000_000_000
  preference = TurnInitiationPreference(lambda key: params.get(key, return_default=True))
  now = 10 * second
  assert not preference.sample(now)
  params.put_bool('FM_TurnHint', True, block=True)
  for i in range(1, 6):
    assert not preference.sample(now + i * second, signaling=True)
  assert not preference.sample(now + 7 * second, maneuver_active=True)
  assert preference.sample(now + 9 * second)
  params.put_bool('FM_TurnHint', False, block=True)
  assert not preference.sample(now + 11 * second, signaling=True)


def test_turn_assist_setting_changes_only_while_idle():
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.prefs import TurnAssistPreference
  params, second = Params(), 1_000_000_000
  get = lambda key: params.get(key, return_default=True)  # noqa: E731
  preference = TurnAssistPreference(get, car_params())
  assert not preference.sample(10 * second)
  for i, wanted in enumerate((True, False)):
    params.put_bool('FM_TurnAssist', wanted, block=True)
    t = (20 + 10 * i) * second
    assert preference.sample(t, signaling=True) is not wanted
    assert preference.sample(t + 2 * second, maneuver_active=True) is not wanted
    assert preference.sample(t + 4 * second) is wanted


def test_other_cars_are_left_alone():
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.prefs import TurnAssistPreference
  Params().put_bool('FM_TurnAssist', True, block=True)
  CP = car.CarParams.new_message(brand='hyundai', carFingerprint='x', steerControlType='torque').as_reader()
  assert not TurnAssistPreference(lambda key: Params().get(key, return_default=True), CP).sample(10 ** 10)
