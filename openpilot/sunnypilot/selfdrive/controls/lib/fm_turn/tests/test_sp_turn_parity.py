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
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.prefs import RepeatDesires, TurnDesire, TurnDesirePreference, TurnMode, TurnModePreference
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
  params.put_bool('FM_TurnHintOnSignal', on_signal, block=True)
  params.put('FM_RepeatDesires', int(RepeatDesires.STOCK if repeat else RepeatDesires.OFF), block=True)
  params.put('FM_TurnDesire', int(TurnDesire.AUTOMATIC if automatic else TurnDesire.OFF), block=True)
  get = lambda key: params.get(key, return_default=True)  # noqa: E731
  intent, preference = TurnIntent(get, CP), TurnDesirePreference(get, CP)

  def clock(now_ns):
    monkeypatch.setattr(time, 'monotonic_ns', lambda: now_ns)
    monkeypatch.setattr(time, 'clock_gettime_ns', lambda _: now_ns + S.BOOT_OFFSET_NS)
  return types.SimpleNamespace(
    intent=intent, unlock=TurnUnlock(), assist=TorqueTurnAssist(CP), vm=VehicleModel(CP), clock=clock,
    observe=lambda intent, sm, model, **timing: intent.observe(sm, model, valid=True, supported=True, **timing),
    gear=car.CarState.new_message(gearShifter='drive').gearShifter,
    lane_state=lambda changing: log.LaneChangeState.laneChangeStarting if changing else log.LaneChangeState.off,
    automatic=lambda now_ns, signaling, maneuver: preference.sample(now_ns, signaling=signaling, maneuver_active=maneuver) != TurnDesire.OFF)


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


@pytest.mark.parametrize('preference,key,choices', [(TurnDesirePreference, 'FM_TurnDesire', TurnDesire), (TurnModePreference, 'FM_TurnMode', TurnMode)])
def test_a_change_waits_for_no_signal_and_no_maneuver(preference, key, choices):
  params, second = Params(), 1_000_000_000
  p = preference(lambda k: params.get(k, return_default=True), car_params())
  assert p.sample(10 * second) == choices.OFF
  before = choices.OFF
  for i, wanted in enumerate((1, 2, 0, 2, 1)):  # on, over and off alike
    params.put(key, wanted, block=True)
    t = (20 + 10 * i) * second
    assert p.sample(t, signaling=True) == before and p.sample(t + 2 * second, maneuver_active=True) == before
    assert p.sample(t + 4 * second) == wanted
    before = wanted


def test_automatic_never_starts_in_a_signal_that_was_on_at_the_start():
  """As on StarPilot. Lane Turn Desire, AdventurePilot's, is there from the first frame."""
  params, second = Params(), 1_000_000_000
  for wanted, first in ((TurnDesire.AUTOMATIC, TurnDesire.OFF), (TurnDesire.LANE_TURN, TurnDesire.LANE_TURN)):
    params.put('FM_TurnDesire', int(wanted), block=True)
    p = TurnDesirePreference(lambda k: params.get(k, return_default=True), car_params())
    assert all(p.sample((10 + i) * second, signaling=True) == first for i in range(20))
    assert p.sample(40 * second) == wanted


@pytest.mark.parametrize('stored', [b'7', b'-1', b'', b'x'])
def test_a_value_that_is_no_choice(stored):
  """Off for the two choices, the hint's own rule for the repeat."""
  params = Params()
  for key in ('FM_TurnDesire', 'FM_TurnMode', 'FM_RepeatDesires'):
    params.put(key, 1, block=True)
    Path(params.get_param_path(key)).write_bytes(stored)
  get = lambda k: params.get(k, return_default=True)  # noqa: E731
  assert TurnDesirePreference(get, car_params()).applied == TurnDesire.OFF and TurnModePreference(get, car_params()).applied == TurnMode.OFF
  assert TurnIntent(get, car_params()).repeat == RepeatDesires.STOCK


def test_other_cars_are_left_alone():
  params = Params()
  params.put('FM_TurnMode', 1, block=True)
  params.put('FM_TurnDesire', 2, block=True)
  get = lambda k: params.get(k, return_default=True)  # noqa: E731
  CP = car.CarParams.new_message(brand='hyundai', carFingerprint='x', steerControlType='torque').as_reader()
  assert TurnModePreference(get, CP).sample(10 ** 10) == TurnMode.OFF and TurnDesirePreference(get, CP).sample(10 ** 10) == TurnDesire.OFF
  rule = TurnIntent(get, CP).lane_turn_rule
  assert rule.enabled is None and rule.repeat and rule.evp_hint is None and not rule.held  # its own Lane Turn Desire, as AdventurePilot has it
