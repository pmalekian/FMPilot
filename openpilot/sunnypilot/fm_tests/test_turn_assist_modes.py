"""Turn Assist and the turn hint through the code that runs them (modeld_v2's main loop, the Controls object, the car port and
the panda), in both steering modes. PLAN 4.5, 6.2, 6.5.

The scripts and StarPilot's recorded answers are the ones of fm_turn/tests. Here lateral stays on at a stop, as
AdventurePilot's angle harness has it, and the hooks must see it as off there: StarPilot's Rivian never steered at a stop.
"""
import json
import os
import shutil
import tempfile
from pathlib import Path

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.sunnypilot.fm_tests import modeld_bench, truck
from openpilot.sunnypilot.fm_tests.controls_bench import BOOT_NS, START_NS, ControlsBench
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.tests import scenario as S

with np.load(Path(S.__file__).parent / 'fixtures' / 'sp_turn.vec') as f:
  VECTORS = {k: f[k] for k in f.files}
SAME = json.loads(str(VECTORS['same']))
MODES = pytest.mark.parametrize('angle_steering', [True, False], ids=['angle', 'torque_only'])
ON = {'FM_TurnAssist': True, 'FM_TurnHint': True}
OFF = {'FM_TurnAssist': False, 'FM_TurnHint': False}
CONTROLLERS = {'stock': {'FM_SteerController': 0}, 'v0': {'FM_SteerController': 0, 'TorqueControlTune': 0.0}, 'starpilot': {'FM_SteerController': 1}}


@pytest.fixture(autouse=True)
def own_params(monkeypatch):
  folder = tempfile.mkdtemp(prefix='fmtest', dir='/dev/shm' if os.path.isdir('/dev/shm') else None)
  monkeypatch.setenv('PARAMS_ROOT', folder + '/params')
  monkeypatch.delenv('OPENPILOT_PREFIX', raising=False)
  yield
  shutil.rmtree(folder, ignore_errors=True)


def starpilot(name, setting, what):
  key = f'{name}/{setting}/{what}'
  return VECTORS[SAME.get(key, key)]


# --- the hint, in modeld ------------------------------------------------------------------------------------------------
def modeld(name, settings, lat=None):
  x = S.script(name)
  at = np.arange(0, len(x['v']), S.MODEL_STEPS)
  paths = [S.plan_path(float(x['plan_k'][i]), float(np.float32(x['v'][i]))) for i in at]
  every = lambda k: x[k][at]  # noqa: E731
  return modeld_bench.run({'v': np.float32(every('v')), 'a_ego': np.float32(np.gradient(x['v'], 0.01)[at]), 'wheel': every('wheel'), 'driver': every('driver'),
                           **{k: every(k) for k in ('left', 'right', 'left_blindspot', 'right_blindspot', 'pressed', 'brake', 'invalid', 'model_stop')},
                           'plan_stop': every('stop'), 'lat': every('lat') if lat is None else lat[at], 'action': every('request'),
                           'plan_x': [p[0] for p in paths], 'plan_y': [p[1] for p in paths],
                           'desire_pred': [np.reshape(S.forecast(x, i), (4, 8)) for i in at]}, settings)


def hint_settings(setting, angle_steering, **more):
  on_signal, repeat, automatic = S.SETTINGS[setting]
  return {'RivianEnableAngleSteering': angle_steering, 'FM_TurnHint': automatic, 'FM_TurnHintOnSignal': on_signal, 'FM_TurnHintRepeat': repeat, **more}


# not here: scripts where DesireHelper has a lane change of its own going (the vectors script that part by hand)
HINT_SCRIPTS = [name for name in S.NAMES if name.removeprefix('right_') not in ('interrupted', 'fast_signal')]


@MODES
@pytest.mark.parametrize('setting', ['on_signal', 'repeat'])
@pytest.mark.parametrize('name', HINT_SCRIPTS)
def test_modeld_sends_starpilots_hint(name, setting, angle_steering):
  got, want = modeld(name, hint_settings(setting, angle_steering)), starpilot(name, setting, 'desire')[:-1]
  assert np.array_equal(got.desire, want), np.flatnonzero(got.desire != want)[:5]
  assert [m.fmTurnHint for m in got.sp] == want.tolist()  # and logs it
  rises = np.count_nonzero((want[1:] > 0) & (want[:-1] == 0))
  assert max(m.fmTurnHintRepeats for m in got.sp) == max(rises - 1, 0) or name.removeprefix('right_') in ('hazards',)


def test_hint_off_sends_nothing():
  got = modeld('stop_then_turn', hint_settings('manual', True))
  assert not got.desire.any() and not any(m.fmTurnHint or m.fmTurnHintReason or m.fmTurnHintRepeats for m in got.sp)


def test_with_lane_turn_desire_on_too_only_the_hint_acts():
  both = modeld('stop_then_turn', hint_settings('on_signal', True, LaneTurnDesire=True))
  assert np.array_equal(both.desire, starpilot('stop_then_turn', 'on_signal', 'desire')[:-1])
  assert not any(m.laneTurnDirection.raw for m in both.sp)


# --- the ramps and the torque assist, in controlsd ------------------------------------------------------------------------
def message(x, i, v, request=None):
  px, py = S.plan_path(float(x['plan_k'][i]), v)
  model = log.ModelDataV2.new_message(frameId=i // S.MODEL_STEPS + 1, timestampEof=START_NS + BOOT_NS)
  model.position.x, model.position.y = px, py
  model.action.desiredCurvature, model.action.shouldStop = float(x['request'][i] if request is None else request), bool(x['model_stop'][i])
  model.meta.desirePrediction = S.forecast(x, i)
  model.meta.laneChangeState = 'laneChangeStarting' if x['lane_change'][i] else 'off'
  return model


def controlsd(name, settings):
  """The script's wheel and speed at 100 Hz through the real Controls object; carControl and carControlSP of every frame."""
  from opendbc.car.structs import car
  x, bench = S.script(name), ControlsBench(settings=settings)
  accel, rows, model = np.gradient(x['v'], 0.01), [], None
  for i in range(len(x['v'])):
    v = float(np.float32(x['v'][i]))
    if i % S.MODEL_STEPS == 0:
      model, stop = message(x, i, v), bool(x['stop'][i])
    cs = car.CarState.new_message(vEgo=v, vEgoRaw=v, aEgo=float(accel[i]), standstill=v < 0.01, steeringAngleDeg=float(x['wheel'][i]), gearShifter='drive',
                                  steeringPressed=bool(x['pressed'][i]), steeringTorque=float(x['driver'][i]), brakePressed=bool(x['brake'][i]),
                                  leftBlinker=bool(x['left'][i]), rightBlinker=bool(x['right'][i]), leftBlindspot=bool(x['left_blindspot'][i]),
                                  rightBlindspot=bool(x['right_blindspot'][i]), canValid=not x['invalid'][i], steerFaultTemporary=bool(x['invalid'][i]))
    CC, _ = bench.step(v=v, car_state=cs, model=model, plan_stop=stop, lat=bool(x['lat'][i]))
    sp = bench.logged()
    rows.append((v, CC.latActive, CC.actuators.curvature, CC.actuators.torque, sp.fmTurnCurvature, sp.fmTurnTorque, sp.fmTurnUnlock))
  return dict(zip(('v', 'lat', 'curvature', 'torque', 'ramp', 'assist', 'unlock'), np.array(rows, dtype=float).T, strict=True))


@pytest.mark.parametrize('name', S.NAMES)
def test_controlsd_adds_starpilots_ramps(name):
  """And the same in both modes: the mode is not something controlsd knows, so every number is equal, torque included."""
  runs = [controlsd(name, {**ON, 'RivianEnableAngleSteering': mode}) for mode in (True, False)]
  for k, v in runs[0].items():
    assert np.array_equal(v, runs[1][k]), k
  held = np.repeat(np.float32(S.script(name)['request'][::S.MODEL_STEPS]), S.MODEL_STEPS)
  want = starpilot(name, 'on_signal', 'curvature') - held
  bad = np.flatnonzero(np.abs(runs[0]['ramp'] - want) > 1e-6)
  assert bad.size == 0, (bad.size, bad[:3], runs[0]['ramp'][bad[:3]], want[bad[:3]])


@MODES
@pytest.mark.parametrize('controller', CONTROLLERS)
def test_torque_assist_is_in_the_request_in_both_modes(controller, angle_steering):
  mode = {'RivianEnableAngleSteering': angle_steering, **CONTROLLERS[controller]}
  for name, side in (('stop_then_turn', 1), ('right_stop_then_turn', -1)):
    x = controlsd(name, {**ON, **mode})
    assert (x['assist'] * side).max() > 0.05  # toward the signaled side: positive left, like torque
    assert not x['assist'][x['v'] > 6.8].any() and not x['assist'][x['v'] <= 0.3].any()  # gone by 15 mph, off at a stop


@MODES
def test_nothing_happens_at_a_stop_though_lateral_is_on(angle_steering):
  x = controlsd('stop_then_turn', {**ON, 'RivianEnableAngleSteering': angle_steering})
  stopped = x['v'] <= 0.3
  assert stopped.sum() > 200 and x['lat'][stopped].all()  # AdventurePilot's angle harness steers at a stop
  assert not x['ramp'][stopped].any() and not x['assist'][stopped].any()


@MODES
@pytest.mark.parametrize('controller', CONTROLLERS)
def test_off_is_off(controller, angle_steering):
  mode = {'RivianEnableAngleSteering': angle_steering, **CONTROLLERS[controller]}
  off = controlsd('stop_then_turn', {**OFF, **mode})
  assert not (off['ramp'].any() or off['assist'].any() or off['unlock'].any())
  hint_only = controlsd('stop_then_turn', {**OFF, 'FM_TurnHint': True, **mode})  # the hint is modeld's; nothing changes here
  assert np.array_equal(hint_only['torque'], off['torque']) and np.array_equal(hint_only['curvature'], off['curvature'])


def test_without_the_hint_the_torque_assist_waits_for_the_driver():
  assist_only = {'FM_TurnAssist': True, 'FM_TurnHint': False}
  waiting = controlsd('stop_then_turn', assist_only)
  assert not waiting['assist'].any() and not waiting['ramp'].any()
  confirmed = controlsd('driver_confirms', assist_only)
  assert np.abs(confirmed['assist']).max() > 0.05 and not confirmed['ramp'].any()


def test_blinker_pause_makes_all_of_it_inert():
  """BlinkerPauseLateralControl drops lateral for the signal (below 30 mph here): no ramps, no torque, no hint."""
  paused = controlsd('stop_then_turn', {**ON, 'BlinkerPauseLateralControl': 1, 'BlinkerMinLateralControlSpeed': 30, 'BlinkerLateralReengageDelay': 0})
  signal = S.script('stop_then_turn')['left']
  assert not paused['lat'][signal].any() and not paused['ramp'].any() and not paused['assist'].any()
  assert not modeld('stop_then_turn', hint_settings('repeat', True), lat=paused['lat'].astype(bool)).desire.any()


# --- at the wheel ---------------------------------------------------------------------------------------------------------
def turn_from_a_stop(settings, frames=900, tap=None, push=None):
  """A signaled left turn from a stop, the wheel free to follow what is sent, Controls and panda in the loop. tap: a frame at
  which the driver taps the wheel icon and then touches the wheel, which hands the turn from angle to torque. push: the driver's
  torque by frame instead."""
  t = truck.Truck(truck.DUAL, settings, speed=0.0, controlsd=ControlsBench(settings=settings), strict_rack=push is not None, free_wheel=push is not None)
  x = {k: np.zeros(frames) for k in ('plan_k', 'request', 'turn_prob', 'opposite', 'lane_prob')}
  x |= {k: np.zeros(frames, bool) for k in ('left', 'right', 'model_stop', 'lane_change')}
  i = np.arange(frames)
  v = np.interp(i, [0, 150, 700, 900], [0, 0, 3.6, 4.2])
  x['request'], x['plan_k'] = (-np.interp(i, [0, 160, 420, 900], [0, 0.001, top, top]) for top in (0.09, 0.13))
  x['left'], x['turn_prob'], x['model_stop'] = i >= 20, np.full(frames, 0.9), i < 140
  assist, model = [], None
  for k in range(frames):
    if k % S.MODEL_STEPS == 0:
      model = message(x, k, float(v[k]))
    if k == tap:
      t.params.put_bool('RivianForceTorqueSteerReq', True, block=True)
    touch = tap is not None and tap + 20 <= k < tap + 60
    t.step(speed=v[k], left=bool(x['left'][k]), model=model, plan_stop=bool(x['model_stop'][k]), hands=touch,
           driver=0.3 if touch else push(k) if push else 0.0)
    assist.append(t.controlsd.logged().fmTurnTorque)
  assert not t.refused, t.refused[:3]
  return {**t.trace(), 'assist': np.array(assist), 'preload': np.array(t.preload)}


@pytest.mark.parametrize('controller', CONTROLLERS)
@pytest.mark.parametrize('tune', [0, 2, 4, 5])
def test_the_wheel_gets_the_torque_only_when_torque_steers(tune, controller):
  settings = {'RivianSteerTune': tune, 'RivianForceTorqueSteerReq': False, **CONTROLLERS[controller]}
  angle, torque, plain = (turn_from_a_stop({**settings, **switches, 'RivianEnableAngleSteering': mode})
                          for switches, mode in ((ON, True), (ON, False), (OFF, False)))
  assert angle['assist'].max() > 0.05 and torque['assist'].max() > 0.05 and not plain['assist'].any()
  assert angle['angle_active'].sum() > 800 and not angle['torque'].any()  # in the request, not on the wire
  assert not torque['angle_active'].any()
  early = slice(200, 420)
  assert torque['torque'][early].sum() > plain['torque'][early].sum()  # more torque into the turn (positive left)
  assert torque['angle'][400] > plain['angle'][400]  # and the wheel is further round


@pytest.mark.parametrize('controller', CONTROLLERS)
@pytest.mark.parametrize('tune', [0, 2, 4, 5])
def test_handing_an_assisted_turn_to_torque(tune, controller):
  settings = {**ON, 'RivianSteerTune': tune, 'RivianEnableAngleSteering': True, 'RivianForceTorqueSteerReq': False, **CONTROLLERS[controller]}
  x = turn_from_a_stop(settings, tap=330)
  switch = np.flatnonzero(np.diff(x['torque_active']) > 0)
  assert len(switch) == 1 and x['overlap'].any()
  assert x['assist'][switch[0] - 20:switch[0]].any()  # the assist is on while torque takes over
  assert (np.abs(np.diff(x['torque_limited']))[switch[0] - 3:switch[0] + 3] <= 5).all()


# --- Lane Turn Desire and the hint: one at a time -------------------------------------------------------------------------
@pytest.mark.parametrize('before,after,left_on', [
  ((False, False), (True, True), 'hint'), ((True, True), (True, True), 'hint'),  # start-up, or both at once: the hint
  ((True, False), (True, True), 'hint'), ((False, True), (True, True), 'lane_turn'),  # the one switched on last
  ((False, False), (True, False), 'lane_turn'), ((False, False), (False, True), 'hint'), ((True, True), (False, False), 'none')])
def test_the_ui_keeps_one_of_the_two(before, after, left_on):
  from types import SimpleNamespace
  from openpilot.selfdrive.ui.sunnypilot.ui_state import UIStateSP
  params = Params()
  ui = SimpleNamespace(params=params, _prev_lane_turn=before[0], _prev_turn_hint=before[1])
  for key, value in zip(('LaneTurnDesire', 'FM_TurnHint'), after, strict=True):
    params.put_bool(key, value, block=True)
  for _ in range(2):  # and it stays that way
    UIStateSP._enforce_lane_turn_hint(ui)
    assert (params.get_bool('LaneTurnDesire'), params.get_bool('FM_TurnHint')) == (left_on == 'lane_turn', left_on == 'hint')
  assert bool(params.get('ParamsVersion')) == (all(after))  # Sunnylink is told only when something was switched off


def test_switching_back_and_forth():
  from types import SimpleNamespace
  from openpilot.selfdrive.ui.sunnypilot.ui_state import UIStateSP
  params = Params()
  ui = SimpleNamespace(params=params, _prev_lane_turn=False, _prev_turn_hint=False)
  for key in ('FM_TurnHint', 'LaneTurnDesire', 'FM_TurnHint', 'LaneTurnDesire'):
    params.put_bool(key, True, block=True)
    UIStateSP._enforce_lane_turn_hint(ui)
    assert params.get_bool(key) and not params.get_bool({'FM_TurnHint': 'LaneTurnDesire', 'LaneTurnDesire': 'FM_TurnHint'}[key])
