"""Forecast-qualified turns preserve lane changes, source guards and native limits."""
from types import SimpleNamespace as NS
from unittest.mock import patch

import pytest

from opendbc.car import structs
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.starpilot.lateral.lane_change_preferences import KEY, LaneChangePolicy, to_value
from openpilot.starpilot.lateral.lane_change_smoothing import LaneChangeSmoother, limit_rate
from openpilot.starpilot.lateral.signal_turn import SignalTurnEvidence
from openpilot.starpilot.lateral.turn_initiation_preferences import KEY as TURN_INITIATION_KEY
from openpilot.starpilot.navigation.intent import TurnIntent

BASE, DRIVE, OFFSET = 10_000_000_000, 9_000_000_000, 2_000_000_000


def forecast(desire, probability=.75):
  row = [0.] * 8
  row[0], row[int(desire)] = 1. - probability, probability
  return row * 4


def frame(tick, direction=-1):
  now = BASE + tick * 50_000_000
  class SM(dict):
    pass
  model = log.ModelDataV2.new_message(timestampEof=now + OFFSET)
  model.meta.desirePrediction = forecast(log.Desire.turnLeft if direction == -1 else log.Desire.turnRight)
  car = structs.CarState.new_message(vEgo=12., aEgo=-1., canValid=True, gearShifter='drive',
                                     leftBlinker=direction == -1, rightBlinker=direction == 1)
  sm = SM(carState=car, carControl=NS(latActive=True), deviceState=NS(started=True, startedMonoTime=DRIVE),
          longitudinalPlan=NS(shouldStop=False, speeds=[5.], modelMonoTime=now), modelV2=model)
  sm.valid, sm.alive = dict.fromkeys(sm, True), dict.fromkeys(sm, True)
  sm.logMonoTime, sm.recv_time = dict.fromkeys(sm, now), dict.fromkeys(sm, now / 1e9)
  return sm, now, model


def matching_forecast(owner, sm, now):
  # Supply a matching forecast for these preference and vehicle admission tests.
  for tick in range(3):
    source, _, model = frame(tick, -1 if sm['carState'].leftBlinker else 1)
    stamp = now - (2 - tick) * 50_000_000
    source.logMonoTime = dict.fromkeys(source, stamp)
    source.recv_time = dict.fromkeys(source, stamp / 1e9)
    source['longitudinalPlan'].modelMonoTime = model.timestampEof = stamp
    source['deviceState'].startedMonoTime = 1
    owner.signal_model.observe(source, model, model_ns=stamp, now_ns=stamp, now_boot_ns=stamp, valid=True, enabled=True)
  return patch('openpilot.starpilot.lateral.signal_turn.boottime_ns', return_value=now)


def observe(owner, tick, direction=-1, change=None, **kwargs):
  sm, now, model = frame(tick, direction)
  if change is not None:
    change(sm, model)
  args = {'model_ns': sm.logMonoTime['modelV2'], 'now_ns': now, 'now_boot_ns': now + OFFSET, 'valid': True, 'enabled': True}
  return owner.observe(sm, model, **(args | kwargs)), sm, now


@pytest.mark.parametrize('direction', [-1, 1])
def test_confirmed_forecast_admits_earlier_hint_and_cancels_pending_lane_change(tmp_path, direction):
  params = Params(str(tmp_path))
  params.put(KEY, to_value(LaneChangePolicy()), block=True)
  cp = structs.CarParams.new_message(carFingerprint='real', brand='hyundai', steerControlType='torque')
  cp.safetyConfigs = [structs.CarParams.SafetyConfig.new_message(safetyModel='hyundaiCanfd')]
  params.put_bool(TURN_INITIATION_KEY, True, block=True)
  intent, helper = TurnIntent(params, cp), DesireHelper()
  sm, now, _ = frame(-1, direction)
  sm['carState'].leftBlinker = sm['carState'].rightBlinker = False
  assert intent.select(sm, now, helper.desire, supported=True, model_stop=False) == log.Desire.none
  assert intent.automatic_turn_enabled
  for tick in range(5):
    sm, now, model = frame(tick, direction)
    with patch('openpilot.starpilot.lateral.signal_turn.boottime_ns', return_value=now + OFFSET):
      selected = intent.select(sm, now, helper.desire, supported=True, model_stop=False)
    ready = intent.signal_model.observe(sm, model, model_ns=now, now_ns=now, now_boot_ns=now + OFFSET,
                                        valid=True, enabled=True, lane_change_state=helper.lane_change_state)
    helper.update(sm['carState'], True, 1., navigation_turn=ready)
    if tick == 0:
      assert helper.lane_change_state == log.LaneChangeState.preLaneChange
    if tick < 3:
      assert selected == log.Desire.none
    else:
      assert selected == (log.Desire.turnLeft if direction == -1 else log.Desire.turnRight)
      assert helper.lane_change_state == log.LaneChangeState.off
  sm['carState'].steeringPressed = True
  with patch('openpilot.starpilot.lateral.signal_turn.boottime_ns', return_value=now + OFFSET):
    assert intent.select(sm, now, helper.desire, supported=True, model_stop=False) == log.Desire.none
  helper.update(sm['carState'], True, 1., navigation_turn=ready)
  assert helper.lane_change_state == log.LaneChangeState.off


@pytest.mark.parametrize('direction', [-1, 1])
def test_ordinary_lane_changes_and_existing_maneuvers_are_not_reclassified(direction):
  evidence, helper = SignalTurnEvidence(), DesireHelper()
  for tick in range(5):
    def lane(sm, model, tick=tick):
      model.meta.desirePrediction = forecast(log.Desire.laneChangeLeft if direction == -1 else log.Desire.laneChangeRight)
      model.meta.desireState = forecast(log.Desire.turnLeft if direction == -1 else log.Desire.turnRight)[:8]
      sm['carState'].steeringPressed = tick > 0
      sm['carState'].steeringTorque = 1. if direction == -1 else -1.
    ready, sm, _ = observe(evidence, tick, direction, lane)
    assert not ready
    helper.update(sm['carState'], True, 1., navigation_turn=ready)
  assert helper.desire == (log.Desire.laneChangeLeft if direction == -1 else log.Desire.laneChangeRight)
  for tick in range(5, 10):
    assert not observe(evidence, tick, direction,
                       lambda sm, model: setattr(model.meta, 'laneChangeState', log.LaneChangeState.laneChangeStarting))[0]


@pytest.mark.parametrize('field,value', [('standstill', True), ('canValid', False), ('canTimeout', True),
  ('steerFaultTemporary', True), ('steerFaultPermanent', True), ('gearShifter', 'reverse'), ('rightBlinker', True),
  ('leftBlindspot', True), ('vEgo', 14.), ('vEgo', float('nan')), ('aEgo', 0.), ('aEgo', float('inf'))])
def test_vehicle_guards_withdraw_confirmation(field, value):
  owner = SignalTurnEvidence()
  for tick in range(3):
    ready, _, _ = observe(owner, tick)
  assert ready
  assert not observe(owner, 3, change=lambda sm, model: setattr(sm['carState'], field, value))[0]


@pytest.mark.parametrize('service', ['carState', 'carControl', 'deviceState', 'longitudinalPlan'])
@pytest.mark.parametrize('failure', ['stale', 'future', 'dead', 'invalid', 'receipt'])
def test_source_guards(service, failure):
  def change(sm, model):
    if failure == 'stale':
      sm.logMonoTime[service] = DRIVE - 2_000_000_000
    if failure == 'future':
      sm.logMonoTime[service] += 1
    if failure == 'dead':
      sm.alive[service] = False
    if failure == 'invalid':
      sm.valid[service] = False
    if failure == 'receipt':
      sm.recv_time[service] = (DRIVE - 2_000_000_000) / 1e9
  owner = SignalTurnEvidence()
  for tick in range(3):
    observe(owner, tick)
  assert not observe(owner, 3, change=change)[0]


def test_invalid_forecasts_stops_disabling_and_suspend_refuse_turn():
  changes = [lambda sm, m: setattr(m.action, 'shouldStop', True),
             lambda sm, m: setattr(sm['longitudinalPlan'], 'shouldStop', True),
             lambda sm, m: setattr(sm['carControl'], 'latActive', False),
             lambda sm, m: setattr(sm['deviceState'], 'started', False),
             lambda sm, m: setattr(m, 'timestampEof', 1),
             lambda sm, m: setattr(m.meta, 'desirePrediction', [0.] * 32),
             lambda sm, m: setattr(m.meta, 'desirePrediction', [float('nan')] * 32),
             lambda sm, m: setattr(m.meta, 'desirePrediction', forecast(log.Desire.turnRight)),
             lambda sm, m: setattr(m.meta, 'desirePrediction', forecast(log.Desire.turnLeft)[:8])]
  for change in changes:
    owner = SignalTurnEvidence()
    for tick in range(3):
      observe(owner, tick)
    assert not observe(owner, 3, change=change)[0]
  owner = SignalTurnEvidence()
  for tick in range(3):
    ready, sm, now = observe(owner, tick)
  assert ready
  assert not owner.current(sm, now, now_boot_ns=now + OFFSET + 1_000_000_000)
  assert not observe(owner, 3, clock_skew_ns=1_000_001)[0]
  assert not observe(owner, 4, enabled=False)[0]
  assert not observe(owner, 5, valid=False)[0]


def test_repeated_frames_cannot_confirm():
  owner = SignalTurnEvidence()
  for tick in range(3):
    assert not observe(owner, tick, change=lambda sm, model: sm.logMonoTime.__setitem__('modelV2', BASE))[0]


def test_forecast_exemption_retains_native_curvature_and_jerk_guard():
  smoother, previous = LaneChangeSmoother(), 0.
  for tick in range(200):
    state = log.LaneChangeState.laneChangeStarting if tick < 150 else log.LaneChangeState.off
    desired = .04 if tick < 100 else -.01
    factor = smoother.factor(active=True, lane_change_state=state, speed=11., minimum_speed=0., duration=5.777777777777778,
                             previous=previous, desired=desired, turn_assist=True, intersection_turn=tick == 0)
    assert factor == 1.
    output, _ = clip_curvature(11., previous, limit_rate(11., previous, desired, factor), 0.)
    assert output == clip_curvature(11., previous, desired, 0.)[0]
    previous = output


def test_recorded_turn_forecasts_and_lane_change_heads_remain_distinct():
  import json
  from pathlib import Path
  recorded = json.loads((Path(__file__).parent / 'fixtures/signal_turn_forecasts.json').read_text())
  for name, direction in (('left_forecast', -1), ('right_forecast', 1)):
    owner = SignalTurnEvidence()
    ready = False
    for row in recorded[name]:
      sm, _, model = frame(0, direction)
      now = BASE + row['dt_ns']
      sm.logMonoTime = dict.fromkeys(sm, now)
      sm.recv_time = dict.fromkeys(sm, now / 1e9)
      sm['carState'].vEgo, sm['carState'].aEgo = row['speed'], row['acceleration']
      sm['longitudinalPlan'].modelMonoTime = now
      model.timestampEof = now + OFFSET
      model.meta.desirePrediction = row['prediction']
      ready = owner.observe(sm, model, model_ns=now, now_ns=now, now_boot_ns=now + OFFSET, valid=True, enabled=True)
    assert ready
  for row in recorded['lane_change_negatives']:
    owner = SignalTurnEvidence()
    for tick in range(6):
      # Put the recorded lane-change forecast inside every other turn gate.
      ready, _, _ = observe(owner, tick, row['direction'],
                            lambda sm, model, prediction=row['prediction']: setattr(model.meta, 'desirePrediction', prediction))
      assert not ready


def test_forecast_never_replaces_opposite_near_curvature():
  smoother = LaneChangeSmoother()
  factor = smoother.factor(active=True, lane_change_state=log.LaneChangeState.preLaneChange, speed=9., minimum_speed=0.,
                           duration=5.777777777777778, previous=0., desired=.0015, turn_assist=True, intersection_turn=True)
  output, _ = clip_curvature(9., 0., limit_rate(9., 0., .0015, factor), 0.)
  assert output >= 0.


@pytest.mark.parametrize('speed, acceleration', [(4.6, 0.), (8.8, -.7), (.4, 1.)])
def test_low_speed_signal_needs_independent_matching_forecast(tmp_path, speed, acceleration):
  params = Params(str(tmp_path))
  params.put_bool(TURN_INITIATION_KEY, True, block=True)
  cp = structs.CarParams.new_message(carFingerprint='TOYOTA_PRIUS', brand='toyota', steerControlType='torque')
  cp.safetyConfigs = [structs.CarParams.SafetyConfig.new_message(safetyModel='toyota')]
  owner = TurnIntent(params, cp)
  owner.guidance.sample(BASE - 1)
  for tick in range(20):
    sm, now, model = frame(tick, -1 if tick < 6 else 1)
    sm['carState'].vEgo, sm['carState'].aEgo = speed, acceleration
    model.meta.desireState = list(model.meta.desirePrediction)[:8]
    if tick < 2 or 6 <= tick < 10 or tick == 13:
      model.meta.desirePrediction = forecast(log.Desire.turnLeft, .05)
    with patch('openpilot.starpilot.lateral.signal_turn.boottime_ns', return_value=now + OFFSET):
      selected = owner.select(sm, now, log.Desire.none, supported=True, model_stop=False)
    expected = {5: log.Desire.turnLeft, 13: log.Desire.turnRight}.get(tick, log.Desire.none)
    assert selected == expected
    owner.signal_model.observe(sm, model, model_ns=now, now_ns=now, now_boot_ns=now + OFFSET, valid=True, enabled=True)


def test_signal_waits_for_stop_then_fresh_departure_forecast(tmp_path):
  params = Params(str(tmp_path))
  params.put_bool(TURN_INITIATION_KEY, True, block=True)
  cp = structs.CarParams.new_message(carFingerprint='TOYOTA_PRIUS', brand='toyota', steerControlType='torque')
  cp.safetyConfigs = [structs.CarParams.SafetyConfig.new_message(safetyModel='toyota')]
  owner = TurnIntent(params, cp)
  owner.guidance.sample(BASE - 1)
  for tick in range(13):
    sm, now, model = frame(tick, 1)
    car, plan = sm['carState'], sm['longitudinalPlan']
    car.vEgo = 6.4 if tick < 8 else 0. if tick == 8 else .7
    car.standstill = tick == 8
    car.aEgo = -.8 if tick < 8 else 1.
    plan.speeds = [6.4, 1.6] if tick < 8 else [.7, 2.]
    if tick == 4:
      plan.speeds = []
    if tick == 5:
      plan.speeds = [float('nan')]
    plan.shouldStop = tick in (6, 8)
    with patch('openpilot.starpilot.lateral.signal_turn.boottime_ns', return_value=now + OFFSET):
      selected = owner.select(sm, now, log.Desire.none, supported=True, model_stop=False)
    assert selected == (log.Desire.turnRight if tick == 12 else log.Desire.none)
    owner.signal_model.observe(sm, model, model_ns=now, now_ns=now, now_boot_ns=now + OFFSET, valid=True, enabled=True)


# FM Pilot: on the Rivian R1 Gen 1 the signal alone hints a turn below 20 mph (signal_turn.py low_speed_confidence)
def rivian_evidence(gen2=False):
  from opendbc.car.rivian.tests.test_fm_angle_harness import car_params
  from openpilot.starpilot.lateral.signal_turn import low_speed_confidence
  return SignalTurnEvidence(low_speed_confidence(car_params(0, gen2=gen2)))


def hinted(evidence, probability, speed, direction=-1, **fields):
  for tick in range(4):
    def change(sm, model):
      sm['carState'].vEgo, sm['carState'].aEgo = speed, fields.get('accel', -1.)
      sm['carState'].leftBlindspot = sm['carState'].rightBlindspot = fields.get('blindspot', False)
      model.meta.desirePrediction = forecast(fields.get('desire', log.Desire.turnLeft if direction == -1 else log.Desire.turnRight), probability)
    override, sm, now = observe(evidence, tick, direction, change)
  return evidence.current(sm, now, now_boot_ns=now + OFFSET), override


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('speed, probability, hint', [(4., .15, True), (8.9, .15, True), (8.9, .05, True), (8.9, 0., True), (9., .15, False), (9., .65, True)])
def test_rivian_hint_needs_no_forecast_below_20_mph_only(speed, probability, hint, direction):
  assert hinted(rivian_evidence(), probability, speed, direction)[0] is hint
  assert hinted(SignalTurnEvidence(), probability, speed, direction)[0] is (probability >= .6)
  assert hinted(rivian_evidence(gen2=True), probability, speed, direction)[0] is (probability >= .6)


def test_rivian_hint_keeps_the_other_checks():
  assert not hinted(rivian_evidence(), .3, 6., blindspot=True)[0]
  assert not hinted(rivian_evidence(), .3, 6., desire=log.Desire.laneChangeLeft)[0]
  # it hints a turn, but only the full confidence takes a pending lane change away
  assert hinted(rivian_evidence(), .3, 6.) == (True, False)
  assert hinted(rivian_evidence(), .75, 6.) == (True, True)


def test_turn_intent_uses_it_for_the_rivian(tmp_path):
  from opendbc.car.rivian.tests.test_fm_angle_harness import car_params
  assert TurnIntent(Params(str(tmp_path)), car_params(0)).signal_model.low_speed_confidence == 0.
  assert TurnIntent().signal_model.low_speed_confidence == .6


@pytest.mark.parametrize('direction', [-1, 1])
def test_rivian_signal_picks_the_side_below_20_mph(direction):
  def run(evidence, own, other, speed):
    turn, opposite = (log.Desire.turnLeft, log.Desire.turnRight)[::direction * -1]
    for tick in range(4):
      def change(sm, model):
        sm['carState'].vEgo, sm['carState'].aEgo = speed, -1.
        prediction = [0.] * 32
        for offset in range(0, 32, 8):
          prediction[offset + int(turn)], prediction[offset + int(opposite)] = own, other
          prediction[offset] = 1. - own - other
        model.meta.desirePrediction = prediction
      override, sm, now = observe(evidence, tick, direction, change)
    return evidence.current(sm, now, now_boot_ns=now + OFFSET), override
  assert run(rivian_evidence(), .15, .7, 6.) == (True, False)
  assert run(rivian_evidence(), .65, .3, 6.) == (True, False)  # hints, but takes no lane change away
  assert run(rivian_evidence(), 0., .9, 6.) == (True, False)
  assert not run(rivian_evidence(), .65, .3, 9.5)[0]
  assert not run(rivian_evidence(gen2=True), .65, .3, 6.)[0]
  assert not run(SignalTurnEvidence(), .65, .3, 6.)[0]


def repeat_hints(tmp_path, monkeypatch, *, enabled=True, switch_at=None, seconds=7., gen2=False, angle=lambda t: 0., speed=5.):
  """Times of the hint's rising edges, and how many frames had it."""
  from opendbc.car.rivian.tests.test_fm_angle_harness import car_params
  params = Params(str(tmp_path))
  params.put_bool(TURN_INITIATION_KEY, True, block=True)
  params.put_bool('TurnHintRepeat', enabled, block=True)
  owner = TurnIntent(params, car_params(0, gen2=gen2))
  owner.guidance.sample(BASE - 1)
  monkeypatch.setattr(owner.signal_model, 'current', lambda sm, now: True)
  edges, frames, previous = [], 0, log.Desire.none
  for tick in range(int(seconds * 20)):
    if switch_at is not None and tick == round(switch_at * 20):
      params.put_bool('TurnHintRepeat', not enabled, block=True)
    sm, now, _ = frame(tick, -1)
    sm['carState'].vEgo, sm['carState'].aEgo, sm['carState'].steeringAngleDeg = speed, 0., angle(tick / 20)
    sm['longitudinalPlan'].speeds = [speed, speed]
    selected = owner.select(sm, now, log.Desire.none, supported=True, model_stop=False)
    if selected != log.Desire.none and previous == log.Desire.none:
      edges.append(tick / 20)
    frames += selected == log.Desire.turnLeft
    previous = selected
  return edges, frames


def test_hint_toggles_apply_from_the_next_signal(tmp_path):
  from opendbc.car.rivian.tests.test_fm_angle_harness import car_params
  params = Params(str(tmp_path))
  params.put_bool(TURN_INITIATION_KEY, True, block=True)
  owner = TurnIntent(params, car_params(0))
  assert (owner.signal_model.low_speed_confidence, owner.repeat_hint) == (0., False)  # the defaults
  def tick(n, direction):
    sm, now, _ = frame(n, direction)
    owner.select(sm, now, log.Desire.none, supported=True, model_stop=False)
    return owner.signal_model.low_speed_confidence, owner.repeat_hint
  assert tick(0, 0) == (0., False)
  params.put_bool('TurnHintOnSignal', False, block=True)
  params.put_bool('TurnHintRepeat', True, block=True)
  assert tick(40, -1) == (0., False)
  assert tick(80, 0) == (.6, True)
  other = TurnIntent(params, car_params(0, gen2=True))
  assert (other.signal_model.low_speed_confidence, other.repeat_hint) == (.6, False)


def test_hint_repeats_until_the_turn_starts(tmp_path, monkeypatch):
  assert repeat_hints(tmp_path, monkeypatch, enabled=False) == ([0.], 140)
  assert repeat_hints(tmp_path, monkeypatch, enabled=False, switch_at=2.) == ([0.], 140)  # not during a signal
  edges, frames = repeat_hints(tmp_path, monkeypatch)
  assert edges == pytest.approx([0., 3.05, 6.1], abs=.051) and frames == 138  # one frame without it before each repeat
  assert len(repeat_hints(tmp_path, monkeypatch, gen2=True)[0]) == 1
  assert len(repeat_hints(tmp_path, monkeypatch, speed=9.5)[0]) == 1
  assert len(repeat_hints(tmp_path, monkeypatch, angle=lambda t: 45.)[0]) == 1
  # turned about 50 deg, then straight again with the signal still on: no second turn
  assert len(repeat_hints(tmp_path, monkeypatch, angle=lambda t: 120. if .5 < t < 4.5 else 0.)[0]) == 1


@pytest.mark.parametrize('turned, expected', [(False, 1), (True, 0)])
def test_rivian_stop_never_holds_the_next_hint_off(tmp_path, turned, expected):
  """The Rivian doesn't steer at a standstill, and the stop request is still on when it moves off."""
  from opendbc.car.rivian.tests.test_fm_angle_harness import car_params
  params = Params(str(tmp_path))
  params.put_bool(TURN_INITIATION_KEY, True, block=True)
  owner = TurnIntent(params, car_params(0))
  owner.guidance.sample(BASE - 1)
  after = []
  previous = log.Desire.none
  for tick in range(300):
    sm, now, model = frame(tick, -1)
    t = tick / 20
    stopped = 6. <= t < 10.
    car, plan = sm['carState'], sm['longitudinalPlan']
    car.vEgo, car.aEgo, car.standstill = (0., 0., True) if stopped else (5., 0., False)
    car.steeringAngleDeg = 200. if turned and 1. < t < 5. else 0.
    sm['carControl'] = NS(latActive=not stopped)
    plan.shouldStop, plan.speeds = 5. <= t < 10.5, [car.vEgo, 5.]
    model.meta.desirePrediction = forecast(log.Desire.turnLeft, 0.)
    with patch('openpilot.starpilot.lateral.signal_turn.boottime_ns', return_value=now + OFFSET):
      selected = owner.select(sm, now, log.Desire.none, supported=True, model_stop=False)
    owner.signal_model.observe(sm, model, model_ns=now, now_ns=now, now_boot_ns=now + OFFSET, valid=True, enabled=True)
    if t >= 6. and selected != log.Desire.none and previous == log.Desire.none:
      after.append(t)
    assert not (stopped and selected != log.Desire.none)
    previous = selected
  assert len(after) == expected
  assert not after or 10.5 <= after[0] < 11.
