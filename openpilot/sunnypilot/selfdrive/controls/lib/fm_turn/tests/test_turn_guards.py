"""When no turn hint may go out, one guard at a time, and the lane-change rule in DesireHelper. The cases of StarPilot's
test_signal_turn.py, test_signal_guidance.py and test_signal_stop_release.py that apply to the Rivian (PLAN 6.2)."""
import math
import time
from types import SimpleNamespace as NS

import pytest

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.turn_intent import TurnIntent
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.tests import scenario as S
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.tests.test_sp_turn_parity import car_params
import itertools

FRAME_NS = 50_000_000
Desire = log.Desire


@pytest.fixture(autouse=True)
def own_params():
  with OpenpilotPrefix():
    yield


class Drive:
  """5 m/s, left signal, a clear turn forecast, a second without a signal first. change(sm, model) edits every frame
  after `settle` signalled ones."""
  def __init__(self, monkeypatch, *, settings=(), v=5.0, left=True, accel=0.0, turn_prob=0.8, CP=None):
    params = Params()
    for key, value in {'FM_TurnDesire': 2, 'FM_RepeatDesires': 0, 'FM_TurnHintOnSignal': True, **dict(settings)}.items():
      params.put(key, value, block=True)
    self.monkeypatch, self.v, self.left, self.accel, self.turn_prob = monkeypatch, v, left, accel, turn_prob
    self.intent, self.k = TurnIntent(lambda key: params.get(key, return_default=True), CP or car_params()), 0
    self.sent = []
    for _ in range(20):
      self.step(signal=False)
    self.sent.clear()

  def step(self, change=None, *, signal=True, current=Desire.none, supported=True, model_stop=False, observe=None):
    self.k += 1
    now = S.START_NS + self.k * FRAME_NS
    self.monkeypatch.setattr(time, 'monotonic_ns', lambda: now)
    self.monkeypatch.setattr(time, 'clock_gettime_ns', lambda _: now + S.BOOT_OFFSET_NS)
    cs = car.CarState.new_message(vEgo=self.v, vEgoRaw=self.v, aEgo=self.accel, canValid=True, gearShifter='drive',
                                  leftBlinker=signal and self.left, rightBlinker=signal and not self.left)
    row = [0.0] * 8
    row[S.TURN_LEFT if self.left else S.TURN_RIGHT], row[0] = self.turn_prob, 1 - self.turn_prob
    model = NS(timestampEof=now + S.BOOT_OFFSET_NS, frameId=self.k, action=NS(shouldStop=False),
               meta=NS(desirePrediction=row * 4, laneChangeState=log.LaneChangeState.off))
    sm = S.SubMaster()
    for service, message in (('carState', cs), ('carControl', NS(latActive=True)), ('deviceState', NS(started=True, startedMonoTime=S.DRIVE_NS)),
                             ('longitudinalPlan', NS(shouldStop=False, speeds=[self.v], modelMonoTime=now)), ('modelV2', model)):
      sm.put(service, message, now)
    if change is not None:
      change(sm, model)
    desire = self.intent.select(sm, now, current, supported=supported, model_stop=model_stop)
    evidence = self.intent.observe(sm, model, **{'model_ns': now, 'now_ns': now, 'now_boot_ns': now + S.BOOT_OFFSET_NS, 'valid': True, 'supported': supported,
                                                        'lane_change_state': log.LaneChangeState.off, **(observe or {})})
    self.sent.append(int(desire))
    return desire, evidence

  def run(self, frames, change=None, **kw):
    for _ in range(frames):
      self.step(change, **kw)
    return self.sent


@pytest.mark.parametrize('left', [True, False])
def test_hint_goes_out_once_after_100_ms(monkeypatch, left):
  sent = Drive(monkeypatch, left=left).run(100)
  want = S.TURN_LEFT if left else S.TURN_RIGHT
  assert set(sent) == {0, want}
  assert 2 <= sent.index(want) <= 4
  assert sum(a == 0 and b == want for a, b in itertools.pairwise(sent)) == 1


CAR = [('canValid', False), ('canTimeout', True), ('gearShifter', 'reverse'), ('gearShifter', 'park'), ('standstill', True), ('vEgo', 0.0), ('vEgo', 0.09),
       ('vEgo', math.nan), ('vEgo', 14.0), ('leftBlindspot', True), ('rightBlinker', True), ('steerFaultTemporary', True), ('steerFaultPermanent', True),
       ('aEgo', math.nan)]


@pytest.mark.parametrize('field,value', CAR, ids=lambda x: str(x))
def test_car_guards(monkeypatch, field, value):
  assert not any(Drive(monkeypatch).run(60, lambda sm, model: setattr(sm['carState'], field, value)))


def test_blind_spot_on_the_other_side_does_not_matter(monkeypatch):
  assert any(Drive(monkeypatch).run(20, lambda sm, model: setattr(sm['carState'], 'rightBlindspot', True)))


@pytest.mark.parametrize('failure', ['stale', 'future', 'dead', 'invalid', 'receipt'])
@pytest.mark.parametrize('service', ['carState', 'carControl', 'deviceState', 'longitudinalPlan'])
def test_source_guards(monkeypatch, service, failure):
  def change(sm, model):
    if failure == 'stale':
      sm.logMonoTime[service] -= 3_000_000_000
    elif failure == 'future':
      sm.logMonoTime[service] += 1
    elif failure == 'receipt':
      sm.recv_time[service] -= 3.0
    else:
      (sm.alive if failure == 'dead' else sm.valid)[service] = False
  assert not any(Drive(monkeypatch).run(60, change))


MODEL = {'plan_stops': lambda sm, m: setattr(sm['longitudinalPlan'], 'shouldStop', True), 'model_stops': lambda sm, m: setattr(m.action, 'shouldStop', True),
         'lateral_off': lambda sm, m: setattr(sm['carControl'], 'latActive', False), 'not_started': lambda sm, m: setattr(sm['deviceState'], 'started', False),
         'old_frame': lambda sm, m: setattr(m, 'timestampEof', 1), 'plan_slows_to_a_crawl': lambda sm, m: setattr(sm['longitudinalPlan'], 'speeds', [5.0, 0.5]),
         'no_plan': lambda sm, m: setattr(sm['longitudinalPlan'], 'speeds', []), 'short_forecast': lambda sm, m: setattr(m.meta, 'desirePrediction', [1.0] * 8),
         'nan_forecast': lambda sm, m: setattr(m.meta, 'desirePrediction', [math.nan] * 32),
         'lane_change_forecast': lambda sm, m: setattr(m.meta, 'desirePrediction', [0.7, 0, 0, 0.3, 0, 0, 0, 0] * 4)}


@pytest.mark.parametrize('case', MODEL)
def test_model_and_plan_guards(monkeypatch, case):
  assert not any(Drive(monkeypatch).run(60, MODEL[case]))


def test_never_replaces_a_desire_that_is_already_set(monkeypatch):
  drive = Drive(monkeypatch)
  for current in (Desire.laneChangeLeft, Desire.laneChangeRight, Desire.turnRight):
    assert {drive.step(current=current)[0] for _ in range(20)} == {current}


def test_not_without_a_desire_input_or_with_the_setting_off(monkeypatch):
  assert not any(Drive(monkeypatch).run(60, supported=False))
  assert not any(Drive(monkeypatch, settings={'FM_TurnDesire': 0}).run(60))


def test_driver_pressing_only_holds_it_off_above_20_mph(monkeypatch):
  press = lambda sm, model: setattr(sm['carState'], 'steeringPressed', True)  # noqa: E731
  assert any(Drive(monkeypatch, v=8.0).run(40, press))
  assert any(Drive(monkeypatch, v=11.0, accel=-1.0).run(40))
  assert not any(Drive(monkeypatch, v=11.0, accel=-1.0).run(40, press))


def test_above_20_mph_needs_braking_and_a_strong_forecast(monkeypatch):
  assert not any(Drive(monkeypatch, v=11.0, accel=-0.3).run(40))
  assert not any(Drive(monkeypatch, v=11.0, accel=-1.0, turn_prob=0.55).run(40))
  assert any(Drive(monkeypatch, v=11.0, accel=-1.0, turn_prob=0.65).run(40))


def test_stop_holds_the_hint_until_the_stop_is_done_or_the_signal_ends(monkeypatch):
  drive = Drive(monkeypatch)
  drive.run(3, model_stop=True)
  assert not any(drive.run(60))  # latched, though the request cleared
  drive.run(5, lambda sm, m: setattr(sm['carState'], 'standstill', True))
  drive.sent.clear()
  assert any(drive.run(20))
  other = Drive(monkeypatch)
  other.run(3, model_stop=True)
  other.run(5, signal=False)
  other.sent.clear()
  assert any(other.run(20))


def test_repeat_every_three_seconds_until_the_turn_starts(monkeypatch):
  rises = lambda sent: [i for i, (a, b) in enumerate(itertools.pairwise(sent)) if not a and b]  # noqa: E731
  assert len(rises(Drive(monkeypatch).run(300))) == 1
  drive = Drive(monkeypatch, settings={'FM_RepeatDesires': 1})
  at = rises(drive.run(300))
  assert len(at) >= 4 and all(60 <= b - a <= 62 for a, b in itertools.pairwise(at))
  drive.run(1, lambda sm, m: setattr(sm['carState'], 'steeringAngleDeg', 151.0))  # latched for the rest of the signal
  drive.sent.clear()
  assert not rises([S.TURN_LEFT, *drive.run(150)])


@pytest.mark.parametrize('left', [True, False])
def test_turn_evidence_cancels_and_blocks_a_pending_lane_change(left):
  """StarPilot desire_helper.py 63-68 (review M8). Stage 2: DesireHelper.update(..., turn_wins=)."""
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
  State = log.LaneChangeState
  cs = car.CarState.new_message(vEgo=12.0, leftBlinker=left, rightBlinker=not left)
  cancelled = DesireHelper()
  cancelled.update(cs, True, 0.0)
  assert cancelled.lane_change_state == State.preLaneChange
  cancelled.update(cs, True, 0.0, turn_wins=True)
  assert cancelled.lane_change_state == State.off and cancelled.lane_change_direction == log.LaneChangeDirection.none
  blocked = DesireHelper()
  for _ in range(5):
    blocked.update(cs, True, 0.0, turn_wins=True)
    assert blocked.lane_change_state == State.off
  started = DesireHelper()
  started.update(cs, True, 0.0)
  cs.steeringPressed, cs.steeringTorque = True, 1.5 if left else -1.5
  started.update(cs, True, 0.0)
  assert started.lane_change_state == State.laneChangeStarting
  started.update(cs, True, 1.0, turn_wins=True)
  assert started.lane_change_state == State.laneChangeStarting  # one that runs is left alone


def test_only_the_chosen_source_acts():
  """On a Rivian FM_TurnDesire stands in for AdventurePilot's own setting, which is not read."""
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
  params, cs = Params(), car.CarState.new_message(vEgo=5.0, leftBlinker=True)
  params.put_bool('LaneTurnDesire', True, block=True)
  for source, wanted in ((0, Desire.none), (1, Desire.turnLeft), (2, Desire.none)):
    params.put('FM_TurnDesire', source, block=True)
    helper, intent = DesireHelper(), TurnIntent(lambda key: params.get(key, return_default=True), car_params())
    helper.update(cs, True, 0.0, lane_turn=intent.lane_turn_rule)
    assert helper.desire == wanted, source
