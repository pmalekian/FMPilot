"""FM_FinishTurn: the ledger on a made-up truck, and through controlsd."""
import math

import numpy as np
import pytest

from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.fm_tests.controls_bench import ControlsBench
from openpilot.sunnypilot.fm_tests.test_closed_loop import own_params  # noqa: F401
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn import finish_turn as ft
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.finish_turn import FinishState, FinishTurn


class Turn:
  """A truck that turns with what it is asked, 0.15 s late. The model asks `request` and plans 90 deg in all, until with `forget` deg turned
  it only plans `left` more. side: +1 right. Everything logged here is positive into the turn."""
  def __init__(self, side=1, v=2.5, request=0.035, forget=12.0, left=29.0, seconds=10.0, total=90.0, swing=0.0, change=None):
    self.f, self.log = FinishTurn(), []
    k, heading, lowest, out = 0.0, 0.0, 0.0, swing > 0.0
    for i in range(round(seconds / DT_CTRL)):
      x = {'request': request, 'v': v, 'torque': 0.0, 'brake': False, 'planned': None, 'frame': i // 5, 'direction': float(side)}
      out = out and heading > -swing  # first the other way
      if out:
        x['request'] = -0.05
      turned = heading - lowest
      planned = total - heading if turned < forget else left
      x.update(change(i * DT_CTRL, turned, self.f) if change else {})
      planned = planned if x['planned'] is None else x['planned']
      self.f.watch(x['direction'], x['v'], side * k, None if planned == 'none' else side * planned, x['frame'])
      added = side * self.f.update(side * x['request'], x['v'], side * x['torque'], x['brake'])
      k += (x['request'] + added - k) * DT_CTRL / (0.15 + DT_CTRL)
      heading += math.degrees(x['v'] * k) * DT_CTRL
      lowest = min(lowest, heading)
      self.log.append((i * DT_CTRL, added, x['request'] + added, turned, self.f.holding, self.f.floor))
    self.t, self.added, self.sent, self.turned, self.holding, self.floor = np.array(self.log, float).T


@pytest.mark.parametrize('side', [-1, 1])
def test_a_forgotten_turn_is_finished(side):
  r = Turn(side)
  start = int(np.argmax(r.added > 0))
  assert not r.added[:start].any() and 11.5 < r.turned[start] < 14  # from two model frames after the plan drops
  assert r.sent.max() == pytest.approx(0.095, abs=1e-3) and 2.5 ** 2 * r.sent.max() < 2.5
  assert np.diff(r.sent).max() <= ft.RISE * DT_CTRL + 1e-9 and -np.diff(r.sent).min() <= ft.FALL * DT_CTRL + 1e-9  # no steps
  assert r.turned[np.flatnonzero(r.added > 1e-3)[-1]] > 50 and not r.holding[-1] and r.added[-1] == 0.0  # ends by itself
  plain = Turn(side, change=lambda t, turned, f: {'brake': True})
  assert not plain.added.any() and r.turned[500] > plain.turned[500] + 15


@pytest.mark.parametrize('side', [-1, 1])
def test_a_good_turn_is_left_alone(side):
  r = Turn(side, forget=999, request=0.08, seconds=7.8)
  assert not r.added.any() and r.turned.max() > 85 and r.f.total == pytest.approx(90, abs=1)


@pytest.mark.parametrize('case', [{'total': 60.0}, {'v': 7.5, 'request': 0.02}, {'forget': 25.0}, {'left': 65.0}, {'forget': 1.0, 'left': 89.0},
                                  {'change': lambda t, turned, f: {'direction': 0.0}}, {'change': lambda t, turned, f: {'planned': 'none'}},
                                  {'change': lambda t, turned, f: {'planned': float('nan')}}, {'change': lambda t, turned, f: {'frame': 0}},
                                  {'change': lambda t, turned, f: {'request': -0.01} if turned > 11 else {}}],
                         ids=['a bend', 'fast', 'late', 'not broken', 'still planned', 'no signal', 'no plan', 'nan', 'frozen model', 'steers away'])
def test_stays_out(case):
  r = Turn(**case)
  assert not r.added.any() and np.isfinite(r.sent).all()


def after(seconds, what):
  """`what` from so many seconds after it started to add."""
  since = []
  def change(t, turned, f):
    if f.floor > 0.0 and not since:
      since.append(t)
    return what if since and t >= since[0] + seconds else {}
  return change


@pytest.mark.parametrize('what,most', [({'torque': 1.2}, 0.45), ({'brake': True}, 0.3), ({'request': -0.01}, 0.3), ({'direction': 0.0}, 0.3),
                                       ({'frame': 10 ** 6}, 0.5), ({'planned': 'none'}, 0.3)],
                         ids=['push', 'brake', 'model steers away', 'signal off', 'model stuck', 'plan gone'])
def test_ends_quickly_and_without_a_step(what, most):
  r = Turn(change=after(0.9, what))
  start = int(np.argmax(r.added > 0)) + 90
  end = int(np.flatnonzero(r.floor > 0)[-1])
  assert r.floor[start - 2] > 0.07 and (end - start) * DT_CTRL < most + 0.05
  assert -np.diff(r.floor).min() <= ft.LET_GO * DT_CTRL + 1e-9 and not r.added[end + 1:].any()


def test_a_push_counts_until_the_next_signal():
  def change(t, turned, f):
    return {'torque': 1.2} if 2.0 < t < 2.3 and turned > 0 else {}  # before the plan drops, turned about 8 deg
  assert not Turn(change=change).added.any()
  assert Turn(change=lambda t, turned, f: {'torque': -1.2}).added.max() > 0.05  # a push into the turn isn't one against it


def test_the_model_comes_back():
  r = Turn(change=lambda t, turned, f: {'planned': 90.0 - turned} if turned > 30 else {})
  assert r.added.max() > 0.04 and r.turned[np.flatnonzero(r.added > 1e-3)[-1]] < 50


def test_a_swing_out_counts_from_its_end():
  r = Turn(swing=8.0)
  start = int(np.argmax(r.added > 0))
  assert r.f.lowest < -7 and 11.5 < r.turned[start] < 15


def test_on_its_own_it_gives_up():
  r = Turn(v=1.0, seconds=14)  # walking pace: 3.5 s
  assert np.ptp(r.t[r.holding > 0]) == pytest.approx(ft.MAX_TIME, abs=0.1) and r.f.over and r.added[-1] == 0.0


# --- through controlsd
def drive(side, settings, collapse=False, seconds=6.0):
  """collapse: a turn from a stop where the request falls while the plan stays. Else the plan is forgotten. -> what the truck is asked, log fields"""
  bench = ControlsBench(settings={'FM_TurnMode': 2, 'FM_TurnDesire': 1, **settings})
  v, k, turned, out, logs = 2.5, 0.0, 0.0, [], []
  t = [0.01 * i * i for i in range(33)]
  for i in range(round(seconds * 100)):
    bend = float(np.interp(turned, [0, 3, 8], [0.08, 0.08, 0.02])) if collapse else 0.035
    plan = 0.09 if collapse else 0.0
    model = log.ModelDataV2.new_message(frameId=i // 5)
    model.action.desiredCurvature = side * bend
    model.orientation.z = [side * math.radians(90 - turned if collapse or turned < 12 else 29)] * 33
    model.orientationRate.t, model.orientationRate.z, model.velocity.x = t, [side * plan * v] * 33, [v] * 33
    sp = custom.ModelDataV2SP.new_message(fmTurnDirection='turnRight' if side > 0 else 'turnLeft')
    cc, _ = bench.step(v=v, angle=-math.degrees(side * k * 3.08 * 15.2), left=side < 0, right=side > 0, model=model, model_sp=sp)
    asked = side * cc.actuators.curvature
    k += (asked - k) * 0.06
    turned += math.degrees(v * k) * 0.01
    out.append(asked)
    logs.append(bench.logged())
  return np.array(out), logs


@pytest.mark.parametrize('side', [-1, 1])
def test_controlsd_steers_to_the_right_only(side):
  (off, off_log), (on, on_log) = drive(side, {}), drive(side, {'FM_FinishTurn': True})
  states = lambda logs: {x.fmFinishTurn for x in logs}  # noqa: E731
  assert off.max() == pytest.approx(0.035, abs=2e-3) and FinishState.WOULD in states(off_log) and FinishState.STEERING not in states(off_log)
  assert max(side * x.fmFinishTurnCurvature for x in off_log) > 0.02  # what it would have added
  if side > 0:
    assert on.max() > 0.07 and FinishState.STEERING in states(on_log) and max(x.fmTurnTurned for x in on_log) > 40
  else:
    assert np.array_equal(on, off) and FinishState.STEERING not in states(on_log)
  assert on_log[-1].fmTurnTotal == pytest.approx(90, abs=1)


@pytest.mark.parametrize('side', [-1, 1])
def test_follow_path_goes_on_when_the_request_collapses_at_the_start(side):
  """58--0: the request falls from 80 to 19e-3 within a second of pulling away, the plan doesn't."""
  (off, _), (on, _) = drive(side, {}, collapse=True, seconds=2.4), drive(side, {'FM_FinishTurn': True}, collapse=True, seconds=2.4)
  assert off[-50:].max() < 0.04
  assert on[-50:].min() > 0.06 if side > 0 else np.array_equal(on, off)


def test_other_turn_modes_are_untouched():
  for mode in (0, 1):
    (off, logs), (on, _) = drive(1, {'FM_TurnMode': mode}, seconds=3.0), drive(1, {'FM_TurnMode': mode, 'FM_FinishTurn': True}, seconds=3.0)
    assert np.array_equal(off, on) and not any(x.fmFinishTurn for x in logs)
