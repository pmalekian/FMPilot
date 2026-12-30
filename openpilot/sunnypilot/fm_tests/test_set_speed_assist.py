"""Set Speed Assist (FM_SetSpeedAssist, from EVPilot) and its engage grace (FM_SetSpeedAssistEngageGrace): the class against EVPilot's
own, then through the real planner. Off is test_stock_equivalence.py."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.sunnypilot.fm_tests import long_forks, planner_bench
from openpilot.sunnypilot.fm_tests.planner_bench import DT, PlannerBench
from openpilot.sunnypilot.fm_tests.test_closed_loop import own_params  # noqa: F401
from openpilot.sunnypilot.selfdrive.controls.lib.set_speed_assist import SetSpeedAssist

MPH = 0.44704
# written out for every run: the runs of a test share one store
ON, NO_GRACE, WITHOUT = ({'FM_SetSpeedAssist': a, 'FM_SetSpeedAssistEngageGrace': b, 'ModelSpeedBoost': 0}
                         for a, b in ((True, True), (True, False), (False, True)))
OFF, WAITING, BOOSTING, GRACE = range(4)


def assist(grace=True):
  a = SetSpeedAssist()
  a.enabled, a.engage_grace = True, grace
  return a


def sm(v=20.0, a_ego=0.0, enabled=True, personality=0, stop=False, lat=0.0):
  return {'carState': NS(vEgo=v, aEgo=a_ego), 'selfdriveState': NS(enabled=enabled, personality=NS(raw=personality)),
          'modelV2': NS(action=NS(shouldStop=stop, desiredCurvature=lat / max(v, 0.1) ** 2))}


# --- against EVPilot ------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize('seed', long_forks.SEEDS)
def test_same_as_evpilot(seed):
  a, want = assist(), long_forks.recorded()[f'assist/{seed}']
  states, got = [], []
  for x in long_forks.assist_inputs(seed):
    got.append(a.update(*x))
    states.append(a.state)
  np.testing.assert_allclose(got, want, atol=1e-12)
  assert {WAITING, BOOSTING, GRACE} == set(states)  # on all the time


def test_first_difference_the_floor_of_the_grace():
  """EVPilot rides through braking down to 0.5 below the lower of truck and model. Here it is the truck's: a model that already brakes
  0.5 harder than the truck gets its braking at once."""
  a = assist()
  a.update(sm(enabled=False, a_ego=-0.2), -1.5, 1.0)
  assert a.update(sm(a_ego=-0.2), -1.5, 1.0) == -1.5 and not a.in_grace
  a = assist()
  a.update(sm(enabled=False, a_ego=-0.2), -0.69, 1.0)
  assert a.update(sm(a_ego=-0.2), -0.69, 1.0) > -0.2 and a.in_grace
  assert a.update(sm(a_ego=-0.2), -0.71, 1.0) == -0.71  # past the floor: over, and not back
  assert a.update(sm(a_ego=-0.2), -0.6, 1.0) == -0.6


def test_second_difference_a_pause_is_not_an_engagement():
  a = assist()
  for _ in range(100):
    a.update(sm(), 0.1, 1.0)
  a.pause(engaged=True)
  assert a.boost == 0 and a.update(sm(a_ego=-0.3), -0.7, 1.0) == -0.7 and not a.in_grace


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), float('-inf')])
@pytest.mark.parametrize('where', ['model', 'cruise', 'accel', 'boosted', 'curvature'])
def test_a_bad_value_is_gone_the_next_frame(where, bad):
  a = assist()
  for _ in range(100):
    a.update(sm(), 0.1, 1.0)
  assert a.boost > 0.5
  x = {'model': 0.1, 'cruise': 1.0, 'accel': 0.0, 'boosted': 0.0, 'curvature': 0.0, where: bad}
  out = a.update(sm(a_ego=x['accel'], lat=x['curvature']), x['model'], x['cruise'], 0.0, x['boosted'])
  assert out == x['model'] or not np.isfinite(x['model'])
  assert a.update(sm(), 0.1, 1.0) == pytest.approx(0.1 + 0.5 * DT) and not a.in_grace


# --- through the planner --------------------------------------------------------------------------------------------------
def steady(settings, frames=160, *, speed=20.0, after=0, **x):
  """Speed control on from the start, a free road, the speed held where it is: the last request."""
  b = PlannerBench(settings, speed=speed)
  for _ in range(frames):
    b.v, b.a = speed, 0.0
    b.step(**{'set_speed': 35.0, **x})
  return b


@pytest.mark.parametrize('personality,cap', [(0, 0.7), (1, 0.5), (2, 0.3)])
def test_cap_by_personality(personality, cap):
  """comma's own boost counts toward it."""
  b = steady(ON, model=0.1, personality=personality)
  assert b.trace()['a_target'][-1] == pytest.approx(0.1 + cap, abs=0.01)
  assert steady(WITHOUT, model=0.1, personality=personality).trace()['a_target'][-1] < 0.1 + cap - 0.1


@pytest.mark.parametrize('mph,works', [(4.0, False), (4.9, False), (5.2, True), (45.0, True)])
def test_above_5_mph(mph, works):
  on, off = (steady(s, model=0.05, speed=mph * MPH, personality=2).trace()['a_target'][-1] for s in (ON, WITHOUT))
  assert (on > off + 0.1) == works and (works or on == off)


@pytest.mark.parametrize('model,share', [(-0.1, 1.0), (-0.2, 0.75), (-0.3, 0.5), (-0.49, 0.025), (-0.5, 0.0), (-0.8, 0.0)])
def test_fades_as_the_model_slows(model, share):
  assert steady(ON, model=model, personality=0).planner.set_speed_assist.boost == pytest.approx(0.7 * share, abs=0.31 if share else 1e-9)
  a = assist()
  for _ in range(200):
    out = a.update(sm(), model, 2.0)
  assert out == pytest.approx(model + 0.7 * share, abs=1e-6)


@pytest.mark.parametrize('lat,share', [(0.5, 1.0), (0.75, 0.5), (1.0, 0.0), (1.5, 0.0)])
def test_fades_in_a_turn(lat, share):
  a = assist()
  for _ in range(200):
    out = a.update(sm(lat=lat), 0.1, 2.0)
  assert out == pytest.approx(0.1 + 0.7 * share, abs=1e-6)
  assert (steady(ON, model=0.1, curvature=lat / 400).planner.set_speed_assist.boost > 0) == (share > 0)


@pytest.mark.parametrize('name', planner_bench.DRIVES)
def test_never_above_cruise_or_the_lead(name, monkeypatch):
  """Whatever the assist adds, the request stays at the lowest of cruise, lead and the model's own."""
  leads, real = [], lp.get_accel_from_plan

  def watch(*a, **kw):
    leads.append(real(*a, **kw))
    return leads[-1]
  monkeypatch.setattr(lp, 'get_accel_from_plan', watch)
  b = planner_bench.drive(name, ON)
  x = b.trace()
  assert len(leads) == len(x['v']) and (x['a_target'] <= np.maximum(x['a_cruise'], -3.5) + 1e-6).all()
  assert (x['a_target'] <= np.clip(leads, -3.5, 2.0) + 1e-6).all()
  assert not np.array_equal(x['a_target'], planner_bench.drive(name, WITHOUT).trace()['a_target'])


def test_nothing_with_steering_only():
  def script(i, v, a):
    return {'enabled': False, 'lateral_only': True, 'manual': 0.2 * np.sin(i / 40), 'model': 0.1}
  on, off = (PlannerBench(s, speed=15.0).run(300, script) for s in (ON, WITHOUT))
  assert np.array_equal(np.array(on.log), np.array(off.log)) and on.planner.set_speed_assist.boost == 0


# --- the engage grace -----------------------------------------------------------------------------------------------------
def engage(settings, *, set_speed=None, frames=60, model=-0.7, truck_accel=-0.3, gas=False):
  """Slowing at -0.3 with the model at -0.7, then speed control on for 3 s."""
  b = PlannerBench(settings, speed=20.0, accel=truck_accel)
  b.run(40, enabled=False, manual=truck_accel, model=model)
  start = b.v
  b.run(frames, set_speed=start if set_speed is None else set_speed, model=model, gas=gas, manual=truck_accel)
  return b, b.log[-frames:]


@pytest.mark.parametrize('set_speed,mph', [(None, 4.6), (38.0, 10.7)])
def test_what_the_grace_costs_in_speed(set_speed, mph):
  """The survey's example: 4.6 mph faster than the model alone after 3 s with the set speed where
  the truck is, 10.7 mph with it well above."""
  asked = {}
  for name, chosen in (('on', ON), ('off', WITHOUT), ('no grace', NO_GRACE)):
    b, rows = engage(chosen, set_speed=set_speed)
    asked[name] = np.array(rows)[:, 0], b
  faster = (asked['on'][1].v - asked['off'][1].v) / MPH
  assert faster == pytest.approx(mph, rel=0.1)
  assert np.array_equal(asked['no grace'][0], asked['off'][0])  # exactly nothing without it


def test_the_grace_ends():
  b, _ = engage(ON, frames=59)
  assert b.planner.set_speed_assist.in_grace
  b.run(3, model=-0.7, set_speed=20.0)
  assert not b.planner.set_speed_assist.in_grace and b.trace()['a_target'][-1] == pytest.approx(-0.7, abs=1e-6)
  for harder in ({'model': -0.9}, {'stop': True, 'model': -0.7}):
    b, _ = engage(ON, frames=20)
    b.run(1, **{'set_speed': 20.0, **harder})
    assert not b.planner.set_speed_assist.in_grace


def no_grace_after(settings, between, **last):
  b = PlannerBench(settings, speed=20.0, accel=0.0)
  b.run(200, model=0.1)  # engaged long ago
  between(b)
  seen = []
  for _ in range(80):
    b.step(model=-0.7, **last)
    seen.append(b.planner.set_speed_assist.in_grace)
    assert b.log[-1][0] <= -0.7 + 1e-6 or b.planner.model_switch_blending or not b.planner.model_controls_speed or len(seen) < 4
  assert not any(seen)


def test_no_new_grace_after_a_gas_override():
  no_grace_after(ON, lambda b: b.run(40, model=-0.7, gas=True, manual=0.5))


def test_no_new_grace_after_the_setting_was_switched():
  def between(b):
    b.params.put_bool('FM_SetSpeedAssist', True, block=True)
    b.run(40, model=0.1)
  no_grace_after(WITHOUT, between)


def test_no_new_grace_after_legacy_speed_control():
  def between(b):
    b.params.put_bool('LegacySpeedControl', True, block=True)
    b.run(60, model=0.1)
    assert not b.planner.model_controls_speed and b.planner.set_speed_assist.boost == 0
    b.params.put_bool('LegacySpeedControl', False, block=True)
    b.run(30, model=0.1)
  no_grace_after(ON, between)


def test_engaging_with_the_gas_pressed_gives_none():
  b, _ = engage(ON, frames=30, gas=True)
  b.run(60, model=-0.7, set_speed=20.0)
  assert not any(row[0] > -0.69 for row in b.log[-55:]) and not b.planner.set_speed_assist.in_grace


# --- the rest of the planner ------------------------------------------------------------------------------------------------
def test_model_speed_boost_waits():
  """On together, only the assist runs; Model Speed Boost starts fresh once it is off."""
  boost = {'ModelSpeedBoost': 10, 'ModelSpeedBoostMinSpeed': 0, 'ModelSpeedBoostMaxSpeed': 90}
  both, alone, neither = (planner_bench.drive('free_road', s) for s in ({**ON, **boost}, ON, {**WITHOUT, **boost}))
  assert np.array_equal(np.array(both.log), np.array(alone.log)) and not np.array_equal(np.array(both.log), np.array(neither.log))


def test_switching_off_ramps_down():
  b = steady(ON, model=0.1, personality=0)
  b.params.put_bool('FM_SetSpeedAssist', False, block=True)
  asked = []
  for _ in range(60):
    b.v, b.a = 20.0, 0.0
    b.step(model=0.1, personality=0, set_speed=35.0)
    asked.append(b.log[-1][0])
  assert np.diff(asked).min() >= -1.5 * DT - 1e-6 and b.planner.set_speed_assist.state == OFF and not b.planner.set_speed_assist.in_use


def test_a_nan_from_the_model():
  b = steady(ON, model=0.1)
  b.step(model=float('nan'), set_speed=35.0)
  b.v, b.a = 20.0, 0.0
  b.step(model=0.1, set_speed=35.0)
  assert np.isfinite(b.log[-1][0]) and np.isfinite(b.planner.set_speed_assist.boost)
  b.run(40, model=0.1, set_speed=35.0)
  assert b.trace()['a_target'][-1] > 0.4


def test_logged():
  b, seen = PlannerBench(ON, speed=20.0), []

  def run(frames, **x):
    for _ in range(frames):
      b.step(**x)
      sp = b.sent['longitudinalPlanSP'].longitudinalPlanSP
      seen.append((sp.fmSetSpeedAssistState, sp.fmSetSpeedAssist))
      assert sp.fmSetSpeedAssist == pytest.approx(b.planner.set_speed_assist.boost, abs=1e-6)
  run(20, enabled=False)
  run(20, model=-0.4, set_speed=30.0)
  run(80, model=0.1, set_speed=30.0)
  run(20, model=-1.0, set_speed=30.0)
  states = [s for s, _ in seen]
  assert states[5] == WAITING and GRACE in states[20:40] and states[90] == BOOSTING and states[-1] == WAITING
  assert all((added > 0) == (state in (BOOSTING, GRACE)) for state, added in seen)
  b = PlannerBench(WITHOUT, speed=20.0).run(60, model=0.1)
  sp = b.sent['longitudinalPlanSP'].longitudinalPlanSP
  assert (sp.fmSetSpeedAssistState, sp.fmSetSpeedAssist) == (OFF, 0)


def test_settings_are_live_within_a_second():
  b = PlannerBench(WITHOUT, speed=20.0).run(100, model=0.1, set_speed=35.0)
  b.params.put_bool('FM_SetSpeedAssist', True, block=True)
  b.run(20, model=0.1, set_speed=35.0)
  assert b.planner.set_speed_assist.enabled and b.planner.set_speed_assist.engage_grace
  b.params.put_bool('FM_SetSpeedAssistEngageGrace', False, block=True)
  b.run(20, model=0.1, set_speed=35.0)
  assert not b.planner.set_speed_assist.engage_grace
