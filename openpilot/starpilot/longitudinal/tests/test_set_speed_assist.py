"""FM Pilot: EVPilot's Set Speed Assist and AdventurePilot's accel integrator on the Rivian R1 Gen 1."""
from types import SimpleNamespace as NS

import pytest

from opendbc.car.rivian.tests.test_fm_angle_harness import car_params
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal.set_speed_assist import GRACE, MAX_BOOST, RAMP_DOWN, RAMP_UP, SetSpeedAssist, supported
from openpilot.starpilot.longitudinal.tests.test_encouragement import cp as civic, frame


def run(ssa, frames, a_e2e=0.1, a_cruise=1.2, v_mph=40., should_stop=False, curvature=0., enabled=True, personality=0, a_ego=0.,
        curve_offset=0., **kwargs):
  sm = {'carState': NS(vEgo=v_mph * CV.MPH_TO_MS, aEgo=a_ego), 'selfdriveState': NS(enabled=enabled, personality=NS(raw=personality)),
        'modelV2': NS(action=NS(shouldStop=should_stop, desiredCurvature=curvature))}
  return [ssa.update(sm, a_e2e, a_cruise, curve_offset, **kwargs) for _ in range(frames)][-1]


@pytest.mark.parametrize('personality', [0, 1, 2])
def test_ramps_to_the_personality_cap_under_cruise(personality):
  ssa = SetSpeedAssist()
  assert run(ssa, 1, personality=personality) == pytest.approx(.1 + RAMP_UP * DT_MDL)
  assert run(ssa, 100, personality=personality) == pytest.approx(.1 + MAX_BOOST[personality])
  assert run(ssa, 100, personality=personality, scale=.5) == pytest.approx(.1 + MAX_BOOST[personality] / 2)
  assert run(ssa, 100, a_cruise=.15, personality=personality) == pytest.approx(.15)


@pytest.mark.parametrize('kw, at_once', [({'a_e2e': -.6}, True), ({'should_stop': True}, True), ({'blocked': True}, True), ({'v_mph': 4.}, False),
                                         ({'a_cruise': -.3}, False), ({'curvature': .01}, False), ({'enabled': False}, False),
                                         ({'curve_offset': -.2}, False)])
def test_backs_off(kw, at_once):
  ssa = SetSpeedAssist()
  run(ssa, 100)
  a_e2e = kw.get('a_e2e', .1)
  first = run(ssa, 1, **kw)
  assert first == pytest.approx(a_e2e) if at_once else first == pytest.approx(a_e2e + MAX_BOOST[0] - RAMP_DOWN * DT_MDL)
  assert run(ssa, 100, **kw) == pytest.approx(a_e2e)


def test_grace_only_after_an_engagement_and_never_through_hard_braking():
  ssa = SetSpeedAssist()
  assert run(ssa, 20, a_e2e=-.3) > -.3 + MAX_BOOST[0] * .5 + .1  # beyond the ordinary cap
  assert run(ssa, round(GRACE / DT_MDL) + 40, a_e2e=-.3) == pytest.approx(-.3 + MAX_BOOST[0] * .5)
  assert run(SetSpeedAssist(), 20, a_e2e=-1.) == -1.  # the truck wasn't braking: the model is, so no grace
  assert run(SetSpeedAssist(), 20, a_e2e=-1., a_ego=-.8) > -.5  # a slowdown already in progress eases out
  braking = SetSpeedAssist()
  run(braking, 5, a_e2e=-.3)
  assert run(braking, 1, a_e2e=-1.2) == -1.2
  blocked = SetSpeedAssist()
  run(blocked, 5, blocked=True)  # a pause without a new engagement gives no second grace
  assert run(blocked, 1, a_e2e=-.3) == pytest.approx(-.3 + RAMP_UP * DT_MDL)


def rivian(gen2=False, alpha=True):
  return car_params(1, alpha=alpha, gen2=gen2)


def drive(params, ticks=120, *, nudge=True, model=0., lead=None, throttle=None, v=16.1, stop=False):
  planner = LongitudinalPlanner(params, init_v=v)
  for tick in range(ticks):
    sm, now = frame(tick)
    sm['selfdriveState'].personality = 'aggressive'
    sm['carState'].vEgo = sm['carState'].vEgoRaw = v
    sm['carState'].vCruise = 50 * 1.609344
    sm['modelV2'].action.desiredAcceleration = model
    sm['modelV2'].action.shouldStop = stop
    if lead is not None:
      d, speed = lead
      for name in ('leadOne', 'leadTwo'):
        point = getattr(sm['radarState'], name)
        point.present, point.radar, point.modelProb = True, True, .95
        point.dRel, point.vRel, point.vLead, point.vLeadK, point.aLeadK, point.aLeadTau = d, speed - v, speed, speed, 0., 1.5
    if throttle is not None:
      planner.throttle_gate.update = lambda *a, **k: throttle
    planner.update(sm, now_ns=now, experimental_speed_nudge=nudge)
    assert planner.mpc.solution_status == 0
  return planner


def test_behind_a_slower_car_far_ahead():
  """Route 0000001a--0 (Dec 24): 36 mph, 50 set, a car doing 40 at 65 m, the model asking for about 0."""
  lead = (65., 17.9)
  assert drive(rivian(), lead=lead, nudge=False).output_a_target < .1
  planner = drive(rivian(), lead=lead)
  assert .3 < planner.output_a_target <= MAX_BOOST[0] + 1e-6
  assert planner.extra_boost_mps2 > .2


@pytest.mark.parametrize('lead', [(20., 10.), (40., 5.), (30., 0.)])
def test_a_close_or_slow_lead_still_brakes_the_same(lead):
  off, on = drive(rivian(), lead=lead, nudge=False), drive(rivian(), lead=lead)
  assert off.output_a_target < -.3
  assert on.output_a_target == pytest.approx(off.output_a_target, abs=1e-3)


def replay(ticks):
  """One planner over [(count, {what the driver and the model do})]; the plan after each tick, and the planner."""
  planner, plans, tick = LongitudinalPlanner(rivian(), init_v=16.1), [], 0
  for count, kw in ticks:
    for _ in range(count):
      sm, now = frame(tick)
      tick += 1
      sm['selfdriveState'].personality = 'aggressive'
      sm['selfdriveState'].enabled = kw.get('enabled', True)
      sm['carState'].vEgo = sm['carState'].vEgoRaw = 16.1
      sm['carState'].vCruise = 50 * 1.609344
      sm['carState'].gasPressed = kw.get('gas', False)
      active = kw.get('enabled', True) and not kw.get('gas', False)
      sm['carControl'].longActive = active
      sm['controlsState'].longControlState = 'pid' if active else 'off'
      sm['modelV2'].action.desiredAcceleration = kw['model']
      sm['modelV2'].action.shouldStop = False
      planner.update(sm, now_ns=now, experimental_speed_nudge=kw.get('nudge', True), traffic_mode=kw.get('traffic', False))
      plans.append(planner.output_a_target)
  return plans, planner


@pytest.mark.parametrize('pause', [{'gas': True}, {'nudge': False}, {'traffic': True}, {'traffic': None}])
def test_a_pause_is_not_a_new_engagement(pause):
  # with the grace restarted here the plan climbed to +1.8 while the model held -0.8
  plans, _ = replay([(100, {'model': 0.}), (20, {'model': -.8} | pause), (80, {'model': -.8})])
  assert max(plans[-75:]) <= -.6


def test_engaging_with_the_gas_pressed_gives_no_grace_either():
  plans, _ = replay([(10, {'model': 0., 'enabled': False}), (30, {'model': -.8, 'gas': True}), (80, {'model': -.8})])
  assert max(plans[-75:]) <= -.6


@pytest.mark.parametrize('model', [-.8, -1.5, -2.5])
def test_engaging_never_rides_through_hard_model_braking(model):
  plans, _ = replay([(10, {'model': 0., 'enabled': False}), (60, {'model': model})])
  assert max(plans[-40:]) <= max(model, -1.) + .25


def test_the_model_stopping_or_braking_wins():
  assert drive(rivian(), model=-1.).output_a_target == pytest.approx(drive(rivian(), model=-1., nudge=False).output_a_target)
  assert drive(rivian(), stop=True).output_should_stop
  assert drive(rivian(), stop=True).set_speed_assist.boost == 0.


def test_only_the_rivian_gen1_with_openpilot_longitudinal():
  assert supported(rivian()) and not supported(rivian(gen2=True)) and not supported(rivian(alpha=False)) and not supported(civic())
  assert LongitudinalPlanner(civic()).set_speed_assist is None


def hold(params, target, *, bias=-.17, seconds=12.):
  """The truck answers 0.3 s late with a steady error, as measured on route 0000001a."""
  control, sent, accel = LongControl(params), [0.] * 30, 0.
  state = car.CarState.new_message(vEgo=15., canValid=True, gearShifter='drive')
  state.cruiseState.available = state.cruiseState.enabled = True
  worst = 0.
  for _ in range(int(seconds / DT_CTRL)):
    state.aEgo = float(accel)
    sent.append(control.update(True, state, target, False, (-3.5, 2.)))
    accel += (sent[-31] + bias - accel) * DT_CTRL / .15
    worst = max(worst, abs(sent[-1] - target))
  return accel, worst


@pytest.mark.parametrize('target', [-1., -.2, 0., .5])
def test_the_truck_settles_on_the_planned_acceleration(target):
  accel, worst = hold(rivian(), target)
  assert accel == pytest.approx(target, abs=.05)
  assert worst < .35 + max(0., abs(target)) * .2  # no large overshoot on the way
  assert hold(rivian(gen2=True), target)[0] == pytest.approx(target - .17, abs=.01)  # what it did before


@pytest.mark.parametrize('launch', ['pid', 'starting'])
def test_the_standstill_hold_lets_a_launch_go(launch):
  from opendbc.car.rivian.standstill_hold import RELEASE_FRAMES, LongCtrlState, StandstillHold
  hold_brake = StandstillHold(rivian().stopAccel)
  assert hold_brake.update(-.2, LongCtrlState.stopping, True, 0., True) == pytest.approx(-.2)
  sent = [hold_brake.update(1., getattr(LongCtrlState, launch), True, 0., True) for _ in range(RELEASE_FRAMES)]
  assert sent[0] == pytest.approx(-.2) and sent[-1] == 1.


def test_no_windup_above_the_car_limit():
  from opendbc.car.rivian.interface import CarInterface
  assert CarInterface.get_pid_accel_limits(rivian(), 5., 20., faster_takeoffs=True) == (-3.5, 2.)
  assert CarInterface.get_pid_accel_limits(rivian(gen2=True), 5., 20., faster_takeoffs=True)[1] > 2.
