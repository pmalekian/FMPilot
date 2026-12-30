"""The owner's settings since Dec 30, 2026 (drive_stack.FIRST_DRIVE), from the model's output to the panda: a crawl, turns
from a stop and at 13 mph, a highway curve, and him taking the wheel. And EVP Follow Path in the combinations around it."""
import math

import numpy as np
import pytest

from openpilot.sunnypilot.fm_tests import planner_bench
from openpilot.sunnypilot.fm_tests.drive_stack import FIRST_DRIVE, Drive, script
from openpilot.sunnypilot.fm_tests.test_closed_loop import TUNES, check, own_params  # noqa: F401

TUNE = 'fm_max_v2'
ramp = lambda *p: lambda t: float(np.interp(t, [a for a, _ in p], [b for _, b in p]))  # noqa: E731
during = lambda a, b: lambda t: a <= t < b  # noqa: E731


def from_a_stop(side):
  """5 s at the light with the signal on, then the turn: 0 to 5 m/s, 9 m radius."""
  k = lambda top: ramp((0, 0), (5.5, 0), (8, side * top), (12, side * top), (14, 0))  # noqa: E731
  return script(17, v=ramp((0, 3), (2, 0), (5, 0), (9, 4), (17, 7)), k=k(0.09), plan=k(0.115), stop=during(1.6, 5),
                turn=ramp((0, 0.2), (5, 0.4), (6, 0.9)), **{'left' if side < 0 else 'right': during(0.5, 13)})


def at_13_mph(side):
  k = lambda top: ramp((0, 0), (3, 0), (4.5, side * top), (7, side * top), (8.5, 0))  # noqa: E731
  return script(12, v=5.8, k=k(0.07), plan=k(0.09), turn=0.8, **{'left' if side < 0 else 'right': during(1, 8)})


SCRIPTS = {
  'crawl': lambda: script(14, v=ramp((0, 0), (2, 0), (12, 4)), lane=0.3, stop=during(0, 1.8)),
  'left from a stop': lambda: from_a_stop(-1),
  'right from a stop': lambda: from_a_stop(1),
  'left at 13 mph': lambda: at_13_mph(-1),
  'right at 13 mph': lambda: at_13_mph(1),
  'highway': lambda: script(15, v=26.0, k=lambda t: 0.0028 * math.sin(t / 2.2), lane=0.2),
}


def checked(d, tune=TUNE):
  """Nothing refused, 0x160 included, torque in the tune's cap and steps; every logged field is finite and says what is in use."""
  x = check(d.t, tune, '', resumes=True)
  for name in ('fmHandoverMode', 'fmReleaseReason', 'fmAssistYield', 'fmDriverTorque', 'fmPushImpulse', 'fmOverlapState', 'fmPreloadTorque',
               'fmHandbackOffset', 'fmRequestReported', 'fmSoftnessLevel', 'fmSoftness', 'fmSteerController', 'fmValuesStatus',
               'fmValuesActive', 'fmTorqueHeadroom', 'fmTurnTorque', 'fmTurnCurvature', 'fmTurnUnlock', 'fmTurnAssistOn', 'fmTurnHintOn',
               'fmCrawlGuard', 'fmTurnMode', 'fmFollowPathCurvature', 'fmWobbleDamping', 'fmTurnHint', 'fmTurnHintReason',
               'fmTurnHintRepeats', 'fmBlendfulMinSpeed', 'fmBlendfulTurnRelease', 'fmBlendfulLetGo', 'fmLowSpeedCurvature',
               'fmCreepCorrection', 'fmTurnDesire', 'fmRepeatDesires', 'fmTurnDirection', 'fmTurnStopHeld'):
    assert np.isfinite(d.field(name)).all(), name
  s, only = d.settings, lambda name: set(np.unique(d.field(name)[150:]).round(4))
  assert only('fmHandoverMode') == {s['FM_HandoverMode']} and only('fmTurnMode') == {s['FM_TurnMode']} and only('fmTurnDesire') == {s['FM_TurnDesire']}
  assert only('fmRepeatDesires') == {s['FM_RepeatDesires']} and only('fmBlendfulMinSpeed') == {0.6} and only('fmBlendfulTurnRelease') == {1}
  assert only('fmSteerController') != {0} and str(d.control[-1].fmValuesStatus) == 'applied' and only('fmTurnHintOn') == {float(s['FM_TurnDesire'] > 0)}
  assert only('fmWobbleDamping') == only('fmLowSpeedCurvature') == only('fmSoftnessLevel') == {0}
  return x


@pytest.mark.parametrize('name', SCRIPTS)
def test_drives(name):
  d = Drive(SCRIPTS[name]())
  x = checked(d)
  assert x['angle_active'][100:].all() and d.t.eac == 2 and not d.field('fmReleaseReason')[100:].any()  # on angle all the way
  wheel, sent, requested = x['angle'], x['angle_command'], x['curvature']
  stopped = x['speed'] < 0.3
  if 'stop' in name or '13' in name:
    side = 1 if 'left' in name else -1
    assert (wheel * side).max() > 150 and abs(wheel[-1]) < 25  # turned, and came back
    hint = d.field('fmTurnHint')
    assert set(np.unique(hint)) == {0, 1 if side > 0 else 2}
    rise = np.flatnonzero(np.diff(hint) > 0) / 100
    if 'stop' in name:
      held = d.field('fmTurnStopHeld')
      standing = np.flatnonzero(stopped)
      first, last = standing[0] + 15, standing[-1] - 5  # the hint takes a model frame or two
      assert not hint[first:last].any() and held[first:last].all()  # held while it stands
      assert hint[60:standing[0] - 5].all() and not held[:standing[0] - 5].any() and not held[standing[-1] + 15:].any()  # and only then
      assert ((rise > 5) & (rise < 5.8)).any()  # a new one as it moves off
      assert np.ptp(wheel[300:500]) < 3  # and the wheel stays put at the light
  if name == 'crawl':
    assert np.abs(wheel).max() < 15
  if name == 'highway':
    assert np.abs(sent - wheel)[100:].max() < 4 and np.abs(requested).max() == pytest.approx(0.0028, rel=0.2)


GRABS = {'with the turn': 1, 'against it': -1}


@pytest.mark.parametrize('how', GRABS)
@pytest.mark.parametrize('speed', [3.0, 8.0, 20.0])
def test_he_takes_the_wheel(speed, how):
  """A push, a hard grab, and again 0.2 s after angle got it back."""
  top = min(1.2 / speed ** 2, 0.012)
  x = script(22, v=speed, k=ramp((0, 0), (2, top), (22, top)))
  force = -GRABS[how]  # the curve is to the right, his torque is positive left
  grabs = [(4.0, 4.8, 2.0), (9.0, 9.6, 5.0)]
  push = lambda t: force * sum(nm for a, b, nm in grabs if a <= t < b)  # noqa: E731
  touch = lambda t: 100 * any(a - 0.3 <= t < b for a, b, _ in grabs)  # noqa: E731
  probe = Drive(x, driver=push, hands=touch, rounds=1)
  back = np.flatnonzero(np.diff(probe.t.trace()['angle_active']) > 0) + 1
  again = back[back > 960][0] / 100 + 0.2
  grabs.append((again, again + 0.5, 4.0))
  d = Drive(x, driver=push, hands=touch, rounds=1)
  t = checked(d)
  assert (np.diff(t['torque_active']) > 0).sum() >= 3 and t['angle_active'][-100:].all() and d.t.eac == 2 and not d.t.erc.toi_act_cmd
  assert d.field('fmPreloadTorque').any() and {2, 3} <= set(d.field('fmOverlapState'))
  reasons = set(d.field('fmReleaseReason')[100:])
  assert reasons <= {0, 2, 6, 7, 8, 10, 11} and len(reasons) >= 2  # the overlap's own, or DD-Angle's


def test_the_speed_side():
  """The planner with its Set Speed Assist and grace, and the crawl guard down to a stop."""
  b = planner_bench.drive('behind_a_lead', FIRST_DRIVE)
  x = b.trace()
  assert np.isfinite(x['a_target']).all() and x['v'].min() == 0 and (x['a_target'] <= np.maximum(x['a_cruise'], -3.5) + 1e-6).all()
  assert b.planner.set_speed_assist.enabled and b.planner.set_speed_assist.engage_grace


# --- EVP Follow Path instead ----------------------------------------------------------------------------------------------
@pytest.mark.parametrize('only_torque', [False, True], ids=['angle', 'torque only'])
@pytest.mark.parametrize('mode', [0, 1, 2])
@pytest.mark.parametrize('tune,controller', [('fm_max_v2', 1), ('stock', 1), ('fm_max_v2', 0)], ids=['v2 starpilot', 'stock starpilot', 'v2 stock law'])
def test_evp_follow_path_closed_loop(tune, controller, mode, only_torque):
  """Turn Mode 2 with every hand-over mode, the overlap on, him leaning in and taking the wheel in the turn."""
  settings = {**TUNES[tune].settings, 'FM_SteerController': controller, 'FM_HandoverMode': mode, 'FM_TurnMode': 2, 'RivianEnableAngleSteering': not only_torque}
  side = -1 if mode == 1 else 1
  lean = lambda t: -side * (1.1 if 8 <= t < 8.6 else 4.0 if 8.6 <= t < 9.2 else 0.0)  # noqa: E731
  d = Drive(from_a_stop(side), settings, driver=lean, hands=lambda t: 100 * (8 <= t < 9.2), rounds=1)
  x = check(d.t, tune, f'{tune} {mode}', resumes=mode == 1)
  added = d.field('fmFollowPathCurvature')
  assert (added * side >= -1e-9).all() and 0.005 < np.abs(added).max() < 0.05 and not added[x['speed'] < 0.3].any()
  assert x['torque_active'].any() and x['angle_active'].any() != only_torque


@pytest.mark.parametrize('mode', [2, 1])
def test_his_turn_modes(mode):
  """EVP Follow Path adds the plan's curvature, StarPilot Turn Assist its own; never both."""
  for name in ('left at 13 mph', 'right from a stop'):
    d = Drive(SCRIPTS[name](), {'FM_TurnMode': mode})
    checked(d)
    assert (np.abs(d.field('fmFollowPathCurvature')).max() > 0.005) == (mode == 2)
    assert (d.field('fmTurnTorque').any() or d.field('fmTurnCurvature').any()) == (mode == 1 and 'stop' in name)
