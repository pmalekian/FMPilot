"""FM_TurnDesire, FM_RepeatDesires, FM_TurnStopCheck and FM_TurnMode 2 (EVP Follow Path), against EVPilot's own code and through modeld's
main loop and controlsd. StarPilot's hint and Turn Assist: test_turn_assist_modes.py and fm_turn/tests."""
import itertools
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.sunnypilot.fm_tests import modeld_bench, truck, turn_forks as F
from openpilot.sunnypilot.fm_tests.controls_bench import ControlsBench
from openpilot.sunnypilot.fm_tests.drive_stack import Drive, script
from openpilot.sunnypilot.fm_tests.test_closed_loop import own_params  # noqa: F401
from openpilot.sunnypilot.fm_tests.test_turn_assist_modes import ON, controlsd
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn import evp_turn as evp
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.tests import scenario as S

WANTED = F.recorded()
OFF, LANE_TURN, AUTOMATIC = range(3)
NO_REPEAT, STOCK, EVP = range(3)
SOURCES = {'FM_TurnHintOnSignal': True, 'FM_TurnStopCheck': False, 'FM_TurnMode': 0}


# --- EVPilot's hint ---------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize('name', F.HINTS)
def test_the_hint_is_evpilots(name):
  """DesireHelper with EVPilot's rule against EVPilot's DesireHelper, with its 3.45 m wheelbase."""
  truck.write_settings({'LaneTurnDesire': False})
  rule = evp.LaneTurnRule(enabled=True, evp_hint=evp.EvpTurnHint(NS(steerRatio=15.2, wheelbase=3.45)))
  x = F.signalled(name)
  got, want = F.hints(DesireHelper(), x, lambda h, cs: h.update(cs, True, 0.0, lane_turn=rule)), WANTED[f'hint/{name}']
  if name.startswith('soon_again'):  # ours on purpose: EVPilot gives the second signal, 2 s after the turn, nothing at all
    second = (x['t'] > 9.5) & (x['t'] < 12)
    assert not want[second].any() and got[second].all()
    got[second] = 0
  np.testing.assert_array_equal(got, want)


def rises(desire):
  return [i for i, (a, b) in enumerate(itertools.pairwise([0, *desire])) if b and not a]


def modeld(x, source, repeat, **more):
  n = len(x['v'])
  arc = np.maximum(x['v'], 0.8)[:, None] * np.linspace(0, 10, 33)
  return modeld_bench.run({'v': x['v'], 'left': x['left'], 'right': x['right'], 'wheel': x['wheel'], 'plan_x': arc, 'plan_y': np.zeros((n, 33)),
                           **({'plan_stop': x['stop'], 'model_stop': x['stop']} if 'stop' in x else {})},
                          {**SOURCES, 'FM_TurnDesire': source, 'FM_RepeatDesires': repeat, **more})


@pytest.mark.parametrize('name', ['turn/left/12', 'soon_again/right/12', 'wait/left/5', 'three_blinks/right/12', 'fast/left/12'])
def test_modeld_sends_it(name):
  """The whole main loop: what the network gets is DesireHelper's decision of the frame before."""
  x = F.signalled(name)
  got = modeld(x, LANE_TURN, EVP)
  CP = truck.build_car()[0]
  rule = evp.LaneTurnRule(enabled=True, evp_hint=evp.EvpTurnHint(CP))
  want = F.hints(DesireHelper(), x, lambda h, cs: h.update(cs, True, 0.0, lane_turn=rule))
  assert np.array_equal(got.desire[1:], want[:-1, 0])
  assert [m.fmTurnDirection.raw for m in got.sp] == want[:, 1].tolist() == [m.laneTurnDirection.raw for m in got.sp]
  assert [m.fmTurnHint for m in got.sp] == got.desire.tolist()


def after_a_turn(side, gap, *, other=False, seconds=6.0, again=None):
  """A turn at 12 mph with its signal off at 7.5 s, a signal `gap` later. again: (from, to) in s of one more after that."""
  x, t = F.signalled(f'soon_again/{side}/12'), np.arange(420) / 20
  first, second = (t > 1) & (t < 7.5), (t >= 7.5 + gap - 1e-6) & (t < 7.5 + gap + seconds - 1e-6)
  if again:
    second |= (t >= again[0]) & (t < again[1])
  same, opposite = ('left', 'right') if side == 'left' else ('right', 'left')
  return {**x, same: first if other else first | second, opposite: second if other else np.zeros(420, bool)}


def first_hint(x, repeat=EVP, **kw):
  """s after the turn's signal went off until the next hint, and which."""
  desire = modeld(x, LANE_TURN, repeat, **kw).desire
  off = int(7.5 * 20)
  i = np.flatnonzero(desire[off + 2:])
  return (None, None) if not len(i) else ((i[0] + 2) / 20, int(desire[off + 2 + i[0]]))


@pytest.mark.parametrize('stop_check', [False, True])
@pytest.mark.parametrize('side', ['left', 'right'])
def test_a_signal_soon_after_a_turn(side, stop_check):
  """To the same side: the hint waits until the turn's signal has been off for 2 s, then goes out if the signal is still on. To the other
  side it is a new turn at once. Frankie, Dec 30, 2026: a second left turn signalled 2.3 s after the first got none."""
  hint, other = (1, 2) if side == 'left' else (2, 1)
  for gap in (0.3, 1.0, 1.9, 2.3, 4.0):
    at, which = first_hint(after_a_turn(side, gap), FM_TurnStopCheck=stop_check)
    assert at == pytest.approx(max(gap, 2.0) + 0.05, abs=0.06) and which == hint, gap
    at, which = first_hint(after_a_turn(side, gap, other=True), FM_TurnStopCheck=stop_check)
    assert at == pytest.approx(gap + 0.05, abs=0.06) and which == other, gap


@pytest.mark.parametrize('side', ['left', 'right'])
def test_a_short_signal_within_the_2_s_gets_nothing(side):
  assert first_hint(after_a_turn(side, 0.3, seconds=1.5)) == (None, None)
  at, _ = first_hint(after_a_turn(side, 0.3, seconds=1.5, again=(10.5, 14)))  # and leaves nothing behind for the next
  assert at == pytest.approx(3.05, abs=0.06)
  assert first_hint(after_a_turn(side, 0.3, seconds=1.5), repeat=STOCK)[0] < 0.5


@pytest.mark.parametrize('side', ['left', 'right'])
def test_automatic_turn_initiation_still_has_evpilots_5_s(side):
  desire = modeld(F.signalled(f'soon_again/{side}/12'), AUTOMATIC, EVP).desire
  assert not desire[int(9.4 * 20):int(12.2 * 20)].any() and desire[int(18.4 * 20):].any()


@pytest.mark.parametrize('side', ['left', 'right'])
def test_signalled_at_a_stop_soon_after_a_turn(side):
  """A turn, 1 s later the signal for the next one, and a stop of 4 s right there: by the time he moves off the 2 s are long over."""
  x = after_a_turn(side, 1.0, seconds=9)
  t = np.arange(420) / 20
  x['v'] = np.interp(t, [0, 7.5, 8.4, 12.4, 14], [5.36, 5.36, 0, 0, 4])
  desire = modeld(x, LANE_TURN, EVP, FM_TurnStopCheck=True).desire
  moving = np.flatnonzero((t > 12.4) & (x['v'] > 0.3))[0]
  assert not desire[int(8.5 * 20):moving].any() and desire[moving:moving + 4].any()


# --- how often --------------------------------------------------------------------------------------------------------------
def heading(x):
  """deg turned toward the signaled side since the signal came on."""
  rate = np.degrees(x['v'] * np.tan(np.radians(np.abs(x['wheel'])) / 15.2) / 3.08)
  return np.cumsum(rate * (x['left'] | x['right'])) / 20


@pytest.mark.parametrize('side', ['left', 'right'])
def test_a_full_circle_with_the_signal_on(side):
  """More than two times round. EVPilot's rule and StarPilot's send nothing more once the turn is under way; AdventurePilot's own keeps
  asking for another turn every 4.9 s for as long as the signal is on (sunnypilot's behavior, kept for Stock)."""
  x = F.signalled(f'circle/{side}/12')
  turned = heading(x)
  assert turned[-1] > 720
  sent = {(source, repeat): rises(modeld(x, source, repeat).desire) for source in (LANE_TURN, AUTOMATIC) for repeat in (NO_REPEAT, STOCK, EVP)}
  for (source, repeat), at in sent.items():
    assert len(at) >= 1, (source, repeat)
    if (source, repeat) == (LANE_TURN, STOCK):
      assert len(at) >= 8 and turned[at[-1]] > 600 and set(np.diff(at)) == {98}
    else:
      assert turned[at[-1]] < 90, (source, repeat, at)
    if repeat == NO_REPEAT:
      assert len(at) == 1


@pytest.mark.parametrize('source', [LANE_TURN, AUTOMATIC])
def test_waiting_with_the_signal_on(source):
  """29 s straight on: once, every 4.9 or 3 s, and every 3 s."""
  x = F.signalled('wait/left/12')
  gaps = {repeat: np.diff(rises(modeld(x, source, repeat).desire)) for repeat in (NO_REPEAT, STOCK, EVP)}
  assert len(gaps[NO_REPEAT]) == 0 and len(gaps[EVP]) >= 8 and set(gaps[EVP]) <= {60, 61}
  assert set(gaps[STOCK]) <= ({98} if source == LANE_TURN else {61, 62})


@pytest.mark.parametrize('repeat', [NO_REPEAT, STOCK, EVP])
@pytest.mark.parametrize('source', [LANE_TURN, AUTOMATIC])
def test_three_blinks_and_the_signal_is_gone(source, repeat):
  """It ends in the middle of the turn: the hint too, on the next frame, and nothing is left for later."""
  x = F.signalled('three_blinks/left/12')
  got, off = modeld(x, source, repeat, FM_TurnMode=2), int(3.5 * 20)
  assert got.desire[:off].any() and not got.desire[off + 1:].any()
  assert not any(m.fmTurnDirection.raw or m.fmTurnHint for m in got.sp[off + 1:])


# --- EVPilot's plan following -------------------------------------------------------------------------------------------------
@pytest.mark.parametrize('seed', F.PATHS)
def test_the_path_is_evpilots(seed):
  p = evp.EvpFollowPath()
  got = np.array([p.update(*x) for x in F.path_inputs(seed)])
  np.testing.assert_allclose(got, WANTED[f'path/{seed}'], atol=1e-12)
  assert (got != [x[0] for x in F.path_inputs(seed)]).mean() > 0.02


def settle(k, v, direction, plan_k=None, active=True, frames=60, p=None):
  p = p or evp.EvpFollowPath()
  for _ in range(frames):
    out = p.update(k, v, direction, active, plan_k)
  return out


NONE, LEFT, RIGHT = 0, 1, 2


def test_evpilots_own_cases():
  """From its test_lane_turn_gain.py: curvature positive right."""
  t, vel = np.linspace(0, 10, 1001), np.full(1001, 4.0)
  yaw = np.where(t < 0.2, 0.1, 0.4)
  assert evp.plan_curvature(t, yaw, vel) == pytest.approx(0.1) and evp.plan_curvature(t, yaw, np.full(1001, 0.2)) == pytest.approx(0.4)
  assert evp.plan_curvature([], [], []) is None and evp.plan_curvature(t, yaw[:5], vel) is None
  assert settle(0.019, 4.0, RIGHT, 0.076) == pytest.approx(0.076) and settle(-0.025, 3.5, LEFT, -0.072) == pytest.approx(-0.072)
  assert settle(0.08, 3.0, RIGHT) == 0.08 and settle(0.09, 4.0, RIGHT, 0.05) == 0.09 and settle(0.03, 4.0, RIGHT, -0.08) == 0.03
  assert settle(0.004, 4.0, RIGHT, 0.015) == 0.004  # lane keeping
  assert settle(0.02, 4.0, NONE, 0.1) == settle(0.02, 4.0, None, 0.1) == settle(0.02, 4.0, RIGHT, 0.1, active=False) == 0.02
  assert settle(-0.05, 3.0, LEFT, -0.3) == pytest.approx(-0.18) and settle(0.19, 3.0, RIGHT, 0.3) == 0.19
  assert settle(-0.02, 5.4, LEFT, -0.1) == pytest.approx(-0.1) and settle(-0.02, 8.5, LEFT, -0.1) == -0.02
  assert settle(0.1, 4.0, RIGHT, 0.2) == pytest.approx(0.13)  # a right turn: 1.3 times the request at most


@pytest.mark.parametrize('side', [-1, 1])
def test_a_full_circle_on_the_path(side):
  """No limit on how far round it goes while the signal is on and the plan bends: 12 s and more than a full turn at 10 mph through
  controlsd. What it adds stays under the plan's own curvature, 1.3 times the request to the right, and 0.18 1/m."""
  settings = {'FM_TurnMode': 2, 'FM_TurnDesire': 1}
  bench, base = (ControlsBench(settings={**settings, 'FM_TurnMode': mode}) for mode in (2, 0))
  from openpilot.cereal import custom, log
  request, plan, v = side * 0.09, side * 0.14, 4.5
  model = log.ModelDataV2.new_message()
  model.action.desiredCurvature = request
  t = [0.01 * i * i for i in range(33)]
  model.orientationRate.t, model.orientationRate.z, model.velocity.x = t, [plan * v] * 33, [v] * 33
  sp = custom.ModelDataV2SP.new_message(fmTurnDirection='turnRight' if side > 0 else 'turnLeft')
  added, final, plain = [], [], []
  for _ in range(1500):
    for b, out in ((bench, final), (base, plain)):
      cc, _ = b.step(v=v, angle=-math.degrees(request * 3.08 * 15.2), left=side < 0, right=side > 0, model=model, model_sp=sp)
      out.append(cc.actuators.curvature)
    added.append(bench.logged().fmFollowPathCurvature)
  added, final = np.array(added) * side, np.array(final) * side
  assert np.degrees(final.sum() * 0.01 * v) > 360
  most = 0.05 if side < 0 else 0.3 * 0.09
  assert added.max() == pytest.approx(most, abs=1e-4) and np.ptp(added[200:]) < 1e-6  # settles, never grows
  assert final.max() <= 0.09 + most + 1e-6 and np.abs(np.diff(final)).max() < 0.005 and plain[-1] * side == pytest.approx(0.09, abs=1e-5)


def test_the_path_fades_out_when_the_signal_ends():
  p = evp.EvpFollowPath()
  settle(-0.05, 4.0, LEFT, -0.1, p=p)
  out = [p.update(-0.05, 4.0, NONE, True, -0.1) for _ in range(60)]
  assert abs(out[0] + 0.1) < 0.002 and (np.diff(out) >= -1e-12).all() and out[50] == out[-1] == -0.05  # back on the request in 0.5 s
  assert (p.blend, p.direction, p.peak, p.exit) == (0.0, 0.0, 0.0, 0.0)


def ending(side, smooth, k=0.05, plan=0.1, seconds=4.0):
  """The request unwinds over 2 s while the plan still bends. -> what goes out, 100 Hz, positive into the turn"""
  p, direction = evp.EvpFollowPath(), RIGHT if side > 0 else LEFT
  settle(side * k, 4.0, direction, side * plan, p=p)
  request = np.interp(np.arange(round(seconds * 100)) / 100, [0, 2], [k, 0.0])
  return side * np.array([p.update(side * r, 4.0, direction, True, side * plan, smooth_end=smooth) for r in request]), request, p


@pytest.mark.parametrize('side,seconds', [(-1, 1.0), (1, 1 / 1.5)])
def test_smooth_end(side, seconds):
  """FM_FollowPathSmoothEnd: the same until the request unwinds, then it lets go over `seconds`, and leaves nothing behind."""
  (quick, request, _), (smooth, _, p) = ending(side, False), ending(side, True)
  start = int(np.argmax(request < 0.8 * 0.05))
  assert np.array_equal(quick[:start], smooth[:start]) and (smooth >= quick - 1e-12).all()
  gone = lambda out: int(np.argmax(out - request < 1e-9)) - start  # noqa: E731
  assert gone(quick) == pytest.approx(25, abs=2) and gone(smooth) == pytest.approx(100 * seconds, abs=2) and p.exit == 1.0
  steepest = lambda out: (out[:-40] - out[40:]).max()  # noqa: E731
  assert steepest(smooth) < 0.8 * steepest(quick)


def test_smooth_end_through_controlsd():
  settings = {'FM_TurnDesire': 1, 'FM_TurnMode': 2}
  off, on = (Drive(turning(), {**settings, 'FM_FollowPathSmoothEnd': s}, rounds=1).field('fmFollowPathCurvature') for s in (False, True))
  assert np.abs(off).max() > 0.01 and np.abs(on).sum() > np.abs(off).sum() and on[-1] == 0.0


# --- which works with which ---------------------------------------------------------------------------------------------------
def turning(side=-1, seconds=9, v=4.0):
  at = lambda *p: lambda t: float(np.interp(t, [a for a, _ in p], [b for _, b in p]))  # noqa: E731
  bend = lambda top: at((0, 0), (2, 0), (3.5, side * top), (6, side * top), (8, 0))  # noqa: E731
  return script(seconds, v=v, k=bend(0.08), plan=bend(0.105), turn=0.8, **{'left' if side < 0 else 'right': lambda t: 0.5 <= t < 7})


def test_the_path_needs_a_turn_desire():
  runs = {(desire, mode): Drive(turning(), {'FM_TurnDesire': desire, 'FM_TurnMode': mode}, rounds=1) for desire, mode in ((0, 2), (0, 0), (1, 2), (2, 2))}
  assert np.array_equal(np.array(runs[0, 2].t.log), np.array(runs[0, 0].t.log)) and not runs[0, 2].field('fmFollowPathCurvature').any()
  for desire in (1, 2):
    assert np.abs(runs[desire, 2].field('fmFollowPathCurvature')).max() > 0.01


@pytest.mark.parametrize('name', ['stop_then_turn', 'right_stop_then_turn', 'rolling_turn', 'pause_in_turn', 'driver_confirms'])
def test_turn_assist_with_lane_turn_desire(name):
  """StarPilot Turn Assist goes by its own rules, whichever hint is chosen; without one only the torque assist, once the driver turns."""
  lane, automatic, none = (controlsd(name, {**ON, 'FM_TurnDesire': desire}) for desire in (LANE_TURN, AUTOMATIC, OFF))
  for k, v in lane.items():
    assert np.array_equal(v, automatic[k]), k
  assert not none['ramp'].any() and (none['assist'].any() == (name == 'driver_confirms'))


# --- the stop check -------------------------------------------------------------------------------------------------------------
def at_the_light(side, *, k=0.0, plan=0.12):
  """Stopped with the signal on and a plan that bends, then away."""
  at = lambda *p: lambda t: float(np.interp(t, [a for a, _ in p], [b for _, b in p]))  # noqa: E731
  return script(13, v=at((0, 4), (3, 0), (8, 0), (11, 4)), k=lambda t: side * k, plan=lambda t: side * plan * (t > 3.5), turn=0.8, stop=lambda t: 2.7 <= t < 8,
                **{'left' if side < 0 else 'right': lambda t: 1 <= t < 12})


def test_what_the_stop_check_prevents():
  """EVP Follow Path has no stop check of its own: with a turning plan at a standstill it turns the wheel on the spot. The check holds it
  and the hint until the truck moves."""
  turned = {}
  for check in (False, True):
    d = Drive(at_the_light(-1), {'FM_TurnMode': 2, 'FM_TurnStopCheck': check, 'FM_AngleCrawlHold': False}, rounds=1)
    x, stopped = d.t.trace(), slice(330, 790)
    turned[check] = np.ptp(x['angle'][stopped])
    added, hint = d.field('fmFollowPathCurvature'), d.field('fmTurnHint')
    assert not d.t.refused
    if check:
      assert not added[stopped].any() and not hint[330:790].any() and d.field('fmTurnStopHeld')[330:790].all()
      rise = np.flatnonzero(np.diff(hint) > 0) / 100
      assert ((rise > 7.9) & (rise < 9)).any() and np.abs(added[830:]).max() > 0.01  # a new hint as it moves off, and the path with it
    else:
      assert np.abs(added[stopped]).max() > 0.05 and hint[stopped].any() and not d.field('fmTurnStopHeld').any()
  print('wheel turned while stopped', turned)
  assert turned[False] > 100 and turned[True] < 5


def test_the_stop_check_is_for_lane_turn_desire_only():
  x = {**F.signalled('stop/left/12')}
  x['stop'] = (x['v'] < 0.3) & (x['t'] < 10)
  automatic = [modeld(x, AUTOMATIC, STOCK, FM_TurnStopCheck=check).desire for check in (False, True)]
  assert np.array_equal(*automatic)
  off, on = (modeld(x, LANE_TURN, EVP, FM_TurnStopCheck=check).desire for check in (False, True))
  standing = x['v'] < 0.3
  assert off[standing].any() and not on[np.flatnonzero(standing)[1:]].any()
  moving = np.flatnonzero(standing)[-1]
  assert any(moving <= i <= moving + 3 for i in rises(on))


def rolling(low):
  """Down to `low` m/s and on through the turn, a stop asked for on the way in."""
  t = np.arange(280) / 20
  x = {'t': t, 'v': np.interp(t, [0, 2, 5, 6, 9], [6, 6, low, low, 5]), 'left': (t > 1) & (t < 11), 'right': np.zeros(280, bool)}
  return {**x, 'wheel': np.interp(t, [6, 7.5, 10, 11.5], [0, 220, 220, 0]), 'stop': (t > 2) & (t < 5.5)}


def test_a_rolling_stop_does_not_hold_the_hint():
  """A stop that was asked for holds nothing by itself: without a standstill the check changes nothing, all through the turn."""
  x = rolling(0.8)
  off, on = (modeld(x, LANE_TURN, EVP, FM_TurnStopCheck=check) for check in (False, True))
  assert np.array_equal(off.desire, on.desire) and not any(m.fmTurnStopHeld for m in on.sp)
  assert on.desire[int(5.5 * 20):int(10.9 * 20)].all() and on.desire[25:110].mean() > 0.95
  assert [m.fmTurnDirection.raw for m in on.sp] == [m.fmTurnDirection.raw for m in off.sp]


def test_a_full_stop_holds_it_only_while_standing():
  x = rolling(0.0)
  got = modeld(x, LANE_TURN, EVP, FM_TurnStopCheck=True)
  standing, held = np.flatnonzero(x['v'] <= 0.3), np.array([m.fmTurnStopHeld for m in got.sp])
  assert np.array_equal(np.flatnonzero(held), standing)
  assert not got.desire[standing[1]:standing[-1] + 1].any()
  before, after = got.desire[25:standing[0]], got.desire[standing[-1] + 2:int(10.9 * 20)]
  assert before.mean() > 0.95 and after.mean() > 0.98


def test_only_a_rivian_reads_these():
  """S: StarPilot's scripts drive the wheel of another car as if nothing had been set."""
  def other(CP):
    CP.brand = 'hyundai'
  x = F.signalled('turn/left/12')
  settings = {**SOURCES, 'FM_TurnDesire': 1, 'FM_RepeatDesires': 2, 'FM_TurnMode': 2, 'FM_TurnStopCheck': True, 'LaneTurnDesire': False}
  got = modeld_bench.run({'v': x['v'], 'left': x['left'], 'wheel': x['wheel']}, settings, change_cp=other)
  assert not got.desire.any() and not any(m.fmTurnDesire for m in got.sp)
  assert S.NAMES and Params() is not None
