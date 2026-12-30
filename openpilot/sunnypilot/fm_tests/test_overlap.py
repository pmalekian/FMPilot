"""Angle-Torque Overlap (FM_AngleTorqueOverlap) with every hand-over mode, closed loop through the real panda safety code and the
strict rack: angle only without a torque request, torque only once the angle request is off. The formulas behind it are in
test_overlap_math.py, the owner's recorded grabs in test_handover_grabs.py.
"""
import json
from pathlib import Path

import numpy as np
import pytest

from openpilot.sunnypilot.fm_tests import drives, mode_digests, test_handover as H, truck
from openpilot.sunnypilot.fm_tests.controls_bench import ControlsBench
from openpilot.sunnypilot.fm_tests.test_closed_loop import CASES, CONTROLLERS, FRANKIE, TUNES, check, own_params  # noqa: F401
from openpilot.sunnypilot.fm_tests.test_turn_assist_modes import turn_from_a_stop
from openpilot.sunnypilot.fm_tests.test_handover import CRAWL, DD, DRIVER, EVP, HAND, LEAN, MODE_TUNES, MODES, NONE, STOCK, YANK, held_by_torque, until_angle

IMPULSE = 2
ON = {'FM_AngleTorqueOverlap': True}
BEFORE = json.loads((Path(__file__).parent / 'fixtures/modes_4ce8894660.json').read_text())
VALUES = {'FM_SteerVal_' + n: v for n, v in FRANKIE.items()} | {'FM_SteerValuesApply': True}


def build(mode, tune='stock', speed=10.0, *, on=True, extra=None, **kw):
  t = H.build(mode, tune, speed, extra={**(extra or {}), 'FM_AngleTorqueOverlap': on}, **{'free_wheel': True, **kw})
  assert hasattr(t.erc, 'push_impulse') == on
  return t


@pytest.fixture
def overlap(monkeypatch):
  """For the hand-over tests that hold with the overlap on as well."""
  plain = H.build
  monkeypatch.setattr(H, 'build', lambda *a, extra=None, **kw: plain(*a, extra={**(extra or {}), **ON}, free_wheel=True, **kw))


def ahead(t):
  """Frames with torque under the angle that aren't for a push: AdventurePilot's own overlap."""
  return t.trace()['overlap'].astype(bool) & ~np.array(t.preload)


# --- off -----------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize('case', mode_digests.CASES)
def test_off_sends_what_the_mode_sent_before(case):
  """4ce8894660, the commit before the overlap: the same bytes and the same numbers back to openpilot."""
  assert mode_digests.digest(case, FM_AngleTorqueOverlap=False) == BEFORE[case]


def test_on_does_not():
  assert mode_digests.digest('0/stock/random_0', **ON) != BEFORE['0/stock/random_0']


# --- grabs ---------------------------------------------------------------------------------------------------------------
# 0.08 Nm*s over 1.25 Nm: 1.5 Nm by frame 32, 3 Nm by 5, 5 Nm by 3 (two more for a wheel that is moving)
TAKES = {
  'resting hand': {},
  'push 1.5 Nm': {STOCK: ({DRIVER}, 8), DD: ({IMPULSE}, 36), EVP: ({DRIVER}, 8)},
  'yank 3 Nm': dict.fromkeys(MODES, ({IMPULSE, DRIVER, YANK}, 7)),
  'grab 5 Nm': dict.fromkeys(MODES, ({IMPULSE, YANK}, 5)),
  'push 1.5 Nm, no hand sensed': dict.fromkeys(MODES, ({IMPULSE}, 36)),
  'grab 5 Nm, no hand sensed': dict.fromkeys(MODES, ({IMPULSE}, 5)),
}


@pytest.mark.parametrize('speed', [3.0, 8.0, 15.0, 25.0])
@pytest.mark.parametrize('tune', MODE_TUNES)
@pytest.mark.parametrize('mode', MODES)
def test_taking_the_wheel_and_giving_it_back(mode, tune, speed):
  t = build(mode, tune, speed)
  lac, bend = t.lac, min(1.2 / speed ** 2, 0.003)
  t.run(120, speed=speed, curvature=bend)
  for side in (-1, 1):
    for name, (nm, frames, hand) in H.PUSHES.items():
      reasons, latest = TAKES[name].get(mode, (set(), 0))
      if mode == DD and speed < 4.17 and hand:  # at a crawl the hand alone may be first
        reasons, latest = reasons | {CRAWL}, max(latest, 60)
      t.run(30, speed=speed, curvature=bend, hands=hand)
      took, why = None, NONE
      for i in range(frames):
        t.step(speed=speed, curvature=bend, driver=side * nm, hands=hand)
        if t.erc.torque_active and took is None:
          took, why = i + 1, int(t.erc.release_reason)
      if reasons:
        assert took is not None and took <= latest and why in reasons, (name, side, took, why)
      else:
        assert took is None and not any(t.preload[-frames:]), (name, side, took, why)
      until_angle(t, speed=speed, curvature=bend)
      t.run(110, speed=speed, curvature=bend)
      assert t.erc.angle_active and t.eac == 2 and not t.erc.toi_act_cmd and not t.erc.torque_prearm
  check(t, tune, f'mode {mode} {tune} at {speed}', resumes=mode == DD)
  assert t.lac is lac


@pytest.mark.parametrize('assist', [False, True], ids=['', 'assist yield'])
@pytest.mark.parametrize('tune', TUNES)
@pytest.mark.parametrize('mode', MODES)
def test_random_driving(mode, tune, assist):
  """Grabs, pushes, signals, dropouts, a disengagement and speeds at random: nothing refused."""
  for seed in range(3 if tune in MODE_TUNES else 1):
    t = build(mode, tune, 8.0, assist=assist, phase=seed * 31)
    for _ in mode_digests.random_drive(t, seed + 10):
      assert not (t.erc.driver_preload and (t.erc.torque_active or t.out.torque or t.out.torqueOutputCan))
      assert t.erc.torque_prearm or t.erc.torque_active or t.preparing[-1] or not t.erc.toi_act_cmd
    x = check(t, tune, f'mode {mode} {tune} seed {seed}', resumes=mode == DD)
    assert sum(t.preload) > 50 and (np.diff(x['torque_active']) > 0).sum() >= 3


@pytest.mark.parametrize('lag', [0, 3])
@pytest.mark.parametrize('speed,share', [(3.0, 0.7), (6.0, 1.6), (6.0, -1.6), (15.0, 0.6), (25.0, 0.5)])
@pytest.mark.parametrize('tune', MODE_TUNES)
@pytest.mark.parametrize('mode', MODES)
def test_taking_it_again_right_after(mode, tune, speed, share, lag):
  """0.2 s after a hand-back, while the command still waits or blends; past 90 deg at the low speeds."""
  t = build(mode, tune, speed, driver_lag=lag)
  t.run(60, speed=speed)
  for nm in (5.0, 2.5, 1.0):
    for _ in held_by_torque(t, share, 25, speed, driver=5.0 * np.sign(share), hands=HAND):
      pass
    for _ in held_by_torque(t, share, 700, speed):
      if t.erc.angle_active:
        break
    for _ in held_by_torque(t, share, 20, speed):
      pass
    for _ in held_by_torque(t, share, 80, speed, driver=nm * np.sign(share), hands=HAND):
      pass
    for _ in held_by_torque(t, 0.0, 250, speed):  # lets the wheel come back
      pass
  x = check(t, tune, f'mode {mode} {tune} {speed} {share}', resumes=mode == DD)
  assert (np.diff(x['torque_active']) > 0).any()


# --- a push that comes to nothing -----------------------------------------------------------------------------------------
@pytest.mark.parametrize('values', [False, True], ids=['plain', 'values'])
@pytest.mark.parametrize('controller', CONTROLLERS)
@pytest.mark.parametrize('mode', MODES)
def test_openpilot_does_not_notice_a_preload(mode, controller, values):
  """1.1 Nm for 0.8 s, no hand sensed: torque builds up under the angle and goes again. Run with the real Controls object against
  the same drive without the overlap: same requests, same frozen integral, same angle on the bus, saved values off alike."""
  runs, extra = [], {**CONTROLLERS[controller], **(VALUES if values else {})}
  for on in (False, True):
    chosen = H.settings('fm_max_v2', FM_HandoverMode=mode, FM_AngleTorqueOverlap=on, **extra)
    t = truck.Truck(truck.DUAL, chosen, speed=9.0, strict_rack=True, free_wheel=True, controlsd=ControlsBench(settings=chosen))
    out = []
    for i in range(500):
      t.step(speed=9.0, curvature=0.008 * np.sin(i / 90), driver=1.1 if 200 <= i < 280 else 0.0)
      out.append((t.torque_request, t.request, t.lac.pid.i, t.limited, t.out.torque, t.out.torqueOutputCan, t.erc.apply_angle_last, t.erc.angle_active,
                  t.controlsd.logged().fmValuesActive))
    runs.append((t, np.array(out, float)))
  (off, a), (on, b) = runs
  assert not on.refused and not off.refused
  np.testing.assert_array_equal(a, b)
  x, during = on.trace(), np.array(on.preload)
  assert during.sum() > 100 and np.abs(x['torque'][during]).max() > 30 and x['angle_active'][-300:].all() and not x['torque_active'].any()
  frozen = b[during, 2]
  assert np.abs(b[during, 0]).max() > 0.05 and (np.diff(frozen)[np.abs(b[during, 0])[1:] > 0.02] == 0).mean() > 0.95
  assert b[during, 8].mean() < 0.1  # on only where the request passes through zero, as on plain angle
  assert not on.erc.toi_act_cmd and not on.erc.torque_prearm and on.erc.torque_cmd == 0 and not x['toi'][~during].any()


@pytest.mark.parametrize('mode', MODES)
def test_the_release_goes_on_from_the_preload(mode):
  """2 Nm of the driver's with torque already there: no step at the switch, and openpilot hears of the torque from then on."""
  t = build(mode, 'fm_max', 6.0)
  t.run(150, speed=6.0, curvature=lambda i: min(0.0003 * i, 0.02))
  t.run(25, speed=6.0, curvature=0.02, driver=-1.2)  # with the turn
  t.run(30, speed=6.0, curvature=0.02, driver=-2.0)
  x = check(t, 'fm_max', f'mode {mode}')
  start = int(np.flatnonzero(np.diff(x['torque_active']) > 0)[0]) + 1
  before, after = x['torque'][start - 1], x['torque'][start]
  assert abs(before) > 50 and abs(after - before) <= 7 and t.preload[start - 1] and not t.preload[start]
  assert x['reported'][start - 1] == 0 and x['reported'][start] * 385 == pytest.approx(after, abs=2)


# --- AdventurePilot's own overlap, and the rest of the settings -----------------------------------------------------------
@pytest.mark.parametrize('tune', MODE_TUNES)
@pytest.mark.parametrize('name', CASES)
@pytest.mark.parametrize('mode', MODES)
def test_fallbacks(mode, name, tune):
  """Rack dropout, Always-Torque Below Speed, icon tap and hand-back. AdventurePilot's overlap starts on the same frame and takes
  as long as without the setting."""
  runs = []
  for on in (False, True):
    options, extra, *_ = drives.DRIVES[name]
    t = build(mode, tune, on=on, extra=extra, **options)
    for _ in drives.drive(t, name):
      pass
    x = check(t, tune, f'mode {mode} {tune} {name}', resumes=mode == DD)
    assert x['angle_active'][-1] and t.eac == 2 and not t.erc.toi_act_cmd
    runs.append(np.flatnonzero(np.diff(ahead(t).astype(int))))
  if name in ('below_speed', 'below_speed_tight', 'icon_tap'):
    assert len(runs[0]) >= 2 and np.array_equal(runs[0][:2], runs[1][:2]), runs


@pytest.mark.parametrize('ended_by', ['speed', 'icon'])
@pytest.mark.parametrize('mode', MODES)
def test_an_overlap_cut_short_is_still_cancelled(overlap, mode, ended_by):
  H.test_an_overlap_cut_short_is_cancelled(mode, ended_by)


@pytest.mark.parametrize('accel', [0.0, 3.0, 9.0])
@pytest.mark.parametrize('mode', MODES)
def test_giving_it_back_deep_in_a_turn(overlap, mode, accel):
  H.test_giving_it_back_deep_in_a_turn(mode, 'fm_max', accel)


@pytest.mark.parametrize('speed,accel', [(8.0, 0.0), (12.0, 0.0), (20.0, 0.0), (26.0, 0.0), (8.0, 4.0), (12.0, 4.0)])  # at 26 m/s it is under stock's 25 deg
@pytest.mark.parametrize('mode', MODES)
def test_never_back_to_an_angle_the_panda_refuses(overlap, mode, speed, accel):
  H.test_never_back_to_an_angle_the_panda_refuses(mode, speed, accel)


def test_dds_way_back_keeps_its_own_steps(overlap):
  H.test_dd_torque_steers_until_angle_takes_over()
  H.test_dd_a_push_while_it_prepares_keeps_torque()


@pytest.mark.parametrize('side', [1, -1])
@pytest.mark.parametrize('tune', MODE_TUNES)
@pytest.mark.parametrize('mode', MODES)
def test_with_assist_yield(overlap, mode, tune, side):
  H.test_assist_yield(mode, False, side, tune)


@pytest.mark.parametrize('pushing', [False, True])
@pytest.mark.parametrize('mode', MODES)
def test_switching_to_torque_only_while_driving(mode, pushing):
  """Steering Mode is read twice a second: AdventurePilot's overlap takes over, also from a preload that is under way."""
  t = build(mode, 'fm_max', 9.0)
  driver = 1.1 if pushing else 0.0
  t.run(130, speed=9.0, curvature=0.012)
  t.run(40, speed=9.0, curvature=0.012, driver=driver)
  assert t.preload[-1] == pushing
  t.params.put_bool('RivianEnableAngleSteering', False, block=True)
  t.run(300, speed=9.0, curvature=0.012, driver=lambda i: driver * (i < 80))
  assert t.erc.torque_active and t.erc.prearm_last_outcome == 'reached' and int(t.erc.release_reason) == 4 and not t.preload[-1]
  t.run(100, speed=9.0, curvature=0.012, driver=3.0)
  t.params.put_bool('RivianEnableAngleSteering', True, block=True)
  t.run(500, speed=9.0, curvature=0.0)
  x = check(t, 'fm_max', f'mode {mode}', resumes=mode == DD)
  assert t.erc.angle_active and t.eac == 2 and not t.erc.toi_act_cmd and (pushing or ahead(t).any()) and x['angle_active'][-50:].all()


@pytest.mark.parametrize('tune', MODE_TUNES)
@pytest.mark.parametrize('mode', MODES)
def test_with_turn_assist(mode, tune):
  """A signalled turn from a stop with Turn Assist's torque in the request, the driver leaning in and then taking the wheel: the
  preload and the torque after it stay within the tune's cap and steps."""
  settings = {**TUNES[tune].settings, 'FM_SteerController': 1, 'FM_TurnAssist': True, 'FM_TurnHint': True, 'RivianEnableAngleSteering': True,
              'FM_HandoverMode': mode, **ON}
  x = turn_from_a_stop(settings, push=lambda i: 1.1 if 300 <= i < 360 else 3.5 if 360 <= i < 420 else 0.0)  # refused frames fail in there
  during, sent = x['preload'], x['torque_limited']
  assert during.sum() >= 30 and np.abs(x['torque'][during]).max() > 10 and x['assist'][during].any() and x['torque_active'][360:420].any()
  assert np.abs(sent[360:480]).max() > 60
  assert (np.abs(sent) <= TUNES[tune].cap(x['speed']) + 1).all() and np.diff(np.abs(x['torque'][300:480][x['toi'][300:480] > 0])).max() <= 5


# --- the way back ---------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize('mode', MODES)
def test_the_command_waits_for_the_rack(mode):
  """With openpilot's angle 8 deg away from the wheel at the hand-back: at the wheel until the rack is Active, on openpilot's angle
  half a second later (DD-Angle's ease-in goes on for 0.8 s)."""
  runs = {}
  for on in (False, True):
    t = build(mode, 'stock', 8.0, on=on)
    t.run(100, speed=8.0)
    t.run(20, speed=8.0, driver=5.0, hands=HAND)
    for _ in held_by_torque(t, 0.0, 900, 8.0):
      if t.erc.angle_active:
        break
    away = 0.0
    for _ in range(100):
      waiting = t.eac != 2
      wanted = t.angle + 8.0 if not away else away
      away = wanted
      t.step(speed=8.0, curvature=float(-t.vm.calc_curvature(np.radians(wanted), 8.0, 0.0)))
      if waiting:
        runs.setdefault(on, []).append(abs(t.erc.apply_angle_last - t.angle))
    assert t.erc.apply_angle_last == pytest.approx(away, abs=1.0) and not t.refused
  assert max(runs[True]) < 0.3 and (mode == DD or max(runs[False]) > 1.0), runs


@pytest.mark.parametrize('mode', MODES)
def test_logged(mode):
  t = build(mode, 'fm_max', 10.0)
  seen = []

  def drive(frames, **kw):
    for _ in range(frames):
      t.step(speed=10.0, curvature=0.005, **kw)
      seen.append(t.ci.CS.handover_log)
  drive(100)
  drive(40, driver=1.1)
  drive(20, driver=3.0)
  drive(500)
  states = [int(s['fmOverlapState']) for s in seen]
  order = [s for i, s in enumerate(states) if i == 0 or s != states[i - 1]]
  assert order in ([0, 1, 0, 2, 3, 0], [0, 1, 0, 1, 0, 2, 3, 0])  # the 3 Nm may build up torque for the frames before they release
  assert max(s['fmDriverTorque'] for s in seen) > 2.5 and 0.08 <= max(s['fmPushImpulse'] for s in seen) < 0.12
  assert {s['fmReleaseReason'] for s in seen} >= {IMPULSE}
  assert any(s['fmPreloadTorque'] for s in seen) and all(not s['fmPreloadTorque'] for s in seen if s['fmOverlapState'] != 1)
  assert LEAN not in {s['fmReleaseReason'] for s in seen}
