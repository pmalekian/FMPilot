"""The hand-over modes (FM_HandoverMode: 0 AdventurePilot, 1 DD-Angle, 2 EVPilot) and Assist Yield, closed loop through the
real panda safety code. That the two ported modes decide like their forks is test_handover_parity.py, that mode 0 is clean
AdventurePilot test_stock_equivalence.py. The rack is the strict one: it goes Active on angle only with ACM_FeatureStatus 2 and
no torque request.
"""
import numpy as np
import pytest

from openpilot.sunnypilot.fm_tests import drives, truck
from openpilot.sunnypilot.fm_tests.test_closed_loop import CASES, TUNES, check, own_params, settings  # noqa: F401

STOCK, DD, EVP = MODES = (0, 1, 2)
MODE_TUNES = ('stock', 'fm_max', 'fm_max_v2')
NONE, DRIVER, DROPOUT, FORCED, START, LEAN, YANK, BACKSTOP, LEVEL, CRAWL, ABORTED = 0, 1, 3, 4, 5, 6, 7, 8, 9, 10, 11
HAND = 100  # capacitive value of a hand that is there; AdventurePilot and EVPilot need over 90, DD-Angle over 70


def build(mode, tune='stock', speed=10.0, *, assist=False, **kw):
  extra = kw.pop('extra', {})
  return truck.Truck(truck.DUAL, settings(tune, FM_HandoverMode=mode, FM_AssistYield=assist, **extra), speed=speed, strict_rack=True, **kw)


def checked(t, mode, tune, what=''):
  assert int(t.erc.handover_mode) == mode
  return check(t, tune, f'mode {mode} {tune} {what}', resumes=mode == DD)


def until_angle(t, most=900, **kw):
  """Drive on until angle has the wheel again: the frames it took."""
  for i in range(most):
    t.step(**{k: v(i) if callable(v) else v for k, v in kw.items()})
    if t.erc.angle_active:
      return i + 1
  raise AssertionError(f'still on torque after {most} frames at {t.speed} m/s, wheel {t.angle:.0f}')


# --- who gets the wheel, and when ----------------------------------------------------------------------------------------
# name: (Nm, frames, hand sensed). For each mode why it lets go, None: it doesn't
PUSHES = {
  'resting hand': (0.5, 300, HAND),
  'push 1.5 Nm': (1.5, 200, HAND),
  'yank 3 Nm': (3.0, 15, HAND),
  'grab 5 Nm': (5.0, 100, HAND),
  'push 1.5 Nm, no hand sensed': (1.5, 200, 0),
  'grab 5 Nm, no hand sensed': (5.0, 100, 0),
}
TAKES = {  # reason, and by which frame of the push at the latest
  STOCK: {'push 1.5 Nm': (DRIVER, 8), 'yank 3 Nm': (DRIVER, 8), 'grab 5 Nm': (DRIVER, 8), 'grab 5 Nm, no hand sensed': (DRIVER, 8)},
  DD: {'push 1.5 Nm': (LEAN, 42), 'yank 3 Nm': (YANK, 4), 'grab 5 Nm': (YANK, 4), 'grab 5 Nm, no hand sensed': (BACKSTOP, 18)},
  EVP: {'push 1.5 Nm': (DRIVER, 8), 'yank 3 Nm': (DRIVER, 8), 'grab 5 Nm': (DRIVER, 8), 'grab 5 Nm, no hand sensed': (DRIVER, 8)},
}


@pytest.mark.parametrize('speed', [3.0, 8.0, 15.0, 25.0])
@pytest.mark.parametrize('tune', MODE_TUNES)
@pytest.mark.parametrize('mode', MODES)
def test_taking_the_wheel_and_giving_it_back(mode, tune, speed):
  t = build(mode, tune, speed)
  lac, bend = t.lac, min(1.2 / speed ** 2, 0.003)
  t.run(120, speed=speed, curvature=bend)
  assert t.erc.angle_active and t.eac == 2
  for with_the_car in (True, False):
    for name, (nm, frames, hand) in PUSHES.items():
      side = -1 if with_the_car else 1  # curvature is positive right, driver torque positive left
      reason, latest = TAKES[mode].get(name, (None, 0))
      if mode == DD and speed < 4.17 and hand:
        reason, latest = reason if name != 'resting hand' else CRAWL, latest or 60
      t.run(30, speed=speed, curvature=bend, hands=hand)  # it lands on the wheel first
      took, why = None, NONE
      for i in range(frames):
        t.step(speed=speed, curvature=bend, driver=side * nm, hands=hand)
        if t.erc.torque_active and took is None:
          took, why = i + 1, int(t.erc.release_reason)
      what = f'{name}, {"with" if with_the_car else "against"} the car'
      if reason is None:
        assert took is None and t.erc.angle_active, (what, took, why)
      elif reason != CRAWL and mode == DD and speed < 4.17:  # at a crawl the hand alone may be first
        assert took is not None and why in (reason, CRAWL), (what, took, why)
      else:
        assert took is not None and took <= latest and why == reason, (what, took, why)
      back = until_angle(t, speed=speed, curvature=bend)
      if reason is not None and mode != DD:  # EVPilot gives it back a quarter of a second sooner
        assert back >= {STOCK: 100, EVP: 75}[mode], (what, back)
      t.run(110, speed=speed, curvature=bend)  # past DD-Angle's soft start
      assert t.erc.angle_active and t.eac == 2 and int(t.erc.release_reason) == NONE
  x = checked(t, mode, tune, f'at {speed}')
  assert x['torque_active'].any() and t.lac is lac


@pytest.mark.parametrize('tune', MODE_TUNES)
@pytest.mark.parametrize('name', CASES)
@pytest.mark.parametrize('mode', [DD, EVP])
def test_fallbacks(mode, name, tune):
  """EPAS dropout, a late rack, Always-Torque Below Speed, the wheel icon and the way back, as test_closed_loop has them for mode 0."""
  options, extra, *_ = drives.DRIVES[name]
  t = build(mode, tune, extra=extra, **options)
  lac, reasons = t.lac, set()
  for _ in drives.drive(t, name):
    reasons.add(int(t.erc.release_reason))
    assert [d for a, d, b in t.sends if (a, b) in ((0x110, 0), (0x110, 4))] == [d for a, d, b in t.sends if (a, b) == (0x110, 0)] * 2
  x = checked(t, mode, tune, name)
  assert t.lac is lac and x['angle_active'][-1] and t.eac == 2
  expected = {'epas_dead': DROPOUT, 'late_rack': START, 'error_at_start': START, 'below_speed': FORCED, 'below_speed_tight': FORCED, 'icon_tap': FORCED}
  assert name.startswith('override') or expected[name] in reasons, reasons
  if name in ('below_speed', 'below_speed_tight', 'icon_tap'):
    assert x['overlap'].sum() > 10 and t.erc.prearm_last_outcome == 'reached'


def held_by_torque(t, share, frames, speed, driver=0.0, hands=0):
  """Torque asked for as a share of the scale, with openpilot wanting the very angle the wheel is at."""
  for i in range(frames):
    wanted = -t.vm.calc_curvature(np.radians(t.angle), max(t.speed, 0.1), 0.0)
    t.step(speed=speed(i) if callable(speed) else speed, curvature=float(wanted), torque=share, driver=driver, hands=hands)
    yield i


@pytest.mark.parametrize('tune', MODE_TUNES)
@pytest.mark.parametrize('mode', MODES)
@pytest.mark.parametrize('speed,share,hold', [
  (3.0, 0.7, 200), (6.0, 1.6, 200), (6.0, 1.6, 62), (6.0, -1.6, 75), (9.0, 1.6, 200), (15.0, 0.6, 200), (25.0, 0.5, 200),
])
def test_taking_it_again_right_after(speed, share, hold, mode, tune):
  """0.2 s after angle got the wheel back, with whatever torque there was: DD-Angle resumes it. Past 90 deg at the lowest
  speeds, and with torque still building up (the short holds)."""
  resumed, kept, wheel = [], 0, 0
  for phase in range(4):
    t = build(mode, tune, speed, phase=phase * 23, driver_lag=(0, 1, 3, 5)[phase])  # the panda reads his torque first
    t.run(60, speed=speed)
    for _ in held_by_torque(t, share, 20, speed, driver=5.0 * np.sign(share), hands=HAND):
      pass
    assert t.erc.torque_active
    for _ in held_by_torque(t, share, hold + 700, speed):
      if t.erc.angle_active:
        break
    if not t.erc.angle_active:  # AdventurePilot and EVPilot give nothing back past 25 deg
      assert mode != DD and abs(t.angle) > 25
      checked(t, mode, tune, 'deep')
      continue
    before = next(v for v in reversed(t.trace()['torque']) if v)
    for _ in held_by_torque(t, share, 20 - 4 * phase, speed):
      pass
    for _ in held_by_torque(t, share, 60, speed, driver=5.0 * np.sign(share), hands=HAND):
      pass
    x = checked(t, mode, tune, f'again at {speed}, {share}')
    start = np.flatnonzero(np.diff(x['torque_active']) > 0)[-1] + 1
    first = x['torque_limited'][start]
    resumed.append(mode == DD and abs(first) > TUNES[tune].step(speed))
    if resumed[-1]:
      assert abs(first - before) <= 8, (before, first)
      kept, wheel = max(kept, abs(first)), max(wheel, abs(x['angle'][start]))
    else:
      assert abs(first) <= TUNES[tune].step(speed), first
  assert any(resumed) == (mode == DD), resumed
  if mode == DD and speed == 6.0 and hold == 200:  # all of it, past 90 deg
    assert kept >= TUNES[tune].cap(speed) * (0.94 if tune == 'stock' else 0.98) and wheel > 90, (kept, wheel)


@pytest.mark.parametrize('accel', [0.0, 3.0, 9.0])
@pytest.mark.parametrize('tune', MODE_TUNES)
@pytest.mark.parametrize('mode', [DD, EVP])
def test_giving_it_back_deep_in_a_turn(mode, tune, accel):
  """Hands off at wheel angles up to the panda's limit and past it, while the truck speeds up."""
  most, back = 0.0, 0
  for speed in (2.0, 4.0, 6.0, 9.0, 13.0, 20.0):
    for share in (0.25, 0.6, 1.0, -1.5):
      t = build(mode, tune, speed)
      t.run(60, speed=speed)
      for _ in held_by_torque(t, share, 150, speed, driver=3.0 * np.sign(share), hands=HAND):
        pass
      for _ in held_by_torque(t, share, 260, lambda i, v=speed: min(v + accel * 0.01 * i, 30.0)):
        if t.erc.angle_active:
          most, back = max(most, abs(t.angle)), back + 1
          break
      for _ in held_by_torque(t, share, 12, lambda i, v=t.speed: min(v + accel * 0.01 * i, 30.0)):
        pass
      checked(t, mode, tune, f'{speed} m/s, {share}, {accel} m/s2')
  assert back >= 6 and (most > {0.0: 60, 3.0: 40, 9.0: 14}[accel] if mode == DD else most <= 25), (back, most)


@pytest.mark.parametrize('speed,accel', [(8.0, 0.0), (12.0, 0.0), (20.0, 0.0), (8.0, 4.0), (12.0, 4.0)])
@pytest.mark.parametrize('mode', [DD, EVP])
def test_never_back_to_an_angle_the_panda_refuses(mode, speed, accel):
  """The wheel held where the panda allows no angle at this speed, hands off: torque goes on until it is inside again."""
  t = build(mode, 'fm_max', speed)
  t.run(60, speed=speed)

  def hold(share, frames, v0, **kw):  # share of the angle for 3.6 m/s^2, about the panda's limit
    for i in range(frames):
      v = v0 + accel * 0.01 * i
      t.angle, t.rate = float(share * t.erc.VM_safety.get_steer_from_curvature(3.6 / v ** 2, v, 0.0) * 57.3), 0.0
      t.step(speed=v, curvature=float(-t.vm.calc_curvature(np.radians(t.angle), v, 0.0)), torque=0.5, **kw)
      yield

  for _ in hold(1.25, 30, speed, driver=5.0, hands=HAND):
    pass
  assert t.erc.torque_active
  for _ in hold(1.25, 160, t.speed):
    assert t.erc.torque_active and not t.erc.angle_active and not t.refused
  if accel == 0:
    for _ in hold(0.8, 200, t.speed):
      if t.erc.angle_active:
        break
    assert t.erc.angle_active == (mode == DD or abs(t.angle) < 25)
  assert not t.refused


@pytest.mark.parametrize('overlap', [False, True], ids=['', 'overlap'])
@pytest.mark.parametrize('speed,wheel', [(26.0, 22.0), (23.5, 24.8), (30.0, 17.0)])
@pytest.mark.parametrize('mode', MODES)
def test_hands_off_past_the_pandas_limit_on_the_highway(mode, speed, wheel, overlap):
  """Under AdventurePilot's 25 deg, past what the panda takes at this speed. Clean AdventurePilot hands back and has its first angle
  frames refused; here torque steers on until the wheel is inside, in Stock mode too (approved by Frankie, Dec 29, 2026)."""
  t = build(mode, 'stock', speed, extra={'FM_AngleTorqueOverlap': overlap})
  t.run(60, speed=speed)

  def hold(angle, frames, **kw):
    for _ in range(frames):
      t.angle, t.rate = angle, 0.0
      t.step(speed=speed, curvature=float(-t.vm.calc_curvature(np.radians(angle), speed, 0.0)), torque=0.5, **kw)
      yield
  for _ in hold(wheel, 40, driver=5.0, hands=HAND):
    pass
  assert t.erc.torque_active
  for _ in hold(wheel, 400):
    assert t.erc.torque_active and not t.erc.angle_active and t.erc.toi_act_cmd and not t.refused
  assert abs(t.erc.torque_cmd) > 100
  for _ in hold(wheel * 0.7, 250):
    if t.erc.angle_active:
      break
  assert t.erc.angle_active
  t.run(60, speed=speed, curvature=0.002)
  checked(t, mode, 'stock', f'{speed} m/s, {wheel} deg')
  assert t.eac == 2


# --- DD-Angle's own way back ----------------------------------------------------------------------------------------------
def test_dd_torque_steers_until_angle_takes_over():
  t = build(DD, 'fm_max', 10.0)
  t.run(120, speed=10.0, curvature=0.008)
  t.run(60, speed=10.0, curvature=0.008, driver=-4.0, hands=HAND)
  until_angle(t, speed=10.0, curvature=0.008)
  t.run(100, speed=10.0, curvature=0.008)
  x, preparing, status = checked(t, DD, 'fm_max'), np.array(t.preparing), np.array(t.feature_status)
  back = np.flatnonzero(np.diff(x['angle_active']) > 0)[-1] + 1
  lead = np.flatnonzero(preparing[:back])
  assert lead[-1] == back - 1 and 6 <= len(lead) <= 40 and (np.abs(x['torque'][lead]) > 20).all()
  assert x['torque'][back] == 0 and status[back - 7:back + 1].tolist() == [2] * 8
  assert np.diff(np.flatnonzero(np.diff(status))).min() > 25  # the EPAS latches an error on two quick changes
  # then the angle command speeds up over 0.8 s
  steps = np.abs(np.diff(x['angle_command'][back - 1:back + 80]))
  follows = np.array([2 in t.waiting[i - 1:i + 1] for i in range(back, back + 80)])  # Angle-Torque Overlap: at the wheel until the rack is on
  assert (follows | (steps <= 0.25 + 2.25 * np.arange(1, len(steps) + 1) / 80 + 1e-6)).all() and follows.sum() <= 5


def test_dd_a_push_while_it_prepares_keeps_torque():
  t = build(DD, 'stock', 10.0)
  t.run(120, speed=10.0, curvature=0.008)
  t.run(60, speed=10.0, curvature=0.008, driver=-4.0, hands=HAND)
  while not t.preparing[-1]:
    t.step(speed=10.0, curvature=0.008)
    assert len(t.preparing) < 900
  t.run(3, speed=10.0, curvature=0.008, driver=1.2)
  assert t.erc.torque_active and int(t.erc.release_reason) == ABORTED and not t.erc.angle_active
  until_angle(t, speed=10.0, curvature=0.008)
  checked(t, DD, 'stock')


def test_dd_target_holds_still_under_force():
  """Sustained 2.7 Nm with no sign of a hand: too little to let go, enough to stop the angle moving on for half a second."""
  t = build(DD, 'stock', 9.0)
  t.run(150, speed=9.0)
  t.run(120, speed=9.0, curvature=lambda i: 0.0003 * i, driver=2.7, hands=0)
  x = checked(t, DD, 'stock')
  still = np.diff(x['angle_command'][150:]) == 0
  assert x['angle_active'][150:].all() and still[5:50].all() and not still[60:].any()


# --- EVPilot's start -------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize('mode', MODES)
def test_starting_with_the_wheel_pushed(mode):
  """Lateral starts while the driver pushes with no hand sensed: EVPilot begins on torque, AdventurePilot and DD-Angle on angle."""
  t = build(mode, 'stock', 14.0)
  t.run(60, speed=14.0, lat=False, driver=1.4)
  t.run(20, speed=14.0, driver=1.4)
  assert t.erc.torque_active == (mode == EVP) and (mode != EVP or int(t.erc.release_reason) == START)
  until_angle(t, speed=14.0)
  t.run(60, speed=14.0)
  checked(t, mode, 'stock')
  assert t.eac == 2


# --- Assist Yield ----------------------------------------------------------------------------------------------------------
def tightening(mode, assist, tune='stock', *, speed=5.0, share=0.5, nm=2.0, only_torque=False, past=True):
  """openpilot's torque turns the wheel, then wants it back while the driver goes on into the turn."""
  t = build(mode, tune, speed, assist=assist, extra={'RivianEnableAngleSteering': not only_torque})
  for _ in held_by_torque(t, 0.0, 60, speed):
    pass
  for _ in held_by_torque(t, share, 160, speed, driver=nm * np.sign(share), hands=HAND):
    pass
  turned = abs(t.angle)
  aim = -t.vm.calc_curvature(np.radians(t.angle * (0.5 if past else 1.5)), speed, 0.0)
  t.run(150, speed=speed, curvature=float(aim), torque=-share, driver=nm * np.sign(share), hands=HAND)
  return t, turned


@pytest.mark.parametrize('tune', MODE_TUNES)
@pytest.mark.parametrize('side', [1, -1])
@pytest.mark.parametrize('only_torque', [False, True], ids=['angle', 'torque only'])
@pytest.mark.parametrize('mode', MODES)
def test_assist_yield(mode, only_torque, side, tune):
  (off, turned), (on, _) = (tightening(mode, assist, tune, share=0.5 * side, only_torque=only_torque) for assist in (False, True))
  assert turned > 30 and on.erc.torque_active
  a, b = checked(off, mode, tune, 'yield off'), checked(on, mode, tune, 'yield on')
  assert a['torque'][-1] * side < -20  # without it the wheel is pulled back
  assert not b['torque'][-90:].any()
  assert (b['torque'] * side >= -8).all()  # never more than the last step through zero
  assert float(on.erc.yield_scale) == 0.0 and float(off.erc.yield_scale) == 1.0


@pytest.mark.parametrize('case', [{'speed': 9.6}, {'share': 0.02, 'nm': 1.2, 'speed': 8.0}, {'nm': 0.8}, {'past': False}],
                         ids=['over 9 m/s', 'under 30 deg', 'not pressed', 'short of the target'])
def test_assist_yield_leaves_the_rest_alone(case):
  if case.get('nm') == 0.8:
    case = {**case, 'only_torque': True}
  (off, turned), (on, _) = (tightening(STOCK, assist, **case) for assist in (False, True))
  assert (turned < 30) == ('share' in case)
  assert np.array_equal(np.array(off.log), np.array(on.log)) and off.erc.torque_active


@pytest.mark.parametrize('mode', MODES)
def test_assist_yield_never_adds_torque(mode):
  """Random driving under 9 m/s, frame by frame against the same truck without it: less torque or the same, never refused."""
  yields = 0
  for seed in range(3):
    t, rng, ask, hand = build(mode, 'fm_max', 5.0, assist=True, phase=seed * 7), np.random.default_rng(seed), 0.0, 0.0
    seen, limits = [], t.erc._yield_to_driver

    def watch(CS, wanted, seen=seen, limits=limits):
      given = limits(CS, wanted)
      seen.append((wanted, given))
      return given
    t.erc._yield_to_driver = watch
    for i in range(1500):
      if i % 50 == 0:
        ask, hand = float(rng.uniform(-1.5, 1.5)), float(rng.choice((0.0, rng.uniform(-5, 5))))
      t.step(speed=float(np.interp(i, [0, 700, 1500], [2, 8.5, 3])), curvature=0.05 * np.sin(i / 90), torque=ask, driver=hand, hands=HAND * (hand != 0))
    checked(t, mode, 'fm_max', f'seed {seed}')
    assert all(given in (0, wanted) for wanted, given in seen)
    yields += sum(given != wanted for wanted, given in seen)
  assert yields > 50


# --- settings -------------------------------------------------------------------------------------------------------------
def test_the_mode_is_read_once():
  t = build(EVP)
  t.params.put('FM_HandoverMode', 1, block=True)
  t.params.put_bool('FM_AssistYield', True, block=True)
  t.run(120)
  assert int(t.erc.handover_mode) == EVP and not t.erc.assist_yield


@pytest.mark.parametrize('stored', [3, 7, -1])
def test_an_unknown_mode_is_adventurepilots(stored):
  assert int(build(stored).erc.handover_mode) == STOCK


@pytest.mark.parametrize('mode', MODES)
def test_logged(mode):
  t = build(mode, 'stock', 14.0)
  t.run(100, speed=14.0)
  t.run(60, speed=14.0, driver=5.0, hands=HAND)
  cs_sp = t.ci.update([(2_000_000_000 + t.n * 10_000_000, [])])[1]
  assert (cs_sp.fmHandoverMode, cs_sp.fmReleaseReason, cs_sp.fmAssistYield) == (mode, int(t.erc.release_reason), 1.0)
  assert cs_sp.fmReleaseReason == (YANK if mode == DD else DRIVER)
  assert (cs_sp.fmDriverTorque != 0) == (mode == EVP)


# --- the one change to AdventurePilot's own hand-over -----------------------------------------------------------------------
@pytest.mark.parametrize('ended_by', ['speed', 'icon'])
@pytest.mark.parametrize('mode', MODES)
def test_an_overlap_cut_short_is_cancelled(mode, ended_by):
  """Nothing forces torque any more before torque could carry the wheel: Always-Torque Below Speed (15 mph) and the truck goes
  on past 18 mph, or the icon switched back. The torque request that was building up under the angle must end, or the rack
  refuses angle after the next grab and the two take turns. Clean AdventurePilot 7176ee58a leaves it on."""
  t = build(mode, 'stock', 9.0, extra={'RivianAngleSteerMinSpeed': 15 if ended_by == 'speed' else 0})
  t.run(200, speed=lambda i: max(9.0 - 0.012 * i, 6.8), curvature=0.04)
  assert t.erc.angle_active and t.eac == 2
  forced = lambda: t.erc.low_speed_force or t.erc.force_torque  # noqa: E731
  if ended_by == 'icon':
    toggle = t.ci.CC._angle_toggle
    toggle.update = lambda *_: True
  for _ in range(60):
    t.step(speed=6.5, curvature=0.04, torque=-0.9)
    if t.erc.torque_prearm and abs(t.erc.torque_cmd) > 20:
      break
  assert t.erc.torque_prearm and t.erc.angle_active and t.erc.toi_act_cmd and forced()
  if ended_by == 'icon':
    toggle.update = lambda *_: False
  after = 0
  for i in range(120):
    t.step(speed=min(6.5 + 0.25 * i, 10.0), curvature=0.008 if after else 0.04, torque=None if after else -0.9)
    after += not forced()
    if after >= 2:
      assert t.preload[-1] or (not t.erc.toi_act_cmd and not t.erc.torque_cmd and t.erc.angle_active), i
  assert after > 90 and t.eac == 2
  n = len(t.log)
  t.run(60, speed=10.0, curvature=0.008, driver=-5.0, hands=HAND)
  t.run(1200, speed=10.0, curvature=0.008)
  x = checked(t, mode, 'stock', ended_by)
  assert np.flatnonzero(np.diff(x['torque_active'][n:])).size == 2 and t.eac == 2  # to torque once, back to angle once
