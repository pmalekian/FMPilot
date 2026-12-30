"""Angle-Torque Overlap (FM_AngleTorqueOverlap) in numbers: the driver's own torque, when a push adds up to a release, when the
torque under the angle builds up, and the blend back to openpilot's angle. The expected values are worked out here from the
design (deadband 1.25 Nm, 0.08 Nm*s, decay 0.0125 a frame, preload at 0.75 Nm, blend 0.5 s), not read from fm_overlap.py.
"""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from opendbc.car.rivian import steer_tune
from opendbc.car.rivian.values import RivianHandoverMode as Mode, RivianReleaseReason as Reason
from openpilot.sunnypilot.fm_tests.test_handover_parity import controller

MPH = 0.44704
OFF, PRELOAD, WAITING, BLENDING = range(4)


class Drive:
  """The car controller's hand-over alone, 10 ms at a time, with the car state given. The rack is Active 3 frames after angle is
  requested, never while torque is."""
  def __init__(self, mode=Mode.STOCK, tune=steer_tune.STOCK, **kw):
    self.c, self.eac_wait, self.speed, self.wheel, self.wanted, self.request = controller(mode, tune=tune, overlap=True, **kw), 0, 10.0, 0.0, 0.0, 0.5
    self.run(120, 0.0)
    assert self.c.angle_active and self.eac == 2

  def step(self, torque, *, left=False, right=False, touch=0, lat=True):
    c = self.c
    self.eac = 2 if self.eac_wait >= 3 else 1
    CS = NS(out=NS(steeringAngleDeg=self.wheel, steeringRateDeg=0.0, steeringTorque=torque, steeringPressed=abs(torque) > 1.0, vEgoRaw=self.speed,
                   vEgo=self.speed, aEgo=0.0, leftBlinker=left, rightBlinker=right, cruiseState=NS(enabled=True)),
            eac_status=self.eac, eac_error_code=0, hands_on_level=1, toi_active=c.torque_active, toi_fault=False,
            sccm_wheel_touch={'SCCM_WheelTouch_Calibration': 100, 'SCCM_WheelTouch_CapacitiveValue': touch, 'SCCM_WheelTouch_ResistiveValue': 0})
    c.VM.wanted = self.wanted
    c.update(CS, lat, NS(curvature=0.0, torque=self.request))
    self.eac_wait = self.eac_wait + 1 if c.angle_active and (self.eac == 2 or not c.toi_act_cmd) else 0
    return c

  def run(self, frames, torque, **kw):
    for _ in range(frames):
      self.step(torque, **kw)
    return self.c

  def push(self, torque, most=300, **kw):
    """Frames until torque takes the wheel, None if it doesn't."""
    for i in range(most):
      if self.step(torque, **kw).torque_active:
        return i + 1
    return None


# --- the driver's own torque ----------------------------------------------------------------------------------------------
@pytest.mark.parametrize('mode', list(Mode))
def test_observer_is_exact_on_a_still_wheel(mode):
  d = Drive(mode)
  d.wheel = d.wanted = 20.0
  d.run(200, 0.0)
  assert d.run(200, 1.1).driver_torque == pytest.approx(1.1, abs=0.02)


@pytest.mark.parametrize('mode', [Mode.STOCK, Mode.EVPILOT])
@pytest.mark.parametrize('degrees,hertz', [(3.0, 4.0), (6.0, 3.0), (2.0, 5.0)])
def test_a_wheel_shaken_by_the_rack_is_not_a_hand(mode, degrees, hertz):
  """What the torsion bar reads when the rack moves the column and nobody holds the wheel, from the equation of motion solved on
  its own (0.1 ms steps): J 0.0205, K 51, D 0.156, friction 0.141 Nm."""
  d, x, rate, seen, raw = Drive(mode), 0.0, 0.0, [], []
  d.speed, d.request = 4.0, 0.0
  for i in range(400):
    for k in range(100):
      s = (i + (k + 1) / 100) * 0.01
      column = math.radians(degrees) * math.sin(2 * math.pi * hertz * s) * min(s, 1.0)
      bar = 51.0 * (x - column)
      rate += (-bar - 0.156 * rate - 0.141 * math.tanh(rate / 0.0066)) / 0.0205 * 1e-4
      x += rate * 1e-4
    d.wheel = math.degrees(column)
    c = d.step(51.0 * (x - column))
    raw.append(abs(51.0 * (x - column)))
    seen.append(abs(c.driver_torque))
    assert c.angle_active and c.push_impulse == 0
  assert max(raw) > 0.9 and max(seen) < 0.5 * max(raw) + 0.1 and max(seen) < 1.25


# --- the release ----------------------------------------------------------------------------------------------------------
def expected_frames(torque):
  return math.ceil(0.08 / ((torque - 1.25) * 0.01) - 1e-9)


@pytest.mark.parametrize('side', [1, -1])
@pytest.mark.parametrize('torque,ms', [(1.5, 320), (2.0, 107), (3.0, 46), (3.9, 31)])
def test_a_steady_push_releases_when_it_adds_up(torque, ms, side):
  """1.5, 2 and 3 Nm: 320, 107 and 46 ms in the design, so by the 32nd, 11th and 5th frame."""
  d = Drive()
  frames = d.push(side * torque)
  assert abs(frames - expected_frames(torque)) <= 1 and abs(expected_frames(torque) * 10 - ms) < 10
  c = d.c
  assert int(c.release_reason) == Reason.IMPULSE and c.hands_off_frames == 0 and not c.angle_active and c.toi_act_cmd


@pytest.mark.parametrize('mode', list(Mode))
def test_no_release_inside_the_deadband(mode):
  d = Drive(mode)
  assert d.push(1.2, 1500) is None and d.push(-1.2, 500) is None
  assert d.c.push_impulse == 0


def test_the_impulse_against_a_reference():
  """Random torque: adds up over the deadband with its sign, shrinks by 0.0125 a frame inside it, and lets go at 0.08."""
  released = 0
  for seed in range(30):
    rng, d, want = np.random.default_rng(seed), Drive(), 0.0
    for i in range(400):
      if i % 6 == 0:
        torque = float(rng.uniform(-2.6, 2.6)) if rng.random() < 0.6 else 0.0
      c = d.step(torque)
      want = want + math.copysign(abs(torque) - 1.25, torque) * 0.01 if abs(torque) > 1.25 else math.copysign(max(abs(want) - 0.0125, 0), want)
      assert c.push_impulse == pytest.approx(want, abs=1e-3)
      if abs(abs(want) - 0.08) > 2e-3:
        assert c.torque_active == (abs(want) > 0.08), (seed, i)
      if c.torque_active:
        released += 1
        break
  assert 10 < released < 30


def test_short_pushes_with_pauses_do_not_add_up():
  d = Drive()
  for _ in range(20):
    assert d.push(2.0, 9) is None  # 0.0675
    assert d.push(0.0, 7) is None  # clears it


@pytest.mark.parametrize('mph,torque,left,right,releases', [
  (30, 2.0, True, False, False), (30, -2.0, False, True, False),  # towards the signal: a lane change
  (30, 2.0, False, True, True), (30, -2.0, True, False, True),
  (30, 2.0, False, False, True), (18, 2.0, True, False, True), (18, -2.0, False, True, True),
])
def test_a_push_towards_the_signal(mph, torque, left, right, releases):
  d = Drive()
  d.speed = mph * MPH
  d.run(60, 0.0)
  assert (d.push(torque, 150, left=left, right=right) is not None) == releases


@pytest.mark.parametrize('mode,reason', [(Mode.STOCK, Reason.DRIVER), (Mode.EVPILOT, Reason.DRIVER), (Mode.DD_ANGLE, Reason.DD_BACKSTOP)])
def test_the_modes_own_test_still_acts_towards_the_signal(mode, reason):
  d = Drive(mode)
  d.speed = 30 * MPH
  assert d.push(5.0, 60, left=True) is not None and int(d.c.release_reason) == reason


# --- the head start -------------------------------------------------------------------------------------------------------
MOST = 150  # frames with both requests on, the way down included
TUNES = {p: steer_tune.PRESETS[p] for p in sorted(steer_tune.PRESETS)}


def frames_up(up, down):
  """How long torque may build when the way back has to fit in: one more step up, the way down at the tune's step, 2 frames for a
  release past 90 deg."""
  return max(n for n in range(MOST) if n + math.ceil(up * (n + 1) / down) + 2 <= MOST)


def spells(on):
  edges = np.flatnonzero(np.diff(np.concatenate([[0], np.asarray(on, int), [0]])))
  return edges[1::2] - edges[::2]


def test_preload_start_and_end():
  """0.75 Nm after a 32 ms low-pass for 2 frames; 0.3 s after the push it comes down at the tune's step, to plain angle steering."""
  for torque in (0.7, 0.76, 1.0, 1.2):
    d, filtered, over, want = Drive(), 0.0, 0, None
    d.request = 0.9
    alpha = 0.01 / (0.032 + 0.01)
    for i in range(50):
      filtered += alpha * (torque - filtered)
      over = over + 1 if filtered > 0.75 else 0
      want = i if want is None and over == 2 else want
      c = d.step(torque)
      assert (c.driver_preload, c.torque_prearm, c.toi_act_cmd) == ((want is not None),) * 3, (torque, i)
      assert c.angle_active and not c.torque_active
    if want is None:
      assert torque == 0.7
      continue
    assert c.torque_cmd == 3 * (50 - want)  # stock: 3 a frame from 0
    down = []
    while d.step(0.0).driver_preload:
      down.append(d.c.torque_cmd)
      assert len(down) < MOST
    turn = len(down) - 1 - int(np.argmax(down[::-1]))
    assert 29 <= turn + 1 <= 45 and (np.diff(down[turn:]) <= 0).all() and np.diff(down[turn:]).min() == -5
    assert not (d.c.torque_prearm or d.c.toi_act_cmd or d.c.torque_cmd) and d.c.angle_active


@pytest.mark.parametrize('wheel', [0.0, 120.0], ids=['', 'past 90 deg'])
@pytest.mark.parametrize('preset', TUNES)
@pytest.mark.parametrize('mode', list(Mode))
def test_both_requests_for_a_second_and_a_half_at_most(mode, preset, wheel):
  """A push that never adds up to a release: torque builds, comes back to nothing within 1.5 s, the request goes off, and it starts
  over. Angle steers all along."""
  tune = TUNES[preset]
  d = Drive(mode, tune)
  d.speed, d.request = 5.0, 1.4
  while d.wheel < wheel:  # slowly: the steering wheel's inertia isn't in the torque here
    d.wheel = d.wanted = d.wheel + 0.2
    d.run(1, 0.0)
  d.run(150, 0.0)
  on, torque, sent = [], [], []
  for _ in range(1000):
    c = d.step(1.1)
    on.append(c.toi_act_cmd or c.torque_prearm)
    torque.append(abs(c.torque_cmd))
    sent.append(c.apply_angle_last)
    assert c.angle_active and not c.torque_active
  length = spells(on)[:-1]  # the last one is cut by the end
  up = frames_up(tune.steer_delta_up(5.0), tune.delta_down)
  assert len(length) >= 6 and length.max() <= MOST, length
  # and uses the time: 92 frames up on Stock, 276 counts. The low-pass and the panda's real-time limit cost FM Max some of its steps
  assert length.min() >= MOST - 12 and 0.85 * up * tune.steer_delta_up(5.0) <= max(torque) <= (up + 2) * tune.steer_delta_up(5.0)
  assert np.ptp(sent) < 1e-6
  while d.step(0.0).driver_preload:
    pass
  c = d.run(30, 0.0)
  assert not (c.toi_act_cmd or c.torque_prearm or c.torque_cmd) and c.angle_active and d.eac == 2


def test_nothing_is_left_on_when_lateral_stops_or_the_rack_drops():
  for ending in ('lateral', 'rack', 'forced'):
    d = Drive()
    d.run(60, 1.1)
    assert d.c.driver_preload and d.c.torque_cmd
    if ending == 'lateral':
      c = d.step(1.1, lat=False)
      assert not c.toi_act_cmd and not c.torque_prearm and not c.driver_preload
    elif ending == 'rack':
      d.eac_wait = 0
      c = d.step(1.1)
      assert not c.driver_preload and not c.torque_prearm
    else:
      d.c.low_speed_force = True
      c = d.step(1.1)
      assert not c.driver_preload


# --- the way back ---------------------------------------------------------------------------------------------------------
def jerk_s(x):
  return x ** 3 * (10 - 15 * x + 6 * x ** 2)


@pytest.mark.parametrize('gap', [-7.8, 4.0, 1.0])
@pytest.mark.parametrize('mode', [Mode.STOCK, Mode.EVPILOT])
def test_the_blend(mode, gap):
  """Waits at the wheel, then min-jerk to the target: starts and ends with no rate, never turns round, peak 1.875 * gap / 0.5 s."""
  d = Drive(mode)
  d.speed = 6.0  # where the limiters leave it alone
  assert d.push(3.0) is not None
  d.wanted = gap
  for _ in range(400):
    if d.step(0.0).angle_active:
      break
  sent, states = [d.c.apply_angle_last], [d.c.handover_log()['fmOverlapState']]
  for _ in range(70):
    c = d.step(0.0)
    sent.append(c.apply_angle_last)
    states.append(c.handover_log()['fmOverlapState'])
  waiting = states.index(BLENDING) if BLENDING in states else None
  assert states[0] == WAITING and waiting == 3 and states[-1] == OFF
  assert sent[:waiting + 1] == pytest.approx([0.0] * (waiting + 1), abs=1e-9)
  blend = np.array(sent[waiting:waiting + 51])
  np.testing.assert_allclose(blend, gap * jerk_s(np.arange(51) / 50), atol=0.03)
  rate = np.diff(blend) * 100
  assert (rate * np.sign(gap) >= -1e-6).all() and np.abs(rate).max() == pytest.approx(1.875 * abs(gap) / 0.5, rel=0.02)
  assert abs(rate[0]) < 0.02 * np.abs(rate).max() and abs(rate[-1]) < 0.02 * np.abs(rate).max()
  assert sent[waiting + 50:] == pytest.approx([gap] * len(sent[waiting + 50:]), abs=1e-6)


def test_the_blend_follows_a_moving_target():
  d = Drive()
  d.speed = 6.0
  d.push(3.0)
  d.wanted = 5.0
  while not d.step(0.0).angle_active:
    pass
  while d.c.handover_log()['fmOverlapState'] != BLENDING:
    d.step(0.0)
  offset = 0.0 - d.wanted
  for i in range(1, 60):
    d.wanted += 0.05
    c = d.step(0.0)
    assert c.apply_angle_last == pytest.approx(d.wanted + offset * (1 - jerk_s(min(i / 50, 1.0))), abs=0.02), i


@pytest.mark.parametrize('mode', [Mode.STOCK, Mode.EVPILOT])
def test_no_wait_or_blend_when_engaging(mode):
  d = Drive(mode)
  d.run(20, 0.0, lat=False)
  d.wanted = 3.0
  states = []
  for _ in range(20):
    d.step(0.0)
    states.append(d.c.handover_log()['fmOverlapState'])
  assert set(states) == {OFF} and d.c.apply_angle_last == pytest.approx(3.0, abs=0.01)
