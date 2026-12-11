"""FM Pilot Curb Guard on EVPilot's angle steering (fm_curb_guard.py)."""
from types import SimpleNamespace

import pytest

from opendbc.car.rivian.fm_curb_guard import (CURB_CLEAR_FRAMES, CURB_HOLD_DEFAULT_M, CURB_MAX_SPEED, CURB_SLOW_DEFAULT_M,
                                              CurbGuard, curb_distances)

FAR = 5.1


def cs(v=2.0, left=False, right=False, **sensors):
  base = {"PAM_FrontLeftSide": FAR, "PAM_FrontLeftCorner": FAR, "PAM_FrontRightSide": FAR, "PAM_FrontRightCorner": FAR}
  base.update(sensors)
  return SimpleNamespace(out=SimpleNamespace(vEgoRaw=v, leftBlinker=left, rightBlinker=right), park_sensors=base)


def run(guard, frames, state, start=0.0, rate=1.0, active=True, sign=-1):
  """Path turning into the turn by `rate` deg per frame from `start`; returns the sent angles."""
  sent, last = [], start
  for i in range(frames):
    desired = start + sign * rate * (i + 1)
    last = guard.update(state, active, desired, last)
    sent.append(last)
  return sent


def guard_on():
  g = CurbGuard()
  g.enabled = True
  return g


def test_off_passes_through():
  g = CurbGuard()
  assert run(g, 50, cs(PAM_FrontRightSide=0.2), start=-20.0) == [-20.0 - (i + 1) for i in range(50)]


def test_clear_sensors_pass_through():
  assert run(guard_on(), 50, cs(), start=-20.0) == [-20.0 - (i + 1) for i in range(50)]


def test_right_turn_holds_within_stop_distance():
  g = guard_on()
  sent = run(g, 100, cs(PAM_FrontRightSide=0.3), start=-20.0)
  assert sent[-1] == pytest.approx(sent[0])  # held at the first frame's angle
  assert g.limiting


def test_hold_never_unwinds():
  g = guard_on()
  run(g, 10, cs(PAM_FrontRightCorner=0.3), start=-20.0)
  held = g.limit
  # the path straightens (still a right turn): the command follows it out, never past it
  last = held
  for i in range(30):
    desired = held + 0.5 * (i + 1)
    last = g.update(cs(PAM_FrontRightCorner=0.3), True, desired, last)
    assert s_between(held, last, desired)
  assert last == pytest.approx(held + 15.0)


def s_between(held, sent, desired):
  return held - 1e-9 <= sent <= desired + 1e-9


def test_slow_zone_scales_the_step():
  g = guard_on()
  sent = run(g, 20, cs(PAM_FrontRightSide=1.25), start=-20.0)  # halfway between Hold At 0.9 and Slow From 1.6
  steps = [b - a for a, b in zip(sent, sent[1:], strict=False)]
  assert all(s == pytest.approx(-0.5) for s in steps)


def test_left_and_right_share_one_slow_distance():
  sent = run(guard_on(), 20, cs(PAM_FrontLeftSide=1.25), start=20.0, sign=1)
  steps = [b - a for a, b in zip(sent, sent[1:], strict=False)]
  assert all(s == pytest.approx(0.5) for s in steps)


def test_defaults_are_the_sliders_defaults():
  g = CurbGuard()
  assert (g.slow_m, g.hold_m) == (CURB_SLOW_DEFAULT_M, CURB_HOLD_DEFAULT_M) == (1.6, 0.9)
  # 0.85 m holds now (the old fixed 0.5 m didn't); 1.7 m is outside the slow zone
  sent = run(guard_on(), 30, cs(PAM_FrontRightSide=0.85), start=-20.0)
  assert sent[-1] == pytest.approx(sent[0])
  assert run(guard_on(), 20, cs(PAM_FrontRightSide=1.7), start=-20.0)[-1] == pytest.approx(-40.0)


def test_slider_distances_are_used():
  g = guard_on()
  g.set_distances(1.0, 0.5)
  sent = run(g, 20, cs(PAM_FrontRightSide=0.75), start=-20.0)  # halfway between 0.5 and 1.0
  steps = [b - a for a, b in zip(sent, sent[1:], strict=False)]
  assert all(s == pytest.approx(-0.5) for s in steps)
  g = guard_on()
  g.set_distances(1.0, 0.5)
  assert run(g, 20, cs(PAM_FrontRightSide=0.85), start=-20.0)[-1] < -20.0 - 1.0  # 0.85 no longer holds


@pytest.mark.parametrize("slow, hold, expected", [
  (1.6, 0.9, (1.6, 0.9)),
  (5.0, 0.1, (3.0, 0.3)),      # each clipped to its range
  (0.8, 1.5, (0.8, 0.6)),      # Hold At kept 0.2 m inside Slow From
  (1.0, 0.9, (1.0, 0.8)),
  ("1.2", "0.7", (1.2, 0.7)),  # params can hand back strings
  (None, 0.9, (1.6, 0.9)),     # unreadable -> defaults
  (float("nan"), 0.9, (1.6, 0.9)),
])
def test_curb_distances(slow, hold, expected):
  assert curb_distances(slow, hold) == pytest.approx(expected)


def test_release_needs_hold_plus_margin():
  g = guard_on()
  run(g, 10, cs(PAM_FrontRightSide=0.5), start=-20.0)
  held = g.limit
  last = held
  for _ in range(CURB_CLEAR_FRAMES + 10):  # 1.05 m is past Hold At but not past 0.9 + 0.2
    last = g.update(cs(PAM_FrontRightSide=1.05), True, -60.0, last)
  assert g.limit == held
  for _ in range(CURB_CLEAR_FRAMES + 1):
    last = g.update(cs(PAM_FrontRightSide=1.15), True, -60.0, last)
  assert g.limit is None


def test_squeeze_lets_openpilot_steer():
  sent = run(guard_on(), 30, cs(PAM_FrontRightSide=0.3, PAM_FrontLeftSide=0.8), start=-20.0)
  assert sent[-1] == pytest.approx(-50.0)


def test_outside_sensor_is_ignored():
  assert run(guard_on(), 30, cs(PAM_FrontLeftSide=1.2), start=-20.0)[-1] == pytest.approx(-50.0)


def test_above_10_mph_does_nothing():
  sent = run(guard_on(), 30, cs(v=CURB_MAX_SPEED + 0.1, PAM_FrontRightSide=0.3), start=-20.0)
  assert sent[-1] == pytest.approx(-50.0)


def test_not_on_angle_does_nothing():
  sent = run(guard_on(), 30, cs(PAM_FrontRightSide=0.3), start=-20.0, active=False)
  assert sent[-1] == pytest.approx(-50.0)


def test_zero_reading_is_not_a_reading():
  assert run(guard_on(), 30, cs(PAM_FrontRightSide=0.0), start=-20.0)[-1] == pytest.approx(-50.0)


def test_no_sensor_data_does_nothing():
  g = guard_on()
  state = cs()
  state.park_sensors = None
  assert run(g, 30, state, start=-20.0)[-1] == pytest.approx(-50.0)


def test_releases_after_clear_and_eases_back():
  g = guard_on()
  sent = run(g, 20, cs(PAM_FrontRightSide=0.3), start=-20.0)
  held = sent[-1]
  last = held
  path = -60.0
  for _ in range(CURB_CLEAR_FRAMES + 200):
    new = g.update(cs(PAM_FrontRightSide=FAR), True, path, last)
    assert abs(new - last) <= 0.6 + 1e-6  # RETURN_RATE 60 deg/s, never a jump
    last = new
  assert last == pytest.approx(path)
  assert g.limit is None


def test_blinker_sets_the_side():
  # small angle asked for, right blinker on: the right side is the inside
  g = guard_on()
  sent = run(g, 20, cs(right=True, PAM_FrontRightSide=0.3), start=0.0, rate=0.2)
  assert sent[-1] == pytest.approx(sent[0])


# Rear (FM_AngleCurbGuardRear)
def rear_on():
  g = guard_on()
  g.rear = True
  return g


def cs_rear(v=2.0, left=False, right=False, **sensors):
  base = {"PAM_RearLeftSide": FAR, "PAM_RearLeftCorner": FAR, "PAM_RearRightSide": FAR, "PAM_RearRightCorner": FAR}
  base.update(sensors)
  state = cs(v, left, right)
  state.park_sensors.update(base)
  return state


def test_rear_ignored_unless_on():
  from opendbc.car.rivian.fm_curb_guard import REAR_MIN_ANGLE
  start = -(REAR_MIN_ANGLE + 10)
  assert run(guard_on(), 30, cs_rear(right=True, PAM_RearRightSide=0.3), start=start) == [start - (i + 1) for i in range(30)]


def test_rear_holds_once_the_turn_is_under_way():
  from opendbc.car.rivian.fm_curb_guard import REAR_MIN_ANGLE
  start = -(REAR_MIN_ANGLE + 10)
  sent = run(rear_on(), 30, cs_rear(right=True, PAM_RearRightCorner=0.3), start=start)
  assert all(a == start for a in sent)  # held where it was, never unwound


def test_rear_not_before_the_turn_is_under_way():
  # the straight curb beside the rear at the start of a turn isn't what the rear wheel cuts toward
  sent = run(rear_on(), 30, cs_rear(right=True, PAM_RearRightSide=0.3), start=-10.0)
  assert sent == [-10.0 - (i + 1) for i in range(30)]


def test_rear_slow_zone_scales_the_step():
  from opendbc.car.rivian.fm_curb_guard import REAR_MIN_ANGLE
  start = -(REAR_MIN_ANGLE + 10)
  sent = run(rear_on(), 10, cs_rear(right=True, PAM_RearRightSide=1.25), start=start)  # halfway between 1.6 and 0.9
  steps = [b - a for a, b in zip(sent, sent[1:], strict=False)]
  assert all(s == pytest.approx(-0.5) for s in steps)


def test_rear_outside_sensor_counts_for_squeeze():
  from opendbc.car.rivian.fm_curb_guard import REAR_MIN_ANGLE
  start = -(REAR_MIN_ANGLE + 10)
  sent = run(rear_on(), 20, cs_rear(right=True, PAM_RearRightSide=0.3, PAM_RearLeftSide=0.6), start=start)
  assert sent == [start - (i + 1) for i in range(20)]


def test_outside_rear_does_not_release_the_front_guard_early_in_a_turn():
  # a car parked alongside the outside rear, front sensor on the curb, wheel under REAR_MIN_ANGLE: the front guard still
  # holds, as with the rear option off (independent review, Dec 9)
  state = cs_rear(right=True, PAM_FrontRightSide=0.3, PAM_RearLeftSide=0.6)
  assert run(rear_on(), 30, state, start=-20.0) == run(guard_on(), 30, state, start=-20.0)
  sent = run(rear_on(), 30, state, start=-20.0)
  assert sent[-1] == pytest.approx(sent[0])


def test_rear_left_turn_uses_the_left_rear():
  from opendbc.car.rivian.fm_curb_guard import REAR_MIN_ANGLE
  start = REAR_MIN_ANGLE + 10
  sent = run(rear_on(), 20, cs_rear(left=True, PAM_RearLeftSide=0.3), start=start, sign=1)
  assert all(a == start for a in sent)
  sent = run(rear_on(), 20, cs_rear(left=True, PAM_RearRightSide=0.3), start=start, sign=1)
  assert sent == [start + (i + 1) for i in range(20)]
