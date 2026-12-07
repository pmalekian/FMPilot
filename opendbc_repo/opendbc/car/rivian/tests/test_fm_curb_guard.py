"""FM Pilot Curb Guard on EVPilot's angle steering (fm_curb_guard.py)."""
from types import SimpleNamespace

import pytest

from opendbc.car.rivian.fm_curb_guard import (CURB_CLEAR_FRAMES, CURB_MAX_SPEED, CurbGuard)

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
  sent = run(g, 20, cs(PAM_FrontRightSide=0.75), start=-20.0)  # halfway between 0.5 and 1.0
  steps = [b - a for a, b in zip(sent, sent[1:], strict=False)]
  assert all(s == pytest.approx(-0.5) for s in steps)


def test_left_slow_zone_starts_further_out():
  sent = run(guard_on(), 20, cs(PAM_FrontLeftSide=1.25), start=20.0, sign=1)
  steps = [b - a for a, b in zip(sent, sent[1:], strict=False)]
  assert all(s == pytest.approx(0.75) for s in steps)  # (1.25 - 0.5) / (1.5 - 0.5)
  # the same reading on a right is outside its 1 m slow zone
  assert run(guard_on(), 20, cs(PAM_FrontRightSide=1.25), start=-20.0)[-1] == pytest.approx(-40.0)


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
