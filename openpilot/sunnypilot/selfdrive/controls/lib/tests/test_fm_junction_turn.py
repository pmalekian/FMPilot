"""FM Pilot Junction Turn (fm_junction_turn): the geometric profile by heading turned, raising only, surviving the turn
desire dropping, and ending on heading. Closed loop on a kinematic truck: the truck follows the output curvature."""
import math
from itertools import pairwise

import numpy as np
import pytest
from types import SimpleNamespace

from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib import fm_junction_turn as JT


class P:
  def __init__(self, on=True):
    self.on = on

  def get_bool(self, k):
    return self.on if k == JT.PARAM else False


def junction(dist=30.0, R=9.0, angle=90.0, valid=True, lat=41.9):
  return SimpleNamespace(valid=valid, pathValid=valid, distance=dist, pathRadius=R, turnAngle=angle, vTurn=4.6,
                         latitude=lat, longitude=-88.2)


def test_profile_shape():
  assert JT.profile(0.0, 81.0, 15.0, 9.0) == 0.0
  assert abs(JT.profile(7.5, 81.0, 15.0, 9.0) - 0.5 / 9.0) < 1e-9
  assert abs(JT.profile(40.0, 81.0, 15.0, 9.0) - 1 / 9.0) < 1e-9
  assert abs(JT.profile(73.5, 81.0, 15.0, 9.0) - 0.5 / 9.0) < 1e-9
  assert JT.profile(90.0, 81.0, 15.0, 9.0) == 0.0
  assert 8.0 <= JT.clothoid_angle_deg(9.0, 4.6, 3.08, 15.2) < 40.0


def test_off_by_default_inert():
  jt = JT.FmJunctionTurn(P(False))
  for _ in range(200):
    assert jt.update(0.02, junction(), 0.1, 0.2, 4.6, True) == 0.02
  assert jt.state == JT.OFF


def drive(model_request, R=9.0, angle=90.0, v=4.6, steps=2000):
  """the truck follows the output curvature; returns (heading turned, peak output, outputs)"""
  jt = JT.FmJunctionTurn(P(True))
  heading, dist, outs = 0.0, 30.0, []
  for i in range(steps):
    dist -= v * DT_CTRL
    req = model_request(heading, i)
    out = jt.update(req, junction(max(dist, -50.0), R, angle), 0.1, None if i == 0 else outs[-1] * v, v, True)
    outs.append(out)
    heading += math.degrees(out * v * DT_CTRL)
    if jt.state == JT.DONE:
      break
  return heading, max(outs), outs, jt


def test_loose_model_is_raised_to_the_corner_and_the_turn_finishes():
  # the model asks 0.045 once it starts turning and drops to 0.023 halfway (the desire dropping): Dec 18 --13
  def req(heading, i):
    if i < 200:
      return 0.0
    return 0.045 if heading < 45 else 0.023
  # the model has to start the turn: give it a small start
  heading, peak, _, jt = drive(lambda h, i: 0.0 if i < 100 else req(h, i) + (0.02 if h < 4.5 else 0.0))
  assert abs(peak - 1 / 9.0) < 0.002 and peak <= 1 / 9.0 + 1e-9   # raised to the corner, never above 1/R
  assert 75.0 < heading < 95.0                      # the turn is made (ends at 0.9 x 90 deg, then the model)
  assert jt.state == JT.DONE


def test_never_lowers_or_pushes_away():
  jt = JT.FmJunctionTurn(P(True))
  jt.update(0.0, junction(30.0), 0.1, 0.0, 4.6, True)
  assert jt.state == JT.ARMED
  assert jt.update(0.2, junction(29.0), 0.1, 0.0, 4.6, True) == 0.2      # a tighter request: untouched (starts it)
  out = jt.update(0.2, junction(28.0), 0.1, 0.5, 4.6, True)
  assert out == 0.2
  # a left turn is never pushed right, a request further left is untouched
  jt = JT.FmJunctionTurn(P(True))
  jt.update(0.0, junction(30.0, angle=-90.0), 0.1, 0.0, 4.6, True)
  for _ in range(100):
    out = jt.update(-0.05, junction(25.0, angle=-90.0), 0.1, -0.2, 4.6, True)
    assert out <= -0.05 + 1e-12


def test_wrong_way_and_speed_let_go():
  jt = JT.FmJunctionTurn(P(True))
  jt.update(0.0, junction(30.0), 0.1, 0.0, 4.6, True)
  for _ in range(200):
    jt.update(-0.02, junction(25.0), 0.1, -0.3, 4.6, True)   # turning left at a right-turn junction
  assert jt.state == JT.DONE
  jt = JT.FmJunctionTurn(P(True))
  jt.update(0.0, junction(30.0), 0.1, 0.0, 14.0, True)       # too fast: never arms
  assert jt.state == JT.OFF


def test_one_turn_per_junction_and_a_stale_log_does_not_arm():
  jt = JT.FmJunctionTurn(P(True))
  jt.update(0.0, junction(30.0), 5.0, 0.0, 4.6, True)        # 5 s old
  assert jt.state == JT.OFF
  _, _, _, jt = drive(lambda h, i: 0.0 if i < 100 else (0.03 if h < 5 else 0.0))
  assert jt.state == JT.DONE
  for _ in range(250):                                       # the last adjustment eases out (rate-limited)
    jt.update(0.0, junction(10.0), 0.1, 0.0, 4.6, True)
  for _ in range(50):
    assert abs(jt.update(0.0, junction(10.0), 0.1, 0.0, 4.6, True)) < 1e-6   # the same junction: not again


def test_queue_guard_hold_wins():
  """Junction Turn sits after Keep Steering Straight in controlsd: while Queue Guard holds, it adds nothing."""
  jt = JT.FmJunctionTurn(P(True))
  jt.update(0.0, junction(30.0), 0.1, 0.0, 4.6, True)
  out = 0.0
  for _ in range(100):
    out = jt.update(0.01, junction(25.0), 0.1, 0.3, 4.6, True, queue_hold=True)
  assert out == 0.01
  for _ in range(100):                                       # hold over: it picks the turn up again
    out = jt.update(0.01, junction(20.0), 0.1, 0.3, 4.6, True)
  assert out > 0.05


def test_swing_out_before_the_turn_does_not_abort():
  """Dec 18 0000019a --1: the heading swung 8 deg the wrong way before the turn and the old guard gave up."""
  jt = JT.FmJunctionTurn(P(True))
  jt.update(0.0, junction(30.0), 0.1, 0.0, 4.6, True)
  for _ in range(100):                                      # 1 s swinging right before a left... here: left before a right
    jt.update(-0.02, junction(25.0), 0.1, -0.15, 4.6, True)
  assert jt.state == JT.ARMED and jt.psi_min < -8.0
  for _ in range(250):                                      # then it turns right
    out = jt.update(0.02, junction(20.0), 0.1, 0.2, 4.6, True)
  assert jt.state == JT.ACTIVE and out > 0.02
  assert jt.psi_total > 0.9 * 90.0                          # the swing is made up


def test_lateral_accel_cap():
  """Dec 18 --6: R 9.3 m asked at 14-21 mph. The profile never asks more than A_LAT_CAP at the current speed."""
  jt = JT.FmJunctionTurn(P(True))
  jt.update(0.0, junction(30.0, R=9.3), 0.1, 0.0, 8.0, True)
  out = 0.0
  for _ in range(300):
    out = jt.update(0.04, junction(20.0, R=9.3), 0.1, 0.3, 8.0, True)
  assert out <= JT.A_LAT_CAP / 8.0 ** 2 + 1e-9 or out == 0.04
  assert out < 1 / 9.3


def test_no_step_when_it_starts_or_hands_back():
  """the adjustment is rate-limited: no step in the output when Junction Turn starts adding or lets go"""
  jt = JT.FmJunctionTurn(P(True))
  jt.update(0.0, junction(30.0, R=9.0), 0.1, 0.0, 4.6, True)
  outs = [jt.update(0.02, junction(20.0, R=9.0), 0.1, 0.45, 4.6, True) for _ in range(300)]
  assert np.abs(np.diff(outs)).max() <= JT.ADJ_RATE * DT_CTRL + 1e-9


def test_exit_settle_holds_back_the_steer_back():
  class PE(P):
    def get_bool(self, k):
      return True if k in (JT.PARAM, JT.PARAM_EXIT) else False
  jt = JT.FmJunctionTurn(PE())
  jt.update(0.0, junction(30.0, R=9.0, angle=-62.0), 0.1, 0.0, 4.6, True)   # a 62 deg left
  # turn left until lined up (yaw -0.5 rad/s), then the model asks right 0.025 for a while
  out = 0.0
  for _ in range(400):
    if jt.state in (JT.EXIT, JT.DONE):
      break
    out = jt.update(-0.08, junction(10.0, R=9.0, angle=-62.0), 0.1, -0.5, 4.6, True)
  assert jt.state == JT.EXIT
  for _ in range(150):
    out = jt.update(0.025, junction(-10.0, R=9.0, angle=-62.0), 0.1, 0.0, 4.6, True)
  assert abs(out - JT.EXIT_MARGIN) < 0.002                    # held near the margin, not 0.025


def test_slower_build_up_at_low_speed():
  """pulling away slowly the added steering may grow only at the low-speed wheel rate (Dec 18 Hawk Hollow right)"""
  jt = JT.FmJunctionTurn(P(True))
  jt.update(0.0, junction(30.0, R=8.8), 0.1, 0.0, 1.6, True)
  outs = [jt.update(0.02, junction(20.0, R=8.8), 0.1, 0.25, 1.6, True) for _ in range(300)]
  assert np.abs(np.diff(outs)).max() <= JT.adj_rate(1.6) * DT_CTRL + 1e-9
  assert JT.adj_rate(1.6) < JT.adj_rate(6.0) <= JT.ADJ_RATE + 1e-12


def test_strength_scales_what_is_added():
  class PS:
    def __init__(self, pct):
      self.pct = pct

    def get_bool(self, k):
      return k == JT.PARAM

    def get(self, k, return_default=False):
      return self.pct if k == JT.PARAM_STRENGTH else None

  def peak_added(pct):
    jt = JT.FmJunctionTurn(PS(pct))
    jt.update(0.0, junction(30.0, R=9.0), 0.1, 0.0, 4.6, True)
    return max(jt.update(0.02, junction(20.0, R=9.0), 0.1, 0.45, 4.6, True) - 0.02 for _ in range(400))
  full, half, none = peak_added(100), peak_added(50), peak_added(0)
  assert none == 0.0 and abs(half - full / 2) < 0.004 and full > 0.05


# --- FM_JunctionTurnAlat: the lateral acceleration cap as a setting (default 25 = 2.5 m/s^2 = unchanged) ---

class PA(P):
  """params with the cap's slider (and the strength slider at its default)"""
  def __init__(self, a_lat=None, on=True):
    super().__init__(on)
    self.a_lat = a_lat
    self.reads = 0

  def get(self, k, return_default=False):
    if k == JT.PARAM_A_LAT:
      self.reads += 1
      return self.a_lat
    return 100 if k == JT.PARAM_STRENGTH else None


def test_a_lat_param_to_cap():
  assert JT.a_lat_cap_from_param(25) == JT.A_LAT_CAP == 2.5  # the default is today's constant, exactly
  assert JT.a_lat_cap_from_param(20) == 2.0 and JT.a_lat_cap_from_param(36) == 3.6
  assert JT.a_lat_cap_from_param(32) == pytest.approx(3.2)
  assert JT.a_lat_cap_from_param(5) == 2.0 and JT.a_lat_cap_from_param(99) == 3.6  # clamped to the slider's range
  for bad in (None, "garbage", b""):
    assert JT.a_lat_cap_from_param(bad) == 2.5
  assert JT.FmJunctionTurn(P(True)).a_lat_cap == 2.5       # a params reader without the key: as before
  assert JT.FmJunctionTurn(PA(None)).a_lat_cap == 2.5
  assert JT.FmJunctionTurn(PA(32)).a_lat_cap == pytest.approx(3.2)


def plateau(params, v, R=9.0, steps=600):
  """mid-turn at speed v with a model asking little: the most Junction Turn's profile asks (toward the turn)"""
  jt = JT.FmJunctionTurn(params)
  jt.update(0.0, junction(30.0, R=R), 0.1, 0.0, v, True)
  targets = []
  for _ in range(steps):
    out = jt.update(0.02, junction(20.0, R=R), 0.1, 0.02 * v, v, True)   # the truck barely turning: stays mid-profile
    targets.append(jt.target)
    assert out <= max(jt.a_lat_cap / v ** 2, 0.02) + 1e-9             # the output never exceeds the cap either
  return max(targets), jt


@pytest.mark.parametrize("steps", [20, 25, 28, 30, 32, 36])
@pytest.mark.parametrize("v", [5.0, 6.0, 7.0, 9.0])
def test_profile_is_capped_at_a_over_v_squared(steps, v):
  a = steps / 10.0
  top, jt = plateau(PA(steps), v)
  assert jt.a_lat_cap == pytest.approx(a)
  expected = min(1.0 / 9.0, a / v ** 2)   # the corner's own curve (R 9 m), or the cap where it binds
  assert top == pytest.approx(expected, rel=1e-9)
  assert top * v ** 2 <= a + 1e-9         # never more lateral acceleration than the setting


def test_a_higher_cap_holds_his_radius_at_his_speed():
  # his corners: ~3.25 m/s^2 at 12-16 mph. R 9 m at 5.4 m/s needs 3.24: 2.5 stops at 0.086 (R 11.7 m), 3.3 reaches 1/9
  low, _ = plateau(PA(25), 5.4)
  high, _ = plateau(PA(33), 5.4)
  assert low == pytest.approx(2.5 / 5.4 ** 2) and low < 1.0 / 9.0
  assert high == pytest.approx(1.0 / 9.0)


def test_default_cap_drives_exactly_as_before():
  def outs(params):
    jt = JT.FmJunctionTurn(params)
    jt.update(0.0, junction(30.0, R=9.3), 0.1, 0.0, 7.0, True)
    return [jt.update(0.03 + 0.01 * math.sin(i / 30.0), junction(20.0, R=9.3), 0.1, 0.25, 7.0, True) for i in range(400)]
  before = outs(P(True))  # no slider at all: the constant
  assert outs(PA(25)) == before and outs(PA(None)) == before
  assert outs(PA(32)) != before


def test_cap_is_read_with_the_other_params_while_driving():
  params = PA(25)
  jt = JT.FmJunctionTurn(params)
  start = params.reads
  for _ in range(4 * JT.PARAMS_PERIOD_FRAMES):
    jt.update(0.0, None, math.inf, 0.0, 5.0, True)
  assert params.reads - start == 4
  params.a_lat = 30
  for _ in range(JT.PARAMS_PERIOD_FRAMES):
    jt.update(0.0, None, math.inf, 0.0, 5.0, True)
  assert jt.a_lat_cap == 3.0


def test_cap_setting_wiring():
  from pathlib import Path
  from openpilot.cereal import custom
  repo = Path(__file__).resolve().parents[6]
  keys = (repo / "openpilot/common/params_keys.h").read_text()
  assert '{"FM_JunctionTurnAlat", {PERSISTENT | BACKUP, INT, "25"}}' in keys  # the default is today's 2.5
  src = (repo / "openpilot/sunnypilot/selfdrive/controls/lib/fm_junction_turn.py").read_text()
  assert "k_ff = min(k_ff, self.a_lat_cap / max(v_ego, 1.0) ** 2)" in src
  controlsd = (repo / "openpilot/selfdrive/controls/controlsd.py").read_text()
  assert "jt.aLatCap = float(self.fm_junction_turn.a_lat_cap)" in controlsd
  # clip_curvature still follows Junction Turn, untouched
  assert controlsd.index("self.fm_junction_turn.update(") < controlsd.index("clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll")
  assert custom.CarControlSP.FmJunctionTurn.schema.fields['aLatCap'].proto.ordinal.explicit == 6


# --- FM_JunctionTurnRadiusScale / FM_JunctionTurnEnd: calibration, defaults = the map's radius and SHRINK ---

class PC(P):
  """params with the two calibration settings (the other sliders at their defaults)"""
  def __init__(self, radius_scale=None, end=None, on=True):
    super().__init__(on)
    self.values = {JT.PARAM_RADIUS_SCALE: radius_scale, JT.PARAM_END: end, JT.PARAM_STRENGTH: 100, JT.PARAM_A_LAT: 25}
    self.reads = 0

  def get(self, k, return_default=False):
    self.reads += k == JT.PARAM_RADIUS_SCALE
    return self.values.get(k)


def test_calibration_params_to_factors():
  assert JT.share_from_percent(100, 100, 160, 100) == 1.0 and JT.share_from_percent(130, 100, 160, 100) == 1.3
  assert JT.share_from_percent(90, 70, 100, 90) == JT.SHRINK == 0.9   # the default end is today's SHRINK, exactly
  assert JT.share_from_percent(80, 70, 100, 90) == 0.8
  assert JT.share_from_percent(50, 100, 160, 100) == 1.0 and JT.share_from_percent(400, 100, 160, 100) == 1.6   # clamped
  assert JT.share_from_percent(10, 70, 100, 90) == 0.7 and JT.share_from_percent(150, 70, 100, 90) == 1.0
  for bad in (None, "garbage", b""):
    assert JT.share_from_percent(bad, 100, 160, 100) == 1.0 and JT.share_from_percent(bad, 70, 100, 90) == 0.9
  jt = JT.FmJunctionTurn(P(True))                       # a params reader without the keys: as before
  assert (jt.radius_scale, jt.end_share) == (1.0, JT.SHRINK)
  jt = JT.FmJunctionTurn(PC())
  assert (jt.radius_scale, jt.end_share) == (1.0, JT.SHRINK)
  jt = JT.FmJunctionTurn(PC(130, 80))
  assert (jt.radius_scale, jt.end_share) == (1.3, 0.8)


def test_calibration_defaults_drive_exactly_as_before():
  def _drive_with(params):
    """closed loop, as drive(): the model asks 0.045 into the turn and drops to 0.023 halfway"""
    jt = JT.FmJunctionTurn(params)
    heading, dist, o = 0.0, 30.0, []
    for i in range(2000):
      dist -= 4.6 * DT_CTRL
      req = 0.0 if i < 200 else (0.045 if heading < 45 else 0.023)
      out = jt.update(req, junction(max(dist, -50.0), 9.3, 85.0), 0.1, None if i == 0 else o[-1] * 4.6, 4.6, True)
      o.append(out)
      heading += math.degrees(out * 4.6 * DT_CTRL)
      if jt.state == JT.DONE:
        break
    return o
  before = _drive_with(P(True))                         # no settings at all: the constants
  assert _drive_with(PC()) == before and _drive_with(PC(100, 90)) == before   # the same floats
  assert _drive_with(PC(130, 90)) != before and _drive_with(PC(100, 80)) != before


@pytest.mark.parametrize("scale", [100, 115, 130, 160])
def test_radius_scale_sets_the_profiles_radius(scale):
  jt = JT.FmJunctionTurn(PC(scale))
  jt.update(0.0, junction(30.0, R=9.0), 0.1, 0.0, 4.0, True)
  assert jt.state == JT.ARMED and jt.radius == pytest.approx(9.0 * scale / 100.0)
  assert jt.psi_total == pytest.approx(0.9 * 90.0)      # the end is not touched by it
  targets = []
  for _ in range(600):                                  # mid-turn at 4 m/s (the 2.5 cap is 0.156: not binding)
    out = jt.update(0.02, junction(20.0, R=9.0), 0.1, 0.08, 4.0, True)
    targets.append(jt.target)
    assert out <= 100.0 / (9.0 * scale) + 1e-9          # never above 1 / (R x scale)
  assert max(targets) == pytest.approx(100.0 / (9.0 * scale), rel=1e-9)   # the plateau is the scaled corner's curve


def test_radius_scale_leaves_the_cap_alone():
  # R 9 m x 1.3 = 11.7 m -> 0.0855; at 7 m/s the 2.5 cap (0.051) still binds, unchanged
  jt = JT.FmJunctionTurn(PC(130))
  jt.update(0.0, junction(30.0, R=9.0), 0.1, 0.0, 7.0, True)
  targets = []
  for _ in range(400):
    jt.update(0.02, junction(20.0, R=9.0), 0.1, 0.14, 7.0, True)
    targets.append(jt.target)
  assert jt.a_lat_cap == 2.5 and max(targets) == pytest.approx(2.5 / 49.0)


def through_a_turn(params, angle=90.0, yaw_rate=0.4, v=4.6):
  """the truck turning steadily through a junction with a model asking little: (the heading turned, since Junction Turn
  started, at which its profile last asked for anything; the frame it was done; psi_total)"""
  jt = JT.FmJunctionTurn(params)
  jt.update(0.0, junction(30.0, R=9.0, angle=angle), 0.1, 0.0, v, True)
  psi_total, last_psi = jt.psi_total, 0.0
  for i in range(3000):
    jt.update(0.02, junction(20.0, R=9.0, angle=angle), 0.1, yaw_rate, v, True)
    if jt.state == JT.ACTIVE and jt.target != 0.0:
      last_psi = jt.psi
    if jt.state == JT.DONE:
      return last_psi, i, psi_total
  raise AssertionError("the turn never finished")


@pytest.mark.parametrize("end", [70, 80, 90, 100])
@pytest.mark.parametrize("angle", [90.0, 60.0])
def test_turn_end_share_sets_where_the_added_steering_finishes(end, angle):
  last_psi, _, psi_total = through_a_turn(PC(100, end), angle)
  assert psi_total == pytest.approx(end / 100.0 * angle)
  step = math.degrees(0.4) * DT_CTRL                    # deg of heading per controlsd frame
  assert psi_total - 2 * step <= last_psi < psi_total   # the profile asks right up to end x the corner's angle, not past


def test_a_shorter_end_finishes_earlier():
  done = [through_a_turn(PC(100, end))[1] for end in (70, 80, 90, 100)]
  assert done == sorted(done) and len(set(done)) == 4
  # 10 % of a 90 degree corner at 22.9 deg/s: ~0.39 s apart
  assert all(b - a == pytest.approx(9.0 / math.degrees(0.4) / DT_CTRL, abs=2) for a, b in pairwise(done))


def test_calibration_is_read_with_the_other_params_and_latched_per_junction():
  params = PC(100, 90)
  jt = JT.FmJunctionTurn(params)
  start = params.reads
  for _ in range(4 * JT.PARAMS_PERIOD_FRAMES):
    jt.update(0.0, None, math.inf, 0.0, 5.0, True)
  assert params.reads - start == 4
  jt.update(0.0, junction(30.0, R=9.0), 0.1, 0.0, 4.6, True)   # armed at the map's radius
  params.values.update({JT.PARAM_RADIUS_SCALE: 130, JT.PARAM_END: 80})
  for _ in range(JT.PARAMS_PERIOD_FRAMES):
    jt.update(0.0, junction(28.0, R=9.0), 0.1, 0.0, 4.6, True)
  assert (jt.radius_scale, jt.end_share) == (1.3, 0.8)
  assert jt.radius == 9.0 and jt.psi_total == pytest.approx(81.0)   # this junction keeps what it armed with
  jt2 = JT.FmJunctionTurn(params)                                  # the next one uses the new values
  jt2.update(0.0, junction(30.0, R=9.0, lat=42.5), 0.1, 0.0, 4.6, True)
  assert jt2.radius == pytest.approx(11.7) and jt2.psi_total == pytest.approx(72.0)


def test_calibration_wiring():
  from pathlib import Path
  from openpilot.cereal import custom
  repo = Path(__file__).resolve().parents[6]
  keys = (repo / "openpilot/common/params_keys.h").read_text()
  assert '{"FM_JunctionTurnRadiusScale", {PERSISTENT | BACKUP, INT, "100"}}' in keys   # defaults = unchanged
  assert '{"FM_JunctionTurnEnd", {PERSISTENT | BACKUP, INT, "90"}}' in keys
  controlsd = (repo / "openpilot/selfdrive/controls/controlsd.py").read_text()
  assert "jt.radiusScale, jt.endShare = float(self.fm_junction_turn.radius_scale_in_use), float(self.fm_junction_turn.end_share)" in controlsd
  assert '{"FM_JunctionTurnRadiusScaleLeft", {PERSISTENT | BACKUP, INT, "0"}}' in keys   # 0 = lefts follow Corner Radius
  fields = custom.CarControlSP.FmJunctionTurn.schema.fields
  assert fields['radiusScale'].proto.ordinal.explicit == 7 and fields['endShare'].proto.ordinal.explicit == 8


# --- review fix: the radius scale shapes the profile only; when the turn starts and how far it runs stay on the map's R

def start_frame(params, ramp=0.0002, yaw_rate=0.0, R=9.0):
  """the controlsd frame Junction Turn goes ACTIVE at, with the request toward the turn ramping up (no heading turned
  unless yaw_rate is given), and the request at that moment"""
  jt = JT.FmJunctionTurn(params)
  jt.update(0.0, junction(30.0, R=R), 0.1, 0.0, 4.6, True)
  for i in range(2000):
    req = ramp * i
    jt.update(req, junction(25.0, R=R), 0.1, yaw_rate, 4.6, True)
    if jt.state == JT.ACTIVE:
      return i, req, jt
  raise AssertionError("never started")


@pytest.mark.parametrize("scale", [100, 115, 130, 160])
def test_radius_scale_does_not_move_the_start_or_the_run_length(scale):
  base_i, base_req, base = start_frame(PC(100))
  i, req, jt = start_frame(PC(scale))
  assert (i, req) == (base_i, base_req)                          # the same frame, the same request
  assert base_req == pytest.approx(JT.START_SHARE / 9.0, abs=0.0002)   # START_SHARE of the MAP's curve (R 9 m)
  assert jt.radius_map == 9.0 and jt.radius == pytest.approx(9.0 * scale / 100.0)
  assert jt.max_dist == base.max_dist                             # how far it may run: the map's radius too
  # by heading (START_DEG) the start never depended on the radius: still the same frame
  assert start_frame(PC(scale), ramp=0.0, yaw_rate=0.2)[0] == start_frame(PC(100), ramp=0.0, yaw_rate=0.2)[0]
  # the profile itself does use the scaled radius
  targets = []
  for _ in range(600):
    jt.update(0.02, junction(20.0, R=9.0), 0.1, 0.08, 4.0, True)
    targets.append(jt.target)
  assert max(targets) == pytest.approx(100.0 / (9.0 * scale), rel=1e-9)


def test_start_uses_the_map_radius_in_the_source():
  from pathlib import Path
  src = (Path(__file__).resolve().parents[6] / "openpilot/sunnypilot/selfdrive/controls/lib/fm_junction_turn.py").read_text()
  assert "toward >= START_SHARE / self.radius_map" in src
  assert "arc = self.radius_map * math.radians(max(self.psi_total - 2.0 * psi_c_map, 0.0))" in src
  assert "k_ff = profile(self.psi, self.psi_total, self.psi_c, self.radius)" in src   # the profile: the scaled radius


# --- Dec 19: the exit settle lets go for the next turn the other way; lefts' own Corner Radius ---

class PEx(P):
  def __init__(self, left=None, scale=None):
    super().__init__(True)
    self.left, self.scale = left, scale

  def get_bool(self, k):
    return k in (JT.PARAM, JT.PARAM_EXIT)

  def get(self, k, return_default=False):
    return {JT.PARAM_STRENGTH: 100, JT.PARAM_RADIUS_SCALE_LEFT: self.left, JT.PARAM_RADIUS_SCALE: self.scale}.get(k)


def _into_exit_after_left(jt):
  jt.update(0.0, junction(30.0, R=9.0, angle=-62.0), 0.1, 0.0, 4.6, True)   # a 62 deg left
  for _ in range(400):
    if jt.state in (JT.EXIT, JT.DONE):
      break
    jt.update(-0.08, junction(10.0, R=9.0, angle=-62.0), 0.1, -0.5, 4.6, True)
  assert jt.state == JT.EXIT


def test_exit_settle_lets_go_for_a_right_blinker():
  jt = JT.FmJunctionTurn(PEx())
  _into_exit_after_left(jt)
  out = 0.0
  for _ in range(150):   # the next corner is a right: blinker right, the model asks 0.05 right
    out = jt.update(0.05, None, math.inf, 0.0, 4.6, True, blinker=1)
  assert jt.state != JT.EXIT and abs(out - 0.05) < 0.002     # not held at the margin any more


def test_exit_settle_still_holds_without_the_blinker_or_with_the_same_side():
  for blinker in (0, -1):
    jt = JT.FmJunctionTurn(PEx())
    _into_exit_after_left(jt)
    out = 0.0
    for _ in range(150):
      out = jt.update(0.025, junction(-10.0, R=9.0, angle=-62.0), 0.1, 0.0, 4.6, True, blinker=blinker)
    assert abs(out - JT.EXIT_MARGIN) < 0.002


def test_exit_settle_lets_go_when_a_junction_the_other_way_arms():
  jt = JT.FmJunctionTurn(PEx())
  _into_exit_after_left(jt)
  nxt = junction(25.0, R=9.0, angle=80.0, lat=41.95)        # the next junction, a right, 25 m ahead (route, no blinker)
  jt.update(0.01, nxt, 0.1, 0.0, 4.6, True)
  assert jt.state == JT.ARMED and jt.side == 1               # let go of the settle and armed the right in the same frame


def test_lefts_use_their_own_radius_rights_the_main_one():
  jt = JT.FmJunctionTurn(PEx(left=170, scale=120))
  jt.update(0.0, junction(30.0, R=10.0, angle=-85.0), 0.1, 0.0, 4.6, True)
  assert abs(jt.radius - 17.0) < 1e-9 and abs(jt.radius_scale_in_use - 1.7) < 1e-9
  jt2 = JT.FmJunctionTurn(PEx(left=170, scale=120))
  jt2.update(0.0, junction(30.0, R=10.0, angle=85.0), 0.1, 0.0, 4.6, True)
  assert abs(jt2.radius - 12.0) < 1e-9 and abs(jt2.radius_scale_in_use - 1.2) < 1e-9


def test_left_radius_zero_or_unset_follows_corner_radius():
  for left in (0, None):
    jt = JT.FmJunctionTurn(PEx(left=left, scale=130))
    jt.update(0.0, junction(30.0, R=10.0, angle=-85.0), 0.1, 0.0, 4.6, True)
    assert abs(jt.radius - 13.0) < 1e-9


def test_left_radius_clamped_to_100_200():
  jt = JT.FmJunctionTurn(PEx(left=50, scale=100))
  assert abs(jt.radius_scale_left - 1.0) < 1e-9
  jt = JT.FmJunctionTurn(PEx(left=500, scale=100))
  assert abs(jt.radius_scale_left - 2.0) < 1e-9


# --- Dec 20: hand back to the model (FM_JunctionTurnHandBack / Width) ---

def test_handback_weight_math():
  assert JT.handback_weight(80.0, 0.0, 25.0) == 1.0            # off
  assert JT.handback_weight(40.0, 45.0, 25.0) == 1.0
  assert abs(JT.handback_weight(57.5, 45.0, 25.0) - 0.5) < 1e-9
  assert JT.handback_weight(70.0, 45.0, 25.0) == 0.0 and JT.handback_weight(95.0, 45.0, 25.0) == 0.0


class PHb(P):
  def __init__(self, start=None, width=None):
    super().__init__(True)
    self.start, self.width = start, width

  def get(self, k, return_default=False):
    return {JT.PARAM_STRENGTH: 100, JT.PARAM_HANDBACK: self.start, JT.PARAM_HANDBACK_WIDTH: self.width}.get(k)


def _run_turn(params, model=0.03, steps=900):
  jt = JT.FmJunctionTurn(params)
  jt.update(0.0, junction(30.0, R=9.0, angle=90.0), 0.1, 0.0, 4.6, True)
  outs = []
  for _ in range(steps):   # the truck turns right at 0.4 rad/s, the model asks a loose 0.03
    outs.append((jt.psi, jt.update(model, junction(10.0, R=9.0, angle=90.0), 0.1, 0.4, 4.6, True), jt.handback))
    if jt.state in (JT.DONE, JT.EXIT):
      break
  return outs


def test_handback_off_is_unchanged():
  a = _run_turn(PHb(None))
  b = _run_turn(PHb(0, 25))
  assert [o[1] for o in a] == [o[1] for o in b]


def test_handback_fades_the_addition_late_in_the_turn():
  off = {round(p): k for p, k, _ in _run_turn(PHb(0))}
  on = _run_turn(PHb(45, 25))
  early = [k for p, k, _ in on if 20 <= p <= 40]
  late = [(p, k, w) for p, k, w in on if 72 <= p < 80]   # past the fade, before the profile ends (psi_total 81)
  assert early and all(abs(k - off.get(round(p), k)) < 0.01 for p, k, _ in on if 20 <= p <= 40)   # full help early
  assert late and all(w == 0.0 for _, _, w in late)
  assert abs(on[-1][1] - 0.03) < 0.003                       # back to the model's own request by the end (after the smoothing)


def test_handback_params_clamped():
  jt = JT.FmJunctionTurn(PHb(5, 100))
  assert jt.handback_start == JT.HANDBACK_MIN and jt.handback_width == JT.HANDBACK_WIDTH_MAX
  jt = JT.FmJunctionTurn(PHb(200, 1))
  assert jt.handback_start == JT.HANDBACK_MAX and jt.handback_width == JT.HANDBACK_WIDTH_MIN


# Dec 20 000001b5 --24 +53..+60.8: a junction learned mid-turn, and the driver steering against the turn ------------------

def _turning(jt, yaw=0.4, v=4.6, steps=200, req=0.06):
  """the truck already turning right (yaw rad/s) with no junction yet"""
  for _ in range(steps):
    jt.update(req, None, math.inf, yaw, v, True)


def test_a_junction_learned_mid_turn_is_skipped():
  jt = JT.FmJunctionTurn(PHb(45, 25))
  _turning(jt)                                        # 2 s at 0.4 rad/s: ~46 deg into a right already
  for _ in range(200):
    out = jt.update(0.06, junction(9.0, R=9.0, angle=100.0), 0.1, 0.4, 4.6, True)
    assert out == 0.06                                # nothing added
  assert jt.state == JT.DONE


def test_a_junction_after_an_earlier_turn_still_arms():
  jt = JT.FmJunctionTurn(PHb(45, 25))
  _turning(jt, steps=150)                             # a right that ended ...
  _turning(jt, yaw=0.0, steps=50, req=0.0)            # ... 0.5 s ago: the window still holds it, the truck is straight now
  assert jt.yaw_sum >= JT.LATE_DEG
  jt.update(0.0, junction(30.0, R=9.0, angle=90.0), 0.1, 0.0, 4.6, True)
  assert jt.state == JT.ARMED


def test_a_curve_the_other_way_does_not_skip():
  jt = JT.FmJunctionTurn(PHb(45, 25))
  _turning(jt, yaw=-0.4, req=-0.06)                   # turning left
  jt.update(-0.06, junction(9.0, R=9.0, angle=100.0), 0.1, -0.4, 4.6, True)
  assert jt.state == JT.ARMED


def _active_right(params=None):
  jt = JT.FmJunctionTurn(params or PHb(45, 25))
  jt.update(0.0, junction(30.0, R=9.0, angle=90.0), 0.1, 0.0, 4.6, True)
  for _ in range(150):
    jt.update(0.03, junction(10.0, R=9.0, angle=90.0), 0.1, 0.4, 4.6, True)
  assert jt.state == JT.ACTIVE and jt.added > 0.01
  return jt


def test_steering_against_the_turn_ends_it():
  jt = _active_right()
  steps = 0
  while jt.state == JT.ACTIVE:                        # he steers left (torque + left) on a right turn
    jt.update(0.03, junction(10.0, R=9.0, angle=90.0), 0.1, 0.4, 4.6, True, steering_pressed=True, steering_torque=1.5)
    steps += 1
  assert jt.state == JT.DONE and abs(steps * DT_CTRL - JT.OVERRIDE_TIME) < 0.02
  added, t_out = jt.adj, 0
  while abs(jt.adj) > 1e-3:
    out = jt.update(0.03, junction(10.0, R=9.0, angle=90.0), 0.1, 0.4, 4.6, True)
    t_out += 1
  # eased out at 250 deg/s of wheel (not the walking-pace build-up rate), and this junction does not come back
  wheel_deg = math.degrees(added * JT.FJ.DEFAULT_STEER_RATIO * JT.FJ.DEFAULT_WHEELBASE)
  assert t_out * DT_CTRL <= wheel_deg / JT.ADJ_RATE_MAX + 0.1
  for _ in range(100):
    out = jt.update(0.03, junction(10.0, R=9.0, angle=90.0), 0.1, 0.4, 4.6, True)
  assert abs(out - 0.03) < 1e-4 and jt.state == JT.DONE and not jt.fast_out


def test_steering_with_the_turn_or_a_short_bump_does_not_end_it():
  jt = _active_right()
  for _ in range(60):                                 # pushing tighter: still his and Junction Turn's together
    jt.update(0.03, junction(10.0, R=9.0, angle=90.0), 0.1, 0.4, 4.6, True, steering_pressed=True, steering_torque=-1.5)
  assert jt.state == JT.ACTIVE
  for _ in range(3):
    for _ in range(10):                               # 0.1 s bumps against it
      jt.update(0.03, junction(10.0, R=9.0, angle=90.0), 0.1, 0.4, 4.6, True, steering_pressed=True, steering_torque=1.5)
    jt.update(0.03, junction(10.0, R=9.0, angle=90.0), 0.1, 0.4, 4.6, True)
  assert jt.state == JT.ACTIVE


def test_steering_against_ends_the_exit_settle():
  jt = JT.FmJunctionTurn(PEx())
  _into_exit_after_left(jt)
  for _ in range(30):                                 # after the left he steers right (torque - = right): against the left
    out = jt.update(0.025, None, math.inf, 0.0, 4.6, True, steering_pressed=True, steering_torque=-1.5)
  assert jt.state == JT.DONE
  for _ in range(100):
    out = jt.update(0.025, None, math.inf, 0.0, 4.6, True)
  assert abs(out - 0.025) < 1e-4                      # no longer held at the margin


def test_handback_does_not_come_back_when_steering_out_of_the_turn():
  jt = JT.FmJunctionTurn(PHb(45, 25))
  jt.update(0.0, junction(30.0, R=9.0, angle=90.0), 0.1, 0.0, 4.6, True)
  while jt.psi < 65.0:
    jt.update(0.03, junction(10.0, R=9.0, angle=90.0), 0.1, 0.4, 4.6, True)
  w65 = jt.handback
  for _ in range(100):                                # steering back out: heading turned falls to ~55 deg
    jt.update(-0.01, junction(10.0, R=9.0, angle=90.0), 0.1, -0.2, 4.6, True)
    assert jt.handback <= w65 + 1e-9
  assert jt.psi < 60.0 and jt.psi_peak >= 65.0


# Start the Turn at the Corner (FM_JunctionTurnBlinkerStart) ---------------------------------------------------------------

class PBs(P):
  def __init__(self, on=True):
    super().__init__(True)
    self.bs = on

  def get_bool(self, k):
    return k == JT.PARAM or (k == JT.PARAM_BLINKER_START and self.bs)


def junction_ti(dist, turn_in_x=-12.0, R=9.0, angle=90.0, cls="residential"):
  j = junction(dist, R, angle)
  j.turnInX, j.osmClassOut = turn_in_x, cls
  return j


def test_entry_curvature_and_turn_in_math():
  assert JT.entry_curvature(-1.0, 9.0, 15.0) == 0.0
  lc = 2 * 9.0 * math.radians(15.0)
  assert abs(JT.entry_curvature(lc / 2, 9.0, 15.0) - 0.5 / 9.0) < 1e-9
  assert abs(JT.entry_curvature(3 * lc, 9.0, 15.0) - 1 / 9.0) < 1e-9
  assert JT.turn_in_x(junction_ti(30.0, -12.5)) == -12.5
  assert JT.turn_in_x(junction(30.0)) is None                     # no path data: no corner start
  assert JT.turn_in_x(junction_ti(30.0, -12.5, R=0.0)) is None


def corner_drive(params, blinker=1, cls="residential", model=0.0, v=4.6, steps=2500, angle=90.0):
  """the truck follows the output; the model asks `model` throughout (it never starts the turn on its own)"""
  jt = JT.FmJunctionTurn(params)
  dist, heading, out, log = 30.0, 0.0, model, []
  side = 1 if angle > 0 else -1
  for _ in range(steps):
    out = jt.update(model, junction_ti(max(dist, 0.0), cls=cls, angle=angle), 0.05, out * v, v, True, blinker=blinker)
    heading += side * math.degrees(out * v * DT_CTRL)
    log.append((dist, out, jt.state, jt.entry_by_distance, jt.d_in))
    dist -= v * DT_CTRL
    if jt.state in (JT.DONE, JT.EXIT):
      break
  return heading, log, jt


def test_corner_start_is_off_by_default():
  heading, log, jt = corner_drive(PBs(False))
  assert abs(heading) < 1.0 and all(o == 0.0 for _, o, *_ in log) and jt.state != JT.ACTIVE


def test_corner_start_turns_at_the_turn_in_point_when_the_model_does_not():
  heading, log, _ = corner_drive(PBs(True))
  first = next(d for d, o, *_ in log if abs(o) > 1e-4)
  assert 11.0 <= first <= 12.1                                     # starts at the turn-in point (12 m before the node)
  assert all(o >= 0.0 for _, o, *_ in log)                         # toward the turn only
  assert 75.0 <= heading <= 95.0                                   # and carries the turn through (psi_total 81 + smoothing)
  assert any(e for *_, e, _ in log)                                # the distance entry set the request
  assert max(o for _, o, *_ in log) <= 2.5 / 4.6 ** 2 + 1e-6       # within the cornering limit


def test_corner_start_left_turn():
  heading, log, _ = corner_drive(PBs(True), blinker=-1, angle=-90.0)
  assert all(o <= 0.0 for _, o, *_ in log) and 75.0 <= heading <= 95.0


@pytest.mark.parametrize("blinker,cls", [(0, "residential"), (-1, "residential"), (1, "service")])
def test_corner_start_needs_the_blinker_that_way_and_not_a_service_road(blinker, cls):
  heading, log, _ = corner_drive(PBs(True), blinker=blinker, cls=cls)
  assert abs(heading) < 1.0 and all(o == 0.0 for _, o, *_ in log)


def test_corner_start_never_lowers_a_model_already_turning():
  _, log, _ = corner_drive(PBs(True), model=0.2, steps=300)
  assert all(o >= 0.2 - 1e-9 for _, o, *_ in log)


def test_turn_in_distance_is_dead_reckoned_near_the_node():
  jt = JT.FmJunctionTurn(PBs(True))
  jt.update(0.0, junction_ti(30.0), 0.0, 0.0, 4.6, True, blinker=0)
  assert jt.state == JT.ARMED and abs(jt.d_in - 18.0) < 1e-6
  jt.update(0.0, junction_ti(20.0), 0.2, 0.0, 4.6, True, blinker=0)
  assert abs(jt.d_in - (20.0 - 4.6 * 0.2 - 12.0)) < 1e-6           # from the junction's distance (its age counted)
  d = jt.d_in
  for _ in range(10):                                              # nearer than TRUST_DIST: the log reads 0, not used
    jt.update(0.0, junction_ti(0.0), 0.0, 0.0, 4.6, True, blinker=0)
  assert abs(jt.d_in - (d - 10 * 4.6 * DT_CTRL)) < 1e-6


def test_corner_start_wiring():
  root = JT.__file__.split("openpilot/sunnypilot/")[0]
  keys = open(root + "openpilot/common/params_keys.h").read()
  assert '{"FM_JunctionTurnBlinkerStart", {PERSISTENT | BACKUP, BOOL, "0"}}' in keys    # off by default
  yaml = open(root + "openpilot/sunnypilot/sunnylink/settings_ui_src/pages/steering.yaml").read()
  assert "key: FM_JunctionTurnBlinkerStart" in yaml
  ctl = open(root + "openpilot/selfdrive/controls/controlsd.py").read()
  assert "jt.turnInDistance = " in ctl and "jt.entryByDistance = bool(self.fm_junction_turn.entry_by_distance)" in ctl
