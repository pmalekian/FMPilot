"""FM Pilot Junction Turn (fm_junction_turn): the geometric profile by heading turned, raising only, surviving the turn
desire dropping, and ending on heading. Closed loop on a kinematic truck: the truck follows the output curvature."""
import math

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
  assert controlsd.index("self.fm_junction_turn.update(") < controlsd.index("clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll)")
  assert custom.CarControlSP.FmJunctionTurn.schema.fields['aLatCap'].proto.ordinal.explicit == 6
