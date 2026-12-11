from types import SimpleNamespace as NS

from openpilot.sunnypilot.selfdrive.controls.lib.fm_follow_plan import FmFollowPlan, PARAM


class FakeParams:
  def __init__(self, on):
    self.on = on

  def get(self, k, return_default=False):
    if k != PARAM:
      return None
    return self.on if isinstance(self.on, int) and not isinstance(self.on, bool) else int(bool(self.on))


def plan(k, v=3.0):
  ts = [0.0, 0.5, 1.0, 2.0]
  return NS(orientationRate=NS(t=ts, z=[k * v] * 4), velocity=NS(t=ts, x=[v] * 4))


def run(fp, req, sign, v, frames=100, k_plan=0.05):
  out = req
  for _ in range(frames):
    out = fp.update(req, sign, v, True, False, plan(k_plan))
  return out


def test_off_by_default_unchanged():
  assert run(FmFollowPlan(FakeParams(False)), 0.005, 1, 2.0) == 0.005


def test_raises_lagging_request_toward_plan_right_and_left():
  assert abs(run(FmFollowPlan(FakeParams(True)), 0.005, 1, 2.0) - (0.05 - (0.05 * 0.2 + 0.01))) < 1e-6
  assert abs(run(FmFollowPlan(FakeParams(True)), -0.005, -1, 2.0, k_plan=-0.05) + (0.05 - 0.02)) < 1e-6


def test_agreeing_request_untouched_and_no_turn_untouched():
  assert run(FmFollowPlan(FakeParams(True)), 0.048, 1, 2.0) == 0.048
  assert run(FmFollowPlan(FakeParams(True)), 0.005, 0, 2.0) == 0.005


def test_fades_in_no_step_and_gone_over_20mph():
  fp = FmFollowPlan(FakeParams(True))
  first = fp.update(0.005, 1, 2.0, True, False, plan(0.05))
  assert abs(first - 0.005) < 0.001
  assert run(FmFollowPlan(FakeParams(True)), 0.005, 1, 9.5) == 0.005


def test_inactive_when_lateral_off_or_lane_change():
  fp = FmFollowPlan(FakeParams(True))
  assert fp.update(0.005, 1, 2.0, False, False, plan(0.05)) == 0.005
  fp = FmFollowPlan(FakeParams(True))
  for _ in range(100):
    out = fp.update(0.005, 1, 2.0, True, True, plan(0.05))
  assert out == 0.005


def lead(d, v, present=True):
  return NS(present=present, dRel=d, vLead=v)


def run_lead(fp, req, sign, v, ld, frames=100, k_plan=0.05):
  out = req
  for _ in range(frames):
    out = fp.update(req, sign, v, True, False, plan(k_plan), ld)
  return out


def test_stopped_car_within_30_m_gates_it_off():
  # Dec 9 2026, 00000154 --11 +42.4 s: it steered the left turn toward a car stopped 19-25 m ahead
  assert run_lead(FmFollowPlan(FakeParams(True)), -0.005, -1, 4.0, lead(20.0, 0.0), k_plan=-0.05) == -0.005


def test_moving_or_far_or_absent_car_does_not_gate():
  want = 0.05 - (0.05 * 0.2 + 0.01)
  for ld in (lead(20.0, 5.0), lead(35.0, 0.0), lead(20.0, 0.0, present=False), None):
    assert abs(run_lead(FmFollowPlan(FakeParams(True)), 0.005, 1, 2.0, ld) - want) < 1e-6


def test_gate_holds_1_5_s_after_the_car_drops_out_then_fades_back():
  fp = FmFollowPlan(FakeParams(True))
  run_lead(fp, 0.005, 1, 2.0, lead(20.0, 0.0))
  assert run_lead(fp, 0.005, 1, 2.0, None, frames=140) == 0.005  # 1.4 s
  assert run_lead(fp, 0.005, 1, 2.0, None, frames=200) > 0.02


def test_mid_turn_radar_flicker_does_not_gate():
  # a car seen with the wheel already 60 deg into a right turn (angle positive left), or for under 0.3 s
  want = 0.05 - (0.05 * 0.2 + 0.01)
  fp = FmFollowPlan(FakeParams(True))
  out = 0.005
  for _ in range(100):
    out = fp.update(0.005, 1, 2.0, True, False, plan(0.05), lead(10.0, 0.0), -60.0)
  assert abs(out - want) < 1e-6
  fp = FmFollowPlan(FakeParams(True))
  for i in range(300):
    out = fp.update(0.005, 1, 2.0, True, False, plan(0.05), lead(10.0, 0.0) if i % 40 < 20 else None)
  assert abs(out - want) < 1e-6


def test_left_turn_wheel_sign():
  # left turn: the wheel 60 deg left (+60) is into the turn, so the car does not count
  fp = FmFollowPlan(FakeParams(True))
  out = -0.005
  for _ in range(100):
    out = fp.update(-0.005, -1, 2.0, True, False, plan(-0.05), lead(10.0, 0.0), 60.0)
  assert abs(out + 0.03) < 1e-6
  assert run_lead(FmFollowPlan(FakeParams(True)), -0.005, -1, 2.0, lead(10.0, 0.0), k_plan=-0.05) == -0.005


def test_stopped_mid_turn_leaves_the_request_alone():
  # 00000148 --1 +69-73 s: stopped mid right turn, the plan's speed and curve near zero; the request must not unwind
  stopped = NS(orientationRate=NS(t=[0.0, 0.5, 1.0, 2.0], z=[0.0] * 4), velocity=NS(t=[0.0, 0.5, 1.0, 2.0], x=[0.0] * 4))
  fp = FmFollowPlan(FakeParams(True))
  out = None
  for _ in range(100):
    out = fp.update(0.068, 1, 0.0, True, False, stopped)
  assert out == 0.068


def test_turn_follow_selector():
  # only Turn Follow = FM Pilot (1) runs this follower; EVPilot (2), Off (0) and junk leave the request alone
  assert run(FmFollowPlan(FakeParams(1)), 0.005, 1, 2.0) != 0.005
  for mode in (0, 2, 7):
    assert run(FmFollowPlan(FakeParams(mode)), 0.005, 1, 2.0) == 0.005


def test_not_allowed_is_off_at_once():
  # controlsd holds FM Pilot's follower off while EVPilot's blends out (Turn Follow switched mid-turn): no stacking
  fp = FmFollowPlan(FakeParams(1))
  assert run(fp, 0.005, 1, 2.0) != 0.005
  out = fp.update(0.005, 1, 2.0, True, False, plan(0.05), allowed=False)
  assert out == 0.005 and fp.amount == 0.0
