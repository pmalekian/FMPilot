from types import SimpleNamespace as NS

from openpilot.sunnypilot.selfdrive.controls.lib.fm_follow_plan import FmFollowPlan, PARAM


class FakeParams:
  def __init__(self, on):
    self.on = on

  def get_bool(self, k):
    return self.on if k == PARAM else False


def plan(k, v=3.0):
  ts = [0.0, 0.5, 1.0, 2.0]
  return NS(orientationRate=NS(t=ts, z=[k * v] * 4), velocity=NS(x=[v] * 4))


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
