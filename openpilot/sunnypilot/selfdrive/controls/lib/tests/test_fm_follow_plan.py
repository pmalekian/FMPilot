from types import SimpleNamespace as NS

import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib.fm_follow_plan import (FmFollowPlan, PARAM, TURN_FOLLOW_OFF, TURN_FOLLOW_TRACKER,
                                                                       read_turn_follow_mode)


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
  # only Turn Follow = FM Pilot (1) or Tracker (3) runs this follower; EVPilot (2), Off (0) and junk leave the request alone
  assert run(FmFollowPlan(FakeParams(1)), 0.005, 1, 2.0) != 0.005
  assert run(FmFollowPlan(FakeParams(3)), 0.005, 1, 2.0) != 0.005
  for mode in (0, 2, 7):
    assert run(FmFollowPlan(FakeParams(mode)), 0.005, 1, 2.0) == 0.005


def test_not_allowed_is_off_at_once():
  # controlsd holds FM Pilot's follower off while EVPilot's blends out (Turn Follow switched mid-turn): no stacking
  fp = FmFollowPlan(FakeParams(1))
  assert run(fp, 0.005, 1, 2.0) != 0.005
  out = fp.update(0.005, 1, 2.0, True, False, plan(0.05), allowed=False)
  assert out == 0.005 and fp.amount == 0.0


# Tracker (Turn Follow = Tracker, FM_TurnFollowPlan 3, Dec 12 2026): the request held within -10 %/+0 % of the plan's
# curve 0.5 s ahead, averaged over the last 6 model frames (new modelV2 frameIds only)

def mplan(k, frame_id, v=3.0):
  return NS(frameId=frame_id, orientationRate=NS(t=[0.0, 0.5, 1.0, 2.0], z=[k * v] * 4),
            velocity=NS(t=[0.0, 0.5, 1.0, 2.0], x=[v] * 4))


class Tracker:
  """controlsd at 100 Hz, modelV2 at 20 Hz: a new frameId every 5 calls."""
  def __init__(self, mode=TURN_FOLLOW_TRACKER):
    self.params = FakeParams(mode)
    self.fp = FmFollowPlan(self.params)
    self.calls = 0

  def step(self, req, sign, k_plan, v=2.0, lat=True, lc=False, ld=None, wheel=0.0, v_plan=3.0):
    out = self.fp.update(req, sign, v, lat, lc, mplan(k_plan, self.calls // 5, v_plan), ld, wheel)
    self.calls += 1
    return out

  def run(self, req, sign, k_plan, frames=100, **kw):
    out = req
    for _ in range(frames):
      out = self.step(req, sign, k_plan, **kw)
    return out


def test_read_turn_follow_mode_accepts_tracker():
  assert read_turn_follow_mode(FakeParams(3)) == TURN_FOLLOW_TRACKER
  assert read_turn_follow_mode(FakeParams(4)) == TURN_FOLLOW_OFF


def test_tracker_soft_request_up_to_0_9x_hard_down_to_1_0x_right_and_left():
  assert abs(Tracker().run(0.005, 1, 0.05) - 0.045) < 1e-9
  assert abs(Tracker().run(0.08, 1, 0.05) - 0.05) < 1e-9
  assert abs(Tracker().run(-0.005, -1, -0.05) + 0.045) < 1e-9
  assert abs(Tracker().run(-0.08, -1, -0.05) + 0.05) < 1e-9
  assert Tracker().run(0.048, 1, 0.05) == 0.048  # within the band: untouched


def test_tracker_band_is_in_road_terms():
  # as the bench: the band follows the plan's own side, even against the turn desire (positive right)
  assert abs(Tracker().run(0.005, 1, -0.01) + 0.009) < 1e-9


def test_tracker_no_change_without_turn_desire_lateral_or_in_lane_change():
  assert Tracker().run(0.005, 0, 0.05) == 0.005
  assert Tracker().run(0.005, 1, 0.05, lat=False) == 0.005
  assert Tracker().run(0.005, 1, 0.05, lc=True) == 0.005
  assert Tracker(TURN_FOLLOW_OFF).run(0.005, 1, 0.05) == 0.005


def test_tracker_no_speed_fade_fades_in_and_out_over_0_5_s():
  # FM Pilot's is gone over 20 mph; Tracker runs as long as the turn desire does
  assert run(FmFollowPlan(FakeParams(1)), 0.005, 1, 9.5) == 0.005
  assert abs(Tracker().run(0.005, 1, 0.05, v=9.5) - 0.045) < 1e-9
  tr = Tracker()
  assert abs(tr.step(0.005, 1, 0.05) - (0.005 + 0.04 * 0.02)) < 1e-9  # first frame: 2 % of the way
  tr.run(0.005, 1, 0.05)
  assert abs(tr.step(0.005, 0, 0.05) - (0.005 + 0.04 * 0.98)) < 1e-9  # desire gone: fading out
  assert tr.run(0.005, 0, 0.05, frames=60) == 0.005
  assert len(tr.fp.plan_avg) == 0 and tr.fp.sign == 0


def test_tracker_queued_car_gate_blocks_it():
  # Dec 9 2026, 00000154 --11 +42.4 s: the boost steered a left turn toward a car stopped 19-25 m ahead
  assert Tracker().run(-0.005, -1, -0.05, v=4.0, ld=lead(20.0, 0.0)) == -0.005
  tr = Tracker()
  tr.run(-0.005, -1, -0.05, ld=lead(20.0, 0.0))
  tr.run(-0.005, -1, -0.08, ld=None, frames=150)  # still held for 1.5 s after the car drops out...
  assert len(tr.fp.plan_avg) == 6 and abs(tr.fp.plan_avg[0] + 0.08) < 1e-9  # ...with the average kept current
  assert abs(tr.run(-0.005, -1, -0.08, frames=100) + 0.072) < 1e-9


def test_tracker_near_stop_scales_out():
  # 00000148 --1 +69-73 s: stopped mid right turn, the plan's speed and curve near zero; the request must not unwind
  assert Tracker().run(0.068, 1, 0.0, v=0.0, v_plan=0.0) == 0.068
  # plan speed 1.5 m/s at 0.5 s: half the change
  assert abs(Tracker().run(0.005, 1, 0.05, v_plan=1.5) - (0.005 + 0.04 * 0.5)) < 1e-9


def test_tracker_averages_six_model_frames_new_frames_only():
  tr = Tracker()
  tr.run(0.2, 1, 0.05)  # 20 model frames: average 0.05, amount 1, hard request clamped to the plan
  out = tr.step(0.2, 1, 0.08)  # calls == 100: frameId 20, a new model frame
  assert abs(out - (5 * 0.05 + 0.08) / 6) < 1e-9
  for _ in range(4):  # the same model frame again (frameId 20): the average doesn't move
    assert abs(tr.step(0.2, 1, 0.08) - (5 * 0.05 + 0.08) / 6) < 1e-9
  assert abs(tr.step(0.2, 1, 0.08) - (4 * 0.05 + 2 * 0.08) / 6) < 1e-9  # frameId 21
  assert abs(tr.run(0.2, 1, 0.08, frames=24) - 0.08) < 1e-9  # 6 model frames in: all 0.08
  # repeated frameId for many calls: one entry
  fp = FmFollowPlan(FakeParams(3))
  for i in range(50):
    fp.update(0.2, 1, 2.0, True, False, mplan(0.05 + i * 0.001, 7))
  assert len(fp.plan_avg) == 1 and abs(fp.plan_avg[0] - 0.05) < 1e-12


def test_tracker_average_cleared_on_a_new_turn():
  tr = Tracker()
  tr.run(0.2, 1, 0.05)
  assert len(tr.fp.plan_avg) == 6
  tr.step(-0.2, -1, -0.03)
  assert list(tr.fp.plan_avg) == [-0.03]


def test_switch_fm_to_tracker_mid_turn_fades_in_again():
  tr = Tracker(1)
  assert abs(tr.run(0.005, 1, 0.05) - 0.03) < 1e-6  # FM Pilot: plan 0.05 - (20 % + 0.01)
  tr.params.on = 3  # read every 50 calls
  out = tr.run(0.005, 1, 0.05, frames=50)
  assert tr.fp.mode == TURN_FOLLOW_TRACKER and tr.fp.amount < 0.05 and abs(out - 0.005) < 0.002
  assert abs(tr.run(0.005, 1, 0.05) - 0.045) < 1e-9


def test_fm_pilot_mode_unchanged_by_tracker():
  # Turn Follow = FM Pilot (1): values as before Tracker, frameId or not
  for pl in (plan(0.05), mplan(0.05, 3)):
    fp = FmFollowPlan(FakeParams(1))
    out = None
    for _ in range(100):
      out = fp.update(0.005, 1, 2.0, True, False, pl)
    assert abs(out - 0.03) < 1e-9 and len(fp.plan_avg) == 0
  assert abs(run(FmFollowPlan(FakeParams(1)), 0.005, 1, 8.0) - (0.005 + 0.025 * float(np.interp(8.0, [6.7056, 8.9408], [1, 0])))) < 1e-9
  assert abs(run(FmFollowPlan(FakeParams(1)), 0.08, 1, 2.0) - 0.07) < 1e-9
