"""FM Pilot Extra Lateral Delay (FM_LatDelayExtra, fm_lat_delay.py): the slider's value in seconds, eased in, added to the
delay modeld gives the model and to controlsd's, the model's plan read that much further ahead (the plan shift) in turns
only (w_turn), and all of it left out entirely at 0 (the default)."""
from itertools import pairwise
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import get_curvature_from_plan
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.fm_lat_delay import (
  ACTION_T_OFFSET, MAX_STEPS, PARAM, RAMP_PER_SECOND, READ_PERIOD_FRAMES, SHIFT_MAX, STEP_SECONDS, TURN_SNAP, TURN_TAU,
  FmLatDelayExtra, extra_from_model, extra_seconds_from_param, model_lat_delay, plan_curvature_at, plan_max_curvature,
  plan_shift, turn_weight, wrap_curvature_hook)

T_IDXS = np.array(ModelConstants.T_IDXS)
T_A = 0.2 + ACTION_T_OFFSET  # the action time Crumbly is given today (0.275 s)

REPO = Path(__file__).resolve().parents[6]


class FakeParams:
  def __init__(self, value=None):
    self.value = value
    self.reads = 0

  def get(self, key, return_default=False):
    assert key == PARAM
    self.reads += 1
    return self.value


@pytest.mark.parametrize("value, seconds", [(0, 0.0), (1, 0.01), (15, 0.15), (18, 0.18), (30, 0.30), (31, 0.30), (500, 0.30),
                                             (-3, 0.0), (None, 0.0), ("garbage", 0.0), ("12", 0.12), (b"7", 0.07)])
def test_param_to_seconds(value, seconds):
  assert extra_seconds_from_param(value) == pytest.approx(seconds, abs=1e-12)
  assert 0.0 <= extra_seconds_from_param(value) <= MAX_STEPS * STEP_SECONDS


def test_default_is_exactly_zero_and_stays_zero():
  d = FmLatDelayExtra(FakeParams(None))
  assert all(d.update() == 0.0 for _ in range(100))
  d = FmLatDelayExtra(FakeParams(0))
  assert all(d.update() == 0.0 for _ in range(100))


def test_a_broken_params_reader_means_unchanged():
  class Broken:
    def get(self, *a, **k):
      raise RuntimeError("no such key")
  d = FmLatDelayExtra(Broken())
  assert d.update() == 0.0


def test_the_drive_starts_at_the_stored_value():
  d = FmLatDelayExtra(FakeParams(15))
  assert d.update() == pytest.approx(0.15)


def test_read_once_a_second():
  params = FakeParams(0)
  d = FmLatDelayExtra(params)
  start = params.reads
  for _ in range(10 * READ_PERIOD_FRAMES):
    d.update()
  assert params.reads - start == 10


def test_a_slider_change_eases_in_and_out():
  params = FakeParams(0)
  d = FmLatDelayExtra(params)
  for _ in range(5):
    d.update()
  params.value = 15
  out = [d.update() for _ in range(3 * READ_PERIOD_FRAMES)]
  steps = [b - a for a, b in pairwise(out)]
  assert max(steps) <= RAMP_PER_SECOND * DT_MDL + 1e-12 and min(steps) >= 0.0  # 10 ms a model frame at most
  assert out[-1] == pytest.approx(0.15)
  # 0.15 s at 0.2 s/s: within a second of the read
  first = next(i for i, x in enumerate(out) if x > 0.0)
  assert out[first + round(0.15 / (RAMP_PER_SECOND * DT_MDL))] == pytest.approx(0.15)
  params.value = 0
  out = [d.update() for _ in range(3 * READ_PERIOD_FRAMES)]
  assert out[-1] == 0.0 and all(b <= a for a, b in pairwise(out))  # and back to exactly 0


def ramp_plan(now: float, rate: float, v: float = 6.0):
  """a plan whose curvature ramps linearly in time: kappa(t) = rate x (now + t) at speed v -> (yaw rate, speed) at T_IDXS"""
  return rate * (now + T_IDXS) * v, np.full(len(T_IDXS), v)


def in_a_turn(d: FmLatDelayExtra, v: float = 6.0) -> FmLatDelayExtra:
  """a slow turn has been in the plan for 3 s: w_turn has settled on 1"""
  for _ in range(60):
    d.plan(T_IDXS, np.full(len(T_IDXS), 0.1 * v), np.full(len(T_IDXS), v), T_A, v)
  assert d.w_turn == 1.0
  return d


def test_plan_curvature_has_the_requests_sign():
  # a plan turning right the way modeld's own plan -> curvature path reads it (yaw and yaw rate positive): positive
  v, kappa = 6.0, 0.05
  yaw_rate = np.full(len(T_IDXS), kappa * v)
  desired = get_curvature_from_plan(yaw_rate * T_IDXS, yaw_rate, T_IDXS, v, T_A)
  assert desired == pytest.approx(kappa) and plan_curvature_at(T_A, T_IDXS, yaw_rate, np.full(len(T_IDXS), v)) == pytest.approx(kappa)
  # tightening to the right: the shift adds to the right (positive); to the left: negative
  assert plan_shift(T_IDXS, *ramp_plan(1.0, 0.04), T_A, 0.15) > 0.0
  assert plan_shift(T_IDXS, *ramp_plan(1.0, -0.04), T_A, 0.15) < 0.0
  # unwinding a right turn: the shift takes curvature off
  yaw_rate, vx = ramp_plan(1.0, -0.02)
  assert plan_shift(T_IDXS, yaw_rate + 0.1 * 6.0, vx, T_A, 0.15) < 0.0


@pytest.mark.parametrize("steps", [5, 10, 15, 18, 30])
@pytest.mark.parametrize("rate", [0.03, -0.05])
def test_on_a_linear_ramp_the_request_leads_the_action_by_exactly_the_extra(steps, rate):
  extra = extra_seconds_from_param(steps)
  d = in_a_turn(FmLatDelayExtra(FakeParams(steps)))        # in a turn (w_turn 1): the whole shift
  action = lambda now: rate * (now + T_A)  # the model's action follows its plan at t_a  # noqa: E731
  for i in range(40):
    now = 0.2 + i * DT_MDL
    assert d.update() == pytest.approx(extra)
    d.plan(T_IDXS, *ramp_plan(now, rate), T_A, 6.0)
    assert d.w_turn == 1.0
    request = action(now) + d.correction(action(now))
    assert request == pytest.approx(action(now + extra), abs=1e-12)  # the action `extra` seconds later
    assert d.shift == pytest.approx(rate * extra, abs=1e-12)


def test_the_plan_shift_is_exactly_zero_when_off_and_bounded_when_on():
  d = in_a_turn(FmLatDelayExtra(FakeParams(0)))
  d.update()
  d.plan(T_IDXS, *ramp_plan(1.0, 0.5), T_A, 6.0)
  assert d.shift == 0.0 and d.correction(0.03) == 0.0 and d.w_turn == 1.0  # off: nothing, even mid-turn
  d = in_a_turn(FmLatDelayExtra(FakeParams(30)))
  d.update()
  d.plan(T_IDXS, *ramp_plan(1.0, 0.5), T_A, 6.0)  # 0.5 1/m per s x 0.3 s = 0.15 asked
  assert d.shift == SHIFT_MAX == 0.05
  d.plan(T_IDXS, *ramp_plan(1.0, -0.5), T_A, 6.0)
  assert d.shift == -SHIFT_MAX
  # no plan, a plan of the wrong length, a plan with NaNs: no shift
  d.plan(T_IDXS, None, None, T_A, 6.0)
  assert d.shift == 0.0
  d.plan(T_IDXS, np.zeros(5), np.zeros(5), T_A, 6.0)
  assert d.shift == 0.0
  yaw_rate, vx = ramp_plan(1.0, 0.03)
  yaw_rate[5:9] = np.nan
  d.plan(T_IDXS, yaw_rate, vx, T_A, 6.0)
  assert d.shift == 0.0
  w = d.w_turn
  d.plan(T_IDXS, *ramp_plan(1.0, 0.03), T_A, float('nan'))   # a speed that can't be read: the shift fades out
  assert d.w_turn < w and abs(d.shift) < 0.03 * 0.3
  # at a crawl the plan's speed is floored at 1 m/s, as the action's
  slow = plan_shift(T_IDXS, 0.02 * T_IDXS, np.full(len(T_IDXS), 0.2), T_A, 0.15)
  assert slow == pytest.approx(0.02 * 0.15)


# --- the plan shift only in turns (w_turn) ---

def turn_plan(v: float, radius: float, start: float = 0.3, ramp: float = 1.0, angle_deg: float = 90.0):
  """a junction turn in the plan: curvature ramps to 1/R over `ramp` s from `start`, holds, and ramps out once the
  heading has turned angle_deg -> (yaw rate, speed) at T_IDXS"""
  hold = max(np.radians(angle_deg) * radius / v - ramp, 0.0)
  end = start + 2.0 * ramp + hold
  share = np.clip((T_IDXS - start) / ramp, 0.0, 1.0) * np.clip((end - T_IDXS) / ramp, 0.0, 1.0)
  return share / radius * v, np.full(len(T_IDXS), v)


def straight_plan(v: float):
  return np.zeros(len(T_IDXS)), np.full(len(T_IDXS), v)


def test_turn_weight_by_curvature_and_speed():
  assert turn_weight(0.0, 6.0) == turn_weight(0.015, 6.0) == 0.0          # straighter than R ~67 m: none
  assert turn_weight(0.025, 6.0) == pytest.approx(0.5)
  assert turn_weight(0.035, 6.0) == turn_weight(0.11, 6.0) == 1.0         # tighter than R ~29 m: all
  assert turn_weight(0.11, 0.0) == turn_weight(0.11, 10.0) == 1.0         # full below 10 m/s
  assert turn_weight(0.11, 12.0) == pytest.approx(0.5)
  assert turn_weight(0.11, 14.0) == turn_weight(0.11, 30.0) == 0.0        # gone by 14 m/s
  assert turn_weight(0.025, 12.0) == pytest.approx(0.25)
  assert turn_weight(float('nan'), 6.0) == 0.0 and turn_weight(0.11, float('nan')) == 0.0
  # continuous: no jump anywhere in curvature or speed
  ws = [turn_weight(k, 6.0) for k in np.linspace(0.0, 0.06, 601)]
  assert max(abs(b - a) for a, b in pairwise(ws)) < 0.0051
  ws = [turn_weight(0.11, v) for v in np.linspace(0.0, 20.0, 2001)]
  assert max(abs(b - a) for a, b in pairwise(ws)) < 0.0026


def test_the_tightest_curvature_in_the_next_two_seconds():
  assert plan_max_curvature(T_IDXS, *turn_plan(6.0, 9.0)) == pytest.approx(1.0 / 9.0)
  assert plan_max_curvature(T_IDXS, *turn_plan(6.0, 9.0, start=1.5)) == pytest.approx(0.5 / 9.0)   # half-way up its ramp at 2 s
  assert plan_max_curvature(T_IDXS, *turn_plan(6.0, 9.0, start=2.5)) == 0.0   # a turn further off than 2 s: not yet
  left = turn_plan(6.0, 9.0)
  assert plan_max_curvature(T_IDXS, -left[0], left[1]) == pytest.approx(1.0 / 9.0)   # either way
  assert plan_max_curvature(T_IDXS, *straight_plan(6.0)) == 0.0
  assert plan_max_curvature(T_IDXS, np.full(33, 0.05), np.full(33, 0.2)) == pytest.approx(0.05)  # speed floored at 1


@pytest.mark.parametrize("steps", [1, 5, 15, 30])
@pytest.mark.parametrize("v", [0.5, 3.0, 6.0, 12.0, 25.0])
def test_a_straight_plan_is_exactly_the_raw_action(steps, v):
  d = FmLatDelayExtra(FakeParams(steps))
  calls = []

  def blendful(curvature):
    calls.append(curvature)
    return 0.0

  hook = wrap_curvature_hook(blendful, d.correction)
  for i in range(100):
    action = 0.004 * np.sin(i / 7.0)
    d.update()
    d.plan(T_IDXS, *straight_plan(v), T_A, v)
    assert d.shift == 0.0 and d.w_turn == 0.0 and d.correction(action) == 0.0
    assert action + hook(action) == action and calls[-1] is action   # the same float goes on, untouched
  # straight right after a turn (w_turn still 1): still exactly the action, at once
  d = in_a_turn(FmLatDelayExtra(FakeParams(steps)))
  d.plan(T_IDXS, *straight_plan(v), T_A, v)
  assert d.shift == 0.0


def test_lane_keeping_wobble_on_a_straight_gets_no_shift():
  # a plan that drifts within R > 67 m (|kappa| <= 0.012), with a slope the shift would otherwise follow
  d = FmLatDelayExtra(FakeParams(15))
  yaw_rate, vx = 0.012 * np.sin(T_IDXS / 1.5) * 8.0, np.full(len(T_IDXS), 8.0)
  assert abs(plan_shift(T_IDXS, yaw_rate, vx, T_A, 0.15)) > 1e-4
  for _ in range(100):
    d.plan(T_IDXS, yaw_rate, vx, T_A, 8.0)
    assert d.shift == 0.0 and d.w_turn == 0.0


@pytest.mark.parametrize("side", [1, -1])
def test_a_ninety_degree_turn_at_6_ms_gets_the_whole_shift(side):
  d = FmLatDelayExtra(FakeParams(15))
  d.update()
  yaw_rate, vx = turn_plan(6.0, 9.0, start=0.0)   # turning in now: curvature climbing to 1/R over the next second
  yaw_rate = side * yaw_rate
  for _ in range(60):   # the turn has been in the plan for 3 s
    d.plan(T_IDXS, yaw_rate, vx, T_A, 6.0)
  full = plan_shift(T_IDXS, yaw_rate, vx, T_A, 0.15)
  assert d.w_turn == 1.0 and d.shift == full
  assert side * full == pytest.approx(0.15 / 9.0, rel=0.05)   # 0.15 s up the 1 s ramp to 1/R, toward the turn


@pytest.mark.parametrize("radius", [250.0, 60.0, 20.0])
def test_a_curve_at_highway_speed_gets_no_shift(radius):
  d = FmLatDelayExtra(FakeParams(30))
  d.update()
  yaw_rate, vx = turn_plan(25.0, radius)
  assert abs(plan_shift(T_IDXS, yaw_rate, vx, T_A, 0.3)) > 0.0
  for _ in range(100):
    d.plan(T_IDXS, yaw_rate, vx, T_A, 25.0)
    assert d.shift == 0.0 and d.w_turn == 0.0
  # and one that was turning slowly, now at speed: fades out, to exactly nothing
  d = in_a_turn(FmLatDelayExtra(FakeParams(30)))
  d.update()
  for _ in range(60):
    d.plan(T_IDXS, yaw_rate, vx, T_A, 25.0)
  assert d.shift == 0.0 and d.w_turn == 0.0


def test_the_turn_weight_cannot_step():
  d = FmLatDelayExtra(FakeParams(15))
  d.update()
  alpha = 1.0 - np.exp(-DT_MDL / TURN_TAU)
  turn, straight = turn_plan(6.0, 9.0), (0.004 * 6.0 * np.ones(len(T_IDXS)) * T_IDXS / 10.0, np.full(len(T_IDXS), 6.0))
  full = plan_shift(T_IDXS, *turn, T_A, 0.15)
  ws, shifts = [d.w_turn], [d.shift]
  for i in range(180):   # 2 s straight-ish, 4 s with the turn in the plan, 3 s without
    plan = turn if 40 <= i < 120 else straight
    d.plan(T_IDXS, *plan, T_A, 6.0)
    ws.append(d.w_turn)
    shifts.append(d.shift)
  steps = np.abs(np.diff(ws))
  assert steps.max() <= alpha + 1e-12 and alpha < 0.16            # the turn appearing: 15 % of the way per model frame
  assert all(0.0 <= w <= 1.0 for w in ws)
  assert ws[40] == 0.0 and ws[41] == pytest.approx(alpha)         # starts from nothing
  assert ws[41 + 5] == pytest.approx(1.0 - np.exp(-6 * DT_MDL / TURN_TAU))   # the 0.3 s first-order filter
  assert ws[120] == 1.0 and ws[-1] == 0.0                         # lands exactly on both ends (within TURN_SNAP)
  assert all(b >= a for a, b in pairwise(ws[40:121])) and all(b <= a for a, b in pairwise(ws[120:]))
  assert np.abs(np.diff(shifts[:121])).max() <= (alpha + TURN_SNAP) * abs(full) + 1e-12   # so the shift eases in
  # speed fading the turn out between 10 and 14 m/s: no step either
  d = in_a_turn(FmLatDelayExtra(FakeParams(15)))
  ws = [d.w_turn]
  for v in np.linspace(9.0, 15.0, 121):
    d.plan(T_IDXS, np.full(len(T_IDXS), 0.05 * v), np.full(len(T_IDXS), v), T_A, float(v))
    ws.append(d.w_turn)
  assert np.abs(np.diff(ws)).max() < 0.02 and ws[0] == 1.0 and ws[-1] < 0.1


def test_a_model_without_an_action_head_gets_no_plan_shift():
  # modeld reads such a model's curvature from its plan at lat_action_t, which already includes the extra
  # (get_curvature_from_output): the shift on top would lead twice
  yaw_rate, vx = turn_plan(6.0, 9.0, start=0.0)
  d = in_a_turn(FmLatDelayExtra(FakeParams(15)))
  d.update()
  d.plan(T_IDXS, yaw_rate, vx, T_A, 6.0, from_action=False)
  assert d.shift == 0.0 and d.correction(0.02) == 0.0 and d.w_turn == 1.0   # (the turn weight is still tracked)
  d.plan(T_IDXS, yaw_rate, vx, T_A, 6.0, from_action=True)
  assert d.shift == plan_shift(T_IDXS, yaw_rate, vx, T_A, 0.15) != 0.0
  d.plan(T_IDXS, yaw_rate, vx, T_A, 6.0)                                    # the default: an action head
  assert d.shift != 0.0
  # and the plan path's own lead is the whole extra: the curvature read at t_a + extra
  plan_read = lambda t: plan_curvature_at(t, T_IDXS, yaw_rate, vx)  # noqa: E731
  assert plan_read(T_A + 0.15) - plan_read(T_A) == pytest.approx(plan_shift(T_IDXS, yaw_rate, vx, T_A, 0.15))
  modeld = (REPO / "openpilot/sunnypilot/modeld_v2/modeld.py").read_text()
  assert "from_action='action' in model_output)" in modeld
  assert "if 'action' not in model_output:" in modeld       # the branch that reads the plan at lat_action_t


def test_the_curvature_hook_is_blendfuls_alone_when_off():
  calls = []

  def blendful(curvature):
    calls.append(curvature)
    return 0.25 * curvature

  off = wrap_curvature_hook(blendful, lambda c: 0.0, lambda c: 0.0)
  k = 0.0123456789
  assert off(k) == blendful(k) and calls[0] is k  # the same argument, the same result: bit-identical
  calls.clear()
  seen = []
  on = wrap_curvature_hook(blendful, lambda c: 0.01, lambda c: seen.append(c) or 0.002)
  out = on(k)
  assert seen == [k + 0.01]                      # the second correction sees the first
  assert calls == [k + 0.012]                    # Blendful sees the corrected curvature
  assert k + out == pytest.approx((k + 0.012) * 1.25)


def test_fill_and_the_controlsd_readers():
  md = SimpleNamespace(fmLatDelay=0.0, fmLatDelayExtra=0.0, fmLatDelayShift=0.0, fmLatDelayTurnWeight=0.0)
  # a modelDataV2SP without the fields (stock modeld, older logs): no extra, controlsd's own delay
  assert extra_from_model(md, False) == 0.0 and extra_from_model(md, True) == 0.0
  assert model_lat_delay(md, True, 0.21) == 0.21 and model_lat_delay(md, False, 0.21) == 0.21
  d = FmLatDelayExtra(FakeParams(15))
  extra = d.update()
  d.fill(md, 0.2 + 0.1 + extra)  # lagd's cached 0.2 + 0.1 s of crawl smoothing + the extra
  assert md.fmLatDelayExtra == pytest.approx(0.15) and md.fmLatDelay == pytest.approx(0.45)
  assert extra_from_model(md, True) == pytest.approx(0.15)
  assert extra_from_model(md, False) == 0.0
  assert model_lat_delay(md, True, 0.21) == pytest.approx(0.45)
  # nonsense in the message is not added
  assert extra_from_model(SimpleNamespace(fmLatDelayExtra=5.0), True) == 0.0
  assert extra_from_model(SimpleNamespace(fmLatDelayExtra=-0.1), True) == 0.0
  assert extra_from_model(SimpleNamespace(fmLatDelayExtra=float('nan')), True) == 0.0


def test_the_models_action_time_moves_by_exactly_the_extra():
  # modeld: lat_action_t = lat_delay + frame_delay (DT_MDL) + action_delay (DT_MDL / 2)
  assert ACTION_T_OFFSET == pytest.approx(DT_MDL + DT_MDL / 2)
  base = 0.2 + ACTION_T_OFFSET
  assert base == pytest.approx(0.275)                      # what Crumbly is given today
  assert base + extra_seconds_from_param(15) == pytest.approx(0.425)  # the measured ~0.43 s


def test_modeld_and_controlsd_wiring():
  modeld = (REPO / "openpilot/sunnypilot/modeld_v2/modeld.py").read_text()
  base = modeld.index("lat_delay = model.lat_delay + lat_smooth_seconds")
  add = modeld.index("if fm_lat_delay_extra := fm_lat_delay.update():")
  action_t = modeld.index("lat_action_t = lat_delay + frame_delay + action_delay")
  lcp = modeld.index("inputs['lateral_control_params'] = np.array([v_ego, lat_delay]")
  assert base < add < action_t < lcp  # added before the model's inputs are built
  assert "fm_lat_delay.fill(mdv2sp_send.modelDataV2SP, lat_delay)" in modeld
  # the plan shift: from the action time without the extra, set before the action is produced, riding the curvature hook
  assert modeld.index("fm_base_lat_delay = lat_delay") < add
  shift = modeld.index("fm_base_lat_delay + frame_delay + action_delay, v_ego,")
  call = modeld.index("action = model.get_action_from_model(")
  assert shift < call < modeld.index("fm_lat_delay.correction")
  controlsd = (REPO / "openpilot/selfdrive/controls/controlsd.py").read_text()
  base = controlsd.index('lat_delay = self.sm["lateralDelay"].lateralDelay + get_lat_smooth_seconds(')
  add = controlsd.index("if fm_lat_delay_extra := fm_lat_delay_extra_from_model(self.sm['modelDataV2SP'], self.sm.seen['modelDataV2SP']):")
  use = controlsd.index("self.calibrated_pose, curvature_limited, lat_delay)")
  assert base < add < use
  keys = (REPO / "openpilot/common/params_keys.h").read_text()
  assert '{"FM_LatDelayExtra", {PERSISTENT | BACKUP, INT, "0"}}' in keys  # off by default


def test_log_fields_are_new_ordinals_at_the_end():
  from openpilot.cereal import custom
  fields = custom.ModelDataV2SP.schema.fields
  assert [fields[f].proto.ordinal.explicit for f in ('fmLatDelay', 'fmLatDelayExtra', 'fmLatDelayShift')] == [32, 33, 34]
  msg = custom.ModelDataV2SP.new_message()
  assert msg.fmLatDelay == 0.0 and msg.fmLatDelayExtra == 0.0 and msg.fmLatDelayShift == 0.0
  assert fields['fmLatDelayTurnWeight'].proto.ordinal.explicit == 40
  d = in_a_turn(FmLatDelayExtra(FakeParams(15)))
  d.fill(msg, 0.35)
  assert msg.fmLatDelayTurnWeight == 1.0
