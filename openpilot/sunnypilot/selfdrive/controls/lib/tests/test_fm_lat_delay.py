"""FM Pilot Extra Lateral Delay (FM_LatDelayExtra, fm_lat_delay.py): the slider's value in seconds, eased in, added to the
delay modeld gives the model and to controlsd's, the model's plan read that much further ahead (the plan shift), and all
of it left out entirely at 0 (the default)."""
from itertools import pairwise
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import get_curvature_from_plan
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.fm_lat_delay import (
  ACTION_T_OFFSET, MAX_STEPS, PARAM, RAMP_PER_SECOND, READ_PERIOD_FRAMES, SHIFT_MAX, STEP_SECONDS, FmLatDelayExtra,
  extra_from_model, extra_seconds_from_param, model_lat_delay, plan_curvature_at, plan_shift, wrap_curvature_hook)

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
  d = FmLatDelayExtra(FakeParams(steps))
  action = lambda now: rate * (now + T_A)  # the model's action follows its plan at t_a  # noqa: E731
  for i in range(40):
    now = 0.2 + i * DT_MDL
    assert d.update() == pytest.approx(extra)
    d.plan(T_IDXS, *ramp_plan(now, rate), T_A)
    request = action(now) + d.correction(action(now))
    assert request == pytest.approx(action(now + extra), abs=1e-12)  # the action `extra` seconds later
    assert d.shift == pytest.approx(rate * extra, abs=1e-12)


def test_the_plan_shift_is_exactly_zero_when_off_and_bounded_when_on():
  d = FmLatDelayExtra(FakeParams(0))
  d.update()
  d.plan(T_IDXS, *ramp_plan(1.0, 0.5), T_A)
  assert d.shift == 0.0 and d.correction(0.03) == 0.0
  d = FmLatDelayExtra(FakeParams(30))
  d.update()
  d.plan(T_IDXS, *ramp_plan(1.0, 0.5), T_A)       # 0.5 1/m per s x 0.3 s = 0.15 asked
  assert d.shift == SHIFT_MAX == 0.05
  d.plan(T_IDXS, *ramp_plan(1.0, -0.5), T_A)
  assert d.shift == -SHIFT_MAX
  # no plan, a plan of the wrong length, a plan with NaNs: no shift
  d.plan(T_IDXS, None, None, T_A)
  assert d.shift == 0.0
  d.plan(T_IDXS, np.zeros(5), np.zeros(5), T_A)
  assert d.shift == 0.0
  yaw_rate, vx = ramp_plan(1.0, 0.03)
  yaw_rate[5:9] = np.nan
  d.plan(T_IDXS, yaw_rate, vx, T_A)
  assert d.shift == 0.0
  # at a crawl the plan's speed is floored at 1 m/s, as the action's
  slow = plan_shift(T_IDXS, 0.02 * T_IDXS, np.full(len(T_IDXS), 0.2), T_A, 0.15)
  assert slow == pytest.approx(0.02 * 0.15)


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
  md = SimpleNamespace(fmLatDelay=0.0, fmLatDelayExtra=0.0, fmLatDelayShift=0.0)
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
  shift = modeld.index("fm_base_lat_delay + frame_delay + action_delay)")
  call = modeld.index("action = model.get_action_from_model(")
  assert shift < call < modeld.index("fm_lat_delay.correction),")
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
