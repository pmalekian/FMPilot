"""FM Pilot Predictive Steering Request (FM_LatPredictive, fm_lat_predictive.py): the model's 20 Hz request sampled at
100 Hz along the plan's curvature rate, each new action filtered against that forecast. The closed-form properties: zero
lag on a ramp at the plan's rate, no bias on a constant, white noise cut to K / (2 - K), bounded extrapolation."""
import math
from itertools import pairwise
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_LATERAL_JERK, get_curvature_from_plan
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib import fm_lat_predictive as LP

REPO = Path(__file__).resolve().parents[6]
T_IDXS = np.array(ModelConstants.T_IDXS)
T_A = 0.275                       # the action's horizon: lat delay 0.2 + 0.075
STEPS = round(DT_MDL / DT_CTRL)   # controlsd frames per model frame: 5


class FakeParams:
  def __init__(self, on=False):
    self.on = on
    self.reads = 0

  def get_bool(self, key):
    assert key == LP.PARAM
    self.reads += 1
    return self.on


def run(lp, actions, slopes, v=3.0, lat_active=True, smooth_share=0.0):
  """controlsd at 100 Hz, modelV2 at 20 Hz: actions[n], slopes[n] arrive at t = n x 50 ms and are held for 5 frames.
  Returns [(t, raw action, request)] for every controlsd frame."""
  out = []
  for n, (a, s) in enumerate(zip(actions, slopes, strict=True)):
    for j in range(STEPS):
      req = lp.update(a, j == 0, s if j == 0 else None, v, lat_active, smooth_share)
      out.append((n * DT_MDL + j * DT_CTRL, a, req))
  return out


def ramp_plan(now: float, rate: float, v: float = 6.0):
  """a plan whose curvature ramps linearly in time, kappa(t) = rate x (now + t): (t, yaw rate, speed)"""
  return T_IDXS, rate * (now + T_IDXS) * v, np.full(len(T_IDXS), v)


# --- the plan's curvature rate ---

def test_slope_of_a_linear_plan_and_its_sign():
  for rate in (0.05, -0.08, 0.0):
    assert LP.plan_curvature_slope(*ramp_plan(1.0, rate), T_A) == pytest.approx(rate, abs=1e-12)
  # the sign is the request's: a plan turning harder to the right, read the way modeld reads a plan into a curvature
  # (yaw, yaw rate positive = right), gives a larger desired curvature later, and a positive slope
  t, yaw_rate, vx = ramp_plan(1.0, 0.05)
  yaw = np.concatenate(([0.0], np.cumsum(0.5 * (yaw_rate[1:] + yaw_rate[:-1]) * np.diff(t))))
  k_now = get_curvature_from_plan(yaw, yaw_rate, t, 6.0, T_A)
  later = ramp_plan(1.5, 0.05)[1]
  yaw_later = np.concatenate(([0.0], np.cumsum(0.5 * (later[1:] + later[:-1]) * np.diff(t))))
  assert get_curvature_from_plan(yaw_later, later, t, 6.0, T_A) > k_now > 0.0
  assert LP.plan_curvature_slope(t, yaw_rate, vx, T_A) > 0.0
  # unwinding a right turn: negative
  assert LP.plan_curvature_slope(t, 0.6 - 0.04 * 6.0 * T_IDXS, vx, T_A) == pytest.approx(-0.04)


def test_slope_at_a_crawl_and_at_the_plans_start():
  # plan speed is floored at 1 m/s, as the action's
  assert LP.plan_curvature_slope(T_IDXS, 0.03 * T_IDXS, np.full(33, 0.2), T_A) == pytest.approx(0.03)
  # an action horizon shorter than the difference's half-width: one-sided from the plan's start
  assert LP.plan_curvature_slope(*ramp_plan(0.0, 0.05), 0.05) == pytest.approx(0.05)


def test_unusable_plans_have_no_slope():
  t, w, v = ramp_plan(1.0, 0.05)
  assert LP.plan_curvature_slope([], [], [], T_A) is None
  assert LP.plan_curvature_slope(t, w[:-1], v, T_A) is None
  assert LP.plan_curvature_slope(t, w, v, float('nan')) is None
  bad = w.copy()
  bad[4:8] = np.nan
  assert LP.plan_curvature_slope(t, bad, v, T_A) is None
  m = SimpleNamespace(orientationRate=SimpleNamespace(t=list(t), z=list(w)), velocity=SimpleNamespace(x=list(v)))
  assert LP.slope_from_model(m, T_A) == pytest.approx(0.05)
  assert LP.slope_from_model(SimpleNamespace(), T_A) is None  # a modelV2 that can't be read
  empty = SimpleNamespace(orientationRate=SimpleNamespace(t=[], z=[]), velocity=SimpleNamespace(x=[]))
  assert LP.slope_from_model(empty, T_A) is None


def test_slope_limit():
  assert LP.slope_limit(0.0) == LP.slope_limit(3.0) == LP.SLOPE_MAX
  assert LP.slope_limit(10.0) == pytest.approx(MAX_LATERAL_JERK / 100.0)   # what clip_curvature lets through anyway
  assert LP.slope_limit(30.0) == pytest.approx(MAX_LATERAL_JERK / 900.0)


# --- the filter ---

@pytest.mark.parametrize("rate", [0.04, -0.1, 0.004])
def test_a_ramp_at_the_plans_rate_is_tracked_with_zero_lag(rate):
  lp = LP.FmLatPredictive(FakeParams(True))
  n = 60
  actions = [rate * i * DT_MDL for i in range(n)]
  out = run(lp, actions, [rate] * n)
  t, raw, req = (np.array(c) for c in zip(*out, strict=True))
  truth = rate * t                                        # the ramp the 20 Hz actions are samples of
  assert np.max(np.abs(req - truth)) < 1e-12              # on it at every 100 Hz frame: no lag, no staircase
  assert lp.kf == pytest.approx(actions[-1], abs=1e-12)   # zero innovation: the forecast lands on each new action
  # the raw staircase it replaces is late by 20 ms on average (0-40 ms)
  assert np.mean(np.abs(raw - truth)) == pytest.approx(abs(rate) * 0.02, rel=1e-9)
  assert np.max(np.abs(np.diff(req))) == pytest.approx(abs(rate) * DT_CTRL, rel=1e-6)   # even steps, not one of 5x


def test_an_offset_start_converges_onto_the_ramp():
  lp = LP.FmLatPredictive(FakeParams(True))
  rate = 0.05
  run(lp, [0.0], [rate])
  lp.kf = 0.03                                            # knocked off the ramp
  errs = []
  for i in range(1, 12):
    run(lp, [rate * i * DT_MDL], [rate])
    errs.append(abs(lp.kf - rate * i * DT_MDL))
  # the error shrinks by (1 - K) every model frame
  assert all(b == pytest.approx((1.0 - LP.K) * a, rel=1e-6) for a, b in pairwise(errs))
  assert errs[-1] < 1e-5


def test_no_bias_on_a_constant():
  lp = LP.FmLatPredictive(FakeParams(True))
  out = run(lp, [0.0375] * 80, [0.0] * 80)
  assert all(req == 0.0375 for _, _, req in out)          # exactly, at every tau


def test_white_noise_on_the_action_is_reduced():
  rng = np.random.default_rng(7)
  n, sigma = 40000, 0.004
  noise = sigma * rng.standard_normal(n)
  lp = LP.FmLatPredictive(FakeParams(True))
  out = run(lp, list(0.02 + noise), [0.0] * n)
  req = np.array([r for _, _, r in out])[::STEPS]         # the request at each model frame
  ratio = float(np.var(req[100:]) / np.var(noise[100:]))
  expected = LP.K / (2.0 - LP.K)                          # K^2 / (1 - (1 - K)^2)
  print(f"\nFM_LatPredictive white-noise variance ratio: {ratio:.4f} (K / (2 - K) = {expected:.4f}), std ratio {math.sqrt(ratio):.3f}")
  assert ratio == pytest.approx(expected, rel=0.04) and ratio < 0.45
  assert np.mean(req[100:]) == pytest.approx(0.02, abs=1e-4)   # and unbiased


def test_tau_is_clamped():
  lp = LP.FmLatPredictive(FakeParams(True))
  assert lp.update(0.01, True, 0.1, 3.0, True) == 0.01 and lp.tau == 0.0
  # tau is controlsd frames since the modelV2 arrived x 10 ms (counted, not wall time: the same in a replay)
  for n in range(1, 6):
    assert lp.update(0.01, False, None, 3.0, True) == pytest.approx(0.01 + 0.1 * n * DT_CTRL)
    assert lp.tau == pytest.approx(n * DT_CTRL)
  # the model stalls: the request stops advancing at TAU_MAX, however long
  for _ in range(5000):
    out = lp.update(0.01, False, None, 3.0, True)
  assert out == pytest.approx(0.01 + 0.1 * LP.TAU_MAX) and lp.tau == LP.TAU_MAX == 0.06
  # the next model frame starts it again
  lp.update(0.01, True, 0.1, 3.0, True)
  assert lp.tau == 0.0
  # before any modelV2 has arrived: held at TAU_MAX, with no rate to apply
  lp = LP.FmLatPredictive(FakeParams(True))
  assert lp.update(0.02, False, None, 3.0, True) == 0.02 and lp.tau == LP.TAU_MAX


def test_tau_does_not_read_the_clock():
  src = (REPO / "openpilot/sunnypilot/selfdrive/controls/lib/fm_lat_predictive.py").read_text()
  assert "import time" not in src and "monotonic" not in src
  controlsd = (REPO / "openpilot/selfdrive/controls/controlsd.py").read_text()
  call = controlsd[controlsd.index("model_request = self.fm_lat_predictive.update("):]
  assert "monotonic" not in call[:call.index("model_curvature = self.fm_follow_plan.update(")]


def test_stopped_with_a_turning_plan_the_request_is_the_action():
  # stopped at a junction, openpilot still steering (steerAtStandstill): modeld holds its request while the plan keeps
  # saying "about to turn". The request must be the action, not parked off it.
  lp = LP.FmLatPredictive(FakeParams(True))
  run(lp, [0.01] * 20, [0.1] * 20, v=4.0)                         # rolling up to the line
  out = run(lp, [0.01] * 200, [0.1] * 200, v=0.0)                 # 10 s stopped, the plan's rate at 0.1 1/m per s
  assert all(req == 0.01 for _, _, req in out)
  assert lp.kf == 0.01 and lp.slope == 0.0
  out = run(lp, [0.01] * 40, [0.15] * 40, v=0.29)                 # creeping under 0.3 m/s: the same
  assert all(req == 0.01 for _, _, req in out)
  # what it did before this fix (v >= 0.3, no smoothing share): parked (1 - K) / K x s x DT_MDL off, plus a sawtooth
  lp2 = LP.FmLatPredictive(FakeParams(True))
  out = run(lp2, [0.01] * 200, [0.15] * 200, v=0.31)
  assert max(req - 0.01 for _, _, req in out) == pytest.approx(0.15 * ((1 - LP.K) / LP.K * DT_MDL + 0.04), rel=1e-6)
  # moving off: starts fresh on the action
  out = run(lp, [0.012], [0.05], v=2.5)
  assert out[0][2] == 0.012 and lp.slope == 0.05


def test_at_a_crawl_the_rate_is_scaled_by_the_unsmoothed_share():
  for share, kept in ((1.0, 0.0), (0.0, 1.0), (0.25, 0.75), (5.0, 0.0), (-1.0, 1.0), (float('nan'), 0.0)):
    lp = LP.FmLatPredictive(FakeParams(True))
    run(lp, [0.0, 0.0], [0.1, 0.1], v=1.5, smooth_share=share)
    assert lp.slope == pytest.approx(0.1 * kept)                  # under 2 m/s: only the share modeld doesn't smooth
    lp = LP.FmLatPredictive(FakeParams(True))
    run(lp, [0.0, 0.0], [0.1, 0.1], v=2.0, smooth_share=share)
    assert lp.slope == 0.1                                        # from 2 m/s: the plan's rate
  # with Slow-Speed Steering Smoothing on (share 1) a steady action under 2 m/s is returned as it is, whatever the plan
  lp = LP.FmLatPredictive(FakeParams(True))
  out = run(lp, [0.03] * 100, [0.15] * 100, v=1.0, smooth_share=1.0)
  assert all(req == 0.03 for _, _, req in out)


def test_the_slope_in_use_is_limited_and_the_request_stays_near_the_action():
  lp = LP.FmLatPredictive(FakeParams(True))
  out = run(lp, [0.02] * 100, [50.0] * 100, v=3.0)        # a wild plan against a steady action
  assert lp.slope == LP.SLOPE_MAX
  bound = LP.SLOPE_MAX * ((1.0 - LP.K) / LP.K * DT_MDL + LP.TAU_MAX)   # steady-state offset + the most extrapolation
  assert max(abs(req - 0.02) for _, _, req in out) <= bound + 1e-12 and bound < 0.015
  # at speed the limit is the lateral-jerk rate: a few 1e-4 1/m at most
  lp = LP.FmLatPredictive(FakeParams(True))
  out = run(lp, [0.001] * 100, [-50.0] * 100, v=30.0)
  assert max(abs(req - 0.001) for _, _, req in out) <= (MAX_LATERAL_JERK / 900.0) * 0.094 + 1e-12
  # an unusable plan: no rate, a plain K filter
  lp = LP.FmLatPredictive(FakeParams(True))
  run(lp, [0.0, 0.01], [None, None])
  assert lp.slope == 0.0 and lp.kf == pytest.approx(LP.K * 0.01)


def test_the_slope_is_read_only_on_a_new_model_frame():
  lp = LP.FmLatPredictive(FakeParams(True))
  lp.update(0.0, True, 0.05, 3.0, True)
  lp.update(0.0, False, -0.1, 3.0, True)                  # not a new frame: ignored
  assert lp.slope == 0.05


def test_not_steering_resets_and_engaging_starts_from_the_action():
  lp = LP.FmLatPredictive(FakeParams(True))
  run(lp, [0.03] * 10, [0.1] * 10)
  assert lp.update(0.07, False, None, 3.0, False) == 0.07 and lp.kf == 0.07 and lp.slope == 0.0 and not lp.primed
  # engaged between model frames: starts on the action, no rate until the next frame
  assert lp.update(0.07, False, None, 3.0, True) == 0.07 and lp.primed
  assert lp.update(0.08, True, 0.1, 3.0, True) == pytest.approx(0.07 + LP.K * 0.01)


def test_off_returns_the_action_itself_and_still_logs():
  lp = LP.FmLatPredictive(FakeParams(False))
  rng = np.random.default_rng(5)
  msg = SimpleNamespace()
  for _ in range(200):
    a = float(0.03 * rng.standard_normal())
    for j in range(STEPS):
      out = lp.update(a, j == 0, 0.05, 3.0, True)
      assert out is a                                      # the same float: bit-identical
  lp.fill(msg)
  assert msg.on is False and msg.action == a
  assert msg.slope == 0.05 and msg.tau == pytest.approx(0.04) and msg.request == pytest.approx(lp.kf + 0.05 * 0.04)
  assert msg.request != a                                  # the shadow filter ran: what it would have sent


def test_errors_in_the_filter_never_escape():
  lp = LP.FmLatPredictive(FakeParams(True))
  assert lp.update(0.02, True, "not a number", 3.0, True) == 0.02               # a slope that can't be used
  nan = float('nan')
  assert math.isnan(lp.update(nan, True, 0.05, 3.0, True))                       # a NaN action passes as it does today
  assert lp.update(0.02, True, 0.05, 3.0, True) == 0.02 and math.isfinite(lp.kf)        # and the filter recovers

  class Broken:
    def get_bool(self, key):
      raise RuntimeError("no such key")
  assert LP.FmLatPredictive(Broken()).enabled is False


def test_setting_is_read_once_a_second():
  params = FakeParams(False)
  lp = LP.FmLatPredictive(params)
  start = params.reads
  for _ in range(5 * LP.PARAMS_PERIOD_FRAMES):
    lp.update(0.0, False, None, 3.0, True)
  assert params.reads - start == 5
  params.on = True
  for _ in range(LP.PARAMS_PERIOD_FRAMES):
    lp.update(0.0, False, None, 3.0, True)
  assert lp.enabled


def test_wiring_params_and_log_fields():
  controlsd = (REPO / "openpilot/selfdrive/controls/controlsd.py").read_text()
  raw = controlsd.index("model_request = model_v2.action.desiredCurvature")
  pred = controlsd.index("model_request = self.fm_lat_predictive.update(\n        model_request, fm_new_model, fm_slope, CS.vEgo, CC.latActive,")
  # a lateral maneuver (no model request in use): the filter starts over when the model is back
  maneuver = controlsd.index("if self.sm.valid['lateralManeuverPlan']:")
  reset = controlsd.index("self.fm_lat_predictive.reset(float(model_v2.action.desiredCurvature))")
  assert maneuver < reset < raw
  chain = controlsd.index("model_curvature = self.fm_follow_plan.update(model_request,")
  clip = controlsd.index("clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll)")
  assert raw < pred < chain < clip   # in place of the raw action, ahead of every FM layer and clip_curvature
  assert "self.fm_lat_predictive.fill(CC_SP.init('fmLatPredictive'))" in controlsd
  keys = (REPO / "openpilot/common/params_keys.h").read_text()
  assert '{"FM_LatPredictive", {PERSISTENT | BACKUP, BOOL, "0"}}' in keys  # off by default
  from openpilot.cereal import custom
  assert custom.CarControlSP.schema.fields['fmLatPredictive'].proto.ordinal.explicit == 11
  msg = custom.CarControlSP.new_message()
  lp = LP.FmLatPredictive(FakeParams(True))
  run(lp, [0.01, 0.02], [0.1, 0.1])
  lp.fill(msg.init('fmLatPredictive'))
  assert msg.fmLatPredictive.on and msg.fmLatPredictive.slope == pytest.approx(0.1)
  assert msg.fmLatPredictive.request == pytest.approx(lp.kf + 0.1 * 0.04)
