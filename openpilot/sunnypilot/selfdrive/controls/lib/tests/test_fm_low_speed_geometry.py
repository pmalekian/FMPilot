"""FM Pilot Low-Speed Geometry (FM_LowSpeedGeometry, fm_low_speed_geometry.py): pure pursuit on the model's planned path
under 5 m/s. The closed form is checked on exact circles (the camera ahead of the rear axle), then the blend, the hold,
the setting easing in, the crawl hold standing down, and that off changes nothing."""
import math
from functools import partial
from itertools import pairwise
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import get_curvature_from_plan
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
from openpilot.sunnypilot.modeld_v2.modeld import ModelState
from openpilot.sunnypilot.selfdrive.controls.lib import fm_low_speed_geometry as G
from openpilot.sunnypilot.selfdrive.controls.lib.fm_lat_delay import wrap_curvature_hook
from openpilot.sunnypilot.selfdrive.controls.lib.fm_low_speed_steering import (CRAWL_HOLDING, CRAWL_OFF, CRAWL_PARAM,
                                                                                CRAWL_RELEASING, SMOOTH_PARAM,
                                                                                FmLowSpeedSteering)

REPO = Path(__file__).resolve().parents[6]
T_IDXS = np.array(ModelConstants.T_IDXS)
CP = SimpleNamespace(lateralSmoothSeconds=0.4000000059604645, lateralCrawlHoldSpeed=3.0)


class FakeParams:
  def __init__(self, on=False):
    self.on = on
    self.reads = 0

  def get_bool(self, key):
    assert key == G.PARAM
    self.reads += 1
    return self.on

  def get(self, key, return_default=False):  # fm_low_speed_steering's two settings: on
    assert key in (SMOOTH_PARAM, CRAWL_PARAM)
    return True


def camera_path(radius: float, v: float, side: int = 1, a: float = G.CAMERA_AHEAD, t=T_IDXS):
  """The camera's path, in its own frame now (x ahead, y right), while the rear axle drives a circle of this radius at
  speed v: side +1 right, -1 left. Exact: rear axle at (R sin th, s R (1 - cos th)), heading s th, th = v t / R; the camera
  is `a` ahead of it along the heading; the frame's origin is the camera now, (a, 0)."""
  th = v * np.asarray(t) / radius
  x = radius * np.sin(th) + a * np.cos(th) - a
  y = side * (radius * (1.0 - np.cos(th)) + a * np.sin(th))
  return x, y


def straight_plan(v: float):
  return v * T_IDXS, np.zeros(len(T_IDXS))


@pytest.mark.parametrize("radius", [6.0, 9.0, 15.0, 30.0, 80.0])
@pytest.mark.parametrize("v", [0.5, 1.0, 2.0, 3.0, 4.0, 5.0])
@pytest.mark.parametrize("side", [1, -1])
def test_a_circle_gives_one_over_its_radius(radius, v, side):
  # the plan as modeld has it: 33 points at T_IDXS (the look-ahead point is interpolated between two of them)
  k = G.pursuit_curvature(*camera_path(radius, v, side), v)
  assert k == pytest.approx(side / radius, rel=0.01)
  # finely sampled, the closed form is exact
  k = G.pursuit_curvature(*camera_path(radius, v, side, t=np.linspace(0.0, 10.0, 20001)), v)
  assert k == pytest.approx(side / radius, rel=1e-5)


@pytest.mark.parametrize("radius", [6.0, 12.0, 40.0])
def test_without_the_camera_offset_it_is_textbook_pure_pursuit(radius):
  # a = 0: a circle through the origin, tangent to x: kappa = 2 y / d^2 (StarPilot's creep-turn form)
  t = np.linspace(0.0, 10.0, 20001)
  x, y = camera_path(radius, 2.0, 1, a=0.0, t=t)
  assert G.pursuit_curvature(x, y, 2.0, camera_ahead=0.0) == pytest.approx(1.0 / radius, rel=1e-5)
  i = int(np.argmax(np.hypot(x, y) >= G.lookahead(2.0)))
  assert 2.0 * y[i] / (x[i] ** 2 + y[i] ** 2) == pytest.approx(1.0 / radius, rel=1e-6)
  # and ignoring the offset on the real (camera) path over-asks: 1.6x here, the 1.3-3x measured on 000001a8
  k0 = G.pursuit_curvature(*camera_path(radius, 2.0, 1, t=t), 2.0, camera_ahead=0.0)
  assert k0 >= min(1.3 / radius, G.MAX_CURVATURE)


@pytest.mark.parametrize("v", [0.3, 1.0, 2.9, 4.0, 5.0, 9.0])
def test_a_straight_plan_gives_zero(v):
  assert G.pursuit_curvature(*straight_plan(max(v, 0.4)), v) == 0.0


def test_the_sign_is_the_requests():
  # a plan turning right as modeld's plan -> curvature path reads it: yaw and yaw rate positive -> positive curvature.
  # The same motion's positions: x = int cos(yaw), y = int sin(yaw) -> y positive (to the right) -> pursuit positive.
  v, kappa = 3.0, 0.08
  yaw = kappa * v * T_IDXS
  assert get_curvature_from_plan(yaw, np.full(len(T_IDXS), kappa * v), T_IDXS, v, 0.275) == pytest.approx(kappa)
  x, y = np.sin(yaw) / kappa, (1.0 - np.cos(yaw)) / kappa  # the rear axle's path for that yaw
  assert y[10] > 0.0
  assert G.pursuit_curvature(x, y, v, camera_ahead=0.0) == pytest.approx(kappa, rel=0.01)
  assert G.pursuit_curvature(*camera_path(1.0 / kappa, v, 1), v) > 0.0 > G.pursuit_curvature(*camera_path(1.0 / kappa, v, -1), v)


def test_lookahead_and_speed_weight():
  assert G.lookahead(0.0) == G.lookahead(2.5) == 3.0 and G.lookahead(5.0) == pytest.approx(6.0)
  assert G.speed_weight(0.0) == G.speed_weight(3.0) == 1.0
  assert G.speed_weight(5.0) == G.speed_weight(12.0) == 0.0
  assert G.speed_weight(4.0) == pytest.approx(0.5)
  # continuous at both ends
  for v in (3.0, 5.0):
    assert abs(G.speed_weight(v + 1e-6) - G.speed_weight(v - 1e-6)) < 1e-5
  ws = [G.speed_weight(v) for v in np.linspace(0.0, 8.0, 801)]
  assert all(a >= b for a, b in pairwise(ws)) and max(a - b for a, b in pairwise(ws)) < 0.006


def test_unusable_plans():
  x, y = camera_path(10.0, 2.0)
  assert G.pursuit_curvature(x[:1], y[:1], 2.0) is None
  assert G.pursuit_curvature(x, y[:-1], 2.0) is None
  assert G.pursuit_curvature(0.05 * T_IDXS, np.zeros(33), 1.0) is None       # stops 0.5 m ahead: no direction to follow
  bad = y.copy()
  bad[7] = np.nan
  assert G.pursuit_curvature(x, bad, 2.0) is None
  assert G.pursuit_curvature(-x, y, 2.0) is None                              # the point is behind
  # a path that bends more than a truck can: capped
  assert G.pursuit_curvature(*camera_path(2.5, 1.0, a=0.0), 1.0, camera_ahead=0.0) == G.MAX_CURVATURE


def run(geo, plan, v, action, lat_active=True, measured=0.0):
  """one model frame; returns the request (before Blendful and the smoothing)"""
  geo.update()
  geo.plan(plan[0], plan[1], v, lat_active, measured)
  return action + geo.correction(action)


def test_blend_by_speed_on_a_circle():
  geo = G.FmLowSpeedGeometry(FakeParams(True))
  action = 0.2  # the action over-asking at a crawl
  for v, share in ((1.0, 1.0), (3.0, 1.0), (3.5, 0.75), (4.0, 0.5), (4.5, 0.25)):
    out = run(geo, camera_path(12.0, v), v, action)
    k = G.pursuit_curvature(*camera_path(12.0, v), v)
    assert geo.weight == pytest.approx(share)
    assert out == pytest.approx(share * k + (1.0 - share) * action)
  # from 5 m/s the model's curvature is returned untouched
  for v in (5.0, 5.01, 9.0, 30.0):
    geo.update()
    geo.plan(*camera_path(60.0, v), v, True, 0.0)
    assert geo.correction(action) == 0.0 and geo.weight == 0.0
  # continuity across 3 and 5 m/s
  outs = [run(geo, camera_path(12.0, v), v, action) for v in np.linspace(2.5, 5.5, 301)]
  assert max(abs(b - a) for a, b in pairwise(outs)) < 2e-3


def test_a_straight_plan_calms_a_noisy_crawl():
  rng = np.random.default_rng(1)
  geo = G.FmLowSpeedGeometry(FakeParams(True))
  outs = [run(geo, straight_plan(1.5), 1.5, 0.04 * rng.standard_normal()) for _ in range(200)]
  assert max(abs(o) for o in outs) < 1e-12  # straight path -> straight wheel, whatever the action says


def test_hold_below_crawl_speed_and_on_a_short_plan():
  geo = G.FmLowSpeedGeometry(FakeParams(True))
  out = run(geo, camera_path(10.0, 1.0), 1.0, 0.0)
  assert out == pytest.approx(0.1, rel=0.01) and not geo.held
  held = out
  # stopped: the plan is noise, the last value is kept
  for _ in range(40):
    assert run(geo, camera_path(4.0, 0.2, -1), 0.2, 0.15) == pytest.approx(held, abs=1e-12) and geo.held
  # creeping with a plan that stops short of the look-ahead: still held
  assert run(geo, (0.05 * T_IDXS, 0.01 * T_IDXS), 1.0, -0.1) == pytest.approx(held, abs=1e-12) and geo.held
  # moving again on a usable plan: fresh
  assert run(geo, straight_plan(1.0), 1.0, 0.15) == pytest.approx(0.0, abs=1e-12) and not geo.held


def test_the_held_value_follows_the_wheel_while_not_steering():
  geo = G.FmLowSpeedGeometry(FakeParams(True))
  run(geo, camera_path(10.0, 1.0), 1.0, 0.0)
  run(geo, straight_plan(0.1), 0.1, 0.0, lat_active=False, measured=-0.03)
  assert geo.pursuit == -0.03 and geo.held
  run(geo, straight_plan(0.1), 0.1, 0.0, lat_active=False, measured=float('nan'))
  assert geo.pursuit == -0.03
  run(geo, straight_plan(0.1), 0.1, 0.0, lat_active=False, measured=5.0)
  assert geo.pursuit == G.MAX_CURVATURE


def test_no_pursuit_value_yet_means_no_blend():
  geo = G.FmLowSpeedGeometry(FakeParams(True))
  assert run(geo, (None, None), 1.0, 0.07) == 0.07 and geo.weight == 0.0
  assert run(geo, straight_plan(0.1), 0.1, 0.07) == 0.07  # stopped from the start: nothing held yet


def test_off_adds_exactly_nothing_and_still_logs():
  geo = G.FmLowSpeedGeometry(FakeParams(False))
  md = SimpleNamespace()
  for i in range(100):
    v = 0.5 + 0.05 * i
    action = 0.03 * math.sin(i)
    geo.update()
    geo.plan(*camera_path(10.0, v), v, True, 0.0)
    assert geo.correction(action) == 0.0
    geo.fill(md)
    assert md.fmGeoOn is False and md.fmGeoWeight == 0.0 and md.fmGeoAction == action
    assert md.fmGeoCurvature == pytest.approx(0.1, rel=0.01) and md.fmGeoHeld is False  # what it would have asked


def test_setting_read_once_a_second_and_eased_in_and_out():
  params = FakeParams(False)
  geo = G.FmLowSpeedGeometry(params)
  start = params.reads
  for _ in range(5 * G.READ_PERIOD_FRAMES):
    geo.update()
  assert params.reads - start == 5 and geo.share == 0.0
  params.on = True
  shares = []
  for _ in range(3 * G.READ_PERIOD_FRAMES):
    geo.update()
    shares.append(geo.share)
  steps = [b - a for a, b in pairwise(shares)]
  assert shares[-1] == 1.0 and max(steps) <= DT_MDL / G.SHARE_RAMP_SECONDS + 1e-12 and min(steps) >= 0.0
  params.on = False
  for _ in range(3 * G.READ_PERIOD_FRAMES):
    geo.update()
  assert geo.share == 0.0  # exactly: off is off
  # a drive that starts with it on starts at full share
  assert G.FmLowSpeedGeometry(FakeParams(True)).share == 1.0


def test_fill():
  geo = G.FmLowSpeedGeometry(FakeParams(True))
  md = SimpleNamespace()
  geo.update()
  geo.fill(md)  # before any plan or action (the Jetlink large model never calls the hook)
  assert (md.fmGeoOn, md.fmGeoWeight, md.fmGeoCurvature, md.fmGeoHeld, md.fmGeoAction) == (True, 0.0, 0.0, False, 0.0)
  run(geo, camera_path(10.0, 4.0), 4.0, 0.02)
  geo.fill(md)
  assert md.fmGeoWeight == pytest.approx(0.5) and md.fmGeoCurvature == pytest.approx(0.1, rel=0.01) and md.fmGeoAction == 0.02


# --- through modeld_v2's get_action_from_model (the action path, post-FOF smoothing) ---

def _state():
  return SimpleNamespace(generation=12, LAT_SMOOTH_SECONDS=0.0, LONG_SMOOTH_SECONDS=0.3, MIN_LAT_CONTROL_SPEED=0.3,
                         PLANPLUS_CONTROL=1.0, mlsim=False, constants=None)


def _action(hook, v_ego, raw_curvature, prev=0.0, lat_smooth_seconds=0.0):
  output = {'action': np.array([[raw_curvature * max(1.0, v_ego) ** 2, 0.0]], dtype=np.float32)}
  prev_action = log.ModelDataV2.Action(desiredCurvature=prev, desiredAcceleration=0.0)
  return ModelState.get_action_from_model(_state(), output, prev_action, 0.3, 0.3, v_ego, hook,
                                          lat_smooth_seconds=lat_smooth_seconds).desiredCurvature


def blendful(calls, curvature):
  calls.append(curvature)
  return 0.1 * curvature


def test_off_is_bit_identical_through_modeld():
  geo = G.FmLowSpeedGeometry(FakeParams(False))
  rng = np.random.default_rng(3)
  for i in range(300):
    v = float(abs(6.0 * math.sin(i / 40.0)))
    raw = float(0.05 * rng.standard_normal())
    prev = float(0.02 * rng.standard_normal())
    smooth = 0.4 if i % 2 else 0.0
    plain_calls, hook_calls = [], []
    plain = _action(partial(blendful, plain_calls), v, raw, prev, smooth)
    geo.update()
    geo.plan(*camera_path(8.0, max(v, 0.4), 1 if i % 3 else -1), v, True, 0.0)
    hooked = _action(wrap_curvature_hook(partial(blendful, hook_calls), lambda c: 0.0, geo.correction), v, raw, prev, smooth)
    assert hooked == plain and hook_calls == plain_calls  # the same floats, not just close


def test_on_it_reaches_the_request_before_blendful_and_the_smoothing():
  geo = G.FmLowSpeedGeometry(FakeParams(True))
  v, raw = 2.0, 0.15
  k = G.pursuit_curvature(*camera_path(10.0, v), v)
  calls = []
  geo.update()
  geo.plan(*camera_path(10.0, v), v, True, 0.0)
  out = _action(wrap_curvature_hook(partial(blendful, calls), geo.correction), v, raw, prev=0.0, lat_smooth_seconds=0.4)
  assert calls[0] == pytest.approx(k)  # Blendful sees the pursuit curvature (all of it under 3 m/s)
  alpha = 1.0 - math.exp(-DT_MDL / 0.4)
  assert out == pytest.approx(alpha * 1.1 * k, rel=1e-5)  # then the low-speed smoothing, as for the model's own


# --- the crawl hold stands down while it is on ---

def test_crawl_hold_is_not_started_while_geometry_is_on():
  ls = FmLowSpeedSteering(CP, FakeParams())
  ls.geometry_on = True
  plan = straight_plan(1.5)
  prev = 0.0
  for i in range(100):
    request = 0.03 * math.sin(i * 0.4)
    ls.update()
    prev = ls.crawl(request, prev, 1.5, plan[0], plan[1], True)
    assert prev == request and not ls.held and ls.crawl_state == CRAWL_OFF


def test_a_hold_in_progress_fades_out_when_geometry_turns_on_and_off_is_unchanged():
  ls = FmLowSpeedSteering(CP, FakeParams())
  plan = straight_plan(1.5)
  prev, states = 0.0, []
  for i in range(60):
    ls.update()
    ls.geometry_on = i >= 20
    prev = ls.crawl(0.05, prev, 1.5, plan[0], plan[1], True)
    states.append(ls.crawl_state)
  assert states[19] == CRAWL_HOLDING and states[20] == CRAWL_RELEASING and states[-1] == CRAWL_OFF
  assert prev == 0.05  # back on the request, with no step on the way (the 1 s crossfade)
  # geometry_on False (the default): the hold as before
  ls = FmLowSpeedSteering(CP, FakeParams())
  assert ls.geometry_on is False
  ls.update()
  ls.crawl(0.05, 0.0, 1.5, plan[0], plan[1], True)
  assert ls.crawl_state == CRAWL_HOLDING


def test_wiring_params_and_log_fields():
  modeld = (REPO / "openpilot/sunnypilot/modeld_v2/modeld.py").read_text()
  assert modeld.index("low_speed.update()\n    fm_geo.update()\n    low_speed.geometry_on = fm_geo.on") > 0
  plan = modeld.index("fm_geo.plan(fm_plan[:, Plan.POSITION][:, 0]")
  call = modeld.index("action = model.get_action_from_model(")
  hook = modeld.index("fm_lat_delay.correction, fm_geo.correction),")  # after the plan shift, ahead of Blendful
  crawl = modeld.index("action.desiredCurvature = low_speed.crawl(")
  assert plan < call < hook < crawl
  assert "fm_geo.fill(mdv2sp_send.modelDataV2SP)" in modeld
  keys = (REPO / "openpilot/common/params_keys.h").read_text()
  assert '{"FM_LowSpeedGeometry", {PERSISTENT | BACKUP, BOOL, "0"}}' in keys  # off by default
  from openpilot.cereal import custom
  fields = custom.ModelDataV2SP.schema.fields
  names = ('fmGeoOn', 'fmGeoWeight', 'fmGeoCurvature', 'fmGeoHeld', 'fmGeoAction')
  assert [fields[f].proto.ordinal.explicit for f in names] == [35, 36, 37, 38, 39]
  msg = custom.ModelDataV2SP.new_message()
  G.FmLowSpeedGeometry(FakeParams(False)).fill(msg)
  assert msg.fmGeoOn is False and msg.fmGeoWeight == 0.0
