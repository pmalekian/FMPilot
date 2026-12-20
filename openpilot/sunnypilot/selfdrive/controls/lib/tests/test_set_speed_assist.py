from types import SimpleNamespace

import pytest

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.set_speed_assist import GRACE, MAX_BOOST, RAMP_DOWN, RAMP_UP, SetSpeedAssist


def run(ssa, frames, a_e2e=0.1, a_cruise=1.2, v_mph=40., should_stop=False, curvature=0., enabled=True, personality=0, a_ego=0., lead=False,
        curve_offset=0., boosted=0.):
  sm = {'carState': SimpleNamespace(vEgo=v_mph * CV.MPH_TO_MS, aEgo=a_ego),
        'selfdriveState': SimpleNamespace(enabled=enabled, personality=SimpleNamespace(raw=personality)),
        'modelV2': SimpleNamespace(action=SimpleNamespace(shouldStop=should_stop, desiredCurvature=curvature)),
        'radarState': SimpleNamespace(leadOne=SimpleNamespace(present=lead))}
  return [ssa.update(sm, a_e2e, a_cruise, curve_offset, boosted) for _ in range(frames)][-1]


@pytest.mark.parametrize("personality", [0, 1, 2])
def test_ramps_to_the_personality_cap_under_cruise(personality):
  ssa = SetSpeedAssist()
  assert run(ssa, 1, personality=personality) == pytest.approx(0.1 + RAMP_UP * DT_MDL)
  assert run(ssa, 100, personality=personality) == pytest.approx(0.1 + MAX_BOOST[personality])
  assert run(ssa, 100, a_cruise=0.35, personality=personality) == pytest.approx(0.35)  # never above the cruise ramp


@pytest.mark.parametrize("boosted, extra", [(0.3, 0.4), (0.7, 0.), (1.0, 0.)])
def test_counts_commas_boost_toward_the_cap(boosted, extra):
  # a_e2e already holds comma's personality boost; SSA only tops up to its aggressive cap of 0.7 above the model (EVPilot cf14dea03)
  a_model = 0.1
  assert run(SetSpeedAssist(), 200, a_e2e=a_model + boosted, a_cruise=2.0, boosted=boosted) == pytest.approx(a_model + boosted + extra)


@pytest.mark.parametrize("kw, at_once", [({"a_e2e": -0.6}, True), ({"a_e2e": -0.5}, False), ({"should_stop": True}, True), ({"v_mph": 4.}, False),
                                         ({"a_cruise": -0.3}, False), ({"curvature": 0.01}, False), ({"enabled": False}, False),
                                         ({"curve_offset": -0.2}, False)])
def test_backs_off(kw, at_once):
  ssa = SetSpeedAssist()
  run(ssa, 100)
  a_e2e = kw.get("a_e2e", 0.1)
  assert (run(ssa, 1, **kw) == pytest.approx(a_e2e)) == at_once
  assert run(ssa, 100, **kw) == pytest.approx(a_e2e)


@pytest.mark.parametrize("v_mph, active", [(4., False), (6., True), (10., True), (19., True)])
def test_works_down_to_5_mph(v_mph, active):
  ssa = SetSpeedAssist()
  assert (run(ssa, 100, v_mph=v_mph) > 0.1 + 0.01) == active


@pytest.mark.parametrize("a_e2e, share", [(0.1, 1.), (-0.1, 1.), (-0.2, 0.75), (-0.3, 0.5), (-0.4, 0.25)])
def test_a_model_slow_down_shrinks_the_cap_in_proportion(a_e2e, share):
  ssa = SetSpeedAssist()
  assert run(ssa, 100, a_e2e=a_e2e, a_cruise=2.0) == pytest.approx(a_e2e + MAX_BOOST[0] * share)


def test_the_model_drifting_past_minus_0_1_trims_the_boost_without_a_drop():
  ssa = SetSpeedAssist()
  run(ssa, 100, a_e2e=0.1, a_cruise=2.0)
  boosts = []
  for a_e2e in [0.1 - 0.01 * i for i in range(31)]:  # the model eases from +0.1 to -0.2 over 1.5 s, as on route 86a69c7afc58c683/28
    run(ssa, 1, a_e2e=a_e2e, a_cruise=2.0)
    boosts.append(ssa.boost)
  assert boosts[-1] == pytest.approx(MAX_BOOST[0] * 0.75)  # the old gate had it at 0 here
  assert all(b - a > -RAMP_DOWN * DT_MDL / 2 for b, a in zip(boosts[1:], boosts, strict=False))  # never drains at the full rate


@pytest.mark.parametrize("lat_accel, share", [(0.3, 1.), (0.5, 1.), (0.75, 0.5), (1.0, 0.)])
def test_a_turn_shrinks_the_cap_in_proportion(lat_accel, share):
  ssa = SetSpeedAssist()
  v = 40. * CV.MPH_TO_MS
  assert run(ssa, 100, a_cruise=2.0, curvature=lat_accel / v ** 2) == pytest.approx(0.1 + MAX_BOOST[0] * share)


def test_a_lead_leaving_mid_boost_does_not_step_the_accel_down():
  ssa = SetSpeedAssist()
  run(ssa, 100, a_e2e=-0.12, a_cruise=2.0, a_ego=-0.2, lead=True)  # boost near the cap, a lead far ahead, the truck easing off
  before = run(ssa, 1, a_e2e=-0.12, a_cruise=2.0, a_ego=-0.2, lead=True)
  assert run(ssa, 1, a_e2e=-0.12, a_cruise=2.0, a_ego=-0.2) == pytest.approx(before)  # the lead leaves: the usual capped boost goes on


SLOWING = {"a_e2e": -0.8, "a_cruise": -0.5, "a_ego": -1.0}  # the model carries the truck's slowdown past the engage


def engaged_ssa():
  ssa = SetSpeedAssist()
  run(ssa, 1, enabled=False)
  return ssa


@pytest.mark.parametrize("after", [{"a_e2e": -1.6}, {"should_stop": True}, {"v_mph": 4.}])
def test_engage_grace_hands_back_at_once(after):
  ssa = engaged_ssa()
  assert run(ssa, 10, **SLOWING) == -0.5  # a ramp from the truck's accel up to the cruise ramp leads
  assert run(ssa, 10, **(SLOWING | {"a_e2e": -1.4})) == -0.5  # also while the model deepens the slowdown a little
  assert run(ssa, 1, **(SLOWING | after)) == after.get("a_e2e", -0.8)  # harder braking, a stop or low speed
  assert run(ssa, 1, **SLOWING) == -0.8  # and it never re-arms


def test_engage_grace_ends_after_the_window_and_fades_out_smoothly():
  ssa = engaged_ssa()
  assert run(ssa, int(GRACE / DT_MDL) - 1, **SLOWING) == -0.5
  assert run(ssa, 2, **SLOWING) == -0.8
  ssa = engaged_ssa()
  run(ssa, 10, **SLOWING)
  assert run(ssa, 1, a_e2e=-0.05, a_cruise=0.5) > -0.5  # braking faded out: no step down


def test_engage_grace_holds_a_slowdown_the_model_starts_after_the_engage():
  ssa = engaged_ssa()
  assert run(ssa, 1, a_e2e=-0.05, a_cruise=0.5) == pytest.approx(-0.05 + RAMP_UP * DT_MDL)  # not slowing yet: the usual ramp
  assert run(ssa, 10, a_e2e=-0.4, a_cruise=0.5, a_ego=-0.5) == pytest.approx(0.5)


@pytest.mark.parametrize("a_ego, v_mph", [(-1.0, 15.), (-2.0, 47.), (0., 15.)])
def test_no_grace_when_a_lead_leaves(a_ego, v_mph):
  # route fc7a/00000106: a 0.5 s phantom lead left while the model braked for a red light, and the old lead-leaves grace sped
  # the truck up toward it. Now the model's braking stands: no boost while it brakes past MODEL_BRAKING.
  ssa = engaged_ssa()
  run(ssa, int(GRACE / DT_MDL) + 10, a_e2e=-2.0, a_cruise=2.0, a_ego=a_ego, v_mph=v_mph)  # past the engage grace, braking
  run(ssa, 10, a_e2e=-2.0, a_cruise=2.0, a_ego=a_ego, v_mph=v_mph, lead=True)  # a lead blips in
  assert run(ssa, 60, a_e2e=-2.0, a_cruise=2.0, a_ego=a_ego, v_mph=v_mph) == -2.0  # and leaves: still the model's -2.0


def test_leaves_the_planner_curve_slowdown_alone():
  # the planner's CurveSpeed slows ahead of a curve the truck isn't in yet: like a turn, no boost against it and no grace
  ssa = SetSpeedAssist()
  assert run(ssa, 100, a_e2e=-0.2, a_cruise=2.0, curve_offset=-0.2) == pytest.approx(-0.2)
  assert run(ssa, 100, a_e2e=-0.2, a_cruise=2.0) > -0.2 + 0.1  # the same model slow-down without the curve gets the boost

  ssa = SetSpeedAssist()
  run(ssa, 1, enabled=False)
  assert run(ssa, 5, a_e2e=-0.3, a_ego=-0.3, curve_offset=-0.3) == pytest.approx(-0.3)  # an engage inside a curve slowdown: no grace
