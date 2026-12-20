"""FM Pilot Accel picker (FM_AccelBoostMode): values, default, and what each mode does in the real planner."""
import numpy as np
import pytest

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.tests import fm_long_scenarios as S
from openpilot.selfdrive.controls.lib.speed_boost import MAX_SPEED, MIN_SPEED, SpeedBoost
from openpilot.sunnypilot.selfdrive.controls.lib.fm_evp_long_modes import (ACCEL_EP_SET_SPEED, ACCEL_MODEL_SPEED_BOOST, ACCEL_OFF,
                                                                          ACCEL_OP_BOOST, PARAM_ACCEL, PARAM_SPEED_BOOST,
                                                                          PARAM_SPEED_BOOST_MAX, PARAM_SPEED_BOOST_MIN, READ_PERIOD,
                                                                          FmEvpLongModes)


@pytest.fixture(autouse=True)
def prefix():
  with OpenpilotPrefix(shared_download_cache=True):
    yield


def test_default_is_op_boost_as_adventurepilot():
  assert FmEvpLongModes().accel_mode == ACCEL_OP_BOOST
  assert Params().get(PARAM_ACCEL, return_default=True) == ACCEL_OP_BOOST


@pytest.mark.parametrize("stored, accel", [(0, ACCEL_OFF), (3, ACCEL_EP_SET_SPEED), (5, ACCEL_OP_BOOST), (2, ACCEL_OP_BOOST),
                                           (4, ACCEL_OP_BOOST), (9, ACCEL_OP_BOOST), (6, ACCEL_MODEL_SPEED_BOOST)])
def test_accel_values(stored, accel):
  """FM's values; FM's retired boosts (2 Sunny Boost, 4 AP Accel Control) and anything else read as the default."""
  Params().put(PARAM_ACCEL, stored, block=True)
  assert FmEvpLongModes().accel_mode == accel


def test_settings_change_while_driving_within_half_a_second():
  modes = FmEvpLongModes()
  Params().put(PARAM_ACCEL, ACCEL_EP_SET_SPEED, block=True)
  frames = 0
  while modes.accel_mode != ACCEL_EP_SET_SPEED:
    modes.update()
    frames += 1
    assert frames * DT_MDL <= READ_PERIOD + DT_MDL


def _drive(mode, name="cruise_aggressive_boost"):
  Params().put(PARAM_ACCEL, mode, block=True)
  return _run(name)


def test_modes_order_the_acceleration_off_below_op_boost_below_set_speed():
  """Model asks +0.4 well below the set speed on Aggressive: Off sends the model's +0.4, OP Boost adds the personality boost,
  EP: Set Speed adds Set Speed Assist on top (towards the cruise ramp, topping up to +0.7 above the model on Aggressive,
  the personality boost included)."""
  off, op, ep = (np.array(_drive(m)["aTarget"][:60]) for m in (ACCEL_OFF, ACCEL_OP_BOOST, ACCEL_EP_SET_SPEED))
  late = slice(40, 60)  # after the boosts have ramped in
  assert np.allclose(off[late], 0.4, atol=0.02)
  assert np.all(op[late] > off[late] + 0.2)
  assert np.all(ep[late] > op[late] + 0.1)


def test_set_speed_assist_never_brakes_less_for_a_lead():
  """Lead braking to a stop: the lead MPC wins the min() in every mode, so the stop is the same."""
  outs = [_drive(m, "lead_brakes_to_stop") for m in (ACCEL_OFF, ACCEL_OP_BOOST, ACCEL_EP_SET_SPEED)]
  for o in outs:
    assert o["v"][-1] < 0.1
  braking = [min(o["aTarget"]) for o in outs]
  assert max(braking) - min(braking) < 0.3


def test_aggressive_smooth_jerk_factor():
  from openpilot.cereal import log
  from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_jerk_factor
  P = log.LongitudinalPersonality
  assert get_jerk_factor(P.aggressive) == 0.5  # AdventurePilot / upstream
  assert get_jerk_factor(P.aggressive, True) == 0.75  # EVPilot
  for p in (P.standard, P.relaxed):
    assert get_jerk_factor(p, True) == get_jerk_factor(p) == 1.0
  assert FmEvpLongModes().aggressive_smooth is False
  Params().put_bool("FM_AggressiveSmooth", True, block=True)
  assert FmEvpLongModes().aggressive_smooth is True


@pytest.mark.parametrize("personality, changes", [(S.AGGRESSIVE, True), (S.STANDARD, False), (S.RELAXED, False)])
def test_aggressive_smooth_only_changes_aggressive(personality, changes):
  """Lead braking to a stop through the real MPC: the toggle changes the plan on Aggressive only, and smooths it there."""
  base = S.run_planner("lead_brakes_to_stop", sc_override={"personality": personality})
  Params().put_bool("FM_AggressiveSmooth", True, block=True)
  smooth = S.run_planner("lead_brakes_to_stop", sc_override={"personality": personality})
  assert (S.compare(base, smooth) > 1e-3) == changes
  if changes:
    jerk = [np.max(np.abs(np.diff(o["aTarget"]))) for o in (base, smooth)]
    assert jerk[1] <= jerk[0] + 1e-6


# ---- Model: Speed Boost (Accel 6): OP: Boost + AdventurePilot's Model Speed Boost (speed_boost.py) ----
# The model holds 22 m/s (49 mph) and takes over whatever speed the truck is pushed to, as on AP's drives; set speed 30.
# Kept out of S.SCENARIOS (the defaults golden file covers exactly those): run as an override of one of them.
CRUISE = "model_cruises_below_set_speed"
CRUISE_SC = {"duration": 40., "v0": 22., "v_cruise": 30., "personality": S.RELAXED, "model_a": lambda t, v: 0.3 if v < 21.9 else 0.0}


def _run(name, record=None):
  if name == CRUISE:
    return S.run_planner("cruise_aggressive_boost", sc_override=CRUISE_SC, record=record)
  return S.run_planner(name, record=record)
OTHER_MODES = (ACCEL_OFF, ACCEL_EP_SET_SPEED, ACCEL_OP_BOOST)


def _boost_state(planner):
  return {"dv": planner.speed_boost.dv, "state": planner.speed_boost.state}


def test_speed_boost_settings_declared_and_read_only_with_its_choice():
  assert ACCEL_MODEL_SPEED_BOOST == 6
  p = Params()
  assert [p.get(k, return_default=True) for k in (PARAM_SPEED_BOOST, PARAM_SPEED_BOOST_MIN, PARAM_SPEED_BOOST_MAX)] == [10, 20, 80]
  p.put(PARAM_SPEED_BOOST, 20, block=True)
  for mode in OTHER_MODES:
    p.put(PARAM_ACCEL, mode, block=True)
    assert FmEvpLongModes().speed_boost_fraction == 0.0
  p.put(PARAM_ACCEL, ACCEL_MODEL_SPEED_BOOST, block=True)
  p.put(PARAM_SPEED_BOOST_MIN, 30, block=True)
  p.put(PARAM_SPEED_BOOST_MAX, 70, block=True)
  modes = FmEvpLongModes()
  assert modes.speed_boost_fraction == pytest.approx(0.20)
  assert modes.speed_boost_window == pytest.approx((30 * 0.44704, 70 * 0.44704))
  p.put(PARAM_SPEED_BOOST, 0, block=True)  # AdventurePilot's "Off" value, not offered on FM Pilot: no boost
  assert FmEvpLongModes().speed_boost_fraction == 0.0
  assert (MIN_SPEED, MAX_SPEED) == pytest.approx((20 * 0.44704, 80 * 0.44704))  # AdventurePilot's defaults


@pytest.mark.parametrize("percent", [5, 10, 20])
def test_model_speed_boost_cruises_the_percentage_above_the_model(percent):
  """Relaxed has no personality boost, so OP: Boost stays at the model's 22 m/s and Model: Speed Boost settles at exactly
  the percentage above it, well under the set speed, adding at most AdventurePilot's 0.4 m/s^2."""
  op = _drive(ACCEL_OP_BOOST, CRUISE)
  assert np.allclose(op["v"], 22.0, atol=0.05)
  Params().put(PARAM_SPEED_BOOST, percent, block=True)
  Params().put(PARAM_ACCEL, ACCEL_MODEL_SPEED_BOOST, block=True)
  out = _run(CRUISE, record=_boost_state)
  assert out["v"][-1] == pytest.approx(22.0 * (1 + percent / 100), abs=0.05)
  assert max(out["v"]) <= 22.0 * (1 + percent / 100) + 0.05
  assert max(out["aTarget"]) <= 0.4 + 1e-6
  assert out["state"][-1] == "grow" and out["dv"][-1] == pytest.approx(22.0 * percent / 100)


@pytest.mark.parametrize("name", [*S.SCENARIOS, CRUISE])
@pytest.mark.parametrize("mode", OTHER_MODES)
def test_other_accel_choices_never_run_the_speed_boost(monkeypatch, mode, name):
  """Off / EP: Set Speed / OP: Boost: the speed boost settings change nothing (every frame of every scenario identical
  with them at their most eager), and the speed boost itself is never run."""
  base = _drive(mode, name)
  for key, value in ((PARAM_SPEED_BOOST, 20), (PARAM_SPEED_BOOST_MIN, 0), (PARAM_SPEED_BOOST_MAX, 100)):
    Params().put(key, value, block=True)

  def never(self, *args, **kwargs):
    raise AssertionError("SpeedBoost.update ran outside Model: Speed Boost")
  monkeypatch.setattr(SpeedBoost, "update", never)
  out = _run(name, record=_boost_state)
  assert S.compare(out, base) == 0.0  # over base's keys: every planner output
  assert set(out["dv"]) == {0.0} and set(out["state"]) == {"off"}


def test_model_speed_boost_with_a_zero_percentage_is_op_boost():
  op = _drive(ACCEL_OP_BOOST, "cruise_aggressive_boost")
  Params().put(PARAM_SPEED_BOOST, 0, block=True)
  assert S.compare(op, _drive(ACCEL_MODEL_SPEED_BOOST, "cruise_aggressive_boost")) == 0.0


def test_model_speed_boost_keeps_op_boost_under_it_and_stops_the_same_for_a_lead():
  """Aggressive: never less acceleration than OP: Boost on a clear road; a lead braking to a stop wins as in every mode."""
  op, boost = (_drive(m, "cruise_aggressive_boost") for m in (ACCEL_OP_BOOST, ACCEL_MODEL_SPEED_BOOST))
  assert np.all(np.array(boost["v"]) >= np.array(op["v"]) - 1e-6)
  op, boost = (_drive(m, "lead_brakes_to_stop") for m in (ACCEL_OP_BOOST, ACCEL_MODEL_SPEED_BOOST))
  assert boost["v"][-1] < 0.1 and abs(min(boost["aTarget"]) - min(op["aTarget"])) < 0.3


@pytest.mark.parametrize("to_mode", OTHER_MODES)
def test_leaving_model_speed_boost_mid_boost(to_mode):
  """Switched away while boosted. To Off / OP: Boost (as AdventurePilot's setting put to Off): the extra speed is scrubbed
  over several seconds, never braking past 0.5 m/s^2, and the truck is back at the model's speed. To EP: Set Speed: the boost
  is dropped at once and Set Speed Assist carries on up from there, the truck never slows. Afterwards the speed boost is out of the loop."""
  Params().put(PARAM_ACCEL, ACCEL_MODEL_SPEED_BOOST, block=True)
  switch_at = round(20. / DT_MDL)
  frames = {"n": 0}

  def record(planner):
    frames["n"] += 1
    if frames["n"] == switch_at:
      Params().put(PARAM_ACCEL, to_mode, block=True)
    return _boost_state(planner) | {"mode": planner.accel_mode}

  out = _run(CRUISE, record=record)
  dv, a, v = np.array(out["dv"]), np.array(out["aTarget"]), np.array(out["v"])
  assert dv[switch_at - 1] == pytest.approx(2.2)
  switched = out["mode"].index(to_mode)
  assert switch_at <= switched <= switch_at + round(READ_PERIOD / DT_MDL) + 1
  gone = switched + int(np.argmax(dv[switched:] == 0.0))
  # no step in the request (the 0.15 is AdventurePilot's: its slowest scrub rate ends as the last of the boost is gone)
  assert np.max(np.abs(np.diff(a[switched - 1:]))) < (0.05 if to_mode == ACCEL_EP_SET_SPEED else 0.16)
  assert set(out["state"][gone + 1:]) == {"off"}
  if to_mode == ACCEL_EP_SET_SPEED:
    assert gone == switched
    assert np.all(np.diff(v[switched:]) >= 0) and v[-1] > v[switched] + 1.0
  else:
    assert 2.0 < (gone - switched) * DT_MDL < 16.0  # 2.2 m/s at AdventurePilot's 0.15-0.5 m/s^2
    assert np.all(np.diff(dv[switched:gone + 1]) < 0)
    assert np.all(a[switched:gone + 1] >= -0.5 - 1e-6) and np.all(a[switched:gone + 1] <= 1e-6)
    assert v[gone] == pytest.approx(22.0, abs=0.5) and np.all(v[gone:] <= v[gone] + 0.05)
