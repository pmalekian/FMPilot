"""FM Pilot Accel picker (FM_AccelBoostMode): values, default, and what each mode does in the real planner."""
import numpy as np
import pytest

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.tests import fm_long_scenarios as S
from openpilot.sunnypilot.selfdrive.controls.lib.fm_evp_long_modes import (ACCEL_EP_SET_SPEED, ACCEL_OFF, ACCEL_OP_BOOST, PARAM_ACCEL,
                                                                          READ_PERIOD, FmEvpLongModes)


@pytest.fixture(autouse=True)
def prefix():
  with OpenpilotPrefix(shared_download_cache=True):
    yield


def test_default_is_op_boost_as_adventurepilot():
  assert FmEvpLongModes().accel_mode == ACCEL_OP_BOOST
  assert Params().get(PARAM_ACCEL, return_default=True) == ACCEL_OP_BOOST


@pytest.mark.parametrize("stored, accel", [(0, ACCEL_OFF), (3, ACCEL_EP_SET_SPEED), (5, ACCEL_OP_BOOST), (2, ACCEL_OP_BOOST),
                                           (4, ACCEL_OP_BOOST), (9, ACCEL_OP_BOOST)])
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
  return S.run_planner(name)


def test_modes_order_the_acceleration_off_below_op_boost_below_set_speed():
  """Model asks +0.4 well below the set speed on Aggressive: Off sends the model's +0.4, OP Boost adds the personality boost,
  EP: Set Speed adds Set Speed Assist on top (towards the cruise ramp, capped at +0.7 on Aggressive)."""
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
