"""FM Pilot: the settings that follow the driving personality keep working with every Accel Boost mode.

The Accel Boost picker only lifts the model's (e2e) target. What changes with the personality elsewhere must not move:
- the lead MPC's follow time (1.45 / 1.45 / 1.25 s relaxed / standard / aggressive, openpilot #39440: Relaxed follows at
  Standard's distance, with gentler acceleration) and jerk factor,
- AP's / sunnypilot's Following Time Offset (SPFollowingTimeOffset, % on that follow time),
- the reduced stop distance and Link Stop Distance to Personality (SPStopDistance, SPStopDistancePersonality),
- the steady-state following distance behind a lead in every personality, for every mode (full planner simulation, as
  openpilot's test_following_distance.py, with the mode set),
- and with the MPC picker (FM_LongMpcMode, openpilot #39445) each MPC uses its own set: Default MPC sunnypilot's keys,
  OP MPC its FM_OpMpc* keys (5.5 m / 0 % floors), never the other's. The steady gap OP MPC keeps with its own settings
  equals Default MPC's with the same values.
"""
import itertools

import pytest

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (STOP_DISTANCE, MPC_MODE_DEFAULT, MPC_MODE_OP,
                                                                           get_jerk_factor, get_T_FOLLOW)
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.tests.test_following_distance import desired_follow_distance, run_following_distance_simulation
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver
from openpilot.sunnypilot.selfdrive.controls.lib.fm_accel_boost_mode import MODES, PARAM_MODE
from openpilot.sunnypilot.selfdrive.controls.lib.fm_long_mpc_mode import PARAM_MODE as PARAM_MPC

P = log.LongitudinalPersonality


def test_follow_time_and_jerk_by_personality():
  assert (get_T_FOLLOW(P.relaxed), get_T_FOLLOW(P.standard), get_T_FOLLOW(P.aggressive)) == (1.45, 1.45, 1.25)
  assert (get_jerk_factor(P.relaxed), get_jerk_factor(P.standard), get_jerk_factor(P.aggressive)) == (1.0, 1.0, 0.5)


def _planner():
  CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.HONDA_CIVIC)
  return LongitudinalPlanner(CP, CP_SP)


class TestPersonalitySettingsWithEveryMode(OpenpilotTestCase):
  def test_planner_reads_follow_offset_and_stop_distance(self):
    params = Params()
    params.put(PARAM_MPC, 0, block=True)  # Default MPC's keys (fm-dev-tq: OP MPC is the default)
    for mode in MODES:
      params.put(PARAM_MODE, mode, block=True)
      params.put("SPFollowingTimeOffset", 10, block=True)
      params.put("SPStopDistance", 45, block=True)
      params.put_bool("SPStopDistancePersonality", True, block=True)
      planner = _planner()
      assert planner.accel_boost.mode == mode
      assert planner.mpc.t_follow_offset_pct == 10
      assert planner.mpc.stop_distance == pytest.approx(4.5)
      assert planner.mpc.personality_linked
      lead = log.RadarState.new_message(leadOne={'present': True, 'dRel': 40.0, 'vLead': 20.0, 'aLeadK': 0.0, 'aLeadTau': 0.3})
      for personality in (P.aggressive, P.standard, P.relaxed):
        planner.mpc.update(None, lead, personality=personality)
        assert planner.mpc.params[0, 4] == pytest.approx(get_T_FOLLOW(personality) * 1.1)  # +10 % follow time

  def test_linked_stop_distance_by_personality(self):
    params = Params()
    params.put(PARAM_MPC, 0, block=True)  # Default MPC's keys (fm-dev-tq: OP MPC is the default)
    params.put("SPFollowingTimeOffset", 0, block=True)
    params.put("SPStopDistance", 45, block=True)
    params.put_bool("SPStopDistancePersonality", True, block=True)
    for mode in MODES:
      params.put(PARAM_MODE, mode, block=True)
      gaps = {}
      for personality in (P.aggressive, P.standard, P.relaxed):
        mpc = _planner().mpc
        mpc.v_cruise_for_stop_gate = 10.0  # slow cruise: the reduced stop distance applies
        lead = log.RadarState.new_message(leadOne={'present': True, 'dRel': 20.0, 'vLead': 0.0, 'aLeadK': 0.0, 'aLeadTau': 0.3})
        mpc.update(None, lead, personality=personality)
        gaps[personality] = float(mpc.params[0, 2])  # the obstacle the MPC sees for the stopped lead
        assert mpc.params[0, 4] == pytest.approx(get_T_FOLLOW(personality))  # follow time for this personality
      # aggressive gets all of the 1.5 m reduction, standard half, relaxed none: the obstacle moves out by that much
      assert gaps[P.aggressive] - gaps[P.relaxed] == pytest.approx(STOP_DISTANCE - 4.5, abs=1e-3), mode
      assert gaps[P.standard] - gaps[P.relaxed] == pytest.approx((STOP_DISTANCE - 4.5) / 2, abs=1e-3), mode


@pytest.mark.parametrize("mode,personality,speed", list(itertools.product(MODES, (P.relaxed, P.standard, P.aggressive), (10, 35))))
def test_following_distance_with_every_mode(mode, personality, speed):
  with _prefix():
    Params().put(PARAM_MODE, mode, block=True)
    steady = run_following_distance_simulation(float(speed), personality=personality)
    expected = desired_follow_distance(float(speed), float(speed), get_T_FOLLOW(personality))
    assert steady == pytest.approx(expected, abs=0.2 * expected + 0.5)  # openpilot's tolerance


def _prefix():
  from openpilot.common.prefix import OpenpilotPrefix
  return OpenpilotPrefix(shared_download_cache=True)


# --- FM Pilot MPC picker: each MPC has its own gap settings ---

DEFAULT_KEYS = ("SPStopDistance", "SPStopDistancePersonality", "SPFollowingTimeOffset")
OP_KEYS = ("FM_OpMpcStopDistance", "FM_OpMpcStopDistancePersonality", "FM_OpMpcFollowingTimeOffset")


def _store(params, keys, stop, linked, offset):
  params.put(keys[0], stop, block=True)
  params.put_bool(keys[1], linked, block=True)
  params.put(keys[2], offset, block=True)


def _mpc_inputs(mode, personality):
  """The stopped-lead obstacle and follow time the planner's MPC gets on a slow-cruise frame."""
  params = Params()
  params.put(PARAM_MPC, mode, block=True)
  planner = _planner()
  mpc = planner.mpc
  mpc.set_mode(planner.mpc_mode.update())
  mpc.v_cruise_for_stop_gate = 10.0
  lead = log.RadarState.new_message(leadOne={'present': True, 'dRel': 20.0, 'vLead': 0.0, 'aLeadK': 0.0, 'aLeadTau': 0.3,
                                             'modelProb': 0.9})
  model = log.ModelDataV2.new_message()
  for model_lead in model.init('leadsV3', 3):
    model_lead.a = [0.0] * 6
  mpc.update(model if mode == MPC_MODE_OP else None, lead, personality=personality)
  return float(mpc.params[0, 2]), float(mpc.params[0, 4])


@pytest.mark.parametrize("personality", (P.aggressive, P.standard, P.relaxed))
def test_op_mpc_ignores_default_mpcs_gap_settings(personality):
  """Default MPC's 4.5 m linked / -20 % stored: OP MPC runs exactly as with stock settings."""
  with _prefix():
    params = Params()
    _store(params, DEFAULT_KEYS, 45, True, -20)
    with_default_set = _mpc_inputs(MPC_MODE_OP, personality)
  with _prefix():
    stock = _mpc_inputs(MPC_MODE_OP, personality)
  assert with_default_set == stock
  assert stock[1] == pytest.approx(get_T_FOLLOW(personality))


@pytest.mark.parametrize("personality", (P.aggressive, P.standard, P.relaxed))
def test_default_mpc_ignores_op_mpcs_gap_settings(personality):
  with _prefix():
    params = Params()
    _store(params, OP_KEYS, 55, True, 20)
    with_op_set = _mpc_inputs(MPC_MODE_DEFAULT, personality)
  with _prefix():
    stock = _mpc_inputs(MPC_MODE_DEFAULT, personality)
  assert with_op_set == stock


@pytest.mark.parametrize("linked", (False, True))
def test_each_mpc_gets_the_same_inputs_from_its_own_set(linked):
  """5.5 m and +10 % in each MPC's own keys give both MPCs the same obstacle and follow time."""
  for personality in (P.aggressive, P.standard, P.relaxed):
    seen = []
    for mode, keys in ((MPC_MODE_DEFAULT, DEFAULT_KEYS), (MPC_MODE_OP, OP_KEYS)):
      with _prefix():
        _store(Params(), keys, 55, linked, 10)
        seen.append(_mpc_inputs(mode, personality))
    assert seen[0] == pytest.approx(seen[1]), (linked, personality)
    assert seen[0][1] == pytest.approx(get_T_FOLLOW(personality) * 1.1)


def test_op_mpc_floor_holds_for_a_stored_value_below_it():
  with _prefix():
    _store(Params(), OP_KEYS, 45, False, -20)
    below = _mpc_inputs(MPC_MODE_OP, P.aggressive)
  with _prefix():
    _store(Params(), OP_KEYS, 55, False, 0)
    floor = _mpc_inputs(MPC_MODE_OP, P.aggressive)
  assert below == floor


STEADY_CASES = list(itertools.product((P.aggressive, P.standard, P.relaxed), (0, 20), (60, 55), (0.0, 10.0)))


def _steady_gap(mode, personality, offset, stop, v_lead):
  # cruise at 13.5 m/s (under 50 kph) so the reduced stop distance is in force; the lead is never faster than that
  keys = OP_KEYS if mode == MPC_MODE_OP else DEFAULT_KEYS
  man = Maneuver('', duration=100., initial_speed=v_lead, lead_relevancy=True, initial_distance_lead=100.,
                 speed_lead_values=[v_lead], breakpoints=[0.], cruise_values=[13.5], personality=personality,
                 settings={"FM_LongMpcMode": mode, keys[2]: offset, keys[0]: stop, keys[1]: True})
  valid, output = man.evaluate()
  assert valid
  return float(output[-1, 2] - output[-1, 1])


@pytest.mark.parametrize("personality,offset,stop,v_lead", STEADY_CASES)
def test_steady_gap_from_each_mpcs_own_settings(personality, offset, stop, v_lead):
  gaps = []
  for mode in (MPC_MODE_DEFAULT, MPC_MODE_OP):
    with _prefix():
      gaps.append(_steady_gap(mode, personality, offset, stop, v_lead))
  assert gaps[0] == pytest.approx(gaps[1], abs=0.05), gaps
  # and it is the gap the settings ask for (openpilot's tolerance), stop distance linked to personality
  reduced = stop / 10.
  effective = {P.aggressive: reduced, P.standard: (reduced + STOP_DISTANCE) / 2, P.relaxed: STOP_DISTANCE}[personality]
  expected = desired_follow_distance(v_lead, v_lead, get_T_FOLLOW(personality) * (1 + offset / 100)) - (STOP_DISTANCE - effective)
  margin = 0.5 if v_lead > 0.0 else 1.15
  assert gaps[0] == pytest.approx(expected, abs=0.2 * expected + margin)
