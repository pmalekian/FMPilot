"""FM Pilot: the closest Following Distance Offset (SPFollowingTimeOffset) is -15 %, not AdventurePilot's -20 %.

openpilot's lead-planner maneuvers (test_longitudinal.py) only run at the default follow time. With AdventurePilot's
-20 % two of them fail: following at 30 m/s, the lead brakes at -5 m/s^2 and the model mispredicts it (Standard and
Relaxed), the gap bottoming out at 0.35 m against the harness's 0.4 m rule. -15 % passes all 245, also with the
shortest Minimum Stop Distance (4.5 m). This test keeps the limit where the maneuvers pass: the planner's clamp, both
sliders, and the hard-braking maneuvers at the limit. FM original.
"""
import re
from pathlib import Path
from unittest import mock

import pytest

from openpilot.common.params import Params
from openpilot.selfdrive.selfdrived.selfdrived import LONGITUDINAL_PERSONALITY_MAP
from openpilot.selfdrive.test.longitudinal_maneuvers import maneuver, test_longitudinal as op_maneuvers
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import FOLLOW_TIME_OFFSET_MAX_PCT, FOLLOW_TIME_OFFSET_MIN_PCT

ROOT = Path(__file__).resolve().parents[4]
STOP_DISTANCE_MIN = 4.5  # m, the Minimum Stop Distance slider's lowest value


def _planner_with(offset_pct, stop_distance):
  """The maneuver harness's planner with the two settings applied as LongitudinalPlannerSP does from Params on a car
  with openpilot longitudinal (the harness's car has none, so the Params read is skipped there)."""
  real = maneuver.LongitudinalPlanner

  def make(CP, CP_SP, init_v=0.0):
    planner = real(CP, CP_SP, init_v=init_v)
    planner.mpc.t_follow_offset_pct = offset_pct
    planner.mpc.stop_distance = stop_distance
    return planner
  return mock.patch.object(maneuver, "LongitudinalPlanner", make)


def _hard_braking_maneuvers():
  out = []
  for personality in LONGITUDINAL_PERSONALITY_MAP:
    out += [m for m in op_maneuvers.create_adv_maneuvers({"personality": personality}) if "brakes hard" in m.title]
  return out


def test_limit_is_minus_15():
  assert FOLLOW_TIME_OFFSET_MIN_PCT == -15
  assert FOLLOW_TIME_OFFSET_MAX_PCT == 20


def test_planner_reads_a_stored_minus_20_as_the_limit():
  from opendbc.car.honda.interface import CarInterface
  from opendbc.car.honda.values import CAR
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  CP.openpilotLongitudinalControl = True
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.HONDA_CIVIC)
  params = Params()
  for stored, used in ((-20, FOLLOW_TIME_OFFSET_MIN_PCT), (-15, -15), (0, 0), (20, 20), (40, FOLLOW_TIME_OFFSET_MAX_PCT)):
    params.put("SPFollowingTimeOffset", stored, block=True)
    assert LongitudinalPlanner(CP, CP_SP).mpc.t_follow_offset_pct == used
  params.remove("SPFollowingTimeOffset")


def test_sliders_stop_at_the_limit():
  yaml_text = (ROOT / "openpilot/sunnypilot/sunnylink/settings_ui_src/pages/cruise.yaml").read_text()
  entry = yaml_text[yaml_text.index("- key: SPFollowingTimeOffset"):]
  assert int(re.search(r"^\s+min: (-?\d+)", entry, re.M).group(1)) == FOLLOW_TIME_OFFSET_MIN_PCT
  device = (ROOT / "openpilot/selfdrive/ui/sunnypilot/layouts/settings/cruise.py").read_text()
  entry = device[device.index('param="SPFollowingTimeOffset"'):]
  assert int(re.search(r"min_value=(-?\d+)", entry).group(1)) == FOLLOW_TIME_OFFSET_MIN_PCT


@pytest.mark.parametrize("stop_distance", [6.0, STOP_DISTANCE_MIN])
def test_hard_braking_maneuvers_pass_at_the_limit(stop_distance):
  maneuvers = _hard_braking_maneuvers()
  assert len(maneuvers) >= 6
  with _planner_with(FOLLOW_TIME_OFFSET_MIN_PCT, stop_distance):
    for m in maneuvers:
      valid, _ = m.evaluate()
      assert valid, f"{m.title} ({LONGITUDINAL_PERSONALITY_MAP[m.personality]}, stop distance {stop_distance} m)"


def test_minus_20_is_too_close():
  """Why the limit exists: at AdventurePilot's -20 % a hard-braking maneuver ends under the 0.4 m rule."""
  with _planner_with(-20, 6.0):
    assert not all(m.evaluate()[0] for m in _hard_braking_maneuvers())
