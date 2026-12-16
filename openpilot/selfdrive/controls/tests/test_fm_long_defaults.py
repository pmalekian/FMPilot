"""FM Pilot: with every FM Pilot longitudinal option at its default, the planner and longcontrol give exactly what the
untouched AdventurePilot code gave on the same synthetic closed-loop drives (fm_long_scenarios.py, golden file from
fm-ap-dev-src f65d7ca3cd)."""
import json

import pytest

from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.tests import fm_long_scenarios as S

with open(S.GOLDEN) as f:
  GOLDEN = json.load(f)

TOL = 1e-5  # the golden is rounded to 1e-7; the MPC is deterministic on one machine


@pytest.fixture(autouse=True)
def prefix():
  with OpenpilotPrefix(shared_download_cache=True):
    yield


@pytest.mark.parametrize("name", sorted(S.SCENARIOS))
def test_planner_unchanged_at_defaults(name):
  assert S.compare(S.run_planner(name), GOLDEN["planner"][name]) < TOL


@pytest.mark.parametrize("name", sorted(S.LONGCONTROL_SCENARIOS))
def test_longcontrol_unchanged_at_defaults(name):
  assert S.compare(S.run_longcontrol(name), GOLDEN["longcontrol"][name]) < TOL
