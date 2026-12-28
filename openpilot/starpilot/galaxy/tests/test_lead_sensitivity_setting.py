"""FM Pilot Custom Lead Sensitivity: one toggle on the Long Planner page, on the comma and in Galaxy, for the Rivian port."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from opendbc.car.honda.interface import CarInterface as HondaInterface
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.rivian.tests.test_fm_angle_harness import car_params
from openpilot.common.params import Params
from openpilot.starpilot.galaxy.settings import AuthorityContext, SettingsGateway
from openpilot.starpilot.longitudinal.lead_sensitivity import KEY
from openpilot.starpilot.ui.feature_settings_owner import FeatureSettingsOwner
from openpilot.starpilot.ui.feature_settings_state import FeaturePage, row_change

LABEL = "Custom Lead Sensitivity"


@pytest.fixture
def setup(tmp_path):
  params = Params(str(tmp_path))
  current = SimpleNamespace(parked=False, cp=car_params(1, 3, alpha=True), raw=b"rivian-cp")
  context = SimpleNamespace(sample=lambda: AuthorityContext(current.parked, current.cp, current.raw))
  return params, current, SettingsGateway(params, Mock(wraps=context), clock=lambda: 10.0)


def rows(gateway):
  page = gateway.page("profiles", "session", b"generation")
  return page, [(i, row) for i, row in enumerate(page["rows"]) if row["label"] == LABEL]


def test_galaxy_toggle_also_while_driving(setup):
  params, _, gateway = setup
  for value, raw in (("On", b"1"), ("Off", b"0")):
    page, [(index, row)] = rows(gateway)
    assert row["available"] and row["choices"] == ["Off", "On"] and row["defaultValue"] == "Off"
    assert row["value"] != value
    for text in ("35%", "45%", "radar and camera", "guardrail"):
      assert text in row["reason"]
    intent = gateway.preview(page["view"], index, 0, "session", b"generation", value=value)
    assert gateway.confirm(intent["intent"], "session", b"generation")
    assert Path(params.get_param_path(KEY)).read_bytes() == raw


@pytest.mark.parametrize("cp", [HondaInterface.get_non_essential_params(HONDA.HONDA_CIVIC), car_params(1, 3, alpha=False)],
                         ids=["other-car", "stock-acc"])
def test_only_shown_where_it_works(setup, cp):
  _, current, gateway = setup
  current.cp = cp
  assert rows(gateway)[1] == []


def test_on_device_row(tmp_path):
  params = Params(str(tmp_path))
  owner = FeatureSettingsOwner(params, lambda group: group == "preferences", vehicle_fingerprint=lambda: "RIVIAN_R1",
                               vehicle_params=lambda: car_params(1, 3, alpha=True))

  def row():
    state = owner.snapshot(FeaturePage.PROFILES, parked=False, system_long=True, lateral_context=True, metric=False)
    found, = (row for row in state.rows if row.key == KEY)
    return found
  assert row().label == LABEL and row().value == row().default_value == "Off" and row().available and "guardrail" in row().reason
  assert owner.apply(row_change(row()))
  assert row().value == "On" and params.get_bool(KEY)
  assert owner.apply(row_change(row()))
  assert row().value == "Off" and not params.get_bool(KEY)
