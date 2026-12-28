"""FM Pilot turn hint toggles: on the Steering & Torque page, on the comma and in Galaxy, for the Rivian R1 Gen 1."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from opendbc.car.honda.interface import CarInterface as HondaInterface
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.rivian.tests.test_fm_angle_harness import car_params
from openpilot.common.params import Params
from openpilot.starpilot.galaxy.settings import AuthorityContext, SettingsGateway
from openpilot.starpilot.lateral.turn_hint_preferences import ON_SIGNAL_KEY, REPEAT_KEY
from openpilot.starpilot.ui.feature_settings_owner import FeatureSettingsOwner
from openpilot.starpilot.ui.feature_settings_state import FeaturePage, row_change

LABELS = {"Turn Desire on Signal": (ON_SIGNAL_KEY, "On"), "Desire Repeat": (REPEAT_KEY, "Off")}


@pytest.fixture
def setup(tmp_path):
  params = Params(str(tmp_path))
  current = SimpleNamespace(parked=False, cp=car_params(0, 3, alpha=True), raw=b"rivian-cp")
  context = SimpleNamespace(sample=lambda: AuthorityContext(current.parked, current.cp, current.raw))
  return params, current, SettingsGateway(params, Mock(wraps=context), clock=lambda: 10.0)


def rows(gateway):
  page = gateway.page("torque", "session", b"generation")
  return page, {row["label"]: (i, row) for i, row in enumerate(page["rows"]) if row["label"] in LABELS}


@pytest.mark.parametrize("label", LABELS)
def test_galaxy_toggle_also_while_driving(setup, label):
  params, _, gateway = setup
  key, default = LABELS[label]
  for value in (("Off", "On") if default == "On" else ("On", "Off")):
    page, found = rows(gateway)
    index, row = found[label]
    assert row["available"] and row["choices"] == ["Off", "On"] and row["defaultValue"] == default and row["value"] != value
    intent = gateway.preview(page["view"], index, 0, "session", b"generation", value=value)
    assert gateway.confirm(intent["intent"], "session", b"generation")
    assert Path(params.get_param_path(key)).read_bytes() == (b"1" if value == "On" else b"0")


@pytest.mark.parametrize("cp", [HondaInterface.get_non_essential_params(HONDA.HONDA_CIVIC), car_params(0, 3, alpha=True, gen2=True)],
                         ids=["other-car", "gen2"])
def test_only_shown_where_it_works(setup, cp):
  _, current, gateway = setup
  current.cp = cp
  assert rows(gateway)[1] == {}


def test_on_device_rows(tmp_path):
  params = Params(str(tmp_path))
  owner = FeatureSettingsOwner(params, lambda group: group == "preferences", vehicle_fingerprint=lambda: "RIVIAN_R1",
                               vehicle_params=lambda: car_params(0, 3, alpha=True))
  for label, (key, default) in LABELS.items():
    def row(key=key):
      state = owner.snapshot(FeaturePage.TORQUE, parked=False, system_long=True, lateral_context=True, metric=False)
      found, = (row for row in state.rows if row.key == key)
      return found
    assert row().label == label and row().value == row().default_value == default and row().available
    assert owner.apply(row_change(row()))
    assert row().value != default and params.get_bool(key) is (default == "Off")
