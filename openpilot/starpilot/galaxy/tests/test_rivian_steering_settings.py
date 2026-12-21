"""FM Pilot: Galaxy shows the Rivian steering choices, says they apply next drive, and saves the exact digit."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from opendbc.car.rivian.interface import CarInterface
from opendbc.car.rivian.values import CAR
from openpilot.common.params import Params
from openpilot.starpilot.car.rivian import steering_settings
from openpilot.starpilot.galaxy.restart_needs import CAR as CAR_RESTART, need
from openpilot.starpilot.galaxy.settings import AuthorityContext, SettingsGateway
from openpilot.starpilot.galaxy.vehicle_configuration import STARTUP_KEYS

LABELS = {"Steering Mode": (steering_settings.STEER_MODE_KEY, steering_settings.STEER_MODES),
          "Steering Torque Tune": (steering_settings.TORQUE_TUNE_KEY, steering_settings.TORQUE_TUNES)}


@pytest.fixture
def setup(tmp_path):
  params = Params(str(tmp_path))
  current = SimpleNamespace(parked=True, cp=CarInterface.get_non_essential_params(CAR.RIVIAN_R1), raw=b"rivian-cp")
  context = SimpleNamespace(sample=lambda: AuthorityContext(current.parked, current.cp, current.raw))
  return params, current, SettingsGateway(params, Mock(wraps=context), clock=lambda: 10)


def index(page, label):
  found, = (i for i, item in enumerate(page["rows"]) if item["label"] == label)
  return found


def test_vehicle_page_lists_choices_with_purpose_and_timing(setup):
  _, _, gateway = setup
  page = gateway.page("vehicle", "session", b"generation")
  for label, (_, choices) in LABELS.items():
    row = page["rows"][index(page, label)]
    assert row["choices"] == list(choices.values())
    assert row["value"] == row["defaultValue"] == choices[0]
    assert row["available"]
    assert row["reason"].startswith("Chooses ")
    assert "Applies at the next drive" in row["reason"]
  assert "harness" in page["rows"][index(page, "Steering Mode")]["reason"]


@pytest.mark.parametrize("label,value,raw", [("Steering Mode", "Angle + torque fallback", b"2"),
                                             ("Steering Torque Tune", "FM Max (580)", b"3")])
def test_gateway_saves_digit_and_asks_about_next_drive(setup, label, value, raw):
  params, _, gateway = setup
  key, _ = LABELS[label]
  page = gateway.page("vehicle", "session", b"generation")
  intent = gateway.preview(page["view"], index(page, label), 0, "session", b"generation", value=value)
  assert "next drive" in intent["question"]
  assert gateway.confirm(intent["intent"], "session", b"generation")
  assert Path(params.get_param_path(key)).read_bytes() == raw
  page = gateway.page("vehicle", "session", b"generation")
  assert page["rows"][index(page, label)]["value"] == value


def test_parked_changes_only(setup):
  params, current, gateway = setup
  current.parked = False
  page = gateway.page("vehicle", "session", b"generation")
  assert not page["rows"][index(page, "Steering Mode")]["available"]
  assert params.get(steering_settings.STEER_MODE_KEY) is None


def test_changes_wait_for_the_next_drive_and_track_startup_inputs():
  for key in (steering_settings.STEER_MODE_KEY, steering_settings.TORQUE_TUNE_KEY):
    assert need(key, "0", "1") == CAR_RESTART
    assert key in STARTUP_KEYS
