"""FM Pilot Blendful: on the Lane Centering page of the comma and Galaxy, and in favorites; turning one on turns the other off."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from opendbc.car.rivian.tests.test_fm_angle_harness import car_params
from openpilot.common.params import Params
from openpilot.starpilot.favorites.actions import mapped_actions
from openpilot.starpilot.galaxy.settings import AuthorityContext, SettingsGateway
from openpilot.starpilot.galaxy.toggle_backup import ToggleBackup
from openpilot.starpilot.lateral.blendful_runtime import KEY, LANE_CENTERING_KEY, MIN_SPEED_KEY, read_settings
from openpilot.starpilot.lateral.lane_runtime import read_settings as read_lane
from openpilot.starpilot.ui import controller_feature
from openpilot.starpilot.ui.feature_settings_owner import FeatureSettingsOwner
from openpilot.starpilot.ui.feature_settings_state import FeaturePage, FeatureSettingsRequest, row_change

LABELS = {KEY: "Use Blendful instead", LANE_CENTERING_KEY: "Enable Lane Centering", MIN_SPEED_KEY: "Blendful minimum speed",
          "LaneCenteringPauseOnSignal": "Pause on signal"}
IDENTITY = ("session", b"generation")


@pytest.fixture
def setup(tmp_path):
  params = Params(str(tmp_path))
  current = SimpleNamespace(parked=False, cp=car_params(1, 3, alpha=True), raw=b"rivian-cp")
  context = SimpleNamespace(sample=lambda: AuthorityContext(current.parked, current.cp, current.raw))
  owner = FeatureSettingsOwner(params, lambda group: True, vehicle_fingerprint=lambda: "RIVIAN_R1", vehicle_params=lambda: current.cp)
  return params, current, SettingsGateway(params, Mock(wraps=context), clock=lambda: 10.0), owner


def write(params, lane, blendful):
  for key, raw in ((LANE_CENTERING_KEY, lane), (KEY, blendful)):
    Path(params.get_param_path(key)).write_bytes(raw)


def saved(params):
  return params.get_bool(LANE_CENTERING_KEY), params.get_bool(KEY)


def galaxy(gateway, key, value=None):
  page = gateway.page("lane", *IDENTITY)
  index, row = next((i, row) for i, row in enumerate(page["rows"]) if row["label"] == LABELS[key])
  if value is not None:
    assert gateway.confirm(gateway.preview(page["view"], index, 0, *IDENTITY, value=value)["intent"], *IDENTITY)
  return row


def device(owner, key):
  state = owner.snapshot(FeaturePage.LANE, parked=False, system_long=True, lateral_context=True, metric=False)
  return next(row for row in state.rows if row.key == key)


def test_off_by_default(setup):
  params, _, gateway, owner = setup
  row = galaxy(gateway, KEY)
  assert row["value"] == row["defaultValue"] == "Off" and row["available"]
  assert device(owner, KEY).value == "Off" and not read_settings(params, read_lane(params)).enabled


@pytest.mark.parametrize("way", ["galaxy", "device", "favorite"])
def test_turning_one_on_turns_the_other_off(setup, way):
  params, _, gateway, owner = setup

  def turn_on(key):
    if way == "galaxy":
      galaxy(gateway, key, "On")
    elif way == "device":
      assert owner.apply(row_change(device(owner, key)))
    else:
      actions = mapped_actions(lambda page: owner.snapshot(page, parked=False, system_long=True, lateral_context=True, metric=False),
                               owner.apply, None, None, requested_keys=frozenset([key]))
      assert actions[key].available and actions[key].invoke()

  for _ in range(2):
    turn_on(KEY)
    assert saved(params) == (False, True)
    turn_on(LANE_CENTERING_KEY)
    assert saved(params) == (True, False)
  galaxy(gateway, LANE_CENTERING_KEY, "Off")  # turning one off leaves both off
  assert saved(params) == (False, False)


def test_new_choice_is_saved_before_the_old_one_goes_off(setup):
  # controlsd never sees both off in between, so the one that lets go does it smoothly
  params, _, _, owner = setup
  write(params, b"1", b"0")
  order = []

  def put_bool(key, value, block=False, original=params.put_bool):
    order.append((key, value))
    return original(key, value, block=block)
  with patch.object(owner, "params", Mock(wraps=params, put_bool=put_bool)):
    assert owner.apply(row_change(device(owner, KEY)))
  assert order == [(KEY, True), (LANE_CENTERING_KEY, False)]


def test_both_saved_by_hand_shows_which_one_acts(setup):
  params, _, gateway, owner = setup
  write(params, b"1", b"1")
  assert "Not acting" in device(owner, KEY).reason and galaxy(gateway, KEY)["value"] == "On"
  assert read_lane(params).enabled and not read_settings(params, read_lane(params)).enabled
  assert owner.apply(row_change(device(owner, LANE_CENTERING_KEY)))
  assert "Not acting" not in device(owner, KEY).reason and read_settings(params, read_lane(params)).enabled


@pytest.mark.parametrize("backup, before, after", [
  ((b"0", b"1"), (b"1", b"0"), (False, True)), ((b"1", b"0"), (b"0", b"1"), (True, False)),
  ((b"1", b"1"), (b"0", b"0"), (True, False)), ((b"0", b"0"), (b"0", b"1"), (False, False))])
def test_restoring_a_backup(setup, backup, before, after):
  params, current, gateway, _ = setup
  current.parked = True
  layout = SimpleNamespace(snapshot=lambda: {"valid": False, "editable": True})
  owner = ToggleBackup(gateway, layout)
  write(params, *backup)
  params.put(MIN_SPEED_KEY, 1.3411, block=True)
  document = owner.export()
  write(params, *before)
  params.put(MIN_SPEED_KEY, 5.0, block=True)
  assert owner.restore(document, IDENTITY, authorized=lambda: True)["complete"]
  assert saved(params) == after and params.get(MIN_SPEED_KEY) == pytest.approx(1.3411, abs=1e-3)


def test_restoring_a_backup_from_before_blendful(setup):
  params, current, gateway, _ = setup
  current.parked = True
  owner = ToggleBackup(gateway, SimpleNamespace(snapshot=lambda: {"valid": False, "editable": True}))
  write(params, b"1", b"0")
  document = owner.export()
  document["settings"] = [row for row in document["settings"] if row["key"] not in (KEY, MIN_SPEED_KEY)]
  write(params, b"0", b"1")
  assert owner.restore(document, IDENTITY, authorized=lambda: True)["complete"]
  assert saved(params) == (True, False)


@pytest.mark.parametrize("metric, value, expected", [(False, "11", 5.0), (False, "1", 0.44704), (False, "3", 1.34112),
                                                     (True, "18", 5.0), (True, "2", 0.5556)])
def test_minimum_speed_in_the_drivers_units(setup, metric, value, expected):
  params, _, gateway, _ = setup
  params.put_bool("IsMetric", metric, block=True)
  params.put(MIN_SPEED_KEY, 3.0, block=True)
  row = galaxy(gateway, MIN_SPEED_KEY, value)
  assert row["defaultValue"] == ("18" if metric else "11")
  assert params.get(MIN_SPEED_KEY) == pytest.approx(expected, abs=1e-3)


def test_pause_on_signal_is_shared(setup):
  params, _, gateway, owner = setup
  assert not galaxy(gateway, "LaneCenteringPauseOnSignal")["available"]
  write(params, b"0", b"1")
  galaxy(gateway, "LaneCenteringPauseOnSignal", "Off")
  assert not read_settings(params, read_lane(params)).pause_on_signal


def test_tuning_preparation_turns_both_off_and_puts_back_one(setup):
  params, current, _, owner = setup
  current.parked = True

  def prepare(value):
    row = owner.controller.setup_row()
    assert row.available
    return owner.controller.apply_setup(FeatureSettingsRequest(row.key, row.source, value, confirmation=True,
      vehicle_fingerprint=owner.vehicle_fingerprint(), capability=row.capability, dependencies=row.dependencies))

  write(params, b"0", b"1")
  assert prepare("On") and saved(params) == (False, False)
  assert prepare("Off") and saved(params) == (False, True)
  write(params, b"1", b"0")
  assert prepare("On")
  assert owner.apply(row_change(device(owner, KEY)))  # picked while prepared, kept, but Lane Centering comes back
  assert prepare("Off") and saved(params) == (True, False)
  # A preparation started before this build doesn't know Blendful
  older = {key: value for key, value in controller_feature.SETUP_DEFAULTS.items() if key != KEY}
  limits = {key: value for key, value in controller_feature.SETUP_LIMITS.items() if key != KEY}
  with patch.object(controller_feature, "SETUP_DEFAULTS", older), patch.object(controller_feature, "SETUP_LIMITS", limits):
    assert prepare("On") and saved(params) == (False, False)
  assert prepare("Off") and saved(params) == (True, False)
