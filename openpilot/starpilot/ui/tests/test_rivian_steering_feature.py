"""FM Pilot: Rivian steering mode and torque tune rows save the exact digit the drive-start reader expects."""
from dataclasses import replace
from pathlib import Path

import pytest

from opendbc.car.rivian.interface import CarInterface as RivianInterface
from opendbc.car.rivian.values import CAR as RIVIAN
from opendbc.car.toyota.interface import CarInterface as ToyotaInterface
from opendbc.car.toyota.values import CAR as TOYOTA
from openpilot.common.params import Params
from openpilot.starpilot.car.rivian import steering_settings
from openpilot.starpilot.ui.feature_settings_owner import FeatureSettingsOwner
from openpilot.starpilot.ui.feature_settings_state import FeaturePage, row_change, row_default

KEYS = (steering_settings.STEER_MODE_KEY, steering_settings.TORQUE_TUNE_KEY)
LABELS = {steering_settings.STEER_MODE_KEY: steering_settings.STEER_MODES,
          steering_settings.TORQUE_TUNE_KEY: steering_settings.TORQUE_TUNES}


class Context:
  def __init__(self, tmp_path):
    self.params = Params(str(tmp_path))
    self.cp = RivianInterface.get_non_essential_params(RIVIAN.RIVIAN_R1)
    self.parked = True
    self.owner = FeatureSettingsOwner(self.params, lambda group: self.parked or group != "parked_preferences",
                                      vehicle_fingerprint=lambda: getattr(self.cp, "carFingerprint", None),
                                      vehicle_params=lambda: self.cp)

  def rows(self, page=FeaturePage.VEHICLE):
    state = self.owner.snapshot(page, parked=self.parked, system_long=True, lateral_context=True, metric=False)
    return {row.key: row for row in state.rows if row.key in KEYS} if page == FeaturePage.VEHICLE else state.rows

  def path(self, key):
    return Path(self.params.get_param_path(key))


@pytest.fixture
def ctx(tmp_path):
  return Context(tmp_path)


def test_rivian_shows_both_settings_with_module_labels_and_defaults(ctx):
  rows = ctx.rows()
  assert set(rows) == set(KEYS)
  assert rows[steering_settings.STEER_MODE_KEY].label == "Steering Mode"
  assert rows[steering_settings.TORQUE_TUNE_KEY].label == "Steering Torque Tune"
  for key, row in rows.items():
    assert row.choices == tuple(LABELS[key].values())
    assert row.value == row.default_value == LABELS[key][0]
    assert row.available and row.source is None and not row.repair_value
    assert row.reason.endswith("Applies at the next drive.")
  assert "harness" in rows[steering_settings.STEER_MODE_KEY].reason
  hub = ctx.rows(FeaturePage.HUB)
  assert [row.label for row in hub if row.page == FeaturePage.VEHICLE] == ["Vehicle Settings"]


def test_cycling_and_direct_choices_save_digits_read_back_at_drive_start(ctx):
  mode = ctx.rows()[steering_settings.STEER_MODE_KEY]
  request = row_change(mode)
  assert request is not None and request.value == "Torque + angle"
  assert ctx.owner.apply(request)
  assert ctx.path(steering_settings.STEER_MODE_KEY).read_bytes() == b"1"
  assert ctx.rows()[steering_settings.STEER_MODE_KEY].value == "Torque + angle"
  assert not ctx.owner.apply(request)  # Bound to the bytes it was shown with.

  for key, value, raw in ((steering_settings.STEER_MODE_KEY, "Angle + torque fallback", b"2"),
                          (steering_settings.TORQUE_TUNE_KEY, "FM Max (580)", b"3"),
                          (steering_settings.TORQUE_TUNE_KEY, "AdventurePilot extended", b"2")):
    request = row_change(ctx.rows()[key])
    assert request is not None
    assert ctx.owner.apply(replace(request, value=value))
    assert ctx.path(key).read_bytes() == raw
    assert ctx.rows()[key].value == value
  assert steering_settings.read(ctx.params) == (steering_settings.STEER_MODE_ANGLE, steering_settings.TUNE_AP_EXTENDED)

  reset = row_default(ctx.rows()[steering_settings.TORQUE_TUNE_KEY])
  assert reset is not None and reset.value == "StarPilot"
  assert ctx.owner.apply(reset)
  assert ctx.path(steering_settings.TORQUE_TUNE_KEY).read_bytes() == b"0"


def test_unknown_labels_and_foreign_request_fields_are_rejected(ctx):
  request = row_change(ctx.rows()[steering_settings.TORQUE_TUNE_KEY])
  assert request is not None
  for bad in (replace(request, value="3"), replace(request, value="FM Max"), replace(request, direction=1),
              replace(request, display_unit="mph"), replace(request, dependencies=(("Other", None),)),
              replace(request, vehicle_fingerprint=None), replace(request, capability=("RIVIAN_R1", "tesla"))):
    assert not ctx.owner.apply(bad)
  assert ctx.params.get(steering_settings.TORQUE_TUNE_KEY) is None


def test_hidden_and_rejected_for_other_or_missing_vehicles(ctx):
  request = row_change(ctx.rows()[steering_settings.STEER_MODE_KEY])
  for cp in (ToyotaInterface.get_non_essential_params(TOYOTA.TOYOTA_COROLLA_TSS2), None):
    ctx.cp = cp
    assert ctx.rows() == {}
    assert not ctx.owner.apply(request)
  assert ctx.params.get(steering_settings.STEER_MODE_KEY) is None


def test_changes_need_parked_authority(ctx):
  request = row_change(ctx.rows()[steering_settings.STEER_MODE_KEY])
  ctx.parked = False
  rows = ctx.rows()
  assert all(not row.available for row in rows.values())
  assert not ctx.owner.apply(request)
  assert ctx.params.get(steering_settings.STEER_MODE_KEY) is None


@pytest.mark.parametrize("raw", [b"4", b"1\n", b" 1", b"01", b"-1", b"\xff", b"1" * 9])
def test_invalid_saved_bytes_repair_only_to_default(ctx, raw):
  key = steering_settings.TORQUE_TUNE_KEY
  ctx.path(key).write_bytes(raw)
  row = ctx.rows()[key]
  if len(raw) > 8:
    assert row.value == "Invalid saved choice" and not row.available and row_change(row) is None
    assert ctx.path(key).read_bytes() == raw
    return
  assert row.value == "Invalid saved choice" and row.repair_value == "StarPilot"
  repair = row_change(row)
  assert repair is not None and repair.value == "StarPilot"
  assert not ctx.owner.apply(replace(repair, value="FM Max (580)"))
  assert ctx.path(key).read_bytes() == raw
  assert ctx.owner.apply(repair)
  assert ctx.path(key).read_bytes() == b"0"
