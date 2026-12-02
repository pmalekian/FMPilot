"""FM Pilot fm-dev-tq: the settings fm-dev-tq removes and locks, the defaults it changes, and its Sunnylink pages.

The fm-dev-sync feature tests run with the locks off (conftest.py at the repo root); this module keeps them on."""
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import MPC_MODE_OP
from openpilot.sunnypilot.selfdrive.controls.lib import fm_lane_keep_mode as lkm
from openpilot.sunnypilot.selfdrive.controls.lib import fm_turn_assist
from openpilot.sunnypilot.selfdrive.controls.lib.fm_long_mpc_mode import LOCKED_GAPS, FmLongMpcMode, GapSettings
from openpilot.sunnypilot.selfdrive.controls.lib.fm_release_guard import PARAM_LIMIT, FmReleaseGuard
from openpilot.sunnypilot.selfdrive.controls.lib.nnlc import helpers as nnlc_helpers

FM_TQ_LOCKS = True  # conftest.py: keep fm-dev-tq's locks on here

REPO = Path(__file__).parents[6]
SETTINGS = REPO / "openpilot/sunnypilot/sunnylink/settings_ui.json"

# Frankie's settings on every Nov 30, 2026 drive (fm-dev-sync d61fc0a5), plus his Dec 1 decisions
TQ_DEFAULTS = {
  "FM_CustomMaxTorque": 580, "FM_LaneKeepMode": 3, "FM_ReleaseGuardLimit": 150, "FM_LowSpeedFFLeft": 1,
  "FM_LowSpeedFFRight": 1, "FM_LowSpeedCorrectionStrength": 80, "FM_LowSpeedCurvatureFloor": False,
  "FM_StraightPullAwayFloor": True, "FM_SmallModelSmoothingMode": 2, "FM_BigModelSmoothingMode": 0,
  "FM_TurnHoldEnabled": True, "FM_TurnHoldPathSource": True, "FM_TurnHoldDriverAdds": True,
  "FM_TurnHoldFollowExit": True, "FM_TurnRestartAfterStop": True, "FM_TurnPathMinRadius": 12.0, "FM_TurnPhaseIn": True,
  "FM_TurnLeadEnabled": True, "FM_TurnLeadMinSpeed": 3.0, "FM_TurnLeadAdaptive": True, "FM_TurnLeadGate": True,
  "FM_TurnLeadGateDist": 3.0, "FM_TurnLeadYield": True, "FM_TurnCarryThrough": False, "FM_TurnQueueGuard": True,
  "FM_TurnPulseOnPullAway": True, "FM_TurnSettle": True, "FM_TurnSettleEarlyPush": False, "FM_AccelBoostMode": 5,
  "FM_AccelBoostIndicator": True, "FM_OpBoostCurveHold": True, "FM_TopReadout": 0, "FM_RadarStationaryGuard": True,
  "FM_RadarLeadConfidence": 35, "FM_CameraLeadConfidence": 45, "FM_SmoothLeadHandoffs": True, "FM_LongMpcMode": 1,
  "TorqueControlTune": 0.0, "TorqueBar": True, "EnforceTorqueControl": True, "LiveTorqueParamsToggle": True,
  "LiveTorqueParamsRelaxedToggle": True, "LagdToggle": False, "LagdToggleDelay": 0.1, "LaneTurnDesire": True,
  "LaneTurnValue": 20.0, "RoadEdgeLaneChangeEnabled": True, "CurveSpeedControl": True,
}
REMOVED_FROM_SUNNYLINK = ("FM_LongMpcMode", "SPStopDistance", "SPStopDistancePersonality", "SPFollowingTimeOffset",
                          "FM_OpMpcStopDistance", "FM_OpMpcStopDistancePersonality", "FM_OpMpcFollowingTimeOffset",
                          "FM_ReleaseGuardLimit", "FM_TopReadout", "NeuralNetworkLateralControl", "LaneCenteringDisplay",
                          "LaneCenteringOffset", "LaneCenteringSingleLine", "FM_TurnCarryThrough")


class DictParams:
  def __init__(self, **values):
    self.values = values

  def get(self, key, return_default=False):
    return self.values.get(key)

  def get_bool(self, key):
    return bool(self.values.get(key))

  def put(self, key, value, block=False):
    self.values[key] = value


@pytest.mark.parametrize("key,value", sorted(TQ_DEFAULTS.items()))
def test_defaults(key, value):
  assert Params().get_default_value(key) == pytest.approx(value) if isinstance(value, float) else \
    Params().get_default_value(key) == value


def test_mpc_is_op_with_stock_gaps_whatever_is_stored():
  params = DictParams(FM_LongMpcMode=0, SPStopDistance=45, SPStopDistancePersonality=True, SPFollowingTimeOffset=-20,
                      FM_OpMpcStopDistance=55, FM_OpMpcStopDistancePersonality=True, FM_OpMpcFollowingTimeOffset=20)
  picker = FmLongMpcMode(params)
  assert picker.mode == MPC_MODE_OP and picker.gaps == LOCKED_GAPS == GapSettings(6.0, False, 0)
  for _ in range(200):
    assert picker.update() == MPC_MODE_OP
  assert picker.gaps == LOCKED_GAPS


@pytest.mark.parametrize("stored", [0, 75, 150, None])
def test_release_guard_is_150_whatever_is_stored(stored):
  g = FmReleaseGuard(SimpleNamespace(brand="rivian"), DictParams(**{PARAM_LIMIT: stored}))
  assert g.available and g.target == 1.0 and g.enabled == 1.0 and g.max_counts == 150


def test_release_guard_still_off_with_lateral_jerk():
  g = FmReleaseGuard(SimpleNamespace(brand="rivian"), DictParams(LateralJerkTorqueController=True))
  assert not g.available


@pytest.mark.parametrize("stored,expected", [(0, lkm.MODE_OFF), (1, lkm.MODE_BLENDFUL), (2, lkm.MODE_BLENDFUL),
                                             (3, lkm.MODE_BLENDFUL)])
def test_blendful_is_the_only_lane_keeping(stored, expected):
  assert lkm.get_lane_keep_mode(DictParams(**{lkm.PARAM_MODE: stored})) == expected


@pytest.mark.parametrize("legacy", [lkm.LEGACY_CENTERING, lkm.LEGACY_GUARD, lkm.LEGACY_BLENDFUL])
def test_older_toggles_read_as_blendful(legacy):
  assert lkm.get_lane_keep_mode(DictParams(**{legacy: True})) == lkm.MODE_BLENDFUL


def test_nnlc_is_removed():
  from opendbc.car import structs
  from openpilot.sunnypilot.selfdrive.car.interfaces import _cleanup_unsupported_params
  assert nnlc_helpers.NNLC_AVAILABLE is False
  with OpenpilotPrefix():
    params = Params()
    params.put_bool("NeuralNetworkLateralControl", True, block=True)
    CP = structs.CarParams(brand="rivian", steerControlType=structs.CarParams.SteerControlType.torque,
                           openpilotLongitudinalControl=True)
    CP_SP = structs.CarParamsSP()
    _cleanup_unsupported_params(CP, CP_SP, params)
    assert not params.get_bool("NeuralNetworkLateralControl")


def _panels():
  return {p["id"]: p for p in json.loads(SETTINGS.read_text())["panels"]}


def _keys(obj):
  if isinstance(obj, dict):
    if "key" in obj and "widget" in obj:
      yield obj["key"]
    for v in obj.values():
      yield from _keys(v)
  elif isinstance(obj, list):
    for v in obj:
      yield from _keys(v)


def _item(panel, key):
  return next(i for s in panel["sections"] for i in s.get("items", []) if i.get("key") == key)


def test_removed_settings_are_not_in_sunnylink():
  keys = set(_keys(_panels()))
  for key in REMOVED_FROM_SUNNYLINK:
    assert key not in keys, key


def test_sunnylink_layout():
  panels = _panels()
  boost = _item(panels["cruise"], "FM_AccelBoostMode")
  assert [o["label"] for o in boost["options"]] == ["Off", "Sunnypilot", "EVPilot", "AdventurePilot", "OpenPilot"]
  smart = next(s for s in panels["cruise"]["sections"] if s["id"] == "smart_cruise")
  keys = [i["key"] for i in smart["items"]]
  assert keys.index("FM_OpBoostCurveHold") == keys.index("CurveSpeedControl") + 1
  assert _item(panels["cruise"], "FM_OpBoostCurveHold")["title"] == "Stop Boost in Curves"
  assert _item(panels["visuals"], "FM_AccelBoostIndicator")
  for key in ("FM_SmallModelSmoothingMode", "FM_BigModelSmoothingMode"):
    assert _item(panels["models"], key)
    assert key not in set(_keys(panels["steering"]))
  for key in ("FM_LowSpeedFFLeft", "FM_LowSpeedFFRight"):
    assert [o["label"] for o in _item(panels["steering"], key)["options"]] == ["Off", "Low", "Medium", "High"]
  lane = _item(panels["steering"], "FM_LaneKeepMode")
  assert [o["value"] for o in lane["options"]] == [lkm.MODE_OFF, lkm.MODE_BLENDFUL]


def test_finish_turn_after_signal_cancels_is_removed():
  a = fm_turn_assist.FmTurnAssist(DictParams(FM_TurnHoldEnabled=True, FM_TurnLeadEnabled=True, FM_TurnCarryThrough=True))
  a.read_params()
  assert fm_turn_assist.CARRY_AVAILABLE is False and not a.carry_enabled


class TestAutoDefaultModel:
  """models/manager.py: until a small-model bundle has been selected once, ask for Crumbly Cheddar's bundle."""

  def manager(self):
    from openpilot.sunnypilot.models import manager as mm
    m = object.__new__(mm.ModelManagerSP)
    m.params = Params()
    m._fm_auto_model_last = -mm.FM_AUTO_MODEL_RETRY_S
    return m, mm

  def test_fresh_install_asks_once_offroad(self):
    from openpilot.sunnypilot.models.model_name import DEFAULT_MODEL_REF
    with OpenpilotPrefix():
      m, mm = self.manager()
      m.params.put_bool("IsOffroad", True, block=True)
      m._fm_auto_default_model()
      assert m.params.get("ModelManager_DownloadRef") == DEFAULT_MODEL_REF
      m.params.remove("ModelManager_DownloadRef")
      m._fm_auto_default_model()  # within the retry period: no second request
      assert m.params.get("ModelManager_DownloadRef") is None

  def test_not_onroad(self):
    with OpenpilotPrefix():
      m, _ = self.manager()
      m.params.put_bool("IsOffroad", False, block=True)
      m._fm_auto_default_model()
      assert m.params.get("ModelManager_DownloadRef") is None

  def test_done_once_a_bundle_is_selected(self):
    with OpenpilotPrefix():
      m, mm = self.manager()
      m.params.put_bool(mm.FM_AUTO_MODEL_DONE, True, block=True)
      m.params.put_bool("IsOffroad", True, block=True)
      m._fm_auto_default_model()
      assert m.params.get("ModelManager_DownloadRef") is None
