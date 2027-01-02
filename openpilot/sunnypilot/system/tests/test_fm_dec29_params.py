"""Every option of the Dec 29 port is declared, kept in backups, and defaults to stock AdventurePilot. PLAN section 2 and 6.6."""
import re
from pathlib import Path

import pytest

from openpilot.common.params import ParamKeyType, Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot import value_table

LEARNED = 'FM_LiveTorqueParametersByScale'
BOOL, INT, FLOAT = ParamKeyType.BOOL, ParamKeyType.INT, ParamKeyType.FLOAT
STOCK = {
  'RivianEnableAngleSteering': (BOOL, True), 'RivianSteerTune': (INT, 0), 'FM_SmoothingMode': (INT, 1), 'FM_SoftnessLevel': (INT, 2),
  'FM_AngleCrawlHold': (BOOL, True),
  'FM_SteerController': (INT, 0), 'FM_SteerValuesApply': (BOOL, False), 'FM_BlendfulMinSpeed': (FLOAT, 5.0), 'FM_BlendfulTurnRelease': (BOOL, False),
  'FM_TurnDesire': (INT, 0), 'FM_TurnHintOnSignal': (BOOL, True), 'FM_TurnMode': (INT, 0), 'FM_RepeatDesires': (INT, 1),
  'FM_TurnStopCheck': (BOOL, False), 'FM_FollowPathSmoothEnd': (BOOL, False), 'FM_FinishTurn': (BOOL, False),
  'FM_WobbleDamping': (BOOL, False),
  'FM_StarPilotLowSpeedCurvature': (BOOL, False), 'FM_HandoverMode': (INT, 0), 'FM_AngleTorqueOverlap': (BOOL, False), 'FM_AssistYield': (BOOL, False),
  'FM_TorqueSmoothingNotLimit': (BOOL, False), 'FM_SetSpeedAssist': (BOOL, False), 'FM_SetSpeedAssistEngageGrace': (BOOL, True),
  'FM_CrawlGuard': (BOOL, False),
  'FM_BlendfulCenterLine': (BOOL, False), 'FM_BlendfulCenterLineDistance': (FLOAT, 1.8), 'FM_BlendfulRightCurb': (BOOL, False),
  'FM_BlendfulRightCurbDistance': (FLOAT, 2.0), 'FM_HoldWheelAtStop': (BOOL, False), 'FM_SmoothExit': (BOOL, False), 'FM_GiveWay': (BOOL, False),
}


@pytest.fixture(autouse=True)
def own_params():
  with OpenpilotPrefix():
    yield


def declared():
  text = (Path(__file__).parents[3] / 'common' / 'params_keys.h').read_text()
  return dict(re.findall(r'^\s*\{"(\w+)",\s*\{([^,]+),', text, re.M))


def test_defaults():
  params = Params()
  for key, (kind, default) in STOCK.items():
    value = params.get(key, return_default=True)
    assert params.get_type(key) == kind and value == default and type(value) is type(default), key


def test_saved_values_are_percent_floats():
  params = Params()
  for v in value_table.VALUES:
    value = params.get(v.param_key, return_default=True)
    assert params.get_type(v.param_key) == FLOAT and value == v.default_percent and type(value) is float, v.param_key


def test_kept_across_restarts_and_in_backups():
  flags = declared()
  for key in (*STOCK, *value_table.PARAM_KEYS):
    assert flags[key].replace(' ', '') == 'PERSISTENT|BACKUP', key


def test_learned_sets_are_kept_but_not_a_setting():
  """torqued's own store (test_fm_torque_sets.py): no default, not logged, not in backups."""
  assert declared()[LEARNED].replace(' ', '') == 'PERSISTENT|DONT_LOG' and Params().get(LEARNED, return_default=True) is None


def test_nothing_else_was_added():
  """A new FM_ key needs a row, a default and a line here."""
  assert {k for k in declared() if k.startswith('FM_')} == {k for k in STOCK if k.startswith('FM_')} | set(value_table.PARAM_KEYS) | {LEARNED}
