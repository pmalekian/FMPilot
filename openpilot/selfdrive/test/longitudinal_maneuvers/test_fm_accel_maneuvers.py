"""FM Pilot: AdventurePilot's longitudinal maneuvers and OP MPC adversarial maneuvers (test_longitudinal.py: openpilot
#39445, 7837414, Armand du Parc Locmaria, comma.ai, MIT) with every choice of FM Pilot's Accel picker (FM_AccelBoostMode:
OP: Boost, the default and AdventurePilot's behaviour; EP: Set Speed, EVPilot's Set Speed Assist; Off; Model: Speed Boost,
AdventurePilot's Model Speed Boost at +20 % from 0 mph), on
maneuver_model.py, where the picked mode actually acts (test_longitudinal.py gives the planner no model plan and a
disengaged selfdriveState, so neither boost runs there).

From FM Pilot c6f282951's test_op_mpc_maneuvers.py (ba02bbb77b, 0955758650; FM original), which ran the same maneuvers
for each Accel choice crossed with FM's lead-planner picker (FM_LongMpcMode). That picker isn't on this branch
(AdventurePilot's lead planner stays, row 27), so only the Accel picker is crossed. The maneuvers are AdventurePilot's
own lists, so they stay in step with it.

Each maneuver runs once per Accel choice. Every run must pass openpilot's rules (no gap under 0.4 m, starts after the lead
goes, force-decel stops), and EP: Set Speed and Off must never bring the truck closer to the lead than OP: Boost does.
On fm-ap-dev-src (9547b7e4fa) the three choices give identical trajectories in all 245 maneuvers: both boosts only raise
the model's request, which loses the planner's min() to the lead planner in every one of them.
"""
from unittest import mock

import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.common.parameterized import parameterized
from openpilot.common.prefix import OpenpilotPrefix

from openpilot.selfdrive.selfdrived.selfdrived import LONGITUDINAL_PERSONALITY_MAP
from openpilot.selfdrive.test.longitudinal_maneuvers import test_longitudinal as ap_maneuvers
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver_model import Maneuver
from openpilot.sunnypilot.selfdrive.controls.lib.fm_evp_long_modes import (ACCEL_EP_SET_SPEED, ACCEL_MODEL_SPEED_BOOST, ACCEL_OFF,
                                                                           ACCEL_OP_BOOST, PARAM_ACCEL, PARAM_SPEED_BOOST,
                                                                           PARAM_SPEED_BOOST_MIN)

SETTINGS = {
  "op_boost": {PARAM_ACCEL: ACCEL_OP_BOOST},
  "ep_set_speed": {PARAM_ACCEL: ACCEL_EP_SET_SPEED},
  "off": {PARAM_ACCEL: ACCEL_OFF},
  # AdventurePilot's Model Speed Boost at its most eager: +20 %, from 0 mph
  "model_speed_boost": {PARAM_ACCEL: ACCEL_MODEL_SPEED_BOOST, PARAM_SPEED_BOOST: 20, PARAM_SPEED_BOOST_MIN: 0},
}
GAP_TOL = 0.01  # m


def _build(create, kwargs, settings):
  """AdventurePilot's maneuver list, built on maneuver_model.Maneuver with these settings."""
  with mock.patch.object(ap_maneuvers, "Maneuver", Maneuver):
    maneuvers = create(kwargs)
  for m in maneuvers:
    m.settings = dict(settings)
  return maneuvers


def _cases(create, kwargs_list):
  """One case per maneuver: the same maneuver built once per Accel choice."""
  out = []
  for kwargs in kwargs_list:
    built = {name: _build(create, kwargs, s) for name, s in SETTINGS.items()}
    out += [{name: ms[i] for name, ms in built.items()} for i in range(len(built["op_boost"]))]
  return out


def _check(per_setting):
  gaps = {}
  for name, maneuver in per_setting.items():
    with OpenpilotPrefix():  # each choice on its own params
      valid, logs = maneuver.evaluate()
    assert valid, f"{name}: {maneuver.title} personality {LONGITUDINAL_PERSONALITY_MAP[maneuver.personality]} " + \
                  f"force_decel {maneuver.force_decel}"
    present = maneuver.lead_present[:len(logs)]
    gaps[name] = float(np.min(logs[present, 6])) if present.any() else np.inf
  for name in ("ep_set_speed", "off", "model_speed_boost"):
    assert gaps[name] >= gaps["op_boost"] - GAP_TOL, \
      f"{name} came closer to the lead than OP: Boost ({gaps[name]:.2f} m vs {gaps['op_boost']:.2f} m)"


class TestFmAccelManeuvers(OpenpilotTestCase):
  @parameterized.expand(_cases(ap_maneuvers.create_maneuvers, [{"force_decel": True}, {"force_decel": False}]),
                        ids=lambda c: f"{c['op_boost'].title}_force_decel_{c['op_boost'].force_decel}")
  def test_maneuver(self, per_setting):
    _check(per_setting)

  @parameterized.expand(_cases(ap_maneuvers.create_adv_maneuvers, [{"personality": p} for p in LONGITUDINAL_PERSONALITY_MAP]),
                        ids=lambda c: f"{c['op_boost'].title}_personality_{LONGITUDINAL_PERSONALITY_MAP[c['op_boost'].personality]}")
  def test_adv_maneuver(self, per_setting):
    _check(per_setting)
