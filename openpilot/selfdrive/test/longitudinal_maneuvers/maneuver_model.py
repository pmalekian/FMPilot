"""FM Pilot: AdventurePilot's maneuver harness (maneuver.py: openpilot's #39402 / #39445 harness, comma.ai, MIT) with what
FM Pilot added to its copy (c6f282951, ba02bbb77b, FM original) so the Accel picker can act in a maneuver:
- settings (Params) written before the planner starts, e.g. {"FM_AccelBoostMode": 3};
- a model plan a little faster than now, with times (modelV2.position / velocity / orientationRate), so openpilot's
  AccelBoost (#39248, "OP: Boost") has a plan-ahead speed to gate on (maneuver.py leaves the plan empty: no boost);
- selfdriveState.enabled, which EVPilot's Set Speed Assist ("EP: Set Speed") needs to run at all;
- (fm-ap-dev-src) the messages come with logMonoTime, which AdventurePilot PR #40's speed-limit resolver reads off the
  SubMaster (0 = never received: no GPS, so its map data counts as stale). maneuver.py hands the planner a plain dict
  and fails on that on this branch.
Everything else (the radar lead through radard's Kalman Track, the model's lead prediction, the pass/fail rules) is
maneuver.py's, unchanged. FM Pilot's lead-planner picker (FM_LongMpcMode) is not on this branch: the lead planner is
AdventurePilot's.
"""
import numpy as np

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.test.longitudinal_maneuvers import maneuver


class _Messages(dict):
  """The messages plus the one SubMaster field the planner reads besides them: logMonoTime, 0 for every service."""
  class _Never(dict):
    def __missing__(self, key):
      return 0

  def __init__(self, msgs):
    super().__init__(msgs)
    self.logMonoTime = self._Never()


class Maneuver(maneuver.Maneuver):
  def __init__(self, title, duration, **kwargs):
    self.settings = dict(kwargs.pop("settings", {}))
    super().__init__(title, duration, **kwargs)

  def _make_messages(self, i):
    msgs = super()._make_messages(i)
    v_ego = float(self.v_ego[i])
    model = msgs['modelV2']
    model.position.t = [float(t) for t in ModelConstants.T_IDXS]
    model.position.x = [float(x) for x in (v_ego + 0.5) * np.array(ModelConstants.T_IDXS)]
    model.velocity.x = [v_ego + 0.5] * len(ModelConstants.T_IDXS)
    model.orientationRate.z = [0.0] * len(ModelConstants.T_IDXS)
    msgs['selfdriveState'] = log.SelfdriveState(personality=self.personality, enabled=self.enabled)
    return _Messages(msgs)

  def evaluate(self):
    params = Params()
    for key, value in self.settings.items():
      params.put(key, value, block=True)
    return super().evaluate()
