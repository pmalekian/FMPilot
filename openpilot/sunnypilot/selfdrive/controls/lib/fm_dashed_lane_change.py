"""
FM Pilot: Dashed Line Lane Change (FM_DashedLaneChange, off by default, Dec 2026).

Under Lane Turn Desire's speed (20 mph) a blinker always plans a turn, and openpilot's lane change logic refuses to run
at all, so a lane change in slow traffic turns toward the nearest drivable path instead. With this on, Rivian's
windshield camera decides (front-object 0x2a3 via the red panda, fmCarState.rivian*): if, when the blinker comes on,
the near line on that side has been a dashed white line for DASHED_HOLD (seen, type 0, color 1: with no line seen the
type/color fields read dashed white by default, so "seen" is required) and openpilot's model sees that line too (lane
line probability >= MODEL_LINE_PROB), the blinker means a lane change: no turn desire, and the lane change logic runs
down to MIN_SPEED (it starts the usual way: with Frankie's nudge setting, when he nudges the wheel). Anything else is the
standard behavior. The choice is made when the blinker comes on and kept while it stays on, except that once the truck
has turned TURN_BACK toward that side it goes back to a turn. Replay Dec 1-3 (blinker uses from 3 to 20 mph): 36 turns,
none would have become a lane change; 3 lane changes, 1 caught (the other 2 had no line seen on that side, so they stay
turns, as now).
"""
import math

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

PARAM = "FM_DashedLaneChange"
DASHED, WHITE = 0, 1
DASHED_HOLD = 1.0       # s the line must have read dashed white before the blinker
MODEL_LINE_PROB = 0.5   # openpilot's own lane line probability on that side
MIN_SPEED = 5 * CV.MPH_TO_MS
TURN_BACK = math.radians(15.0)
PARAMS_PERIOD_FRAMES = 50


class FmDashedLaneChange:
  def __init__(self, params=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.enabled = False
    self.frame = 0
    self.hold = {-1: 0.0, 1: 0.0}  # s the near line on each side (-1 left, +1 right) has read dashed white
    self.side = 0                  # the blinker side being handled as a lane change, 0 none
    self.decided = False           # the blinker's choice has been made for this blinker
    self.turned = 0.0
    self.read_params()

  def read_params(self) -> None:
    self.enabled = self.params.get_bool(PARAM)

  def update(self, fm, fresh: bool, left_blinker: bool, right_blinker: bool, v_ego: float, curvature: float,
             line_probs=None, dt: float = DT_MDL) -> int:
    """The side (-1 left, +1 right) whose blinker is a lane change now, 0 for standard behavior. curvature: the truck's
    (positive right); line_probs: modelV2.laneLineProbs (left near = 1, right near = 2)."""
    self.frame += 1
    if self.frame % PARAMS_PERIOD_FRAMES == 0:
      self.read_params()
    if not self.enabled:
      self._reset()
      return 0
    for s, seen, typ, color, idx in ((-1, fm.rivianLeftSeen, fm.rivianLeftType, fm.rivianLeftColor, 1),
                                     (1, fm.rivianRightSeen, fm.rivianRightType, fm.rivianRightColor, 2)):
      model_ok = line_probs is None or (len(line_probs) > idx and line_probs[idx] >= MODEL_LINE_PROB)
      dashed = fresh and fm.rivianLanesFresh and seen and typ == DASHED and color == WHITE and model_ok
      self.hold[s] = self.hold[s] + dt if dashed else 0.0

    blinker = -1 if (left_blinker and not right_blinker) else (1 if (right_blinker and not left_blinker) else 0)
    if blinker == 0:
      self.side, self.decided, self.turned = 0, False, 0.0
      return 0
    if not self.decided:
      self.decided = True
      self.turned = 0.0
      self.side = blinker if (self.hold[blinker] >= DASHED_HOLD - 1e-6 and v_ego >= MIN_SPEED) else 0
    elif blinker != self.side and self.side != 0:
      self.side = 0  # the other blinker: standard behavior for the rest of it
    if self.side != 0:
      self.turned += self.side * curvature * max(v_ego, 0.0) * dt
      if self.turned >= TURN_BACK or v_ego < MIN_SPEED:
        self.side = 0  # it's a turn after all, or slowed to a crawl: back to the standard turn
    return self.side

  def _reset(self) -> None:
    self.hold = {-1: 0.0, 1: 0.0}
    self.side, self.decided, self.turned = 0, False, 0.0
