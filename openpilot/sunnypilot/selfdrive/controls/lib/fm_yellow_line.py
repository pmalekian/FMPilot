"""
FM Pilot: Yellow Line Lane Change Block (FM_YellowLineLaneChangeBlock, off by default, Dec 2026). Ported to fm-evp-dev
from FM Pilot's fm-sync/rivian-sensors (ada6602e) unchanged. As with a road edge (auto_lane_change.py), the block holds
an automatic lane change (Auto Lane Change timer) and swaps the alert; a nudge on the wheel still starts it. Replayed
on the fm-evp-dev drives of Dec 7-9 (32.5 min above 20 mph): 24 left-blinker episodes, the block on at the start of 4,
all moves into a left-turn lane off a double yellow begun with a nudge (unaffected; on a timer they would have waited
0.2-3 s for one, as the truck wasn't slowing 0.5 m/s^2 yet).

On a two-way road the left lane line is a double yellow, but sunnypilot's road-edge lane change block (relc.py) sees the
oncoming lane as more road: replayed on Dec 2-3 it blocked a left lane change in only 3% of 20.8 min of left double
yellow above 20 mph (solid yellow 58%; tools/fm/rivian_research/yellow_edge.py on fm-dev-sync-a). Rivian's windshield
camera says which kind of line it is (front-object 0x2a3 through the red panda, rivian_front_object.dbc; card publishes
it in fmCarState): with this on, a left lane change is blocked the same quiet way as at a road edge while the left near
line is a solid or double yellow. Near lines only (the far lines' types flicker), left only (the right near line read
yellow 6% of the time, unexplained), from 20 mph (relc's speed, so Lane Turn Desire turns under 20 mph are untouched),
on for ON_TIME before blocking and clear for OFF_TIME before allowing again. Nothing without fresh camera data (no red
panda). Turn lanes: a left-turn lane opens off the double yellow, so the camera still reports yellow while the truck
moves into it; on Dec 1-3 all 4 such moves (00000116 --11 +47, 00000117 --13 +19, 00000119 --1 +1, 0000011a --2 +1.5)
began while braking at 0.58-1.15 m/s^2, so no block while the truck slows harder than TURN_LANE_DECEL (averaged over
DECEL_TAU). The cost: a lane change across a yellow while braking isn't blocked either.
AdventurePilot port (row 22): unchanged from FM Pilot c6f282951 (158176a8a5); wired the same way in both modelds.
"""
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

PARAM = "FM_YellowLineLaneChangeBlock"
MIN_SPEED = 20 * CV.MPH_TO_MS
YELLOW = 2
BLOCK_TYPES = (1, 4)  # solid, double (0 dashed yellow: passing allowed)
ON_TIME = 0.5   # s
OFF_TIME = 1.5  # s
TURN_LANE_DECEL = -0.5  # m/s^2
DECEL_TAU = 1.0         # s
PARAMS_PERIOD_FRAMES = 50


def left_yellow(fm) -> bool:
  """The camera's left near line is a solid or double yellow."""
  return bool(fm.rivianLanesFresh and fm.rivianLeftSeen and fm.rivianLeftColor == YELLOW and fm.rivianLeftType in BLOCK_TYPES)


class FmYellowLineBlock:
  def __init__(self, params=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.enabled = False
    self.frame = 0
    self.blocking = False
    self.on_time = 0.0
    self.off_time = 0.0
    self.a_avg = 0.0
    self.read_params()

  def read_params(self) -> None:
    self.enabled = self.params.get_bool(PARAM)

  def update(self, fm, fresh: bool, v_ego: float, dt: float = DT_MDL, a_ego: float = 0.0) -> bool:
    """True while a left lane change must wait. fm: fmCarState; fresh: it is alive (card running, recent)."""
    self.frame += 1
    self.a_avg += (a_ego - self.a_avg) * dt / (DECEL_TAU + dt)
    if self.frame % PARAMS_PERIOD_FRAMES == 0:
      self.read_params()
    if not (self.enabled and fresh and v_ego >= MIN_SPEED):
      self.blocking, self.on_time, self.off_time = False, 0.0, 0.0
      return False
    if left_yellow(fm):
      self.on_time, self.off_time = self.on_time + dt, 0.0
      self.blocking = self.blocking or self.on_time >= ON_TIME - 1e-6
    else:
      self.on_time, self.off_time = 0.0, self.off_time + dt
      if self.off_time >= OFF_TIME - 1e-6:
        self.blocking = False
    return self.blocking and self.a_avg > TURN_LANE_DECEL  # slowing for a turn lane: let it through
