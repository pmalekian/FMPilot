"""
FM Pilot: what Blendful can do with the right curb (the model's right road edge). Both off by default, for right-hand traffic.

- FM_BlendfulRightCurb: with no lane lines, keep the middle of the car FM_BlendfulRightCurbDistance from the right curb (RightCurb).
- FM_BlendfulCenterLine: with only a left line, keep at least FM_BlendfulCenterLineDistance from it, the curb being the limit
  (CenterLine, used in Blendful._target). Idea from AdventurePilot's One-Line Mode (lane_centering.py, ported from StarPilot).

Both only ever push to the right. Measured on Dec 30, 2026 (6 drives, 360 s without lines): the right edge is known to under 1 m std 94 %
of the time, both edges 77 %. By hand the owner sits 2.0 m from it (p10/90 1.8/2.3 over the road widths there), openpilot 2.3 m (1.8/3.1).
The edge jumps sideways by over 0.7 m about every 11 s, at side streets, driveways and parked cars.

Letting go, at once: a turn signal or a turn, the plan moving left of where it was (going around something) or already far left of the
curb rule, the edge suddenly closer. Slowly: lines are back, the curb is gone or too far, a bend, or too fast.
"""
import numpy as np

from openpilot.common.realtime import DT_MDL

MAX_EDGE_STD = 1.0            # m, lane_centering.MAX_ROAD_EDGE_STD
CURB_RANGE = (1.0, 4.5)       # m from the middle of the car: further away it isn't this lane's
CURB_DISTANCE = (1.6, 2.8, 2.0)         # m, lowest, highest and default setting
CENTER_LINE_DISTANCE = (1.4, 2.4, 1.8)  # m
CURB_LIMIT = 1.8              # m, keeping away from a center line never brings the car closer to the curb than this
EXTRA_TAU = 1.0               # s
FULL_EXTRA = 0.1              # m
MAX_ERROR = 0.5               # m, half of Blendful's: a slow move over
JUMP = 0.5                    # m, a curb this far from where it was isn't followed
TRACK_TAU = 0.3               # s
HOLD_TIME = 1.0               # s the last correction goes on without a usable curb
ACQUIRE_TIME = 1.0            # s a curb must be steady before it counts
RAMP_TIME = 1.5               # s, trust in and out
SWERVE = (0.25, 0.5)          # m the plan moves left of its usual place
SWERVE_CLEAR_TIME = 1.0       # s
USUAL_TAU = 4.0               # s: shorter, and a slow swerve passes for the usual place. Longer, and the model's own way back to its
                              # place after the curb rule let go would keep the rule out
FAR_LEFT = (0.9, 1.4)         # m, a plan this far left of the rule has a reason the curb doesn't know
BEND = (0.01, 0.02)           # 1/m
SPEED = (16.0, 18.0)          # m/s


def clamp_distance(value, limits) -> float:
  low, high, default = limits
  try:
    distance = float(value)
  except (TypeError, ValueError, OverflowError):
    return default
  return min(max(distance, low), high) if np.isfinite(distance) else default


def right_edge(model_output) -> np.ndarray | None:
  """The right road edge (m to the right, at X_IDXS), None if there is none the model is sure of, near enough to be this lane's."""
  if 'road_edges' not in model_output or 'road_edges_stds' not in model_output:
    return None
  edge, std = model_output['road_edges'][0, 1, :, 0], float(model_output['road_edges_stds'][0, 1, 0, 0])
  if not (std < MAX_EDGE_STD and np.isfinite(edge).all() and CURB_RANGE[0] < edge[0] < CURB_RANGE[1]):
    return None
  return edge


class CenterLine:
  """How much further than half a lane to keep from a left line that is on its own."""
  def __init__(self):
    self.distance: float | None = None  # the setting, None = off
    self.extra = 0.0       # m
    self.lost = 0.0        # s without a curb
    self.wanted = 0.0

  @property
  def weight(self) -> float:
    """Blendful follows a line on its own at half strength on a straight. Not while it moves away from it."""
    return min(self.extra / FULL_EXTRA, 1.0)

  def update(self, model_output, x: np.ndarray, lookahead: float, half_lane: float, left_only: bool) -> None:
    edge = right_edge(model_output) if self.distance is not None and left_only else None
    if edge is not None:
      window = (x >= 0.5 * lookahead) & (x <= 1.5 * lookahead)
      space = float(np.median((edge - model_output['lane_lines'][0, 1, :, 0])[window]))
      self.wanted, self.lost = max(min(self.distance, space - CURB_LIMIT) - half_lane, 0.0), 0.0
    else:
      self.lost += DT_MDL
      if self.lost > HOLD_TIME or self.distance is None:
        self.wanted = 0.0
    self.extra += (self.wanted - self.extra) * DT_MDL / (EXTRA_TAU + DT_MDL)
    if self.wanted == 0.0 and self.extra < 0.01:
      self.extra = 0.0


class RightCurb:
  def __init__(self):
    self.distance: float | None = None  # the setting, None = off
    self.reset()

  def reset(self):
    self.curb: np.ndarray | None = None  # low-passed
    self.steady = 0.0     # s
    self.lost = 0.0       # s
    self.candidate: float | None = None
    self.candidate_time = 0.0
    self.usual: float | None = None
    self.clear = SWERVE_CLEAR_TIME
    self.trust = 0.0
    self.dk = 0.0
    self.let_go = False   # let go at once on this frame
    self.now = 0.0        # m to the curb, 0 = none

  def _track(self, edge: np.ndarray | None, ahead: int) -> bool:
    """Follow the curb through noise, not through jumps. True: self.curb is where it is now."""
    if edge is not None and self.curb is not None and abs(edge[ahead] - self.curb[ahead]) < JUMP:
      self.curb = self.curb + (edge - self.curb) * DT_MDL / (TRACK_TAU + DT_MDL)
      self.steady, self.lost, self.candidate = self.steady + DT_MDL, 0.0, None
      return True
    self.lost += DT_MDL
    if edge is None:
      self.candidate = None
    elif self.candidate is None or abs(edge[ahead] - self.candidate) > JUMP:
      self.candidate, self.candidate_time = float(edge[ahead]), 0.0
    else:
      self.candidate += (edge[ahead] - self.candidate) * DT_MDL / (TRACK_TAU + DT_MDL)
      self.candidate_time += DT_MDL
      if self.trust <= 0.0 and self.candidate_time >= TRACK_TAU:  # a new one, once the old one is out of the steering
        self.curb, self.steady, self.lost, self.candidate, self.usual = edge.copy(), 0.0, 0.0, None, None
    return False

  def update(self, model_output, x: np.ndarray, v_ego: float, path: np.ndarray, planned: float, window: np.ndarray, ahead: int, bend: float,
             no_lines: bool, turning: bool) -> float:
    """path: what the request makes of the road ahead, m to the right at x. planned: the model's planned path itself at x[ahead].
    window: the part of x it is corrected over, ahead: its middle.
    Returns the curvature to add (1/m, positive right), trust included."""
    self.let_go = False
    if self.distance is None or turning:
      self.let_go = self.trust > 0.0
      self.reset_steering()
      if self.distance is None:
        return 0.0
    edge = right_edge(model_output)
    tracked = self._track(edge, ahead)
    self.now = float(self.curb[0]) if self.curb is not None and self.lost < HOLD_TIME else 0.0

    room = 1.0
    if not tracked and edge is not None and self.curb is not None and edge[ahead] < self.curb[ahead]:
      room = 0.0  # suddenly closer: a parked car can look like this
    if tracked:
      error = self.curb - self.distance - path  # positive: the path is left of the rule
      self.dk = 2.0 * float(np.sum(np.clip(error[window], 0.0, MAX_ERROR) * x[window] ** 2) / np.sum(x[window] ** 4))
      left = float(self.curb[ahead]) - self.distance - min(float(path[ahead]), planned)  # the plan shows a way around first
      self.usual = left if self.usual is None else self.usual
      swerve = left - self.usual
      room = float(np.interp(swerve, SWERVE, [1.0, 0.0]) * np.interp(left, FAR_LEFT, [1.0, 0.0]))
      self.usual += swerve * DT_MDL / (USUAL_TAU + DT_MDL)
      self.clear = 0.0 if room < 1.0 else self.clear + DT_MDL

    usable = no_lines and not turning and self.steady >= ACQUIRE_TIME and self.lost < HOLD_TIME and self.clear >= SWERVE_CLEAR_TIME
    wanted = float(usable) * float(np.interp(bend, BEND, [1.0, 0.0]) * np.interp(v_ego, SPEED, [1.0, 0.0]))
    step = DT_MDL / RAMP_TIME
    self.trust = min(max(wanted, self.trust - step), self.trust + step)
    if room < self.trust:
      self.trust, self.let_go = room, True
    return self.trust * self.dk

  def reset_steering(self):
    self.trust = self.dk = 0.0
    self.clear = 0.0
    self.usual = None
