"""
FM Pilot: what Blendful can do with the right curb (the model's right road edge). Both off by default, for right-hand traffic.

- FM_BlendfulRightCurb: with no lane lines, keep the middle of the car FM_BlendfulRightCurbDistance from the right curb (RightCurb).
- FM_BlendfulCenterLine: with only a left line, keep at least FM_BlendfulCenterLineDistance from it, the curb being the limit
  (CenterLine, used in Blendful._target). Idea from AdventurePilot's One-Line Mode (lane_centering.py, ported from StarPilot).

Both push to the right only. The one exception: until the car is past something parked, RightCurb also holds back a model that steers to the
curb early (Jan 1, 2027, 62--1: it came back while still alongside).

On streets without lines the model often takes the whole street for one lane and drives in the middle, and in left bends it cuts to the left
(drives of Dec 30, 2026 to Jan 1, 2027: 2.9 m from the right curb in left bends, 4.2 m in the worst tenth; by hand the owner keeps 2.0 m).
The first version of RightCurb kept out of those places, and pushed toward parked cars until the model swerved (Dec 31 5e--1, Jan 1 5f--4). Now:
- Something standing at the curb (SomethingParked: radar, or a car the model sees there): no push until the car is past it.
- The model's own right line, however faint, more than FREE_GAP from the curb: something is there that the model makes room for. No push. On
  a free street it stays within about 1.2 m, beside parked cars it is 1.5 to 3 m.
- While the model steers away from the curb, at most parallel to the curb: never toward it.
- No push at or inside the distance, where the car is now. Bends count, with the distance square to the curb.
- In left bends only from LEFT_BEND_FROM m, and never more than LEFT_BEND_SHARE of the model's own steering: when the street forks, the right
  edge goes off into the side street, and steering by it takes the car there (Jan 1, 2027, 64--2 +20: it took a fifth to a third of the model's
  left steering away for 2.5 s, and the truck went for the cul-de-sac). Nothing at all once the edge bends much less than the model.
"""
import numpy as np

from openpilot.common.realtime import DT_MDL

MAX_EDGE_STD = 1.0            # m, lane_centering.MAX_ROAD_EDGE_STD
CURB_RANGE = (0.8, 5.5)       # m from the middle of the car
CURB_DISTANCE = (1.6, 2.8, 2.0)         # m, lowest, highest and default setting
CENTER_LINE_DISTANCE = (1.4, 2.4, 1.8)  # m
CURB_LIMIT = 1.8              # m, keeping away from a center line never brings the car closer to the curb than this
EXTRA_TAU = 1.0               # s
FULL_EXTRA = 0.1              # m
MAX_ERROR = 0.7               # m: a slow move over
JUMP = 0.5                    # m, a curb this far from where it was isn't followed
TRACK_TAU = 0.3               # s
HOLD_TIME = 1.0               # s the last correction goes on without a usable curb
ACQUIRE_TIME = 0.5            # s the curb must be steady, and the lines gone, before it counts
RAMP_TIME = 1.0               # s, trust in and out
HERE_FADE = 0.3               # m, full push from this much further from the curb than the setting, none at it
LEAVING = 0.5                 # m: with the path ahead this much further out than that, it counts as there already
FREE_GAP = (1.3, 1.6)         # m from the model's right line to the curb
STEERS_AWAY = 1e-3            # 1/m more to the left than the curb bends
LEFT_BEND = (3e-3, 6e-3)      # 1/m the model steers left: from here on the next three count, fully at the second
LEFT_BEND_FROM = 3.0          # m from the curb
LEFT_BEND_SHARE = 0.15        # of the model's own curvature
PEELS_OFF = (0.25, 0.4)       # the curb's bend / the model's: no push, full push. Plain left bends 0.43 and up, the fork 0.44 down to below 0
BEND = (0.03, 0.045)          # 1/m, tighter is a corner
MAX_ROAD = 9.5                # m between the two edges: wider has more than one lane each way
SPEED = (16.0, 18.0)          # m/s

CAMERA_TO_BUMPER = 1.5        # m, radar distances start at the bumper
PARKED_RANGE = 35.0           # m, beyond it the curb isn't known well enough to say which side of it something stands
PARKED_SPEED = 1.5            # m/s
INSIDE_CURB = 0.2             # m, mailboxes and poles stand outside
PATH_MARGIN = 1.0             # m left of the planned path that still counts
PARKED_HITS = 3               # model frames
PASSED = 8.5                  # m past where it was seen: its length, and this car's rear behind the camera
CURB_COMES_LEFT = 2.0         # m: there the curb crosses in front, in a left bend or at a junction, and what stands before it isn't parked
CURB_FROM_PATH = 4.8          # m: nor is it with this much street between the path and the curb. At parked cars it was 3.6 to 4.0
                              # (-0.1 to 1.7 m to the right), at three false alarms 5 to 13 (2.1 to 3.6 m to the left), 62--2, --3, --5
MAX_HOLD = 6e-3               # 1/m held back while passing
CLEAR_OF_PARKED = 3.7         # m from the curb: a parked car (2.1 m), half of this one and half a metre. Further out it may come back to here
HOLD_RAMP = 0.3               # s
LEAD_PROB = 0.35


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


class SomethingParked:
  """Is anything standing between the planned path and the right curb? It counts until the car has passed it."""
  def __init__(self):
    self.hits = 0.0
    self.left_to_pass = 0.0  # m

  def update(self, standing: list[tuple[float, float]], model_output, x: np.ndarray, v_ego: float, path: np.ndarray, edge: np.ndarray | None) -> bool:
    """standing: (m ahead of the camera, m to the right) of what the radar sees standing still."""
    self.left_to_pass = max(self.left_to_pass - v_ego * DT_MDL, 0.0)
    if edge is not None:
      there = [d for d, y in standing if self._at_the_curb(d, y, x, path, edge, PATH_MARGIN)]
      if 'lead_prob' in model_output and 'lead' in model_output:
        for prob, lead in zip(model_output['lead_prob'][0], model_output['lead'][0], strict=False):
          # a car the model sees over there, standing or not: nothing drives between this car and the curb
          if prob > LEAD_PROB and self._at_the_curb(float(lead[0, 0]), float(lead[0, 1]), x, path, edge, -1.0):
            there.append(float(lead[0, 0]))
      self.hits = min(self.hits + 1.0, 2 * PARKED_HITS) if there else max(self.hits - 0.25, 0.0)
      if there and self.hits >= PARKED_HITS:
        self.left_to_pass = max(self.left_to_pass, max(there) + PASSED)
    return self.left_to_pass > 0.0

  @staticmethod
  def _at_the_curb(distance: float, y: float, x: np.ndarray, path: np.ndarray, edge: np.ndarray, margin: float) -> bool:
    if not 0.0 < distance < PARKED_RANGE:
      return False
    path_there, curb_there = float(np.interp(distance, x, path)), float(np.interp(distance, x, edge))
    if curb_there - edge[0] < -CURB_COMES_LEFT or curb_there - path_there > CURB_FROM_PATH:
      return False
    return path_there - margin < y < curb_there - INSIDE_CURB


def standing_still(points, v_ego: float) -> list[tuple[float, float]]:
  """What SomethingParked wants from radarTracks.points (yRel is positive left)."""
  return [(p.dRel + CAMERA_TO_BUMPER, -p.yRel) for p in points if abs(p.vRel + v_ego) < PARKED_SPEED]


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
    self.parked = SomethingParked()
    self.is_parked = False
    self.free = 0.0       # the model's right line leaves no room for anything at the curb
    self.no_lines_time = 0.0
    self.trust = 0.0
    self.dk = 0.0
    self.let_go = False   # let go at once on this frame
    self.now = 0.0        # m to the curb, 0 = none
    self.hold = 0.0       # 0 to 1, passing something parked
    self.hold_dk = 0.0    # 1/m, to the left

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
        self.curb, self.steady, self.lost, self.candidate = edge.copy(), 0.0, 0.0, None
    return False

  def update(self, model_output, x: np.ndarray, v_ego: float, path: np.ndarray, window: np.ndarray, ahead: int, model_curvature: float,
             no_lines: bool, turning: bool, standing: list[tuple[float, float]] | None = None) -> float:
    """path: where the request goes, m to the right at x. window: the part of x it is corrected over, ahead: its middle.
    Returns the curvature to add (1/m, positive right), trust included."""
    self.let_go = False
    if self.distance is None:
      self.let_go, self.trust, self.dk, self.hold, self.hold_dk = self.trust > 0.0, 0.0, 0.0, 0.0, 0.0
      return 0.0
    edge = right_edge(model_output)
    planned = np.interp(x, model_output['plan'][0, :, 0], model_output['plan'][0, :, 1])
    self.is_parked = self.parked.update(standing or [], model_output, x, v_ego, planned, edge)
    tracked = self._track(edge, ahead)
    self.now = float(self.curb[0]) if self.curb is not None and self.lost < HOLD_TIME else 0.0
    self.no_lines_time = self.no_lines_time + DT_MDL if no_lines else 0.0

    # suddenly closer, and not for one frame only
    closer = self.candidate is not None and self.candidate_time > DT_MDL and self.curb is not None and self.candidate < self.curb[ahead]
    if tracked:
      self._aim(model_output, x, path, window, ahead, model_curvature)
    room = 0.0 if turning or self.is_parked or closer else self.free
    usable = self.no_lines_time >= ACQUIRE_TIME and self.steady >= ACQUIRE_TIME and self.lost < HOLD_TIME and not self._wide_road(model_output)
    wanted = float(usable) * float(np.interp(abs(model_curvature), BEND, [1.0, 0.0]) * np.interp(v_ego, SPEED, [1.0, 0.0]))
    step = DT_MDL / RAMP_TIME
    self.trust = min(max(wanted, self.trust - step), self.trust + step)
    if room < self.trust:
      self.trust, self.let_go = room, True
    return self.trust * self.dk + self._hold_off(x, path, edge, window, turning)

  def _hold_off(self, x, path, edge, window, turning) -> float:
    """While something parked isn't passed: what keeps a path that goes to the curb as far from it as the car is now. Never to the right."""
    passing = self.is_parked and not turning
    self.hold = min(self.hold + DT_MDL / HOLD_RAMP, 1.0) if passing else max(self.hold - DT_MDL / HOLD_RAMP, 0.0)
    if self.hold <= 0.0:
      self.hold_dk = 0.0
    elif passing and edge is not None:  # from this frame's edge alone: it may jump beside a car, its shape doesn't
      closer = np.minimum(edge - min(float(edge[0]), CLEAR_OF_PARKED) - path, 0.0)[window]
      self.hold_dk = max(2.0 * float(np.sum(closer * x[window] ** 2) / np.sum(x[window] ** 4)), -MAX_HOLD)
    return self.hold * self.hold_dk

  def _aim(self, model_output, x, path, window, ahead, model_curvature):
    """self.dk: what it takes to get to the distance, and self.free."""
    curb = self.curb
    line = model_output['lane_lines'][0, 2, :, 0]
    gap = max(float(curb[0] - line[0]), float(curb[ahead] - line[ahead]))
    self.free = float(np.interp(gap, FREE_GAP, [1.0, 0.0]))

    square = 1.0 / np.sqrt(1.0 + np.gradient(curb, x) ** 2)  # the curb runs off at an angle in a bend: the distance to it is shorter than sideways
    error = np.clip((curb - path) * square - self.distance, 0.0, MAX_ERROR)
    dk = 2.0 * float(np.sum(error[window] * x[window] ** 2) / np.sum(x[window] ** 4))
    now = float(curb[0] * square[0])
    here = max(now, float((curb[ahead] - path[ahead]) * square[ahead]) - LEAVING)  # or about to be
    push = dk * float(np.interp(here - self.distance, [0.0, HERE_FADE], [0.0, 1.0]))

    near = x <= x[window][-1]
    curb_bend = 2.0 * float(np.polyfit(x[near], curb[near], 2)[0])
    left = float(np.interp(-model_curvature, LEFT_BEND, [0.0, 1.0]))
    if left > 0.0:
      in_bend = min(dk * float(np.interp(now - max(self.distance, LEFT_BEND_FROM), [0.0, HERE_FADE], [0.0, 1.0])), LEFT_BEND_SHARE * -model_curvature)
      in_bend *= float(np.interp(curb_bend / model_curvature, PEELS_OFF, [0.0, 1.0]))
      push += left * (min(in_bend, push) - push)
    if model_curvature < curb_bend - STEERS_AWAY:
      push = min(push, curb_bend - model_curvature)
    self.dk = push

  @staticmethod
  def _wide_road(model_output) -> bool:
    left, std = float(model_output['road_edges'][0, 0, 0, 0]), float(model_output['road_edges_stds'][0, 0, 0, 0])
    return std < MAX_EDGE_STD and float(model_output['road_edges'][0, 1, 0, 0]) - left > MAX_ROAD
