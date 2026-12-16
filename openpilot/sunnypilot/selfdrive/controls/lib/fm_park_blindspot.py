"""
FM Pilot: Low-Speed Blind Spot (FM_ParkBlindspot, off by default, Dec 2026).

Rivian's blind-spot flag never comes on below ~16 mph, so under 20 mph Lane Turn Desire (lane_turn_desire.py) starts a
turn toward a car alongside. This reads the park-assist SIDE ultrasonics (red panda, fmCarState: FDS/RDS left, FPS/RPS
right; the closest reading in the last 60 ms, so a 20 Hz reader misses no echo) as a second blind-spot source under
20 mph, and the desire helper withholds the START of a turn desire on that side while it is on (a turn already under
way is never cancelled).

Rule (tuned on 5.8 h of Dec 1-9 logs with the park-assist tap, analysis scripts scratchpad/usbs/evalall.py): an echo
counts from ECHO_MIN_M to ECHO_MAX_M (closer is nearly always the curb or the truck's own lane edge) and only if the
model's road edge on that side has stayed at least HALF_WIDTH_M + echo + EDGE_MARGIN_M from the camera over the last
EDGE_WINDOW s (the object is well inside the road, not the curb; the window covers an intersection's corner, where the
model's edge jumps out while the curb is still beside the truck); each echo is held ECHO_HOLD s. It turns on when the
rear-side sensor starts seeing something (front clear for the FRONT_CLEAR s before) and the front-side follows within
SEQ_WINDOW s (a car coming up alongside), or when both see something for BOTH_TIME s; not as a new onset while the wheel
is turned more than ONSET_MAX_STEER_DEG. It stays on while either sees something and for OFF_TIME after. Drive gear only.
On the tuning logs: against Rivian's flag at 16-30 mph recall 0.68, precision 0.80 (lag ~3 s: it only sees a car once
alongside); under 20 mph 66 onsets/h moving; 0 of 208 blinker turns under 20 mph held back before starting, 1 fired
during a turn, 3 of 20 other blinker uses (2 with Rivian's flag on too). Thresholds were scored on the logs they were
tuned on; there is no ground truth below 16 mph.
AdventurePilot port (row 23): unchanged from FM Pilot c6f282951 (036c0236a3); the same desire_helper.py hook as FM.
"""
import math
from collections import deque

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

PARAM = "FM_ParkBlindspot"
MAX_SPEED = 20 * CV.MPH_TO_MS
ECHO_MIN_M = 1.3
ECHO_MAX_M = 3.0
HALF_WIDTH_M = 1.0   # camera (centre) to the truck's side
EDGE_MARGIN_M = 1.0
EDGE_WINDOW = 3.0    # s
ECHO_HOLD = 0.3      # s
FRONT_CLEAR = 1.0    # s
SEQ_WINDOW = 3.0     # s
BOTH_TIME = 1.0      # s
OFF_TIME = 1.0       # s
ONSET_MAX_STEER_DEG = 45.0
PARAMS_PERIOD_FRAMES = 50


def road_edges_at_truck(model) -> tuple[float, float]:
  """The model's left and right road edges at the truck (y at the first point, m, positive right); nan if missing."""
  edges = model.roadEdges
  return tuple(float(edges[i].y[0]) if len(edges) > i and len(edges[i].y) else math.nan for i in (0, 1))  # type: ignore[return-value]


def _frames(t: float) -> int:
  return int(round(t / DT_MDL))


class _Side:
  def __init__(self):
    self.edges: deque[float] = deque(maxlen=_frames(EDGE_WINDOW))
    self.f_hold = self.r_hold = 0
    self.f_prev = False
    self.r_prev = False
    self.front_since = 10 ** 6   # frames since the front was last occupied
    self.armed = False           # a rear onset with the front clear: waiting for the front
    self.window_left = 0
    self.both_frames = 0
    self.active = False
    self.off_left = 0
    self.on = False

  def _occupied(self, d: float, edge_min: float) -> bool:
    return ECHO_MIN_M <= d < ECHO_MAX_M and edge_min >= HALF_WIDTH_M + d + EDGE_MARGIN_M

  def update(self, front_m: float, rear_m: float, edge_y: float, onset_ok: bool) -> bool:
    self.edges.append(abs(edge_y) if math.isfinite(edge_y) else math.inf)  # no model edge: no gate
    edge_min = min(self.edges)
    hold = _frames(ECHO_HOLD)
    if self._occupied(front_m, edge_min):
      self.f_hold, occ_f = hold, True
    else:
      occ_f, self.f_hold = self.f_hold > 0, max(self.f_hold - 1, 0)
    if self._occupied(rear_m, edge_min):
      self.r_hold, occ_r = hold, True
    else:
      occ_r, self.r_hold = self.r_hold > 0, max(self.r_hold - 1, 0)

    trigger = False
    # a car coming up alongside: rear first (front clear before), then the front within SEQ_WINDOW
    if occ_r and not self.r_prev:
      if self.front_since > _frames(FRONT_CLEAR) and not occ_f:
        self.armed, self.window_left = True, _frames(SEQ_WINDOW)
    if self.armed:
      if occ_f and not self.f_prev:
        trigger, self.armed = True, False
      elif not occ_r:
        self.window_left -= 1
        if self.window_left <= 0:
          self.armed = False
    # or both sensors on together long enough
    self.both_frames = self.both_frames + 1 if (occ_f and occ_r) else 0
    if self.both_frames >= _frames(BOTH_TIME):
      trigger = True
    self.front_since = 0 if occ_f else self.front_since + 1
    self.f_prev, self.r_prev = occ_f, occ_r

    if trigger and (onset_ok or self.active or self.off_left > 0):
      self.active = True
    if self.active and not (occ_f or occ_r):
      self.active, self.off_left = False, _frames(OFF_TIME)
    self.on = self.active or self.off_left > 0
    if not self.active and self.off_left > 0:
      self.off_left -= 1
    return self.on


class FmParkBlindspot:
  def __init__(self, params=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.enabled = False
    self.frame = 0
    self.left, self.right = _Side(), _Side()
    self.read_params()

  def read_params(self) -> None:
    self.enabled = self.params.get_bool(PARAM)

  def update(self, fm, fresh: bool, v_ego: float, steering_angle_deg: float, in_drive: bool,
             edge_left_y: float, edge_right_y: float) -> tuple[bool, bool]:
    """(left, right): a vehicle alongside on that side, for withholding the start of a turn desire. fm: fmCarState
    (the side sensors); fresh: it is alive; edge_*_y: the model's road edges at the truck (roadEdges[i].y[0])."""
    self.frame += 1
    if self.frame % PARAMS_PERIOD_FRAMES == 0:
      self.read_params()
    if not (self.enabled and fresh and fm.parkFresh):
      self.left, self.right = _Side(), _Side()
      return False, False
    onset_ok = abs(steering_angle_deg) <= ONSET_MAX_STEER_DEG
    left = self.left.update(fm.parkFrontLeftSide, fm.parkRearLeftSide, edge_left_y, onset_ok)
    right = self.right.update(fm.parkFrontRightSide, fm.parkRearRightSide, edge_right_y, onset_ok)
    gate = in_drive and v_ego < MAX_SPEED
    return left and gate, right and gate
