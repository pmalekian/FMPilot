"""
FM Pilot: Keep Steering Straight During a Hold (FM_TurnQueueStraight, off by default, Dec 4 2026).

Queue Guard withholds the turn desire while the truck waits behind a car, but the model may still steer toward the turn
without it: 0000013e --4 +3.5..+7.5 s (Dec 4 09:37, Chronos on angle), after Frankie cancelled the blinker in a queue,
the model kept asking a hard left (0.1-0.22 1/m) for 4 s at 1-2 mph. With this on, while Queue Guard holds a turn (and,
after a blinker cancel during a hold, while the truck is still in the queue: fmModel.queueStraight) the request toward
that side is capped at CAP (about 25 deg of wheel at low speed: lane corrections, not a turn). Steering away from it is
never limited. If the request is already past the cap when it starts, the cap starts from where the wheel is (the
truck's own curvature, or the request if that is less: at a crawl the model can ask far past full lock) and comes down
at EASE_RATE (no step); when the hold ends it lifts over RELEASE_TIME, so the turn starts smoothly. Only the requested
curvature changes, after Turn Assist and AP's off-tracking, before controlsd's curvature limits; your hands hand steering
over as usual.
Made to be switched on from Sunnylink if Catch Creeping Into a Queue alone doesn't stop the model turning in a queue;
to be removed if it does (see FM_PILOT_HANDOFF.md).

FM original (Frankie Malekian); ported unchanged to AdventurePilot from FM Pilot c6f282951 (fm-evp-tt).
Ported to EVPilot (fm-evp-dev, Dec 7 2026) from FM Pilot's fm-sync/angle-turn-fixes unchanged; on EVPilot the hold is applied
in desire_helper and the straight side reaches controlsd in modelDataV2SP.fmQueueStraight (FM used fmModel).
"""
from openpilot.common.realtime import DT_CTRL

PARAM = "FM_TurnQueueStraight"
CAP = 0.01            # 1/m toward the held turn (r 100 m; ~25 deg of wheel at low speed)
EASE_RATE = 0.08      # 1/m per s: the cap coming down from a request already past it (~200 deg/s of wheel at a crawl)
RELEASE_TIME = 0.5    # s: the cap lifting to the request once the hold ends
MIN_RELEASE_RATE = 0.02  # 1/m per s
PARAMS_PERIOD_FRAMES = 50


class FmQueueStraight:
  def __init__(self, params=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.enabled = False
    self.frame = 0
    self._reset()
    self.read_params()

  def read_params(self) -> None:
    self.enabled = self.params.get_bool(PARAM)

  def _reset(self) -> None:
    self.side = 0          # the side being capped (+1 right, -1 left), 0 none
    self.limit = 0.0       # toward: the cap this frame
    self.releasing = False
    self.release_rate = 0.0
    self.active = False    # logged: capping this frame
    self.cut = 0.0         # logged: toward, what the cap took off the request

  def update(self, desired_curvature: float, side: int, lat_active: bool, actual_curvature: float | None = None) -> float:
    """desired_curvature: the request (1/m, positive right); side: fmModel.queueStraight; actual_curvature: the truck's
    own (controlsd's self.curvature, from the wheel), where the cap starts when the request is past it."""
    self.frame += 1
    if self.frame % PARAMS_PERIOD_FRAMES == 0:
      self.read_params()
    self.active, self.cut = False, 0.0
    if not self.enabled or not lat_active or (side != 0 and self.side != 0 and side != self.side):
      self._reset()
      if not self.enabled or not lat_active:
        return desired_curvature

    if side != 0:
      toward = side * desired_curvature
      if self.side == 0:
        start = toward if actual_curvature is None else min(toward, max(side * actual_curvature, 0.0))
        self.side, self.limit = side, max(start, CAP)  # from where the wheel is (or the request): never a step
      else:
        self.limit = max(self.limit - EASE_RATE * DT_CTRL, CAP)
      self.releasing = False
    elif self.side != 0:
      toward = self.side * desired_curvature
      if not self.releasing:
        self.releasing = True
        self.release_rate = max((toward - self.limit) / RELEASE_TIME, MIN_RELEASE_RATE)
      self.limit += self.release_rate * DT_CTRL
      if self.limit >= toward:
        self._reset()
        return desired_curvature
    else:
      return desired_curvature

    if toward > self.limit:
      self.active = True
      self.cut = toward - self.limit
      return desired_curvature - self.side * self.cut
    self.active = side != 0
    return desired_curvature
