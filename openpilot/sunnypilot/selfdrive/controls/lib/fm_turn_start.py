"""
FM Pilot: No Swing-Out at the Start of a Turn (FM_TurnNoSwingOut, off by default, Dec 9 2026).
FM original (Frankie Malekian), ported unchanged to AdventurePilot from FM Pilot c6f282951 (fm-evp-tt).

At the start of a slow blinker turn the model sometimes steers the other way first. Dec 9 00000156 --1 +43.0 s (Chronos
on angle, Queue Guard let a left turn go at 3 mph behind a car pulling away): within 0.1 s of the turn desire the request
went right, to 0.024-0.028 1/m (65 deg of wheel) for 1.4 s while the model's own plan still pointed straight; Frankie
steered left. Of 9 slow left-turn starts in the Dec 7-9 logs, 4 of the 6 begun rolling did it (00000147 --1, 00000148
--0, 00000149 --2, 00000156 --1; 17-67 deg); lefts begun stopped and all 7 rights did not.

With this on, from the start of a blinker turn (modelDataV2SP.laneTurnDirection; full under 15 mph, gone by 20) until
the truck has gone WINDOW_DIST or the wheel is TURNED_IN into the turn, the request AWAY from the turn is held to what
the approach itself was asking just before the turn began (the request low-passed over BASE_TAU while there was no turn
desire: a road bending the other way, a lane correction) plus MARGIN. Steering INTO the turn is never limited, so the
turn can't start later; once the wheel is turned in, the model's own corrections (widening a turn cut too tight,
straightening out) are untouched. If the request is already past the limit when it starts, the limit starts there and
eases down (no step); when the window ends it lifts over RELEASE_TIME. Only the requested curvature changes, after the
off-tracking gain and Keep Steering Straight, before controlsd's curvature limits; your hands hand steering over as
usual. Logged in carControlSP.fmTurnStartCut (1/m taken off, positive right).
"""
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL

PARAM = "FM_TurnNoSwingOut"
MARGIN = 0.003        # 1/m away from the turn always allowed (~8 deg of wheel at low speed): lane corrections
BASE_TAU = 0.3        # s: low-pass on the request before the turn, the approach's own steering
WINDOW_DIST = 80.0    # m travelled after the turn starts, at most (was 10 m: Dec 18 the guard ended ~12 m after a
                      # 14 mph turn desire, still before turn-in, and the wheel swung 35 deg out; the turn desire comes
                      # 20-55 m before the corner, so the window now ends at turn-in, TURNED_IN, in practice)
TURNED_IN = 30.0      # deg of wheel into the turn: the turn is under way, the guard is done for this turn
EASE_RATE = 0.04      # 1/m per s: the limit coming down from a request already past it at the start
RELEASE_TIME = 0.5    # s: the limit lifting to the request once the window ends
MIN_RELEASE_RATE = 0.02  # 1/m per s
FULL_SPEED = 15 * CV.MPH_TO_MS
MAX_SPEED = 20 * CV.MPH_TO_MS
PARAMS_PERIOD_FRAMES = 50


class FmTurnStart:
  def __init__(self, params=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.enabled = False
    self.frame = 0
    self.base = None       # the low-passed request while there is no turn desire (1/m, positive right)
    self._reset()
    self.read_params()

  def read_params(self) -> None:
    self.enabled = self.params.get_bool(PARAM)

  def _reset(self) -> None:
    self.side = 0          # the turn being guarded: +1 right, -1 left; 0 none
    self.limit = 0.0       # away from the turn: what the request may reach this frame
    self.floor = 0.0       # away: where the limit settles (the approach's own steering + MARGIN)
    self.dist = 0.0        # m travelled since the turn started
    self.done = False      # the window has ended for this turn (re-arms once the turn desire is gone)
    self.releasing = False
    self.release_rate = 0.0
    self.cut = 0.0         # logged: what was taken off the request this frame (1/m, positive right)

  def update(self, desired_curvature: float, turn_sign: int, v_ego: float, lat_active: bool, lane_changing: bool,
             steering_angle_deg: float, dt: float = DT_CTRL, blinker: int = 0, junction_near: bool = False) -> float:
    """desired_curvature: the request (1/m, positive right); turn_sign: +1 right, -1 left, 0 no turn desire
    (modelDataV2SP.laneTurnDirection); steering_angle_deg: the wheel (positive left); blinker: +1 right, -1 left, 0.
    The approach's own steering (base) is only learned with no blinker on: between the blinker and the turn desire the
    model can already start the swing (Dec 18, a left turn: 16 deg right while base followed it). junction_near: a
    junction turn is armed ahead (Junction Turn): base isn't learned either (Dec 18 0000019a --1: the swing began ~1 s
    before the blinker and base took 0.009 of it). A turn desire dropping while the blinker stays on to the same side
    (a Queue Guard hold, Forget a Cancelled Turn) keeps the guard on instead of lifting it (same turn: it swung 75 deg)."""
    if turn_sign == 0 and self.side != 0 and blinker == self.side and not self.done:
      turn_sign = self.side
    self.frame += 1
    if self.frame % PARAMS_PERIOD_FRAMES == 0:
      self.read_params()
    self.cut = 0.0
    if not self.enabled or not lat_active:
      self._reset()
      self.base = None
      return desired_curvature

    if turn_sign == 0 or lane_changing:
      if not lane_changing and blinker == 0 and not junction_near:
        self.base = desired_curvature if self.base is None else self.base + (desired_curvature - self.base) * min(dt / BASE_TAU, 1.0)
      if self.side == 0:
        self.done = False
        return desired_curvature
      self.done = True  # the turn desire went away: lift the limit, then re-arm
    elif self.side != turn_sign and not self.done:
      # a new turn (or the other way): start from the approach's own steering
      self._reset()
      self.side = turn_sign
      base_away = max(-self.side * (self.base or 0.0), 0.0)
      self.floor = base_away + MARGIN
      self.limit = max(self.floor, -self.side * desired_curvature)  # never a step at the start
    elif self.side == 0:
      return desired_curvature  # done for this turn; waiting for the desire to end

    away = -self.side * desired_curvature
    if not self.done:
      self.dist += max(v_ego, 0.0) * dt
      turned_in = self.side * -steering_angle_deg >= TURNED_IN  # angle positive left, side +1 right
      if self.dist >= WINDOW_DIST or turned_in:
        self.done = True
      else:
        self.limit = max(self.limit - EASE_RATE * dt, self.floor)
    if self.done:
      if not self.releasing:
        self.releasing = True
        self.release_rate = max((away - self.limit) / RELEASE_TIME, MIN_RELEASE_RATE)
      self.limit += self.release_rate * dt
      if self.limit >= away:
        side_sign = turn_sign
        self._reset()
        self.done = side_sign != 0  # stays done until the desire ends
        return desired_curvature

    if away <= self.limit:
      return desired_curvature
    amount = min(max((MAX_SPEED - v_ego) / (MAX_SPEED - FULL_SPEED), 0.0), 1.0)
    cut = (away - self.limit) * amount
    self.cut = -self.side * cut
    return desired_curvature + self.side * cut
