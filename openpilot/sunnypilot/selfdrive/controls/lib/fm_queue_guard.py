"""
FM Pilot: Queue Guard.

Below 20 mph a blinker starts the turn at once (AP's Lane Turn Desire), so waiting in a line of cars to turn, every
creep forward steers toward the turn: in 000000af--3 (Nov 20, a left at a stop sign, the car ahead 2.4-5.4 m away) each
1-5 mph creep asked 0.015-0.048 1/m and wound the wheel to 79 deg, toward the median.

With the setting on, the turn waits while the truck is in a queue: it starts holding once the truck is stopped (under
0.3 m/s) during a turn with a lead within 8 m, and keeps holding while that lead stays within 10 m. While it holds, the
turn desire is withheld from everything (the model, Turn Assist, the "Turning" alert), so nothing steers toward the
turn. It lets go when the lead pulls more than 10 m ahead or is gone, the truck reaches 10 mph, or the truck has turned
10 degrees toward the turn (you are steering it yourself); the turn then comes back as a fresh turn (the model gets a
new desire pulse, Turn Assist starts a new turn). Replayed on 000000af--3 a 5 mph limit let go during a 5.5 mph creep
(+22.3 s) with the car 6 m ahead, which is when the wheel wound to 79 deg, so the limit is 10 mph.

It never starts once the truck has turned 10 degrees toward the turn since the turn desire began (a turn already
under way that stops behind a car keeps going), and it only uses the lead in the truck's path (radarState.leadOne).

While it holds, modeld logs fmModel.queueGuard (published before modelDataV2SP, so controlsd never sees the hidden
desire first), and Turn Assist (fm_turn_assist.py) takes the hold as a wait, never as the blinker cancelling mid-turn:
Finish Turn After Signal Cancels can't start a carry from it.

FM Pilot's own, ported unchanged from fm-dev-nav-settle ca08aac9 (5a112cd there).

Option "Let Go When the Car Ahead Pulls Away" (PARAM_PULL_AWAY, off by default, Dec 2026): pulling away from a queue
the hold used to last until the car ahead was 10 m away or the truck reached 10 mph, so a corner right after the stop
line turned late (Dec 2: 12:14:50, 12:44:58, 16:08:23, held 0.6-1.5 s into the pull-away). With it, the hold also ends
once the truck is rolling (PULL_AWAY_EGO) and the car ahead is doing at least PULL_AWAY_LEAD and pulling away from the
truck by PULL_AWAY_REL, all for PULL_AWAY_S. A creep that matches the car ahead's speed (000000af--3's 5.5 mph creep, the
reason for the 10 mph limit) never pulls away from it, so it still holds. Replayed on Dec 2: those three holds end
0.6-1.5 s sooner and no queue stopped again close ahead after the earlier release.
"""
import math

PARAM = "FM_TurnQueueGuard"
STOP_SPEED = 0.3  # m/s: it only starts holding with the truck stopped (controlsd's standstill line)
QUEUE_SPEED = 10 * 0.44704  # m/s (10 mph): never holds at or above this
LEAD_CLOSE = 8.0  # m: a lead this close while stopped is a car to wait for
LEAD_CLEAR = 10.0  # m: holding ends once the lead is farther than this, or gone
TURNED_LIMIT = math.radians(10.0)  # a turn already this far along is never held
PARAM_PULL_AWAY = "FM_TurnQueueGuardPullAway"
PULL_AWAY_LEAD = 2.0  # m/s (4.5 mph): the car ahead is really moving, not creeping
PULL_AWAY_REL = 0.5   # m/s: and faster than the truck, so the gap grows
PULL_AWAY_EGO = 0.5   # m/s: the truck is rolling too
PULL_AWAY_S = 0.5     # all of it this long
PARAMS_PERIOD_FRAMES = 50


class FmQueueGuard:
  def __init__(self, params=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.enabled = False
    self.frame = 0
    self.holding = False
    self.sign = 0  # the turn being watched: +1 right, -1 left
    self.turned = 0.0  # rad toward the turn since its desire began
    self.pull_away = False
    self.pull_away_s = 0.0  # how long the car ahead has been pulling away during a hold
    self.read_params()

  def read_params(self) -> None:
    self.enabled = self.params.get_bool(PARAM)
    self.pull_away = self.params.get_bool(PARAM_PULL_AWAY)

  def update(self, sign: int, v_ego: float, curvature: float, dt: float, lead_present: bool, lead_distance: float,
             lead_speed: float = math.nan) -> bool:
    """True while the turn must wait. sign: the turn desire this frame (+1 right, -1 left, 0 none); curvature: the
    truck's own (controlsState.curvature, positive to the right); lead_speed: the car ahead's speed (m/s), for the
    pull-away option."""
    self.frame += 1
    if self.frame % PARAMS_PERIOD_FRAMES == 0:
      self.read_params()
    if not self.enabled or sign == 0:
      self.holding, self.sign, self.turned = False, 0, 0.0
      return False
    if sign != self.sign:
      self.sign, self.turned, self.holding = sign, 0.0, False
    self.turned += sign * curvature * max(v_ego, 0.0) * dt
    lead_close = lead_present and math.isfinite(lead_distance)
    if v_ego >= QUEUE_SPEED or self.turned >= TURNED_LIMIT:
      self.holding = False
    elif not self.holding:
      self.holding = (v_ego < STOP_SPEED and lead_close and lead_distance < LEAD_CLOSE and self.turned < TURNED_LIMIT)
    else:
      self.holding = lead_close and lead_distance < LEAD_CLEAR and not self._pulled_away(v_ego, lead_speed, dt)
    if not self.holding:
      self.pull_away_s = 0.0
    return self.holding

  def _pulled_away(self, v_ego: float, lead_speed: float, dt: float) -> bool:
    """With the option on: the car ahead has been pulling away while the truck rolls, for PULL_AWAY_S."""
    if not self.pull_away:
      return False
    going = (math.isfinite(lead_speed) and lead_speed >= PULL_AWAY_LEAD and v_ego >= PULL_AWAY_EGO and
             lead_speed - v_ego >= PULL_AWAY_REL)
    self.pull_away_s = self.pull_away_s + dt if going else 0.0
    return self.pull_away_s >= PULL_AWAY_S - 1e-6
