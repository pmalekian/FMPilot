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

FM Pilot's own, ported unchanged from fm-dev-nav-settle ca08aac9 (5a112cd there). FM original (Frankie Malekian);
ported unchanged to AdventurePilot from FM Pilot c6f282951 (fm-evp-tt).

Option "Let Go When the Car Ahead Pulls Away" (PARAM_PULL_AWAY, off by default, Dec 2026): pulling away from a queue
the hold used to last until the car ahead was 10 m away or the truck reached 10 mph, so a corner right after the stop
line turned late (Dec 2: 12:14:50, 12:44:58, 16:08:23, held 0.6-1.5 s into the pull-away). With it, the hold also ends
once the truck is rolling (PULL_AWAY_EGO) and the car ahead is doing at least PULL_AWAY_LEAD and pulling away from the
truck by PULL_AWAY_REL, all for PULL_AWAY_S. A creep that matches the car ahead's speed (000000af--3's 5.5 mph creep, the
reason for the 10 mph limit) never pulls away from it, so it still holds. Replayed on Dec 2: those three holds end
0.6-1.5 s sooner and no queue stopped again close ahead after the earlier release.

Ported to EVPilot (fm-evp-dev, Dec 7 2026) from FM Pilot's fm-sync/angle-turn-fixes unchanged; on EVPilot the hold is applied
in desire_helper and the straight side reaches controlsd in modelDataV2SP.fmQueueStraight (FM used fmModel).
"""
import math

from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.fm_queue_rivian import OFF, CONFIRMED, ERROR, OUT_OF_PATH, match_lead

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

# Option "Catch Creeping Into a Queue" (PARAM_CREEP, on by default, Dec 4 2026): the hold used to start only once the truck
# had stopped. 0000013e --4 +1..+8 s (Dec 4 09:37, Chronos on angle): creeping at 1-3 mph with the left blinker on behind a
# stopped car 6-8 m ahead, the model asked a hard left and the wheel went to 312 deg; the truck never stopped, so Queue Guard
# never held. With it, a hold also starts while the truck rolls under CREEP_SPEED, once a car in its path within
# CREEP_LEAD is stopped (under CREEP_LEAD_STOPPED) and the wheel is less than CREEP_WHEEL into the turn, all for
# CREEP_TIME; a hold started that way lasts until that car is CREEP_CLEAR away (the pull-away option and the 10 mph /
# 10 degree limits as before). The stopped-car and wheel conditions keep it out of turns already under way: a first version
# (any car under 1 m/s within 11 m) flickered on in 0000013e --1 +0..+7 s, a right turn with the wheel already 117-380 deg
# in and the car ahead moving 0.5-0.9 m/s. Replayed (Chronos on angle): 0000013e --4 holds from +0.1 s (4.3 mph, car
# 9.4 m ahead) until the blinker was cancelled at +3.5 s, covering the swing that started at +1.5 s; Dec 2 queues
# 00000118 (12:14) and 0000011d (16:08) start 3.4 s / 2.9 s sooner, rolling in at 5 mph, and with the pull-away option
# end at the same moment; 0000011a (12:44) unchanged; no hold in 0000013e's 8 turns or 00000139 --11..14, --25..26.
PARAM_CREEP = "FM_TurnQueueGuardCreep"
CREEP_SPEED = 6 * 0.44704  # m/s (6 mph)
CREEP_LEAD = 10.0          # m
CREEP_LEAD_STOPPED = 0.5   # m/s: the car ahead is stopped, not creeping
CREEP_WHEEL = 30.0         # deg toward the turn: the wheel isn't already turning in
CREEP_TIME = 0.3           # s
CREEP_CLEAR = 10.0 + 2.0   # m: holding ends once the car ahead is farther (2 m above where it starts)

# Option "Catch Rolling Up to a Queue" (PARAM_APPROACH, off by default, Dec 9 2026): 00000154 --11 +42.4 s (Dec 8 21:18,
# Chronos on angle, Follow the Plan on): rolling up at 9-15 mph with the left blinker on to a car stopped 19-25 m ahead,
# the turn desire was live and the wheel went to 102 deg toward that car at 9 mph; the creep hold (under 6 mph, car within
# 10 m) never applied. With it, a hold also starts while the truck rolls under APPROACH_SPEED once a car in its path within
# APPROACH_LEAD is stopped (under APPROACH_LEAD_STOPPED) and the wheel is less than CREEP_WHEEL into the turn, for
# APPROACH_TIME, with the truck rolling (over APPROACH_MIN_SPEED) and that car seen by both the radar and the model
# (radar track, model lead probability APPROACH_MODEL_PROB or more). The replay over the Nov-Dec drives held falsely without
# that: 00000155 --0 +36.6 s (the clean right turn bookmarked Dec 8) and 00000147 --1 +111.5 s saw a model-only car moving
# 0.7-2 m/s, and radar-only stationary objects (model probability 0) show up around the corner as the wheel turns.
# Such a hold ignores the 10 mph limit up to APPROACH_SPEED, rides out radar dropouts up to APPROACH_LOST,
# and ends once that car is APPROACH_CLEAR away (or pulls away, with that option); once the truck is creeping close
# behind it (the creep hold's own conditions) it carries on as a creep hold, with the 12 m clear and 10 mph limit.
PARAM_APPROACH = "FM_TurnQueueGuardApproach"
APPROACH_SPEED = 15 * 0.44704  # m/s (15 mph)
APPROACH_LEAD = 30.0           # m
APPROACH_LEAD_STOPPED = 0.5    # m/s (Dec 8: -0.3 to +0.4)
APPROACH_TIME = 0.5            # s
APPROACH_MIN_SPEED = 1.0       # m/s: stopped further back is not this option's case
APPROACH_MODEL_PROB = 0.3      # Dec 8: 0.42-0.91 on that car
APPROACH_CLEAR = 30.0 + 2.0    # m
APPROACH_LOST = 1.5            # s: the car ahead may drop out of the radar this long (it did for 1.0 s at --11 +42.3 s)

# Sub-option "Catch a Crawling Queue (Rivian's Camera)" (PARAM_RIVIAN, under Catch Rolling Up to a Queue, off by default,
# Dec 10 2026). The approach hold only takes a car under 0.5 m/s, so a queue that is still crawling (or a car slowing to a
# stop at the light) isn't caught until it stops: 00000149 --1 +49-52 s (Dec 7, Chronos, left blinker): rolling up at
# 3-7 m/s behind a car slowing 3.3 -> 0.3 m/s 14 -> 8 m ahead, the turn desire wound the wheel 33 deg left at +51.5 s and
# Frankie took over at +52.0 s; the 0.5 m/s rule would start at ~+52.0 s. A higher speed threshold alone would also take
# radar ghosts and the model's misplaced leads, so a crawling car needs a second sensor: Rivian's windshield camera
# (fmCarState.rivianObjects, fm_queue_rivian.match_lead) must show exactly one car at the radar lead's distance, speed and
# side, in the truck's path. With it on, a hold also starts, for a LEFT turn only, while the truck rolls inside the approach
# window (APPROACH_MIN_SPEED-APPROACH_SPEED, wheel under CREEP_WHEEL into the turn) once the lead the radar tracks and the
# model sees (the approach rule's own check) is within APPROACH_LEAD, between CRAWL_LEAD_MIN and CRAWL_LEAD_SPEED, and the
# camera has confirmed that same car (no jump in its distance) for APPROACH_TIME. Lefts only: every queue case so far is a
# left (000000af --3, 0000013e --4, 00000154 --11, 00000149 --1), and on a right it held a turn already under way behind
# a car making the same turn (0000015a --2 +23.5 s, wheel 4-27 deg right). Weak corroboration (no fresh list, no match,
# two candidates, the car not in the path) starts nothing, so today's rules decide. A crawl hold ends when:
# - the queue pulls away, for PULL_AWAY_S: the lead at CRAWL_RELEASE_SPEED, or today's pull-away (the lead at
#   PULL_AWAY_LEAD and PULL_AWAY_REL faster than the truck, the truck rolling), with or without that option. A creep that
#   keeps pace with the car ahead never pulls away from it (the reason today's rule has the relative part), so ordinary
#   stop-and-go stays held. That car is then not taken again until it slows under CRAWL_REARM_SPEED (a new desire pulse
#   at every surge would steer toward the turn each time);
# - the car moves aside: the camera puts it out of the path, or the radar lead jumps to another car (LEAD_JUMP from where
#   the held one should be). That opens CRAWL_REACQUIRE for the car behind it: one the camera confirms crawling keeps the
#   crawl hold, one today's rules would hold (e.g. a stopped car, which the camera drops) takes over at once, else it ends;
# - corroboration stays weak for CRAWL_UNCONFIRMED (the camera mostly drops stopped cars from its list);
# - the approach hold's own limits: the car APPROACH_CLEAR away or out of the radar APPROACH_LOST, the truck at
#   APPROACH_SPEED or turned TURNED_LIMIT.
# Whenever a crawl hold ends (except at those limits), today's rules (stopped, creep, approach) are checked in the same
# frame with their waits served, and one that would hold takes over, so the hold has no gap: modeld pulses the turn desire
# on each new start, and a one-frame gap delivered the turn (review sim: crawl -> stopped behind a car inching at 0.8 m/s).
# The approach rule takes over without its APPROACH_MIN_SPEED: the truck is already held, not stopped further back (with
# the key off it would have started while the truck still rolled, and the crawl hold kept its timer at zero).
PARAM_RIVIAN = "FM_TurnQueueGuardRivian"
CRAWL_LEAD_SPEED = 3.0         # m/s: slower than this is a crawl (00000149 --1: 3.3 -> 0.3 m/s slowing into the queue)
CRAWL_LEAD_MIN = -0.5          # m/s: and not a car coming toward the truck (crossing or oncoming)
CRAWL_RELEASE_SPEED = 4.0      # m/s: the queue is moving again
CRAWL_REARM_SPEED = 1.0        # m/s: after it pulled away, the same car is taken again only once this slow
CRAWL_REACQUIRE = 1.0          # s
CRAWL_UNCONFIRMED = 1.0        # s
LEAD_JUMP = 3.0                # m: the radar lead is this far from where the held car should be: another car

# Keep Steering Straight During a Hold (controlsd, fm_queue_straight.py) caps steering toward this side. It is the held turn
# while Queue Guard holds; if the blinker is cancelled during a hold, it stays on that side while the truck is still in
# the queue (under CREEP_SPEED, the car ahead within CREEP_CLEAR and not pulling away): 0000013e --4 +3.5..+7.5 s, after
# Frankie cancelled the blinker the model kept asking a hard left (0.1-0.22 1/m) for 4 s at 1-2 mph. A crawl hold sets it
# only under CREEP_SPEED: above that the truck is following a moving car, which may be turning itself.

# today's rules a crawl hold hands over to (_today_rule)
TODAY_NONE, TODAY_STOP, TODAY_CREEP, TODAY_APPROACH = range(4)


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
    self.creep = False
    self.creep_s = 0.0  # how long the creep conditions have held
    self.creep_hold = False  # the current hold was started by Catch Creeping Into a Queue
    self.approach = False
    self.approach_s = 0.0  # how long the approach conditions have held
    self.approach_hold = False  # the current hold was started by Catch Rolling Up to a Queue
    self.lost_s = 0.0  # during an approach hold: how long the car ahead has been out of the radar
    self.rivian = False  # Catch a Crawling Queue (Rivian's camera)
    self.crawl_s = 0.0  # how long the crawl conditions have held, camera-confirmed, on the same car
    self.crawl_hold = False  # the current hold was started by Catch a Crawling Queue
    self.crawl_pred_d = math.nan  # where the car the crawl watches/holds for should be now, m
    self.crawl_unconfirmed_s = 0.0  # during a crawl hold: how long the camera hasn't confirmed it
    self.crawl_reacquire_s = -1.0  # during a crawl hold: time since the car moved aside / the radar jumped (-1: none)
    self.crawl_pull_s = 0.0  # during a crawl hold: how long the queue has been pulling away
    self.crawl_blocked = False  # the car the crawl watches pulled away from a crawl hold: not taken until it slows again
    self.rivian_match = OFF  # fm_queue_rivian status for the radar lead this frame (logged)
    self.rivian_obj = None  # the matched camera record (logged)
    self.rivian_failed = False  # matching raised once (logged once)
    self.rule = 0  # what holds: 0 none, 1 stopped, 2 creep, 3 approach, 4 crawl (logged)
    self.straight_sign = 0  # Keep Steering Straight During a Hold: the side to cap, 0 none
    self.straight_pull_s = 0.0  # how long the car ahead has been pulling away after a cancelled hold
    self.read_params()

  def read_params(self) -> None:
    self.enabled = self.params.get_bool(PARAM)
    self.pull_away = self.params.get_bool(PARAM_PULL_AWAY)
    self.creep = self.params.get_bool(PARAM_CREEP)
    self.approach = self.params.get_bool(PARAM_APPROACH)
    self.rivian = self.params.get_bool(PARAM_RIVIAN)

  def update(self, sign: int, v_ego: float, curvature: float, dt: float, lead_present: bool, lead_distance: float,
             lead_speed: float = math.nan, steering_angle_deg: float = 0.0, lead_confirmed: bool = False,
             lead_y: float = 0.0, rivian_objects=None) -> bool:
    """True while the turn must wait. sign: the turn desire this frame (+1 right, -1 left, 0 none); curvature: the
    truck's own (controlsState.curvature, positive to the right); lead_speed: the car ahead's speed (m/s), for the
    pull-away option; steering_angle_deg: the wheel (positive left), for Catch Creeping Into a Queue; lead_confirmed: that
    car is a radar track the model also sees, for Catch Rolling Up to a Queue; lead_y: its side (radarState yRel, m
    positive left) and rivian_objects: Rivian's camera objects (fmCarState.rivianObjects, None when not fresh), for
    Catch a Crawling Queue."""
    self.frame += 1
    if self.frame % PARAMS_PERIOD_FRAMES == 0:
      self.read_params()
    held_sign = self.sign if self.holding else 0
    self.rivian_match, self.rivian_obj = OFF, None
    if self.enabled and self.approach and self.rivian and sign == -1 and lead_present:
      try:
        self.rivian_match, self.rivian_obj = match_lead(rivian_objects, lead_distance, lead_y, lead_speed, curvature)
      except Exception:
        # never take modeld down over the camera: no confirmation, so today's rules decide
        self.rivian_match, self.rivian_obj = ERROR, None
        if not self.rivian_failed:
          self.rivian_failed = True
          cloudlog.exception("FM Pilot Queue Guard: matching Rivian's camera objects failed (logged once)")
    holding = self._update(sign, v_ego, curvature, dt, lead_present, lead_distance, lead_speed, steering_angle_deg,
                           lead_confirmed)
    self.rule = 0 if not holding else 4 if self.crawl_hold else 3 if self.approach_hold else 2 if self.creep_hold else 1
    if holding:
      self.straight_sign = self.sign if not self.crawl_hold or v_ego < CREEP_SPEED else 0
    elif sign == 0 and (held_sign != 0 or self.straight_sign != 0) and self.enabled:
      # the blinker was cancelled during a hold: stay on that side while still in the queue
      side = held_sign or self.straight_sign
      going = (self.pull_away and math.isfinite(lead_speed) and lead_speed >= PULL_AWAY_LEAD and v_ego >= PULL_AWAY_EGO
               and lead_speed - v_ego >= PULL_AWAY_REL)
      self.straight_pull_s = self.straight_pull_s + dt if going else 0.0
      in_queue = (v_ego < CREEP_SPEED and lead_present and math.isfinite(lead_distance) and lead_distance < CREEP_CLEAR
                  and self.straight_pull_s < PULL_AWAY_S - 1e-6)
      self.straight_sign = side if in_queue else 0
    else:
      self.straight_sign = 0
    if self.straight_sign == 0 or holding:
      self.straight_pull_s = 0.0
    return holding

  def _creeping(self, sign: int, v_ego: float, lead_close: bool, lead_distance: float, lead_speed: float,
                steering_angle_deg: float) -> bool:
    """Catch Creeping Into a Queue's conditions this frame."""
    return (self.creep and v_ego < CREEP_SPEED and lead_close and lead_distance < CREEP_LEAD
            and math.isfinite(lead_speed) and lead_speed < CREEP_LEAD_STOPPED
            and -sign * steering_angle_deg < CREEP_WHEEL)  # wheel toward the turn (angle is positive left)

  def _approaching(self, sign: int, v_ego: float, lead_close: bool, lead_distance: float, lead_speed: float,
                   steering_angle_deg: float, lead_confirmed: bool, min_speed: float = APPROACH_MIN_SPEED) -> bool:
    """Catch Rolling Up to a Queue's conditions this frame."""
    return (self.approach and min_speed < v_ego < APPROACH_SPEED and lead_close and lead_confirmed
            and lead_distance < APPROACH_LEAD
            and math.isfinite(lead_speed) and lead_speed < APPROACH_LEAD_STOPPED
            and -sign * steering_angle_deg < CREEP_WHEEL)

  def _today_rule(self, sign: int, v_ego: float, lead_close: bool, lead_distance: float, lead_speed: float,
                  steering_angle_deg: float, lead_confirmed: bool) -> int:
    """Which of today's rules would take over a crawl hold this frame, its wait served (TODAY_*), in their order."""
    if v_ego < STOP_SPEED and lead_close and lead_distance < LEAD_CLOSE:
      return TODAY_STOP
    if self._creeping(sign, v_ego, lead_close, lead_distance, lead_speed, steering_angle_deg):
      return TODAY_CREEP
    if self._approaching(sign, v_ego, lead_close, lead_distance, lead_speed, steering_angle_deg, lead_confirmed, -math.inf):
      return TODAY_APPROACH
    return TODAY_NONE

  def _update(self, sign: int, v_ego: float, curvature: float, dt: float, lead_present: bool, lead_distance: float,
              lead_speed: float, steering_angle_deg: float, lead_confirmed: bool = False) -> bool:
    if not self.enabled or sign == 0:
      self.holding, self.sign, self.turned = False, 0, 0.0
      self.creep_s, self.creep_hold, self.pull_away_s = 0.0, False, 0.0
      self.approach_s, self.approach_hold, self.lost_s = 0.0, False, 0.0
      self._crawl_reset()
      return False
    if sign != self.sign:
      self.sign, self.turned, self.holding = sign, 0.0, False
      self._crawl_reset()
    self.turned += sign * curvature * max(v_ego, 0.0) * dt
    lead_close = lead_present and math.isfinite(lead_distance)
    speed_limit = APPROACH_SPEED if (self.approach_hold or self.crawl_hold or (self.approach and not self.holding)) else QUEUE_SPEED
    if v_ego >= speed_limit or self.turned >= TURNED_LIMIT:
      self.holding = False
      self.creep_s = self.approach_s = 0.0
      self.crawl_s = 0.0
    elif not self.holding:
      self.holding = (v_ego < STOP_SPEED and lead_close and lead_distance < LEAD_CLOSE and self.turned < TURNED_LIMIT)
      creeping = self._creeping(sign, v_ego, lead_close, lead_distance, lead_speed, steering_angle_deg)
      self.creep_s = self.creep_s + dt if creeping else 0.0
      self.creep_hold = not self.holding and self.creep_s >= CREEP_TIME - 1e-6
      approaching = self._approaching(sign, v_ego, lead_close, lead_distance, lead_speed, steering_angle_deg, lead_confirmed)
      self.approach_s = self.approach_s + dt if approaching else 0.0
      self.approach_hold = not self.holding and not self.creep_hold and self.approach_s >= APPROACH_TIME - 1e-6
      self.crawl_hold = (not self.holding and not self.creep_hold and not self.approach_hold
                         and self._crawl_start(v_ego, dt, lead_close, lead_distance, lead_speed, steering_angle_deg, lead_confirmed))
      self.holding = self.holding or self.creep_hold or self.approach_hold or self.crawl_hold
      self.lost_s = 0.0
    elif self.crawl_hold:
      self.holding = self._crawl_keep(sign, v_ego, dt, lead_close, lead_distance, lead_speed, steering_angle_deg,
                                      lead_confirmed)
      if not self.holding:
        # today's rules take over in this same frame if they would hold, their waits served: no gap, no new desire pulse
        today = self._today_rule(sign, v_ego, lead_close, lead_distance, lead_speed, steering_angle_deg, lead_confirmed)
        self.crawl_hold = False
        self.creep_hold, self.approach_hold = today == TODAY_CREEP, today == TODAY_APPROACH
        self.holding = today != TODAY_NONE
        self.lost_s = 0.0
    else:
      if self.approach_hold and lead_close and v_ego < CREEP_SPEED and lead_distance < CREEP_LEAD:
        self.approach_hold, self.creep_hold = False, True  # in the queue now: the creep hold's rules from here
      if self.approach_hold:
        self.lost_s = 0.0 if lead_close else self.lost_s + dt
        self.holding = (self.lost_s < APPROACH_LOST - 1e-6 and (not lead_close or lead_distance < APPROACH_CLEAR)
                        and not self._pulled_away(v_ego, lead_speed, dt))
      else:
        clear = CREEP_CLEAR if self.creep_hold else LEAD_CLEAR
        self.holding = lead_close and lead_distance < clear and not self._pulled_away(v_ego, lead_speed, dt)
    if not self.holding:
      self.pull_away_s = self.lost_s = 0.0
      self.creep_hold = self.approach_hold = False
      self.crawl_hold = False
    else:
      self.creep_s = self.approach_s = 0.0
      self.crawl_s = 0.0
    if not self.crawl_hold:
      if self.holding:
        self.crawl_pred_d = math.nan
      self.crawl_unconfirmed_s = self.crawl_pull_s = 0.0
      self.crawl_reacquire_s = -1.0
    return self.holding

  def _crawl_reset(self) -> None:
    self.crawl_s, self.crawl_hold, self.crawl_pred_d, self.crawl_blocked = 0.0, False, math.nan, False
    self.crawl_unconfirmed_s = self.crawl_pull_s = 0.0
    self.crawl_reacquire_s = -1.0

  def _crawl_same_car(self, v_ego: float, dt: float, lead_distance: float, lead_speed: float) -> bool:
    """Whether the radar lead is still the car the crawl rule watches (no jump from where it should be), and tracks it."""
    pred = self.crawl_pred_d
    same = not math.isfinite(pred) or abs(lead_distance - pred) < LEAD_JUMP
    self.crawl_pred_d = lead_distance + (lead_speed - v_ego) * dt if math.isfinite(lead_speed) else lead_distance
    return same

  @staticmethod
  def _crawl_speed(lead_speed: float) -> bool:
    return math.isfinite(lead_speed) and CRAWL_LEAD_MIN < lead_speed < CRAWL_LEAD_SPEED

  def _crawl_start(self, v_ego: float, dt: float, lead_close: bool, lead_distance: float, lead_speed: float,
                   steering_angle_deg: float, lead_confirmed: bool) -> bool:
    """Catch a Crawling Queue (lefts only): a camera-confirmed car in the path, slower than CRAWL_LEAD_SPEED, for
    APPROACH_TIME, unless that car just pulled away from a crawl hold and hasn't slowed under CRAWL_REARM_SPEED since."""
    if not (self.approach and self.rivian) or self.sign != -1:
      self.crawl_s, self.crawl_pred_d, self.crawl_blocked = 0.0, math.nan, False
      return False
    if lead_close:
      if not self._crawl_same_car(v_ego, dt, lead_distance, lead_speed):
        self.crawl_s, self.crawl_blocked = 0.0, False  # another car: start over on it
    else:
      self.crawl_pred_d = math.nan
    if self.crawl_blocked and lead_close and math.isfinite(lead_speed) and lead_speed < CRAWL_REARM_SPEED:
      self.crawl_blocked = False
    crawling = (APPROACH_MIN_SPEED < v_ego < APPROACH_SPEED and lead_close and lead_confirmed
                and lead_distance < APPROACH_LEAD and self._crawl_speed(lead_speed)
                and -self.sign * steering_angle_deg < CREEP_WHEEL and self.rivian_match == CONFIRMED and not self.crawl_blocked)
    self.crawl_s = self.crawl_s + dt if crawling else 0.0
    return self.crawl_s >= APPROACH_TIME - 1e-6

  def _crawl_keep(self, sign: int, v_ego: float, dt: float, lead_close: bool, lead_distance: float, lead_speed: float,
                  steering_angle_deg: float, lead_confirmed: bool) -> bool:
    """Whether a crawl hold goes on (see Catch a Crawling Queue above); when not, today's rules may take it over."""
    if not lead_close:
      self.lost_s += dt
      self.crawl_pred_d = math.nan
      return self.lost_s < APPROACH_LOST - 1e-6
    self.lost_s = 0.0
    if lead_distance >= APPROACH_CLEAR:
      return False
    jumped = not self._crawl_same_car(v_ego, dt, lead_distance, lead_speed)
    going = math.isfinite(lead_speed) and (lead_speed >= CRAWL_RELEASE_SPEED or (
      lead_speed >= PULL_AWAY_LEAD and v_ego >= PULL_AWAY_EGO and lead_speed - v_ego >= PULL_AWAY_REL))
    self.crawl_pull_s = self.crawl_pull_s + dt if going and not jumped else 0.0
    if self.crawl_pull_s >= PULL_AWAY_S - 1e-6:
      self.crawl_blocked = True
      return False
    crawling = lead_confirmed and self._crawl_speed(lead_speed) and self.rivian_match == CONFIRMED
    self.crawl_unconfirmed_s = 0.0 if crawling else self.crawl_unconfirmed_s + dt
    if (jumped or self.rivian_match == OUT_OF_PATH) and self.crawl_reacquire_s < 0.0:
      self.crawl_reacquire_s = 0.0  # the car moved aside or the radar went to another: a window for the car behind
    if self.crawl_reacquire_s >= 0.0:
      if crawling:
        self.crawl_reacquire_s = -1.0  # a crawling car in the path again: the hold goes on for it
      else:
        self.crawl_reacquire_s += dt
        if (self.crawl_reacquire_s >= CRAWL_REACQUIRE - 1e-6 or
            self._today_rule(sign, v_ego, lead_close, lead_distance, lead_speed, steering_angle_deg, lead_confirmed) != TODAY_NONE):
          return False
    return self.crawl_unconfirmed_s < CRAWL_UNCONFIRMED - 1e-6

  def _pulled_away(self, v_ego: float, lead_speed: float, dt: float) -> bool:
    """With the option on: the car ahead has been pulling away while the truck rolls, for PULL_AWAY_S."""
    if not self.pull_away:
      return False
    going = (math.isfinite(lead_speed) and lead_speed >= PULL_AWAY_LEAD and v_ego >= PULL_AWAY_EGO and
             lead_speed - v_ego >= PULL_AWAY_REL)
    self.pull_away_s = self.pull_away_s + dt if going else 0.0
    return self.pull_away_s >= PULL_AWAY_S - 1e-6
