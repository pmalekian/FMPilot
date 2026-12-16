import math

from openpilot.cereal import log, custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeController, AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LaneTurnController
from openpilot.sunnypilot.selfdrive.controls.lib.fm_queue_guard import FmQueueGuard, APPROACH_MODEL_PROB
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn_plan import DesireGate, TURN as FM_PLAN_TURN
from openpilot.sunnypilot.selfdrive.controls.lib.fm_park_blindspot import FmParkBlindspot

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = custom.ModelDataV2SP.TurnDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5

# EVPilot (evpilotgo/openpilot bff1afbd9, MIT): the model only sees a turn desire on its rising edge, and forgets it
# ~6.5 s later, so a turn signalled early (approaching, waiting at a light, lining up) is dropped
# before the truck gets there. Re-send it until the truck has actually turned: wheel
# near centre, and the heading hasn't changed TURN_STARTED_HEADING toward the signal
# yet. A pulse once the truck has turned reads as a request for another turn.
# Lining up before a turn moves the wheel 75-80 deg but the heading only ~5-15 deg.
# Early in a turn the heading lags the wheel (the pulses that caused phantom turns on
# route 0000009c fired at 14-29 deg heading but 166-237 deg wheel), so the wheel limit
# is what keeps pulses out of a turn; the heading latch covers the wheel coming back
# to centre after the turn with the blinker still on.
# FM Pilot: the started latch (turn_started / turn_heading) is computed whatever the repeat picker says, Off included:
# FM's other turn features (Forget a Cancelled Turn, Turn Plan) read it.
TURN_REPULSE_MAX_ANGLE = 30.                    # deg
TURN_REPULSE_INTERVAL = 60                      # model frames (3 s), keeps the pulse well under the ~6.5 s forget time
TURN_STARTED_HEADING = math.radians(30.)        # rad, latched until the turn desire ends
TURN_STARTED_ANGLE = 150.                       # deg, a wheel this far is a real turn (lining up reaches ~80), also latched
TURN_HEADING_STEER_RATIO = 15.2                 # kinematic heading estimate (R1), a rough latch only
TURN_HEADING_WHEELBASE = 3.45                   # m; FM Pilot: defaults only, the car's own CarParams values are used
# After a completed turn (started latch tripped, then the blinker went off), a blinker
# that comes back on within TURN_COOLDOWN gets no turn desire for that whole blinker
# episode: route 2e5e/00000057 488.5 s, blinker back on 1.5 s after a right turn sent
# the truck toward the next side street. Lane changes are unaffected.
TURN_COOLDOWN = 5.                              # s
# FM Pilot Repeat the Turn Desire (FM_TurnDesireRepeat, a picker, Off by default; FM c6f282951):
#   0 Off: a held turn desire is one pulse at the start (modeld only feeds the model a desire on the frame it turns on).
#     AdventurePilot had option 1 always on; Off is the owner's chosen default here.
#   1 sunnypilot: sunnypilot #2097 (Discountchubbs, Nov 28 2026, MIT), the turn_frames / turn_repulse lines below, kept
#     exactly as upstream: the desire drops to none for one frame every turn_repulse model frames (98 = ~4.9 s; modeld_v2
#     sets it from the model's desire history), so the model gets the pulse again during a long turn. With any other
#     choice, update() holds turn_frames at 0 so that drop never comes.
#   2 EVPilot: EVPilot's repeat-until-turned + cooldown (above).
#   3 FM Pilot (Dec 14): EVPilot's, but no repeats while the truck is stopped, and one right away when it starts moving.
# A stored "1" from the old on/off toggle still means sunnypilot's. Only one runs. Only the model's input changes:
# laneTurnDirection (the alerts, FM's turn features) does not.
FM_TURN_REPEAT_PARAM = "FM_TurnDesireRepeat"
FM_TURN_REPEAT_OFF, FM_TURN_REPEAT_SP, FM_TURN_REPEAT_EVP, FM_TURN_REPEAT_FM = 0, 1, 2, 3
FM_PARAMS_PERIOD_FRAMES = 50
# FM Pilot's repeat (3): Frankie, Dec 14: waiting at a light with the blinker on, EVPilot's repeats every 3 s made Chronos
# too eager and the turn too tight; without repeats a long blinker is forgotten. Stopped (below FM_REPEAT_STOP_V) no
# repeat is sent; once moving again (above FM_REPEAT_MOVE_V, the gap stops a creep from flickering) one is sent right
# away, unless one went out under FM_REPEAT_MOVE_MIN_GAP ago (a creeping queue doesn't get a pulse per inch), then
# EVPilot's every 3 s until the truck has turned. The first turn desire when the blinker comes on is unchanged.
FM_REPEAT_STOP_V = 0.25          # m/s: stopped
FM_REPEAT_MOVE_V = 0.6           # m/s (~1.3 mph): moving again
FM_REPEAT_MOVE_MIN_GAP = 30      # model frames (1.5 s) since the last pulse before a move-off pulse
# FM Pilot Forget a Cancelled Turn (FM_TurnDesireClear, off by default; modeld_v2/fm_turn_clear.py acts on it): the model
# keeps a turn desire pulse in its desire history for ~6.6 s, so a blinker cancelled right after the turn desire came on
# still turns the truck (route 00000163 --10 +38.5 s, Dec 12: under 20 mph with the left blinker on, cancelled a moment
# later to go straight; the model asked for more and more left curvature for 6 s). turn_cancelled is set for the one
# frame the turn request ends (or changes side) before the turn started: the started latch above (heading 30 deg or
# wheel 150 deg, any frame of the request), or the wheel more than TURN_REPULSE_MAX_ANGLE toward the signalled side
# when it ends. A blinker that ends mid-turn never sets it. It works with every Repeat the Turn Desire choice, Off
# included: the latch runs whatever the picker says, and the repeats' one-frame gaps are desire only.
# FM Pilot Turn Plan (FM_TurnPlanDesire, off by default; fm_turn_plan.py, fm_turnd; FM f9a8e9264d + follow-ups): above the
# turn-desire speed a blinker the plan calls a turn (route or OSM) blocks the lane change and sends the turn desire once
# the turn is close. It reads turn_started (the latch above, computed for every Repeat the Turn Desire choice, Off
# included), so it works with any repeat choice.
FM_TURN_PLAN_DESIRE_PARAM = "FM_TurnPlanDesire"
FM_TURN_PLAN_MAX_AGE = 1.0  # s, an older fmTurnPlan is ignored (a turn desire already on stays on)

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}

class DesireHelper:
  def __init__(self, wheelbase: float | None = None, steer_ratio: float | None = None):
    # FM Pilot (a4b1f04384): the heading estimate uses the identified car's wheelbase and steer ratio (CarParams: R1S
    # 3.08 m, R1T 3.45 m), not EVPilot's fixed R1T values, which made an R1S's "turn started" latch trip ~11 % late
    self.turn_heading_wheelbase = wheelbase if wheelbase is not None and wheelbase > 1.0 else TURN_HEADING_WHEELBASE
    self.turn_heading_steer_ratio = steer_ratio if steer_ratio is not None and steer_ratio > 1.0 else TURN_HEADING_STEER_RATIO
    # FM Pilot state (kept apart from upstream's lines so syncs merge cleanly)
    self.fm_queue_guard = FmQueueGuard()  # FM Pilot: a turn waits while stopped close behind a car
    self.fm_park_bs = FmParkBlindspot()  # FM Pilot Low-Speed Blind Spot (side ultrasonics)
    self.fm_park_bs_left = self.fm_park_bs_right = False
    self.fm_queue_hold = False
    self.fm_queue_straight = 0
    self.fm_turn_repeat = False   # Repeat the Turn Desire = sunnypilot
    self.evp_turn_repeat = False  # = EVPilot or FM Pilot
    self.fm_stop_repeat = False   # = FM Pilot: EVPilot's, minus repeats while stopped
    self.fm_repeat_stopped = False
    # FM Pilot Forget a Cancelled Turn (above): set every frame, whatever the toggle; modeld acts on it only with it on
    self.turn_cancelled = False
    self.fm_turn_request = TurnDirection.none  # the turn request before Queue Guard's hold, last frame
    self.fm_request_turned = False  # the started latch tripped during this turn request
    self.fm_turn_plan_desire = False  # FM Pilot Turn Plan (FM_TurnPlanDesire)
    self.fm_turn_plan_gate = DesireGate()
    self.fm_plan_turn = False   # Turn Plan: this blinker is a turn the plan has started the turn desire for
    self.fm_plan_block = False  # Turn Plan: this blinker is a planned turn, so no lane change
    self.fm_params = None
    self.fm_params_frame = 0
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.prev_steering_pressed = False
    self.steering_pressed = False
    self.desire = log.Desire.none
    self.alc = AutoLaneChangeController(self)
    self.lane_turn_controller = LaneTurnController(self)
    self.lane_turn_direction = TurnDirection.none
    self.turn_frames = 0
    self.turn_repulse = 98  # set by modeld from the desire history length
    self.turn_started = False
    self.turn_heading = 0.0  # rad turned toward the signalled side since the turn desire came on
    self.turn_cooldown = 0.0  # s left in which a new blinker gets no turn desire
    self.turn_suppressed = False  # this blinker episode came on during the cooldown
    self.prev_turn_signalled = False

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def update(self, carstate, lateral_active, lane_change_prob, left_edge_detected=False, right_edge_detected=False,
             lead=None, curvature=0.0, fm_car_state=None, fm_fresh=False, fm_turn_plan=None, fm_turn_plan_age=math.inf,
             road_edges=(math.nan, math.nan)):
    """lead: radarState.leadOne (or None); curvature: controlsState.curvature, both for FM Pilot's Queue Guard.
    fm_car_state / fm_fresh: fmCarState and whether it is alive, for Queue Guard's Catch a Crawling Queue and FM Pilot's
    Low-Speed Blind Spot; road_edges: the model's road edges at the truck (roadEdges[0].y[0], roadEdges[1].y[0]), for
    the Low-Speed Blind Spot.
    fm_turn_plan / fm_turn_plan_age: fmTurnPlan and its age in s (None when fm_turnd isn't running), for FM Pilot Turn Plan."""
    self.alc.update_params()
    self.lane_turn_controller.update_params()
    self.fm_read_params()
    if not self.fm_turn_repeat and not self.evp_turn_repeat:
      self.turn_frames = 0  # FM Pilot: Repeat the Turn Desire Off, sunnypilot's turn desire drop never comes
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    # FM Pilot Low-Speed Blind Spot (FM_ParkBlindspot, off by default): under 20 mph the side ultrasonics count as a
    # blind spot for the START of a turn desire; a turn desire already on that side is never cancelled by them
    if fm_car_state is not None:
      self.fm_park_bs_left, self.fm_park_bs_right = self.fm_park_bs.update(
        fm_car_state, fm_fresh, v_ego, float(carstate.steeringAngleDeg), str(carstate.gearShifter) == 'drive',
        float(road_edges[0]), float(road_edges[1]))
    # the controller's own turn, not lane_turn_direction: Queue Guard blanks that during a hold, and a held turn is still
    # a turn already under way
    prev_turn = self.lane_turn_controller.get_turn_direction()
    bs_left = carstate.leftBlindspot or (self.fm_park_bs_left and prev_turn != TurnDirection.turnLeft)
    bs_right = carstate.rightBlindspot or (self.fm_park_bs_right and prev_turn != TurnDirection.turnRight)

    # Lane turn controller update
    self.lane_turn_controller.update_lane_turn(blindspot_left=bs_left, blindspot_right=bs_right,
                                               left_blinker=carstate.leftBlinker, right_blinker=carstate.rightBlinker, v_ego=v_ego)
    self.lane_turn_direction = self.lane_turn_controller.get_turn_direction()
    # FM Pilot Turn Plan (FM_TurnPlanDesire, off by default): above the turn-desire speed, a blinker the plan calls a
    # turn (route or OSM) is a turn, not a lane change: no lane change, and the turn desire once the turn is close
    self.fm_plan_turn, self.fm_plan_block = self.fm_turn_plan_update(carstate, lateral_active, fm_turn_plan, fm_turn_plan_age,
                                                                     carstate.leftBlindspot, carstate.rightBlindspot)
    if self.fm_plan_turn and self.lane_turn_direction == TurnDirection.none:
      self.lane_turn_direction = TurnDirection.turnLeft if carstate.leftBlinker else TurnDirection.turnRight
    # EVPilot's cooldown, only with its repeat (Repeat the Turn Desire = EVPilot or FM Pilot)
    self.turn_cooldown = max(0., self.turn_cooldown - DT_MDL) if self.evp_turn_repeat else 0.
    turn_signalled = self.lane_turn_direction != TurnDirection.none
    if not turn_signalled:
      self.turn_suppressed = False
    elif not self.prev_turn_signalled and self.turn_cooldown > 0.:
      self.turn_suppressed = True
    self.prev_turn_signalled = turn_signalled
    if self.turn_suppressed:
      self.lane_turn_direction = TurnDirection.none
    # FM Pilot Forget a Cancelled Turn: the turn request as it stands here (blinker under the turn-desire speed, Turn Plan,
    # cooldown); not Queue Guard's hold below (the turn comes back), nor the repeats' one-frame gaps (desire only)
    fm_turn_request = self.lane_turn_direction

    # FM Pilot Queue Guard (FM_TurnQueueGuard, off by default): while the truck waits behind a car, the turn desire is
    # withheld from everything (the model, the "Turning" alert) until that car pulls away; then it comes back as a fresh turn.
    turn_sign = 1 if self.lane_turn_direction == TurnDirection.turnRight else (-1 if self.lane_turn_direction == TurnDirection.turnLeft else 0)
    lead_present = bool(lead is not None and lead.present)
    # Catch a Crawling Queue: Rivian's camera objects confirm the radar's lead (None when not fresh: the guard falls back)
    try:
      rivian_objects = (fm_car_state.rivianObjects if fm_car_state is not None and fm_fresh
                        and getattr(fm_car_state, 'rivianObjectsFresh', False) else None)
    except Exception:
      rivian_objects = None
    self.fm_queue_hold = self.fm_queue_guard.update(turn_sign, v_ego, float(curvature), DT_MDL, lead_present,
                                                    float(lead.dRel) if lead_present else float('inf'),
                                                    float(getattr(lead, 'vLead', float('nan'))) if lead_present else float('nan'),
                                                    float(getattr(carstate, 'steeringAngleDeg', 0.0)),
                                                    lead_present and bool(getattr(lead, 'radar', False))
                                                    and float(getattr(lead, 'modelProb', 0.0)) >= APPROACH_MODEL_PROB,
                                                    float(getattr(lead, 'yRel', 0.0)) if lead_present else 0.0,
                                                    rivian_objects)
    self.fm_queue_straight = self.fm_queue_guard.straight_sign
    if self.fm_queue_hold:
      self.lane_turn_direction = TurnDirection.none

    # only count steering presses that start after engaging (openpilot #39549)
    self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or self.alc.lane_change_set_timer == AutoLaneChangeMode.OFF \
       or self.fm_plan_block:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
    else:
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = self.steering_pressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        edge_detected = ((left_edge_detected and self.lane_change_direction == LaneChangeDirection.left) or
                         (right_edge_detected and self.lane_change_direction == LaneChangeDirection.right))

        self.alc.update_lane_change(blindspot_detected, edge_detected, carstate.brakePressed, torque_applied)

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif (torque_applied or self.alc.auto_lane_change_allowed) and not self.alc.lane_change_blocked:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        if lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.prev_one_blinker = one_blinker and lateral_active
    if self.fm_plan_block:
      self.prev_one_blinker = False  # FM Turn Plan: once the plan lets go (a nudge), the held blinker can start a lane change

    if self.lane_turn_direction != TurnDirection.none:
      self.turn_frames += 1
      # EVPilot's started latch, every frame of a turn request whatever the repeat picker says
      turn_sign = 1. if self.lane_turn_direction == TurnDirection.turnLeft else -1.  # steering angle + = left
      yaw_rate = v_ego * math.tan(math.radians(carstate.steeringAngleDeg) / self.turn_heading_steer_ratio) / self.turn_heading_wheelbase
      self.turn_heading += turn_sign * yaw_rate * DT_MDL
      if self.turn_heading > TURN_STARTED_HEADING or abs(carstate.steeringAngleDeg) > TURN_STARTED_ANGLE:
        self.turn_started = True
      before_turn = not self.turn_started and abs(carstate.steeringAngleDeg) < TURN_REPULSE_MAX_ANGLE
      if self.evp_turn_repeat:
        due = self.turn_frames >= min(self.turn_repulse, TURN_REPULSE_INTERVAL)
        if self.fm_stop_repeat:
          was_stopped = self.fm_repeat_stopped
          if v_ego < FM_REPEAT_STOP_V:
            self.fm_repeat_stopped = True
          elif v_ego > FM_REPEAT_MOVE_V:
            self.fm_repeat_stopped = False
          if self.fm_repeat_stopped:
            due = False  # FM Pilot: no repeats while stopped
          elif was_stopped:
            due = self.turn_frames >= FM_REPEAT_MOVE_MIN_GAP  # moving again: one right away (unless one just went out)
        if due and before_turn:
          self.turn_frames = 0
          self.desire = log.Desire.none  # one-frame gap so the next frame is a fresh rising edge
        else:
          self.desire = TURN_DESIRES[self.lane_turn_direction]
      else:
        self.desire = TURN_DESIRES[self.lane_turn_direction] if self.turn_frames % self.turn_repulse else log.Desire.none
    else:
      if self.turn_started and self.evp_turn_repeat:
        self.turn_cooldown = TURN_COOLDOWN
      self.turn_frames = 0
      self.turn_started = False
      self.turn_heading = 0.0
      self.fm_repeat_stopped = False
      self.desire = log.Desire.none
      if self.lane_change_state == LaneChangeState.laneChangeStarting:
        if self.lane_change_direction == LaneChangeDirection.left:
          self.desire = log.Desire.laneChangeLeft
        elif self.lane_change_direction == LaneChangeDirection.right:
          self.desire = log.Desire.laneChangeRight

    self.turn_cancelled = self.fm_turn_cancel_update(fm_turn_request, float(getattr(carstate, 'steeringAngleDeg', 0.0)))

    self.alc.update_state()

  def fm_turn_cancel_update(self, request, steering_angle_deg: float) -> bool:
    """FM Pilot Forget a Cancelled Turn -> True on the frame the turn request ends (or changes side) before the turn
    started. Runs after the started latch's update: on the frame the request ends that latch is already reset, so
    fm_request_turned (the latch tripped on any frame of this request, Queue Guard holds included) is what counts."""
    prev, self.fm_turn_request = self.fm_turn_request, request
    cancelled = False
    if prev != TurnDirection.none and request != prev:
      toward = steering_angle_deg if prev == TurnDirection.turnLeft else -steering_angle_deg  # angle positive left
      started = self.fm_request_turned or toward > TURN_REPULSE_MAX_ANGLE or abs(steering_angle_deg) > TURN_STARTED_ANGLE
      cancelled = not started
      self.fm_request_turned = False
    if request != TurnDirection.none and self.turn_started:
      self.fm_request_turned = True
    return cancelled

  def fm_read_params(self) -> None:
    if self.fm_params_frame % FM_PARAMS_PERIOD_FRAMES == 0:
      if self.fm_params is None:
        from openpilot.common.params import Params
        self.fm_params = Params()
      try:
        mode = int(self.fm_params.get(FM_TURN_REPEAT_PARAM, return_default=True))
      except (TypeError, ValueError):
        mode = FM_TURN_REPEAT_OFF
      self.fm_turn_repeat = mode == FM_TURN_REPEAT_SP
      self.evp_turn_repeat = mode in (FM_TURN_REPEAT_EVP, FM_TURN_REPEAT_FM)  # FM Pilot's is EVPilot's plus the stop rule
      self.fm_stop_repeat = mode == FM_TURN_REPEAT_FM
      self.fm_turn_plan_desire = self.fm_params.get_bool(FM_TURN_PLAN_DESIRE_PARAM)
    self.fm_params_frame += 1

  def fm_turn_plan_update(self, carstate, lateral_active, plan, age, bs_left, bs_right) -> tuple[bool, bool]:
    """FM Pilot Turn Plan -> (turn desire on, lane change blocked). Only above the turn-desire speed (below it the turn
    desire is sunnypilot's, as before); the plan's own gate latches per blinker (fm_turn_plan.DesireGate).
    bs_left / bs_right: the blind spots a turn desire must not start into (carState's today; FM's Low-Speed Blind Spot
    widens them when it is ported)."""
    left, right = carstate.leftBlinker, carstate.rightBlinker
    side = "left" if left and not right else ("right" if right and not left else "")
    if not self.fm_turn_plan_desire:
      self.fm_turn_plan_gate.reset(side)
      return False, False
    kind, plan_side, dist, source = "", "", -1.0, ""
    if plan is not None and age <= FM_TURN_PLAN_MAX_AGE:
      kind = str(plan.kind)
      plan_side = "left" if plan.side < 0 else ("right" if plan.side > 0 else "")
      dist = float(plan.distance) - carstate.vEgo * max(age, 0.0) if plan.distance >= 0 else -1.0
      source = str(plan.source)
    if (side == "left" and bs_left) or (side == "right" and bs_right):
      kind = ""  # a car in the blind spot never starts it (as sunnypilot's turn desire); a started one stays
    nudge = lateral_active and carstate.steeringPressed and \
      ((carstate.steeringTorque > 0 and side == "left") or (carstate.steeringTorque < 0 and side == "right"))
    on, block = self.fm_turn_plan_gate.update(kind if kind == FM_PLAN_TURN else "", plan_side, dist, source, side,
                                             carstate.vEgo, DT_MDL, nudge, turned=self.turn_started,
                                             lane_change_started=self.lane_change_state == LaneChangeState.laneChangeStarting)
    if carstate.vEgo < self.lane_turn_controller.lane_turn_value:
      # sunnypilot's own turn desire covers this speed (and no lane change starts below it); a turn desire the plan
      # already started stays on as the truck slows through it, so it can't drop out with a car in the blind spot
      return on, False
    return on, block
