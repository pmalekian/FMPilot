import math

from openpilot.cereal import log, custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeController, AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LaneTurnController
from openpilot.sunnypilot.selfdrive.controls.lib.fm_queue_guard import FmQueueGuard, APPROACH_MODEL_PROB
from openpilot.sunnypilot.selfdrive.controls.lib.fm_park_blindspot import FmParkBlindspot

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = custom.ModelDataV2SP.TurnDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5

# FM Pilot Repeat the Turn Desire (FM_TurnDesireRepeat, off by default), sunnypilot #2097 (Discountchubbs, Nov 28, 2026,
# MIT): modeld feeds the model a desire only on the frame it turns on, so a held turn desire is one pulse at the start.
# With this on, the desire drops to none for one frame every TURN_REPULSE_FRAMES (98 model frames, ~4.9 s) so the
# model gets the pulse again during a long turn. Only the model's input changes: laneTurnDirection (the alerts, FM's
# turn features) does not.
FM_TURN_REPEAT_PARAM = "FM_TurnDesireRepeat"
TURN_REPULSE_FRAMES = 98
FM_PARAMS_PERIOD_FRAMES = 50

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}

class DesireHelper:
  def __init__(self):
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
    self.fm_queue_guard = FmQueueGuard()  # FM Pilot: a turn waits while stopped close behind a car
    self.fm_park_bs = FmParkBlindspot()  # FM Pilot Low-Speed Blind Spot (side ultrasonics)
    self.fm_park_bs_left = self.fm_park_bs_right = False
    self.fm_queue_hold = False
    self.fm_queue_straight = 0
    self.turn_frames = 0
    self.fm_turn_repeat = False
    self.fm_params = None
    self.fm_params_frame = 0

  def fm_read_params(self) -> None:
    if self.fm_params_frame % FM_PARAMS_PERIOD_FRAMES == 0:
      if self.fm_params is None:
        from openpilot.common.params import Params
        self.fm_params = Params()
      self.fm_turn_repeat = self.fm_params.get_bool(FM_TURN_REPEAT_PARAM)
    self.fm_params_frame += 1

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def update(self, carstate, lateral_active, lane_change_prob, left_edge_detected=False, right_edge_detected=False,
             lead=None, curvature=0.0, fm_car_state=None, fm_fresh=False, road_edges=(math.nan, math.nan)):
    """lead: radarState.leadOne (or None); curvature: controlsState.curvature, both for FM Pilot's Queue Guard.
    fm_car_state / fm_fresh: fmCarState and whether it is alive; road_edges: the model's road edges at the truck
    (roadEdges[0].y[0], roadEdges[1].y[0]); for FM Pilot's Low-Speed Blind Spot."""
    self.alc.update_params()
    self.lane_turn_controller.update_params()
    self.fm_read_params()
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

    # FM Pilot Queue Guard (FM_TurnQueueGuard, off by default): while the truck waits behind a car, the turn desire is
    # withheld from everything (the model, the "Turning" alert) until that car pulls away; then it comes back as a fresh turn.
    turn_sign = 1 if self.lane_turn_direction == TurnDirection.turnRight else (-1 if self.lane_turn_direction == TurnDirection.turnLeft else 0)
    lead_present = bool(lead is not None and lead.present)
    self.fm_queue_hold = self.fm_queue_guard.update(turn_sign, v_ego, float(curvature), DT_MDL, lead_present,
                                                    float(lead.dRel) if lead_present else float('inf'),
                                                    float(getattr(lead, 'vLead', float('nan'))) if lead_present else float('nan'),
                                                    float(getattr(carstate, 'steeringAngleDeg', 0.0)),
                                                    lead_present and bool(getattr(lead, 'radar', False))
                                                    and float(getattr(lead, 'modelProb', 0.0)) >= APPROACH_MODEL_PROB)
    self.fm_queue_straight = self.fm_queue_guard.straight_sign
    if self.fm_queue_hold:
      self.lane_turn_direction = TurnDirection.none

    # only count steering presses that start after engaging (openpilot #39549)
    self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or self.alc.lane_change_set_timer == AutoLaneChangeMode.OFF:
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

    if self.lane_turn_direction != TurnDirection.none:
      self.turn_frames += 1
      repulse = self.fm_turn_repeat and self.turn_frames % TURN_REPULSE_FRAMES == 0
      self.desire = log.Desire.none if repulse else TURN_DESIRES[self.lane_turn_direction]
    else:
      self.turn_frames = 0
      self.desire = log.Desire.none
      if self.lane_change_state == LaneChangeState.laneChangeStarting:
        if self.lane_change_direction == LaneChangeDirection.left:
          self.desire = log.Desire.laneChangeLeft
        elif self.lane_change_direction == LaneChangeDirection.right:
          self.desire = log.Desire.laneChangeRight

    self.alc.update_state()
