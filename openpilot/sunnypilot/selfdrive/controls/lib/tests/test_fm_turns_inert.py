"""FM Pilot turn features on AdventurePilot: with their params at the defaults, DesireHelper's outputs are AdventurePilot's.

ApDesireHelper below is a frozen copy of AdventurePilot's DesireHelper.update (AP dev-a-src a7f1617a7, = sunnypilot
291ec773d with sunnypilot #2097's turn desire repeat always on). Random drives are run through both:
- FM_TurnDesireRepeat = 1 (sunnypilot): every output is identical, every frame;
- FM_TurnDesireRepeat = 0 (Off, the default, the owner's choice): identical except that the turn desire is not dropped
  for one frame every turn_repulse frames during a long turn (the only intended change to AP's default).
"""
import numpy as np

from openpilot.cereal import log, custom
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, FM_TURN_REPEAT_PARAM, TURN_DESIRES, \
  LANE_CHANGE_SPEED_MIN, LANE_CHANGE_TIME_MAX, LANE_CHANGE_START_TIME
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeController, AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LaneTurnController

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = custom.ModelDataV2SP.TurnDirection
LANE_TURN_VALUE = 8.9  # m/s (20 mph)


class ApDesireHelper:
  """AdventurePilot's DesireHelper (a7f1617a7), frozen, plus the engage-press rule this branch adds for every setting
  (openpilot #39549): only a wheel press that starts after engaging counts as a lane-change nudge."""
  def __init__(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.desire = log.Desire.none
    self.alc = AutoLaneChangeController(self)
    self.lane_turn_controller = LaneTurnController(self)
    self.lane_turn_direction = TurnDirection.none
    self.turn_frames = 0
    self.turn_repulse = 98
    self.prev_steering_pressed = False
    self.steering_pressed = False

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def update(self, carstate, lateral_active, lane_change_prob, left_edge_detected=False, right_edge_detected=False):
    self.alc.update_params()
    self.lane_turn_controller.update_params()
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN
    self.lane_turn_controller.update_lane_turn(blindspot_left=carstate.leftBlindspot, blindspot_right=carstate.rightBlindspot,
                                               left_blinker=carstate.leftBlinker, right_blinker=carstate.rightBlinker, v_ego=v_ego)
    self.lane_turn_direction = self.lane_turn_controller.get_turn_direction()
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
        self.lane_change_direction = self.get_lane_change_direction(carstate)
      elif self.lane_change_state == LaneChangeState.preLaneChange:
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
      self.desire = TURN_DESIRES[self.lane_turn_direction] if self.turn_frames % self.turn_repulse else log.Desire.none
    else:
      self.turn_frames = 0
      self.desire = log.Desire.none
      if self.lane_change_state == LaneChangeState.laneChangeStarting:
        if self.lane_change_direction == LaneChangeDirection.left:
          self.desire = log.Desire.laneChangeLeft
        elif self.lane_change_direction == LaneChangeDirection.right:
          self.desire = log.Desire.laneChangeRight
    self.alc.update_state()


class FakeParams:
  def __init__(self, values):
    self.values = values

  def get(self, key, return_default=False):
    return int(self.values.get(key, 0))

  def get_bool(self, key):
    return bool(self.values.get(key, False))


def _setup(dh, timer):
  dh.alc.update_params = lambda: None
  dh.alc.lane_change_set_timer = timer
  dh.alc.lane_change_bsm_delay = False
  dh.lane_turn_controller.update_params = lambda: None
  dh.lane_turn_controller.enabled = True
  dh.lane_turn_controller.lane_turn_value = LANE_TURN_VALUE
  return dh


def _drive(seed, frames=6000):
  """Random segments: blinkers, speed across the turn-desire and lane-change speeds, wheel, presses, blind spots."""
  rng = np.random.default_rng(seed)
  out = []
  while len(out) < frames:
    n = int(rng.integers(5, 220))
    seg = {
      'left': bool(rng.random() < 0.4), 'right': bool(rng.random() < 0.3), 'v': float(rng.uniform(0., 16.)),
      'angle': float(rng.choice([0., rng.uniform(-40, 40), rng.uniform(-260, 260)])),
      'pressed': bool(rng.random() < 0.2), 'torque': float(rng.uniform(-2, 2)), 'lbs': bool(rng.random() < 0.15),
      'rbs': bool(rng.random() < 0.15), 'brake': bool(rng.random() < 0.05), 'lat': bool(rng.random() < 0.9),
      'prob': float(rng.choice([0., 0.01, 0.5])), 'ledge': bool(rng.random() < 0.1), 'redge': bool(rng.random() < 0.1),
    }
    for _ in range(n):
      cs = log.Event.new_message(carState={}).carState
      cs.vEgo = max(seg['v'] + float(rng.normal(0, 0.05)), 0.)
      cs.leftBlinker, cs.rightBlinker = seg['left'], seg['right']
      cs.steeringAngleDeg = seg['angle'] + float(rng.normal(0, 1.))
      cs.steeringPressed, cs.steeringTorque = seg['pressed'], seg['torque']
      cs.leftBlindspot, cs.rightBlindspot, cs.brakePressed = seg['lbs'], seg['rbs'], seg['brake']
      out.append((cs, seg['lat'], seg['prob'], seg['ledge'], seg['redge']))
  return out


def _lead_and_camera(rng):
  """A radar lead, the truck's curvature and Rivian's camera objects, as modeld passes them (Queue Guard's inputs)."""
  from types import SimpleNamespace as NS
  d = float(rng.uniform(1., 40.))
  lead = NS(present=bool(rng.random() < 0.7), dRel=d, vLead=float(rng.uniform(-0.5, 5.)), yRel=float(rng.uniform(-1.5, 1.5)),
            radar=bool(rng.random() < 0.8), modelProb=float(rng.random()))
  objs = [NS(distance=d + float(rng.normal(0, 0.5)), lateral=float(rng.uniform(-1, 1)), speed=lead.vLead, lateralSpeed=0.)]
  fm = NS(rivianObjectsFresh=bool(rng.random() < 0.8), rivianObjects=objs)
  return lead, float(rng.uniform(-0.05, 0.05)), fm, bool(rng.random() < 0.9)


def _compare(repeat, seed, timer):
  ap = _setup(ApDesireHelper(), timer)
  fm = _setup(DesireHelper(3.08, 15.2), timer)
  fm.fm_params = FakeParams({FM_TURN_REPEAT_PARAM: repeat})
  rng = np.random.default_rng(seed + 100)
  diffs = 0
  for cs, lat, prob, ledge, redge in _drive(seed):
    ap.update(cs, lat, prob, ledge, redge)
    lead, curvature, fm_car_state, fm_fresh = _lead_and_camera(rng)
    fm.update(cs, lat, prob, ledge, redge, lead=lead, curvature=curvature, fm_car_state=fm_car_state, fm_fresh=fm_fresh)
    assert not fm.fm_queue_hold and fm.fm_queue_straight == 0  # Queue Guard off (its default)
    assert (fm.lane_change_state, fm.lane_change_direction, fm.lane_turn_direction) == \
           (ap.lane_change_state, ap.lane_change_direction, ap.lane_turn_direction)
    if repeat == 1:
      assert fm.desire == ap.desire
    elif fm.desire != ap.desire:
      # Off: the only difference is sunnypilot #2097's one-frame drop during a turn, which no longer comes
      assert ap.desire == log.Desire.none and ap.lane_turn_direction != TurnDirection.none
      assert fm.desire == TURN_DESIRES[fm.lane_turn_direction]
      diffs += 1
  return diffs


def test_sunnypilot_choice_is_adventurepilot():
  for seed in range(4):
    for timer in (AutoLaneChangeMode.NUDGE, AutoLaneChangeMode.NUDGELESS, AutoLaneChangeMode.OFF):
      _compare(1, seed, timer)


def test_off_differs_only_by_the_repeat():
  diffs = sum(_compare(0, seed, AutoLaneChangeMode.NUDGE) for seed in range(4))
  assert diffs > 0  # the drives do hold turns long enough for #2097's drop


# controlsd's turn followers (Turn Follow = Off, the default): the request passes through bit for bit

class _ParamsOff:
  def get(self, key, return_default=False):
    return 0

  def get_bool(self, key):
    return False


def _plan(rng):
  from types import SimpleNamespace as NS
  ts = [0.0, 0.25, 0.5, 1.0, 2.0]
  return NS(orientationRate=NS(t=ts, z=list(rng.uniform(-0.5, 0.5, 5))), velocity=NS(t=ts, x=list(rng.uniform(0., 9., 5))),
            frameId=int(rng.integers(0, 1 << 20)))


def test_turn_follow_off_is_a_pass_through():
  from types import SimpleNamespace as NS
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_follow_plan import FmFollowPlan
  from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_gain import LaneTurnGain, plan_curvature
  rng = np.random.default_rng(7)
  fp, ltg = FmFollowPlan(_ParamsOff()), LaneTurnGain()
  for _ in range(20000):
    k = float(rng.uniform(-0.2, 0.2))
    sign = int(rng.choice([-1, 0, 1]))
    model = _plan(rng)
    lead = NS(present=bool(rng.random() < 0.5), dRel=float(rng.uniform(0, 40)), vLead=float(rng.uniform(0, 5)))
    out = fp.update(k, sign, float(rng.uniform(0, 12)), bool(rng.random() < 0.9), bool(rng.random() < 0.1), model, lead,
                    float(rng.uniform(-300, 300)), allowed=False)
    assert out == k
    direction = [TurnDirection.none, TurnDirection.turnLeft, TurnDirection.turnRight][int(rng.integers(0, 3))]
    plan_k = plan_curvature(model.orientationRate.t, model.orientationRate.z, model.velocity.x)
    assert ltg.update(k, float(rng.uniform(0, 12)), direction, False, plan_k) == k  # evp_follow False


def test_queue_straight_and_no_swing_out_off_are_pass_throughs():
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_queue_straight import FmQueueStraight
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn_start import FmTurnStart
  rng = np.random.default_rng(11)
  qs, ts = FmQueueStraight(_ParamsOff()), FmTurnStart(_ParamsOff())
  for _ in range(20000):
    k = float(rng.uniform(-0.2, 0.2))
    lat = bool(rng.random() < 0.9)
    assert qs.update(k, int(rng.choice([-1, 0, 1])), lat, float(rng.uniform(-0.2, 0.2))) == k
    assert ts.update(k, int(rng.choice([-1, 0, 1])), float(rng.uniform(0, 12)), lat, bool(rng.random() < 0.1),
                     float(rng.uniform(-300, 300))) == k
    assert ts.cut == 0.0  # carControlSP.fmTurnStartCut stays 0
