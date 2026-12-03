"""FM Pilot: Calmer Straight Pull-Away (FM_StraightPullAwayFloor on torque, FM_AnglePullAwayFloor on angle).

Action-head models (Cheddar, TSFDOM ...) output a lateral accel that modeld_v2 turns into a curvature by dividing by the
speed squared, with the speed floored at ACTION_SPEED_FLOOR (1.0 m/s). A model that is not exactly zero at a standstill
(Cheddar: about -0.014 to -0.026 m/s^2, i.e. left) is therefore read as a tight curve the moment openpilot starts steering
at 0.3 m/s: the wheel is pulled to 15-63 deg and then straightened as the speed passes 1 m/s.

Calmer Crawl-Speed Steering (FM_LowSpeedCurvatureFloor) uses Discountchubbs's 2.5 m/s floor from sunnypilot #2091
(MIT) throughout driving, which also softens turns from a stop and at crawl speed. Calmer Straight Pull-Away uses a
calm floor only when pulling away straight from a stop:

- Decided at a standstill: calm if nothing says turn (blinker, turn desire, a held press, wheel past 30 deg).
- During the pull-away a blinker, a turn desire or a press held 0.3 s switches to the usual floor for the rest of it.
  The wheel angle is not checked while moving: the model's own leftover request could wind it past the limit and
  switch the floor back, which is the jerk again.
- Every switch toward the usual floor blends over 0.5 s (no one-frame jump in the request).
- Slowing into crawl speed from above (no stop) keeps the usual floor, so rolling crawl turns are as before.
- From the calm floor's speed both floors give the same curvature, so the end of the pull-away is seamless.

The calm floor follows how openpilot steers right now (fmCarState.angleActive, from the Rivian controller):
- torque (also an angle truck handed to torque by a driver takeover): 2.5 m/s when Calmer Straight Pull-Away is on;
- angle: Angle Pull-Away, Off / 2.5 / 3.5 / 4.5 m/s. Angle steering turns the wheel to whatever is asked, so the
  5-11 deg Cheddar's standstill bias still asks for at 2.5 m/s shows; 4.5 m/s cuts it to about 2-3 deg.
A switch between angle and torque mid-pull-away moves the calm floor over 0.5 s; to a mode whose setting is Off, it
blends to the usual floor for the rest of the pull-away.
"""
import math

PARAM_CRAWL_SPEED = "FM_LowSpeedCurvatureFloor"
PARAM_STRAIGHT_PULL_AWAY = "FM_StraightPullAwayFloor"
PARAM_ANGLE_PULL_AWAY = "FM_AnglePullAwayFloor"
ACTION_SPEED_FLOOR = 1.0  # m/s, AP's stock floor
STRAIGHT_FLOOR = 2.5       # m/s, sunnypilot #2091's floor; the torque calm floor
ANGLE_FLOORS = (None, 2.5, 3.5, 4.5)  # m/s, Angle Pull-Away: Off, 2.5, 3.5, 4.5
STOPPED_SPEED = 0.1        # m/s, at a standstill the decision is taken afresh every frame (openpilot doesn't steer here)
TURNING_ANGLE_DEG = 30.0   # at a standstill, a wheel wound further than this is a turn in progress
PRESS_HOLD_S = 0.3         # a press must last this long to count as steering a turn (not a brush or a wheel reaction)
BLEND_S = 0.5              # calm -> usual floor, and one calm floor -> another, over this long
DT = 0.05                  # modeld's frame (20 Hz)
# a calm-floor change moves its gain (1 / floor^2) at most this much a frame: 2.5 <-> 4.5 m/s takes BLEND_S
GAIN_STEP = (1.0 / STRAIGHT_FLOOR ** 2 - 1.0 / ANGLE_FLOORS[-1] ** 2) * DT / BLEND_S


def angle_floor(setting) -> float | None:
  """Angle Pull-Away (0 Off, 1 2.5, 2 3.5, 3 4.5 m/s) as a calm floor; None = off. Anything unknown is Off."""
  try:
    i = int(setting)
  except (TypeError, ValueError, OverflowError):
    return None
  return ANGLE_FLOORS[i] if 0 <= i < len(ANGLE_FLOORS) else None


def angle_steering(sm) -> bool:
  """openpilot is steering on the angle channel now (fmCarState from card); torque when it is missing or stale."""
  return bool(sm.seen['fmCarState'] and sm.alive['fmCarState'] and sm['fmCarState'].angleActive)


class StraightPullAway:
  """Once per model frame: the speed floor the action is converted with."""

  def __init__(self):
    self.usual = 1.0      # 0 = calm floor, 1 = usual floor; in between blends the two curvatures
    self.target = 1.0
    self.press_time = 0.0
    self.base_floor = ACTION_SPEED_FLOOR
    self.torque_floor: float | None = None  # the settings: calm floor on torque / on angle, None = off
    self.angle_floor: float | None = None
    self.calm_gain = 1.0 / STRAIGHT_FLOOR ** 2  # 1 / (calm floor in use)^2, moved toward the mode's floor

  def read_params(self, params) -> None:
    self.base_floor = STRAIGHT_FLOOR if params.get_bool(PARAM_CRAWL_SPEED) else ACTION_SPEED_FLOOR
    self.torque_floor = STRAIGHT_FLOOR if params.get_bool(PARAM_STRAIGHT_PULL_AWAY) else None
    self.angle_floor = angle_floor(params.get(PARAM_ANGLE_PULL_AWAY, return_default=True))

  def speed_floor(self, v_ego: float, car_state, desire_active: bool, angle_active: bool = False) -> float:
    calm = self.angle_floor if angle_active else self.torque_floor
    return self.update(calm, self.base_floor, v_ego, car_state.leftBlinker or car_state.rightBlinker,
                       desire_active, car_state.steeringAngleDeg, car_state.steeringPressed)

  @property
  def calm_floor(self) -> float:
    return 1.0 / math.sqrt(self.calm_gain)

  def update(self, calm_floor: float | None, base_floor: float, v_ego: float, blinker: bool, desire_active: bool,
             wheel_angle_deg: float, steering_pressed: bool) -> float:
    """The floor to use: base_floor (the usual one), the calm floor, or one between (while blending).
    calm_floor: the calm floor for how openpilot steers now; None when that mode's setting is off."""
    v_ego = v_ego if math.isfinite(v_ego) else 0.0
    enabled = calm_floor is not None and math.isfinite(calm_floor) and calm_floor > 0.0
    self.press_time = self.press_time + DT if steering_pressed else 0.0
    turning = bool(blinker or desire_active or self.press_time >= PRESS_HOLD_S)

    if v_ego < STOPPED_SPEED:
      # openpilot doesn't steer at a standstill, so the decision can be taken without a blend
      at_angle = abs(wheel_angle_deg) > TURNING_ANGLE_DEG if math.isfinite(wheel_angle_deg) else True
      self.target = 1.0 if (not enabled or turning or at_angle) else 0.0
      self.usual = self.target
      if enabled:
        self.calm_gain = 1.0 / calm_floor ** 2
    elif v_ego >= self.calm_floor:
      self.target = self.usual = 1.0  # both floors agree here; a slow-down from above keeps the usual floor
    else:
      if turning or not enabled:
        self.target = 1.0
      else:  # angle <-> torque mid-pull-away: move to that mode's calm floor without a jump
        self.calm_gain += max(-GAIN_STEP, min(GAIN_STEP, 1.0 / calm_floor ** 2 - self.calm_gain))
      self.usual = min(self.target, self.usual + DT / BLEND_S) if self.usual < self.target else self.target

    straight = max(self.calm_floor, base_floor)
    if self.usual >= 1.0 or base_floor >= straight:
      return base_floor
    # the floor that gives the blend of the two curvatures (a / max(v, f)^2); >= v_ego, so modeld's max() keeps it
    inv = self.usual / max(v_ego, base_floor) ** 2 + (1.0 - self.usual) / max(v_ego, straight) ** 2
    return 1.0 / math.sqrt(inv)
