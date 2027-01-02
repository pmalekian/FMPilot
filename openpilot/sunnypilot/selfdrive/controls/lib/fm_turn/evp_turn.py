"""
EVPilot's turns: when Lane Turn Desire's hint goes to the driving model again (EvpTurnHint, in DesireHelper: FM_RepeatDesires 2), and steering
to the model's own planned path in a signalled low-speed turn (EvpFollowPath, in controlsd: FM_TurnMode 2). EVPilot always has both.

Copyright (c) 2020, Comma.ai, Inc.
SPDX-License-Identifier: MIT
Copyright (c) 2024, Haibin Wen, SUNNYPILOT LLC (custom MIT license, LICENSE.md):
"This software is licensed under a custom license requiring permission for use."

Ported for FM Pilot from EVPilot (evpilotgo/openpilot), dev 69daa3ad12:
- EvpTurnHint: selfdrive/controls/lib/desire_helper.py (d155c39bae, 4165d81ee9). Its R1T wheelbase and steering ratio are the car's own
  here (CarParams).
- EvpFollowPath: sunnypilot/selfdrive/controls/lib/lane_turn_gain.py, LaneTurnGain (b83f28ec11, 2648a36e3e, 19f399bcfc), unchanged but for
  what FM_FollowPathSmoothEnd and FM_FinishTurn ask for.
"""
import math
from dataclasses import dataclass

import numpy as np

from openpilot.cereal import custom
from openpilot.common.realtime import DT_CTRL, DT_MDL

TurnDirection = custom.ModelDataV2SP.TurnDirection

# The model only sees a turn desire on its rising edge, and forgets it ~6.5 s later, so a turn signalled early (approaching, waiting at a
# light, lining up) is dropped before the truck gets there. Re-send it until the truck has actually turned: wheel near centre, and the
# heading hasn't changed TURN_STARTED_HEADING toward the signal yet. A pulse once the truck has turned reads as a request for another turn.
# Lining up before a turn moves the wheel 75-80 deg but the heading only ~5-15 deg. Early in a turn the heading lags the wheel, so the
# wheel limit is what keeps pulses out of a turn; the heading latch covers the wheel coming back to centre with the blinker still on.
TURN_REPULSE_MAX_ANGLE = 30.                # deg
TURN_REPULSE_INTERVAL = 60                  # model frames (3 s), keeps the pulse well under the ~6.5 s forget time
TURN_STARTED_HEADING = math.radians(30.)    # rad, latched until the turn desire ends
TURN_STARTED_ANGLE = 150.                   # deg, a wheel this far is a real turn (lining up reaches ~80), also latched
# After a completed turn (started latch tripped, then the blinker went off), a blinker that comes back on within TURN_COOLDOWN gets no turn
# desire at first: on their route 2e5e/00000057 an immediate one sent the truck toward the next side street. EVPilot holds it back for that
# whole blinker episode; FM Pilot only until the cooldown is over (Frankie, Dec 30 2026: a second left turn signalled 2.3 s after the first
# got no desire at all), and not at all for a signal to the other side, which is a new turn.
TURN_COOLDOWN = 2.                          # s (EVPilot: 5)


class EvpTurnHint:
  """In DesireHelper, one call each per model frame: admit() before the lane change logic, send() after it."""

  def __init__(self, cp):
    self.steer_ratio, self.wheelbase = cp.steerRatio, cp.wheelbase
    self.frames = 0  # since the last pulse
    self.started = False
    self.heading = 0.  # rad turned toward the signalled side since the turn desire came on
    self.cooldown = 0.  # s left in which a new blinker gets no turn desire
    self.suppressed = False  # this blinker episode came on during the cooldown
    self.prev_signalled = False
    self.direction = TurnDirection.none  # of the turn desire being sent
    self.turned = TurnDirection.none  # side of the completed turn the cooldown is for

  def pause(self):
    """No desire now, held for a stop. The latches stay; what comes after is a fresh hint, so the time to the next one starts over."""
    self.frames = 0

  def admit(self, direction):
    """direction: what the lane turn controller wants."""
    self.cooldown = max(0., self.cooldown - DT_MDL)
    signalled = direction != TurnDirection.none
    if not signalled:
      self.suppressed = False
    elif not self.prev_signalled and self.cooldown > 0. and direction == self.turned:
      self.suppressed = True
    elif self.cooldown <= 0.:
      self.suppressed = False  # still signalling when the cooldown ends: a turn the driver means
    self.prev_signalled = signalled
    return TurnDirection.none if self.suppressed else direction

  def send(self, direction, carstate, max_interval: int) -> bool:
    """direction: what admit() returned. max_interval: model frames after which it may have forgotten the hint. -> the hint goes out."""
    if direction == TurnDirection.none:
      if self.started:
        self.cooldown, self.turned = TURN_COOLDOWN, self.direction
      self.frames, self.started, self.heading, self.direction = 0, False, 0., TurnDirection.none
      return False

    self.direction = direction
    self.frames += 1
    turn_sign = 1. if direction == TurnDirection.turnLeft else -1.  # steering angle + = left
    yaw_rate = carstate.vEgo * math.tan(math.radians(carstate.steeringAngleDeg) / self.steer_ratio) / self.wheelbase
    self.heading += turn_sign * yaw_rate * DT_MDL
    if self.heading > TURN_STARTED_HEADING or abs(carstate.steeringAngleDeg) > TURN_STARTED_ANGLE:
      self.started = True
    before_turn = not self.started and abs(carstate.steeringAngleDeg) < TURN_REPULSE_MAX_ANGLE
    if self.frames >= min(max_interval, TURN_REPULSE_INTERVAL) and before_turn:
      self.frames = 0  # one frame without it, so the next one is a fresh rising edge
      return False
    return True


@dataclass(frozen=True)
class LaneTurnRule:
  """How DesireHelper runs its lane turn desire this frame (TurnIntent.lane_turn_rule). As it is here: AdventurePilot's."""
  enabled: bool | None = None  # None: its own setting (LaneTurnDesire)
  repeat: bool = True  # its constant re-pulse
  evp_hint: EvpTurnHint | None = None  # EVPilot's rule instead of that
  held: bool = False  # no desire now: FM_TurnStopCheck


# EvpFollowPath. The model's steering request (action) lags its own planned path in turns. While the turn desire is active, steer to the
# plan's curvature TURN_PLAN_LEAD ahead when it bends further toward the signalled side than the action.
# - Only the signalled direction, only plans bending more than TURN_PLAN_MIN_CURVATURE (not lane keeping), never past
#   TURN_PLAN_MAX_CURVATURE, and never loosening the action.
# - Right turns are capped at TURN_RIGHT_MAX_RATIO x the action (not below TURN_RIGHT_MIN_CAP): uncapped they clipped the curb (rear
#   wheels track inside). Left turns keep the full plan.
# - Only on the way in: once the action unwinds below TURN_EXIT_FRACTION of its peak, following fades out and the action steers the exit.
# clip_curvature and the car's steering limits still apply. Curvature is positive right.
TURN_BLEND_RATE = 2.0              # blend units per second (0 -> 1 in 0.5 s), so the blinker cancelling mid-unwind doesn't step the command
TURN_PLAN_LEAD = 0.3               # s ahead on the model's planned path
TURN_PLAN_MIN_CURVATURE = 0.02     # 1/m
TURN_PLAN_MAX_CURVATURE = 0.18     # 1/m (~5.5 m radius)
TURN_PLAN_SPEED_BP = [5.4, 8.0]    # m/s, full up to ~12 mph, none from ~18 mph
TURN_PLAN_SPEED_V = [1.0, 0.0]
TURN_PLAN_SMOOTH_TAU = 0.3         # s, low-pass on the plan curvature: read raw it jumps frame to frame and the wheel wobbles
TURN_RIGHT_MAX_RATIO = 1.3
TURN_RIGHT_MIN_CAP = 0.08          # 1/m, so a lagging action can still turn in
TURN_EXIT_FRACTION = 0.8
TURN_EXIT_MIN_PEAK = 0.04          # 1/m, only for a real turn: peak tighter than ~25 m radius
TURN_EXIT_RATE = 4.0               # following fades out at this rate once unwinding (1 -> 0 in 0.25 s)
# FM_FollowPathSmoothEnd (Jan 1, 2027, drive 64). The plan still has 15 to 50 deg of the turn to go when the action unwinds, so EVPilot's ending
# takes up to 40e-3 1/m out of the request within a few frames and the wheel spins back at up to 283 deg/s. Over 18 logged turns these take 2 to
# 14e-3 1/m off the biggest 0.4 s drop where Follow Path was helping, for 2 to 4 deg more turn. Quicker to the right: the curb is on the inside.
SMOOTH_EXIT_RATE_LEFT, SMOOTH_EXIT_RATE_RIGHT = 1.0, 1.5


def plan_curvature(t, yaw_rate, vel_x, lead: float = TURN_PLAN_LEAD) -> float | None:
  """Curvature of the model's planned path `lead` seconds ahead (orientationRate.z / velocity.x, same sign as action.desiredCurvature).
  None if the plan is unusable."""
  if len(t) < 2 or len(yaw_rate) != len(t) or len(vel_x) != len(t):
    return None
  k = float(np.interp(lead, t, yaw_rate)) / max(float(np.interp(lead, t, vel_x)), 1.0)
  return k if np.isfinite(k) else None


def turn_sign(turn_direction) -> float:
  # compare with ==: a capnp enum read from a message doesn't hash like the int, so a dict lookup always misses
  if turn_direction == TurnDirection.turnLeft:
    return -1.0
  if turn_direction == TurnDirection.turnRight:
    return 1.0
  return 0.0


class EvpFollowPath:
  def __init__(self):
    self.reset()

  def reset(self):
    self.blend = 0.0
    self.direction = 0.0  # sign of the turn being blended, held while blending out
    self.plan_k = None    # low-passed plan curvature
    self.peak = 0.0       # tightest action curvature (into the turn) in this turn
    self.exit = 0.0       # 0 -> 1 as following fades out at the turn exit

  def _smooth_plan(self, plan_k: float | None) -> float | None:
    if plan_k is None:
      return self.plan_k
    if self.plan_k is None:
      self.plan_k = plan_k
    else:
      self.plan_k += DT_CTRL / (TURN_PLAN_SMOOTH_TAU + DT_CTRL) * (plan_k - self.plan_k)
    return self.plan_k

  def update(self, curvature: float, v_ego: float, turn_direction, active: bool, plan_k: float | None = None, *, smooth_end: bool = False,
             exit_counts: bool = True) -> float:
    plan_k = self._smooth_plan(plan_k)
    sign = turn_sign(turn_direction) if active else 0.0
    if sign != 0.0 and sign != self.direction:
      # a new turn (or the other direction): start the blend from 0 for it
      self.direction = sign
      self.blend = 0.0
      self.peak = 0.0
      self.exit = 0.0
    target = 1.0 if sign != 0.0 else 0.0
    step = TURN_BLEND_RATE * DT_CTRL
    self.blend = float(np.clip(target, self.blend - step, self.blend + step))
    if self.blend <= 0.0:
      self.direction = 0.0
      self.peak = 0.0
      self.exit = 0.0
      return curvature

    # turn exit: the action is unwinding from its peak, so stop pulling it back toward the plan
    s_action = self.direction * curvature
    self.peak = max(self.peak, s_action)
    if self.exit > 0.0 or (exit_counts and self.peak >= TURN_EXIT_MIN_PEAK and s_action < TURN_EXIT_FRACTION * self.peak):
      rate = (SMOOTH_EXIT_RATE_RIGHT if self.direction > 0.0 else SMOOTH_EXIT_RATE_LEFT) if smooth_end else TURN_EXIT_RATE
      self.exit = min(1.0, self.exit + rate * DT_CTRL)

    # follow the plan: move toward the plan's curvature when it bends further into the turn than the action
    follow = self.blend * (1.0 - self.exit) * float(np.interp(v_ego, TURN_PLAN_SPEED_BP, TURN_PLAN_SPEED_V))
    if plan_k is not None and follow > 0.0:
      s, p = self.direction * curvature, self.direction * plan_k
      if p > TURN_PLAN_MIN_CURVATURE and p > s:
        target = min(p, max(s, TURN_PLAN_MAX_CURVATURE))
        if self.direction > 0.0:
          target = min(target, max(s, TURN_RIGHT_MAX_RATIO * s, TURN_RIGHT_MIN_CAP))
        curvature = self.direction * (s + follow * (target - s))

    return curvature
