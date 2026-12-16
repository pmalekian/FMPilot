"""FM Pilot "Curb Guard" (FM_AngleCurbGuard, off by default; FM original, Frankie Malekian), ported to AdventurePilot's
angle steering (fm-ap-dev-src, Dec 15 2026) unchanged from FM Pilot c6f282951 (its EVPilot port of Dec 7 2026, from FM
Pilot's ext_controller 2e004cd1, 36c24999, ddb33ad7, ac5e7f25). Dual-intercept harness only (RivianFlags.DUAL_INTERCEPT:
the ultrasonics come from the red panda's park-assist tap, CarState.park_sensors).

In a slow turn on angle, once the front park-assist ultrasonics on the inside of the turn (side and corner, as the red
panda's park-assist tap receives them) see something within the hold distance, the angle command may not turn further
into the turn than it was then; it is free again once they read past the hold distance + CURB_CLEAR_MARGIN_M for
CURB_CLEAR_FRAMES, the turn ends, or the speed passes CURB_MAX_SPEED. From the slow distance in the command turns further
in only by a share of the path's own step, falling from all at the slow line to none at the hold distance.
The two distances are Frankie's sliders (Dec 11 2026): FM_CurbGuardSlowDist "Slow From" (default 1.6 m, 0.8-3.0) and
FM_CurbGuardHoldDist "Hold At" (default 0.9 m, 0.3-1.5, kept at least CURB_MIN_GAP_M inside Slow From), one pair for
front, rear and both turn directions. Before them it was 1.0 m on rights, 1.5 m on lefts, 1.0 m rear, hold 0.5 m,
release 0.7 m: on his Dec 11 curb test the side sensor first saw the curb at 1.6 m, 0.5 s before contact.
Squeeze: when the outside side or corner is also within CURB_SQUEEZE_M (a narrow gate) it neither slows nor holds.
It never unwinds the wheel, and AdventurePilot's limits (lat-accel, EPAS envelope and rate, panda step) apply after it.
Leaving a hold or the slow zone, the command eases back onto the path at RETURN_RATE instead of jumping.
Rear (FM_AngleCurbGuardRear, a sub-option, off by default, Dec 2026): the inside rear wheel cuts inside the front's path
(off-tracking), so with it on the inside rear side and corner sensors count too, once the turn is under way (the angle
sent at least REAR_MIN_ANGLE into the turn: before that the rear sensors see the straight curb beside the truck, which
the rear wheel isn't cutting toward yet). Same response as the front (the same two distances,
the closer of front and rear decides); from that angle the outside rear sensors also join the squeeze check.

Differences from FM Pilot's own line: AdventurePilot (like EVPilot) hands steering to cooperative torque as soon as the
driver holds the wheel, so the guard only ever acts hands-off (FM's "driver's push into the turn is never held back" is automatic here). The turn side comes
from the blinker, else the angle asked for (FM also used its Push Into the Turn state for this).
"""
import math

import numpy as np

CURB_SLOW_DEFAULT_M = 1.6     # FM_CurbGuardSlowDist default
CURB_HOLD_DEFAULT_M = 0.9     # FM_CurbGuardHoldDist default
CURB_SLOW_RANGE = (0.8, 3.0)  # m, the sliders' ranges
CURB_HOLD_RANGE = (0.3, 1.5)
CURB_MIN_GAP_M = 0.2          # Hold At stays at least this far inside Slow From
CURB_CLEAR_MARGIN_M = 0.2     # free again once past Hold At + this
CURB_SQUEEZE_M = 1.0
CURB_CLEAR_FRAMES = 50
CURB_MAX_SPEED = 4.5     # m/s (10 mph)
CURB_MIN_VALID_M = 0.1   # a raw 0 (blocked or faulted sensor, unverified) is not a reading
CURB_SAT_DEG = 3.0       # held back by more than this: limiting (logged/test hook)
TURN_MIN_ANGLE = 10.0    # deg asked for before a side counts as the inside of a turn (no blinker)
RETURN_RATE = 60.0       # deg/s back onto the path after a hold or the slow zone
RETURN_DONE_DEG = 0.5
RETURN_MAX_FRAMES = 400
DT = 0.01
CURB_INSIDE = {1: ("PAM_FrontLeftSide", "PAM_FrontLeftCorner"), -1: ("PAM_FrontRightSide", "PAM_FrontRightCorner")}
CURB_INSIDE_REAR = {1: ("PAM_RearLeftSide", "PAM_RearLeftCorner"), -1: ("PAM_RearRightSide", "PAM_RearRightCorner")}
REAR_MIN_ANGLE = 60.0    # deg sent into the turn before the rear sensors count


def curb_distances(slow, hold) -> tuple[float, float]:
  """The sliders' (slow from, hold at) in m: each clipped to its range, Hold At at least CURB_MIN_GAP_M inside Slow From.
  Unreadable values fall back to the defaults. Shared with the Park Sensors icon (its amber and red zones)."""
  try:
    slow, hold = float(slow), float(hold)
  except (TypeError, ValueError):
    return CURB_SLOW_DEFAULT_M, CURB_HOLD_DEFAULT_M
  if not (math.isfinite(slow) and math.isfinite(hold)):
    return CURB_SLOW_DEFAULT_M, CURB_HOLD_DEFAULT_M
  slow = float(np.clip(slow, *CURB_SLOW_RANGE))
  hold = min(float(np.clip(hold, *CURB_HOLD_RANGE)), slow - CURB_MIN_GAP_M)
  return slow, hold


def turn_sign(CS, desired_angle: float) -> int:
  """+1 left, -1 right (angle sign), 0 not turning."""
  left, right = bool(getattr(CS.out, "leftBlinker", False)), bool(getattr(CS.out, "rightBlinker", False))
  if left != right:
    return 1 if left else -1
  if abs(desired_angle) >= TURN_MIN_ANGLE:
    return int(np.sign(desired_angle))
  return 0


class CurbGuard:
  def __init__(self):
    self.enabled = False
    self.rear = False          # FM_AngleCurbGuardRear: watch the inside rear sensors too
    self.limit = None          # the angle the command may not pass into the turn while holding
    self.sign = 0
    self.clear_frames = 0
    self.shaped = False        # the slow zone held the command back this frame
    self.limiting = False      # the hold keeps the command more than CURB_SAT_DEG short of the path
    self.returning = False
    self.return_frames = 0
    self.desired_last = 0.0
    self.slow_m, self.hold_m = CURB_SLOW_DEFAULT_M, CURB_HOLD_DEFAULT_M

  def set_distances(self, slow, hold) -> None:
    self.slow_m, self.hold_m = curb_distances(slow, hold)

  def _release(self, angle_active: bool) -> None:
    if (self.limit is not None or self.shaped) and angle_active:
      self.returning, self.return_frames = True, 0
    self.limit, self.sign, self.clear_frames, self.shaped = None, 0, 0, False

  def update(self, CS, angle_active: bool, desired_angle: float, apply_angle_last: float) -> float:
    """The angle to send before AdventurePilot's limits, given the angle asked for and the last angle sent."""
    path_step = desired_angle - self.desired_last
    self.desired_last = desired_angle
    apply_angle = self._guard(CS, angle_active, desired_angle, apply_angle_last, path_step)

    # ease back onto the path after a hold or the slow zone (no jump), following the path meanwhile
    if self.returning:
      if not angle_active:
        self.returning = False
      else:
        self.return_frames += 1
        follow = apply_angle_last + path_step
        eased = follow + float(np.clip(apply_angle - follow, -RETURN_RATE * DT, RETURN_RATE * DT))
        # never past the path: if this frame's move crosses it, stop on it
        apply_angle = apply_angle if (apply_angle - apply_angle_last) * (apply_angle - eased) <= 0.0 else eased
        if abs(desired_angle - apply_angle) < RETURN_DONE_DEG or self.return_frames >= RETURN_MAX_FRAMES:
          self.returning = False
    return apply_angle

  def _share(self, near: float) -> float:
    """How much of the path's step into the turn is allowed: 1 at the slow line or beyond, 0 at the hold distance."""
    return float(np.clip((near - self.hold_m) / (self.slow_m - self.hold_m), 0.0, 1.0))

  def _guard(self, CS, angle_active, desired_angle, apply_angle_last, path_step) -> float:
    self.limiting = False
    s = turn_sign(CS, desired_angle)
    if not (self.enabled and angle_active and s != 0 and CS.out.vEgoRaw < CURB_MAX_SPEED):
      self._release(angle_active)
      return desired_angle
    if s != self.sign:
      self._release(angle_active)
      self.sign = s
    sensors = getattr(CS, "park_sensors", None) or {}

    def nearest(keys):
      return min((d for d in (sensors.get(k, math.inf) for k in keys) if d >= CURB_MIN_VALID_M), default=math.inf)

    near, far_side = nearest(CURB_INSIDE[s]), nearest(CURB_INSIDE[-s])
    share = self._share(near)
    if self.rear and s * apply_angle_last >= REAR_MIN_ANGLE:
      # the outside rear joins the squeeze check only once the rear counts (else a car parked alongside would release
      # the front guard too)
      far_side = min(far_side, nearest(CURB_INSIDE_REAR[-s]))
      near_rear = nearest(CURB_INSIDE_REAR[s])
      near, share = min(near, near_rear), min(share, self._share(near_rear))
    if far_side < CURB_SQUEEZE_M:  # squeezed between two things: a wider turn is no better
      self._release(angle_active)
      self.sign = s
      return desired_angle
    if self.limit is None:
      if near < self.hold_m:
        self.limit = apply_angle_last
    else:
      self.clear_frames = self.clear_frames + 1 if near > self.hold_m + CURB_CLEAR_MARGIN_M else 0
      if self.clear_frames >= CURB_CLEAR_FRAMES:
        self._release(angle_active)
        self.sign = s
    if self.limit is not None:
      self.shaped = False
      if s * desired_angle > s * self.limit:
        self.limiting = s * (desired_angle - self.limit) > CURB_SAT_DEG
        return self.limit
      return desired_angle
    # slow zone: further in only by a share of the path's own step this frame; turning out is never held back
    if share < 1.0 and s * (desired_angle - apply_angle_last) > 0.0:
      self.shaped = True
      step_in = min(max(s * path_step, 0.0) * share, s * (desired_angle - apply_angle_last))
      return apply_angle_last + s * step_in
    if self.shaped and share >= 1.0:
      self.returning, self.return_frames = True, 0
    self.shaped = False
    return desired_angle
