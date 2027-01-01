"""
FM Pilot: Smooth Exit After a Correction (FM_SmoothExit, off by default).

When the driver tightens a turn and lets go, torque steers the way out: the wheel is further in than openpilot wants, so the request sits
at its limit. The request turns around only once the wheel is there, and by then the torque needs 0.2 to 0.6 s at the tune's step to come
off (drives of Dec 30, 2026: the wheel went a median 21 deg past openpilot's angle in 29 such turns, 1 deg in 15 that angle steered out).

This takes torque off the request in proportion to how fast the wheel turns, measured against how fast openpilot's own angle moves. The
torque comes off, and pushes back, before the wheel arrives. It goes in after the tune's low-pass, which would delay it, and before every
limit: the step per frame, the driver's torque, the cap and the real-time limit apply to what comes out as to any request.

It starts once the driver has pushed while torque steers, the push is over and the wheel is further in than openpilot wants. It ends when
the wheel has settled at openpilot's angle, or angle steers again. It never acts against a hand that pushes.

FM Pilot original (Dec 31, 2026).
"""
import math

from opendbc.car import DT_CTRL
from opendbc.car.rivian.fm_driver_torque import DriverTorqueObserver

PARAM = "FM_SmoothExit"
DAMPING = 4.0                 # counts per deg/s
MAX_DAMPING = 800.0           # counts: more than a pinned request (508), so that it can push back
MAX_SPEED = 13.0              # m/s, turns only
PUSH_TORQUE = 1.25            # Nm of the driver's own (fm_overlap.IMPULSE_DEADBAND)
PUSH_OVER_TIME = 0.065        # s below it: half a swing of the wheel on its torsion bar (8 Hz), which can hide the hand on a jerky push
START_GAP_DEG = 8.0           # the wheel is this much further in than openpilot's angle
SETTLED_GAP_DEG = 4.0
SETTLED_RATE = 15.0           # deg/s
SETTLED_TIME = 0.3            # s
RATE_RC = 0.02                # s, low-pass on the wheel's speed
TARGET_RATE_RC = 0.15         # s, on the speed of openpilot's angle: it comes in 20 Hz steps
MAX_TARGET_RATE = 200.0       # deg/s
FADE_TIME = 0.1               # s, in and out


class SmoothExit:
  def __init__(self):
    self.enabled = False
    self.damped = 0.0           # counts taken off this frame's request, positive left
    self.reset()

  def reset(self):
    self.observer = DriverTorqueObserver()
    self.pushed = False         # the driver has pushed since torque took the wheel
    self.quiet_time = 0.0       # s without a push
    self.exiting = False
    self.weight = 0.0
    self.rate = 0.0
    self.target_rate = 0.0
    self.target_last: float | None = None
    self.settled_time = 0.0
    self.damped = 0.0

  def update(self, CS, torque_steers: bool, desired_angle: float) -> None:
    """Every frame. torque_steers: torque has the wheel. desired_angle: openpilot's, deg, positive left."""
    if not self.enabled:
      if self.target_last is not None:
        self.reset()
      return
    wheel = CS.out.steeringAngleDeg
    self.quiet_time = 0.0 if abs(self.observer.update(wheel, CS.out.steeringTorque)) > PUSH_TORQUE else self.quiet_time + DT_CTRL
    pushing = self.quiet_time < PUSH_OVER_TIME
    self.rate += (CS.out.steeringRateDeg - self.rate) * DT_CTRL / (RATE_RC + DT_CTRL)
    moved = 0.0 if self.target_last is None else (desired_angle - self.target_last) / DT_CTRL
    self.target_rate += (moved - self.target_rate) * DT_CTRL / (TARGET_RATE_RC + DT_CTRL)
    self.target_last = desired_angle

    if not torque_steers or CS.out.vEgoRaw > MAX_SPEED:
      self.pushed = self.exiting = False
      self.weight = self.settled_time = self.damped = 0.0
      return
    self.pushed = self.pushed or pushing
    further_in = (wheel - desired_angle) * math.copysign(1.0, wheel)
    if self.pushed and not pushing and further_in > START_GAP_DEG:
      self.exiting = True
    settled = abs(wheel - desired_angle) < SETTLED_GAP_DEG and abs(self.rate) < SETTLED_RATE
    self.settled_time = self.settled_time + DT_CTRL if settled else 0.0
    if self.exiting and self.settled_time >= SETTLED_TIME:
      self.pushed = self.exiting = False
    step = DT_CTRL / FADE_TIME
    self.weight = min(self.weight + step, 1.0) if self.exiting and not pushing else max(self.weight - step, 0.0)

  def shape(self, request: int) -> int:
    """The torque request in counts, positive left, with the damping taken off."""
    self.damped = 0.0
    if self.weight <= 0.0:
      return request
    against = self.rate - max(-MAX_TARGET_RATE, min(MAX_TARGET_RATE, self.target_rate))
    self.damped = self.weight * max(-MAX_DAMPING, min(MAX_DAMPING, DAMPING * against))
    return int(round(request - self.damped))
