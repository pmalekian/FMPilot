"""EVPilot's Set Speed Assist on the Rivian R1 Gen 1, in place of StarPilot's clear-road boost (Add Extra Boost).

StarPilot's boost (encouragement.py) needs a road clear of slower cars for over a second, so behind a slower car far ahead
it adds nothing: on route 0000001a (Dec 24, 2026) the truck fell to 36 mph, 215 ft behind a car doing 40 with 50 set. This
one raises the model's request toward the cruise ramp with a lead too, and leaves the lead to the lead MPC, which stays in
the planner's min().

From EVPilot (evpilotgo/openpilot bff1afbd9 and e32b39a27, Oct-Dec 2026, MIT) through FM Pilot's AdventurePilot build
(opendbc/sunnypilot set_speed_assist.py). FM Pilot: `blocked` and `reset` for StarPilot's planner, and the personality
boost strength can lower the cap; the grace's floor is the truck's own accel, not the model's, so an engagement never rides
through the model's hard braking.
"""
import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

MAX_BOOST = (0.7, 0.5, 0.3)  # m/s^2 above the model, by driving personality: aggressive, standard, relaxed
MIN_SPEED = 5 * CV.MPH_TO_MS
LAT_ACCEL_FADE, MAX_LAT_ACCEL = 0.5, 1.0  # m/s^2, the cap shrinks to 0 through a turn, off above
MODEL_SLOWING, MODEL_BRAKING = -0.1, -0.5  # m/s^2, the cap shrinks from full at a -0.1 model slow-down to 0 at -0.5
RAMP_UP, RAMP_DOWN = 0.5, 1.5  # m/s^3
GRACE, GRACE_MARGIN, GRACE_JERK = 3., 0.5, 1.2  # s, m/s^2 of extra model braking it rides through, m/s^3


def supported(cp) -> bool:
  if cp.brand != 'rivian' or not cp.openpilotLongitudinalControl or cp.passive or cp.dashcamOnly or cp.notCar:
    return False
  from opendbc.car.rivian.values import base_gen1
  return bool(base_gen1(cp))


class SetSpeedAssist:
  """Raises only the model's accel toward the cruise ramp, which tapers to 0 at the set speed. Lead MPC and cruise stay in
  the planner's min(), model braking wins."""
  def __init__(self):
    self.reset(engaged=False)

  def reset(self, *, engaged: bool) -> None:
    self.boost = 0.
    self.engaged, self.grace, self.floor, self.ramp = engaged, 0., 0., 0.

  def update(self, sm, a_e2e: float, a_cruise: float, curve_offset: float = 0., *, blocked: bool = False, scale: float = 1.) -> float:
    cs, action, engaged = sm['carState'], sm['modelV2'].action, sm['selfdriveState'].enabled
    if blocked:
      self.reset(engaged=engaged)
      return a_e2e
    v, a_ego = cs.vEgo, cs.aEgo
    lat_accel = abs(action.desiredCurvature) * v ** 2
    # curve_offset < 0: the planner's curve slowdown is on, so leave it to the model like a turn
    ok = engaged and not action.shouldStop and lat_accel < MAX_LAT_ACCEL and curve_offset >= 0.
    allowed = ok and v > MIN_SPEED

    # Grace: at an engage the model carries the slowdown in progress forward and deepens it at first. For a few seconds a
    # ramp from the truck's accel up to the cruise ramp leads instead, while the model brakes no harder than the truck was
    # then plus a margin; harder braking or a stop hands back at once.
    if engaged and not self.engaged:
      self.grace, self.floor, self.ramp = GRACE, a_ego - GRACE_MARGIN, a_ego
    self.engaged, self.grace = engaged, self.grace - DT_MDL if allowed and a_e2e >= self.floor else 0.
    if self.grace > 0 and a_e2e < MODEL_SLOWING:  # carried as a boost, so it hands back smoothly once the braking fades out
      self.ramp = min(self.ramp + GRACE_JERK * DT_MDL, a_cruise)
      self.boost = max(self.ramp - a_e2e, 0.)
      return a_e2e + self.boost

    if a_e2e < MODEL_BRAKING or action.shouldStop:
      self.boost = 0.
    else:
      # Proportional, not cutoffs: the model slows a little as the boost speeds it past what it wants, and hard gates pulsed
      cap = MAX_BOOST[sm['selfdriveState'].personality.raw] * min(1., max(0., scale))
      cap *= float(np.interp(a_e2e, [MODEL_BRAKING, MODEL_SLOWING], [0., 1.]) *
                   np.interp(lat_accel, [LAT_ACCEL_FADE, MAX_LAT_ACCEL], [1., 0.]))
      target = float(np.clip(a_cruise - a_e2e, 0., cap)) if allowed else 0.
      self.boost = float(np.clip(target, self.boost - RAMP_DOWN * DT_MDL, self.boost + RAMP_UP * DT_MDL))
    return a_e2e + self.boost
