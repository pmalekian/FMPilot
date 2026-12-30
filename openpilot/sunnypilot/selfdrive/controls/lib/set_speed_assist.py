"""
EVPilot's Set Speed Assist (FM_SetSpeedAssist): speeds up toward the set speed when only the driving model holds the car back.

Copyright (c) 2020, Comma.ai, Inc.
SPDX-License-Identifier: MIT
Copyright (c) 2024, Haibin Wen, SUNNYPILOT LLC (custom MIT license, LICENSE.md):
"This software is licensed under a custom license requiring permission for use."

Ported for FM Pilot from EVPilot (evpilotgo/openpilot), dev 69daa3ad12, sunnypilot/selfdrive/controls/lib/set_speed_assist.py, with
its constants. What differs, all but the last from FM Pilot's StarPilot port (af2b9153d4, 14992f50a6):
- A gas override, or a setting switched while driving, is not a new engagement: no engage grace after it (pause).
- The floor of the engage grace is the truck's own accel - 0.5. EVPilot takes the lower of the truck's and the model's, so an
  engagement could ride through the model's hard braking.
- The engage grace is a setting of its own (FM_SetSpeedAssistEngageGrace).
- A frame with a value that isn't finite is left alone. It would stay in the boost until the next disengagement.
"""
import math

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

MAX_BOOST = (0.7, 0.5, 0.3)  # m/s^2 above the model, by driving personality: aggressive, standard, relaxed. comma's accel boost counts toward it
MIN_SPEED = 5 * CV.MPH_TO_MS
LAT_ACCEL_FADE, MAX_LAT_ACCEL = 0.5, 1.0  # m/s^2, the cap shrinks to 0 through a turn, off above
MODEL_SLOWING, MODEL_BRAKING = -0.1, -0.5  # m/s^2, the cap shrinks from full at a -0.1 model slow-down to 0 at -0.5, braking drops it at once
RAMP_UP, RAMP_DOWN = 0.5, 1.5  # m/s^3
GRACE, GRACE_MARGIN, GRACE_JERK = 3., 0.5, 1.2  # s, m/s^2 of extra model braking it rides through, m/s^3, see update

# longitudinalPlanSP.fmSetSpeedAssistState
OFF, WAITING, BOOSTING, ENGAGE_GRACE = range(4)


class SetSpeedAssist:
  """Raises only the model's accel toward the cruise ramp, which tapers to 0 at the set speed. Lead MPC and cruise stay in the
  planner's min(), model braking wins."""
  def __init__(self):
    self.enabled, self.engage_grace = False, True
    self.pause(engaged=False)

  @property
  def in_use(self) -> bool:
    """On, or just switched off with the boost still ramping down."""
    return self.enabled or self.boost > 0.

  @property
  def state(self) -> int:
    if self.in_grace:
      return ENGAGE_GRACE
    if self.boost > 0.:
      return BOOSTING
    return WAITING if self.enabled else OFF

  def pause(self, *, engaged: bool) -> None:
    """No boost while the model's request isn't used. engaged: speed control is on, so what follows is not a new engagement."""
    self.boost, self.in_grace = 0., False
    self.engaged, self.grace, self.floor, self.ramp = engaged, 0., 0., 0.

  def update(self, sm, a_e2e: float, a_cruise: float, curve_offset: float = 0., boosted: float = 0.) -> float:
    """boosted: the part of a_e2e that comma's personality accel boost already added."""
    cs, action, engaged = sm['carState'], sm['modelV2'].action, sm['selfdriveState'].enabled
    v, a_ego = cs.vEgo, cs.aEgo
    lat_accel = abs(action.desiredCurvature) * v ** 2
    if not all(map(math.isfinite, (a_e2e, a_cruise, curve_offset, boosted, a_ego, lat_accel))):
      self.pause(engaged=engaged)
      return a_e2e

    # curve_offset < 0: the planner's curve slowdown is on, so leave it to the model like a turn
    ok = self.enabled and engaged and not action.shouldStop and lat_accel < MAX_LAT_ACCEL and curve_offset >= 0.
    allowed = ok and v > MIN_SPEED

    # Grace: at an engage the model carries the slowdown in progress forward and deepens it at first. For a few seconds a ramp
    # from the truck's accel up to the cruise ramp leads instead, while the model brakes no harder than the truck was then plus
    # a margin; harder braking or a stop hands back at once.
    # There is no grace when a lead leaves: it assumed the model was braking for that car, but it may be braking for something
    # else. EVPilot's route fc7a/00000106: a 0.5 s phantom lead (wet road at night) left while the model braked for a red light,
    # and the grace sped the truck up 45 -> 51 mph toward it.
    if engaged and not self.engaged:
      self.grace, self.floor, self.ramp = GRACE, a_ego - GRACE_MARGIN, a_ego
    self.engaged, self.grace = engaged, self.grace - DT_MDL if allowed and self.engage_grace and a_e2e >= self.floor else 0.
    self.in_grace = self.grace > 0 and a_e2e < MODEL_SLOWING
    if self.in_grace:  # carried as a boost, so it hands back to the model smoothly once the braking fades out
      self.ramp = min(self.ramp + GRACE_JERK * DT_MDL, a_cruise)
      self.boost = max(self.ramp - a_e2e, 0.)
      return a_e2e + self.boost

    if a_e2e < MODEL_BRAKING or action.shouldStop:
      self.boost = 0.
    else:
      # Proportional, not cutoffs: the model slows a little as the boost speeds it past what it wants, and hard gates there and in turns pulsed
      cap = MAX_BOOST[sm['selfdriveState'].personality.raw] * float(np.interp(a_e2e, [MODEL_BRAKING, MODEL_SLOWING], [0., 1.]) *
                                                                    np.interp(lat_accel, [LAT_ACCEL_FADE, MAX_LAT_ACCEL], [1., 0.]))
      cap = max(cap - boosted, 0.)  # top up to the cap, don't stack on comma's boost
      target = float(np.clip(a_cruise - a_e2e, 0., cap)) if allowed else 0.
      self.boost = float(np.clip(target, self.boost - RAMP_DOWN * DT_MDL, self.boost + RAMP_UP * DT_MDL))
    return a_e2e + self.boost
