"""
Rear-axle off-tracking compensation for the Rivian R1T and R1S, ported from Gerrylum's rx-wb-stg (ce7e5c82cf).

In a turn the rear axle cuts inside the front's path by r - sqrt(r^2 - L^2). This widens openpilot's turn by
gain times that cut-in, so the rear wheels clear the curb the front wheels cleared. A geometric estimate from
the wheelbase, not curb sensing. Off by default.

FM Pilot: both settings can be changed while driving. controlsd re-reads them once a second, and the gain in use moves
toward the new value at OFFTRACK_GAIN_RAMP per second (a full 0 <-> 1 change, including the toggle, takes 1 s), so a
change mid-turn widens or narrows the turn gradually instead of stepping the curvature request.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

import numpy as np

from openpilot.common.realtime import DT_CTRL

OFFTRACK_GAIN_RAMP = 1.0  # gain per second


def offtrack_curvature(curvature: float, wheelbase: float, gain: float) -> float:
  # The guard is unchanged: 1/|k| never raises (it is inf for a subnormal k and nan for nan), so the same curvatures
  # are left alone as before.
  radius = 1. / abs(curvature) if curvature else math.inf
  if gain <= 0. or not wheelbase < radius < math.inf:
    return curvature
  # EVPilot (Gerrylum, a05009167): worked in curvature (k = 1/r) so a near-zero curvature can't blow up. The cut-in is
  # r - sqrt(r^2 - L^2) = r * c with c = 1 - sqrt(1 - (L*k)^2), written as (L*k)^2 / (1 + sqrt(1 - (L*k)^2)) to stay
  # exact for small k; 1 / (r + gain * r * c) = k / (1 + gain * c). The old radius form squared r and raised
  # OverflowError (crashing controlsd) for |k| below ~1e-154.
  x = wheelbase * curvature
  cut = x * x / (1. + math.sqrt(max(0., 1. - x * x)))
  return curvature / (1. + gain * cut)


class RivianOfftrack:
  def __init__(self, CP, params):
    # Takes the caller's Params, as lane centering does, so this stays testable off-device
    self.params = params
    self.wheelbase = CP.wheelbase  # the VIN-aware figure: 3.45 m on an R1T, 3.08 m otherwise
    self.is_rivian = CP.brand == 'rivian'
    self.gain = 0.0         # the gain in use (ramped)
    self.gain_target = 0.0  # what the settings ask for (0 while off)
    self._read = False

  def get_params(self) -> None:
    if not self.is_rivian or not self.params.get_bool("RivianOfftrackCompensationEnabled"):
      target = 0.0
    else:
      gain = self.params.get("RivianOfftrackCompensationGain", return_default=True)
      target = float(np.clip(gain, 0.0, 1.0))
    self.gain_target = target
    if not self._read:  # the drive starts with the stored settings, no ramp
      self.gain = target
      self._read = True

  def update(self, desired_curvature: float, lat_active: bool) -> float:
    # a mid-drive change ramps (lateral on or off); an unchanged setting leaves the gain exactly as read
    step = OFFTRACK_GAIN_RAMP * DT_CTRL
    self.gain = min(max(self.gain_target, self.gain - step), self.gain + step)
    if not lat_active:
      return desired_curvature
    return offtrack_curvature(desired_curvature, self.wheelbase, self.gain)
