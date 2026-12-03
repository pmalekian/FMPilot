"""
Rear-axle off-tracking compensation for the Rivian R1T and R1S, ported from Gerrylum's rx-wb-stg (ce7e5c82cf).

In a turn the rear axle cuts inside the front's path by r - sqrt(r^2 - L^2). This widens openpilot's turn by
gain times that cut-in, so the rear wheels clear the curb the front wheels cleared. A geometric estimate from
the wheelbase, not curb sensing. Off by default.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

import numpy as np

from openpilot.common.realtime import DT_CTRL

# FM Pilot "Off-Tracking Only Near a Curb" (FM_OfftrackNearCurbOnly, off by default, Dec 2026): the compensation widens
# every turn 3-8% (Dec 2), curb or not. With this on (and the compensation on), the widening is scaled by how close the
# inside rear park-assist sensors (side and corner, red panda bus 5, fmCarState.parkRear*) read: all of the gain at
# NEAR_FULL_M or closer, none from NEAR_NONE_M; the weight rises at WEIGHT_UP and falls at WEIGHT_DOWN per second, so the
# request never steps. Without fresh sensor data the compensation runs as set. Dec 2: the inside rear sensors saw
# something in 23 of 35 openpilot-steered turns, the closest 1.02 m, so it would hardly have widened (low curbs often
# don't show on them).
NEAR_PARAM = "FM_OfftrackNearCurbOnly"
NEAR_FULL_M = 0.6
NEAR_NONE_M = 1.2
WEIGHT_UP = 4.0    # 1/s
WEIGHT_DOWN = 1.0  # 1/s


def offtrack_curvature(curvature: float, wheelbase: float, gain: float) -> float:
  # FM Pilot: worked in curvature (k = 1/r) so a near-zero curvature can't blow up: r - sqrt(r^2 - L^2) = r * c with
  # c = 1 - sqrt(1 - (L*k)^2), written as (L*k)^2 / (1 + sqrt(1 - (L*k)^2)) to stay exact for small k. The radius form
  # squared r and raised OverflowError (crashing controlsd) for |k| below ~1e-154. Same result elsewhere: unchanged at
  # 0, NaN, inf and |L*k| >= 1 (the radius form's r <= L). Near-zero curvature crash fix from EVPilot a0500916
  # (Gerry / gerrylum, MIT), as carried on FM Pilot fm-dev-nav-settle.
  x = wheelbase * curvature
  if gain <= 0. or not math.isfinite(curvature) or abs(x) >= 1.:
    return curvature
  cut = x * x / (1. + math.sqrt(1. - x * x))
  return curvature / (1. + gain * cut)


class RivianOfftrack:
  def __init__(self, CP, params):
    # Takes the caller's Params, as lane centering does, so this stays testable off-device
    self.params = params
    self.wheelbase = CP.wheelbase  # the VIN-aware figure: 3.45 m on an R1T, 3.08 m otherwise
    self.is_rivian = CP.brand == 'rivian'
    self.gain = 0.0
    self.near_curb_only = False
    self.weight = 0.0  # Off-Tracking Only Near a Curb: share of the gain in use

  def get_params(self) -> None:
    self.near_curb_only = bool(self.params.get_bool(NEAR_PARAM)) if self.is_rivian else False
    if not self.is_rivian or not self.params.get_bool("RivianOfftrackCompensationEnabled"):
      self.gain = 0.0
      return
    gain = self.params.get("RivianOfftrackCompensationGain", return_default=True)
    self.gain = float(np.clip(gain, 0.0, 1.0))

  def update(self, desired_curvature: float, lat_active: bool, fm=None, fresh: bool = False) -> float:
    if not lat_active:
      self.weight = 0.0
      return desired_curvature
    gain = self.gain
    if self.near_curb_only and fm is not None and fresh and fm.parkFresh:
      # the inside of the turn: curvature is positive to the right
      inside = fm.parkRearRight if desired_curvature > 0.0 else fm.parkRearLeft
      target = float(np.interp(inside, [NEAR_FULL_M, NEAR_NONE_M], [1.0, 0.0]))
      rate = WEIGHT_UP if target > self.weight else WEIGHT_DOWN
      self.weight += float(np.clip(target - self.weight, -rate * DT_CTRL, rate * DT_CTRL))
      gain *= self.weight
    else:
      self.weight = 1.0
    return offtrack_curvature(desired_curvature, self.wheelbase, gain)
