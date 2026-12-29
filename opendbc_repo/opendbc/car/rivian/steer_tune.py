"""Driver-selectable steering tunes for a Rivian's torque channel, on any harness: the primary steering on torque
control, and the fallback / hand-over torque on the angle harness.

The settings offer a preset (Stock / Highway / Aggressive / Custom / FM Max). Custom exposes five settings:
  low-speed boost   0-100 %  moves the 9 and 13 m/s points of the torque cap from stock toward the ceiling
  highway boost     0-100 %  moves the 25 and 27 m/s points the same way (the lookup blends between them)
  step up           3-4      torque increase per 10 ms frame
  step down         5-7      torque decrease per 10 ms frame
  smoothing         on/off   the curvature smoothing and crawl hold the angle harness uses (values.py); the angle
                    harness has its own switches for those and ignores this one
On the angle harness Highway and Custom are not offered and drive as Stock (resolve).

Every tune except FM Max stays at or below CEILING, the last limits from the 2026 R1T tuning work (p90-sized low/mid
cap, highway floored at stock + 10 %, rates 4/7). Going past stock sets RivianSafetyFlagsSP.EXTENDED_TORQUE, and the
panda then allows exactly the ceiling (rivian.h RIVIAN_EXTENDED_STEERING_LIMITS); without the flag it keeps the stock limits,
and so does the controller (for_controller), whatever the settings say.

FM Max has its own panda flag, RivianSafetyFlagsSP.FM_MAX_TORQUE, and its own panda limits; it is not an extended tune.
It keeps the stock scale (what a request of 1.0 means, so the loop gain below saturation is stock) and raises only the
cap: up to 580 at 9 m/s and below, back to stock from 17 m/s. The torque controller reaches the part above the scale by
asking for more than 1.0, up to `headroom` (controller_headroom).
FM Max is from FM Pilot (Frankie Malekian): its StarPilot port's TorqueTune("FM Max") and fm-dev-sync-a's
fm_torque_mode; the high curve's shape is from AdventurePilot 5270cbba (Uncle-Tony, MIT).
"""
from dataclasses import dataclass
from collections.abc import Callable
from typing import Any

import numpy as np

from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.rivian.values import CarControllerParams
from opendbc.sunnypilot.car.rivian.values import RivianSafetyFlagsSP

PARAM_PRESET = "RivianSteerTune"
PARAM_LOW_BOOST = "RivianSteerLowBoost"
PARAM_HIGH_BOOST = "RivianSteerHighBoost"
PARAM_DELTA_UP = "RivianSteerDeltaUp"
PARAM_DELTA_DOWN = "RivianSteerDeltaDown"
PARAM_SMOOTHING = "RivianSteerSmoothing"
PARAMS = (PARAM_PRESET, PARAM_LOW_BOOST, PARAM_HIGH_BOOST, PARAM_DELTA_UP, PARAM_DELTA_DOWN, PARAM_SMOOTHING)

PRESET_STOCK, PRESET_HIGHWAY, PRESET_AGGRESSIVE, PRESET_CUSTOM, PRESET_FM_MAX = 0, 1, 2, 3, 4
# Not on the angle harness. These two can step down 5 or 6 a frame, but once the driver's torque lowers the limit the
# panda's extended limits want the full 7: it refuses the frame when the driver fights the wheel hard. Aggressive steps
# down 7 and FM Max has its own panda limits.
ANGLE_HARNESS_EXCLUDED = (PRESET_HIGHWAY, PRESET_CUSTOM)

LOOKUP_BP = tuple(CarControllerParams.STEER_MAX_LOOKUP[0])  # 9, 13, 25, 27 m/s
STOCK_V = tuple(CarControllerParams.STEER_MAX_LOOKUP[1])    # 385, 350, 295, 275
CEILING_V = (440, 420, 325, 305)
LOW_POINTS = (0, 1)   # 9 and 13 m/s: the low-speed boost
HIGH_POINTS = (2, 3)  # 25 and 27 m/s: the highway boost
DELTA_UP_RANGE = (CarControllerParams.STEER_DELTA_UP, 4)        # 3-4
DELTA_DOWN_RANGE = (CarControllerParams.STEER_DELTA_DOWN, 7)    # 5-7
# low-pass on the requested torque for every extended tune, rc (s) by speed (m/s): the 2026 aggressive tune's filter,
# which that tune was driven with. The torque controller's output is scaled by the cap, so a higher cap is also a
# higher loop gain; unfiltered, the extended tunes chatter at low and mid speed (seen at 11-16 m/s on Aggressive,
# 2026-12). Off from 20 m/s, where the cap barely moves. Never on FM Max: it is not extended and its loop gain is stock.
TORQUE_FILTER_RC = ((5., 10., 20.), (0.2, 0.1, 0.0))
FAST_RAMP_MAX_SPEED = 25 * CV.MPH_TO_MS  # delta_up_fast applies below this (the FM Max panda allows it below 12.5 m/s)
FM_MAX_HIGH_LOOKUP = ((9., 17., 25., 27.), (580, 332, 295, 275))  # the cap is the larger of this and the scale


@dataclass(frozen=True)
class SteerTune:
  low_boost: int = 0
  high_boost: int = 0
  delta_up: int = DELTA_UP_RANGE[0]
  delta_down: int = DELTA_DOWN_RANGE[0]
  smoothing: bool = False
  high: tuple[tuple[float, ...], tuple[int, ...]] | None = None  # a cap above the scale; None: cap = scale
  delta_up_fast: int | None = None  # step up below FAST_RAMP_MAX_SPEED; None: delta_up at every speed
  high_angle_cap: float = 0.95      # fraction of the cap past 90 deg of wheel, where the rack is saturated
  fm_max: bool = False              # needs the panda's FM Max limits (FM_MAX_TORQUE), not the extended ones

  @property
  def lookup(self) -> tuple[tuple[float, ...], tuple[int, ...]]:
    """The scale curve: the torque a request of 1.0 means, by speed. Also the cap, unless `high` raises it."""
    v = []
    for i, (stock, ceiling) in enumerate(zip(STOCK_V, CEILING_V, strict=True)):
      boost = self.low_boost if i in LOW_POINTS else self.high_boost
      v.append(stock + round((ceiling - stock) * boost / 100))
    return LOOKUP_BP, tuple(v)

  @property
  def extended(self) -> bool:
    """Needs the panda's extended limits: anything past stock torque or rates (smoothing alone does not)."""
    return bool(self.low_boost or self.high_boost or self.delta_up != DELTA_UP_RANGE[0] or self.delta_down != DELTA_DOWN_RANGE[0])

  def steer_scale(self, v_ego_raw: float) -> int:
    """The torque a request of 1.0 means at this speed; applied torque is normalized by this, never by the cap."""
    return round(float(np.interp(v_ego_raw, *self.lookup)))

  def steer_cap(self, v_ego_raw: float) -> int:
    """The most torque sent at this speed."""
    scale = self.steer_scale(v_ego_raw)
    if self.high is None:
      return scale
    return max(scale, round(float(np.interp(v_ego_raw, *self.high))))

  def headroom(self, v_ego_raw: float) -> float:
    """The largest request that still adds torque: cap / scale, 1.0 for every tune without `high`."""
    return self.steer_cap(v_ego_raw) / max(self.steer_scale(v_ego_raw), 1)

  def steer_delta_up(self, v_ego_raw: float) -> int:
    """Torque increase per frame at this speed."""
    if self.delta_up_fast is not None and v_ego_raw < FAST_RAMP_MAX_SPEED:
      return self.delta_up_fast
    return self.delta_up


STOCK = SteerTune()
PRESETS = {
  PRESET_STOCK: STOCK,
  # the measured win from the tuning work: highway under-steer gone, nothing changed at low speed
  PRESET_HIGHWAY: SteerTune(high_boost=100),
  # the whole ceiling, with the smoothing for the low-speed oscillation the faster rates make more visible
  PRESET_AGGRESSIVE: SteerTune(low_boost=100, high_boost=100, delta_up=DELTA_UP_RANGE[1], delta_down=DELTA_DOWN_RANGE[1], smoothing=True),
  # stock scale and rates, more torque and a faster ramp at low speed
  PRESET_FM_MAX: SteerTune(high=FM_MAX_HIGH_LOOKUP, delta_up_fast=5, high_angle_cap=1.0, fm_max=True),
}


def _int(value: Any, default: int) -> int:
  if isinstance(value, bytes):
    value = value.decode()
  try:
    return int(value)
  except (TypeError, ValueError):
    return default


def _bool(value: Any) -> bool:
  if isinstance(value, bytes):
    value = value.decode()
  return value is True or str(value) in ("1", "True", "true")


def _clip(value: int, lo: int, hi: int) -> int:
  return max(lo, min(hi, value))


def resolve(get: Callable[[str], Any], angle_harness: bool = False) -> SteerTune:
  """The tune the settings ask for, clipped to the allowed ranges. `get(key)` returns the stored value or None.
  The panda flag (sunnypilot interfaces) and the car controller (for_controller) both come from here."""
  preset = _int(get(PARAM_PRESET), PRESET_STOCK)
  if angle_harness and preset in ANGLE_HARNESS_EXCLUDED:
    return STOCK
  if preset != PRESET_CUSTOM:
    return PRESETS.get(preset, STOCK)
  return SteerTune(
    low_boost=_clip(_int(get(PARAM_LOW_BOOST), 0), 0, 100),
    high_boost=_clip(_int(get(PARAM_HIGH_BOOST), 0), 0, 100),
    delta_up=_clip(_int(get(PARAM_DELTA_UP), DELTA_UP_RANGE[0]), *DELTA_UP_RANGE),
    delta_down=_clip(_int(get(PARAM_DELTA_DOWN), DELTA_DOWN_RANGE[0]), *DELTA_DOWN_RANGE),
    smoothing=_bool(get(PARAM_SMOOTHING)),
  )


def for_controller(extended_allowed: bool, get: Callable[[str], Any] | None, fm_max_allowed: bool = False,
                   angle_harness: bool = False) -> SteerTune:
  """The tune the controller may use: the settings' only when the panda has that tune's limits for this drive, otherwise
  stock torque and rates (the panda would refuse anything more). The panda uses its stock limits when both flags are
  set, so that is stock here too."""
  if get is None:
    return STOCK
  tune = resolve(get, angle_harness)
  both = extended_allowed and fm_max_allowed
  if (tune.extended and (both or not extended_allowed)) or (tune.fm_max and (both or not fm_max_allowed)):
    return SteerTune(smoothing=tune.smoothing)
  return tune


def controller_headroom(CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> Callable[[float], float]:
  """The largest torque request by vEgoRaw for this drive's torque controller: FM Max's headroom when card set its panda
  flag alone, 1.0 at every speed otherwise (both flags set mean stock limits, as in for_controller and the panda)."""
  if CP.brand == 'rivian' and CP.steerControlType == structs.CarParams.SteerControlType.torque:
    flags = CP_SP.safetyParam & (RivianSafetyFlagsSP.EXTENDED_TORQUE | RivianSafetyFlagsSP.FM_MAX_TORQUE)
    if flags == RivianSafetyFlagsSP.FM_MAX_TORQUE:
      return PRESETS[PRESET_FM_MAX].headroom
  return lambda v_ego_raw: 1.0
