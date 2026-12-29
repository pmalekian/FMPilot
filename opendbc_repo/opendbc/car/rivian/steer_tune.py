"""Driver-selectable steering tunes for a Rivian's torque channel, on any harness: the primary steering on torque
control, and the fallback / hand-over torque on the angle harness.

The settings offer a preset (Stock / Highway / Aggressive / Custom / FM Max / FM Max v2). Custom exposes five settings:
  low-speed boost   0-100 %  moves the 9 and 13 m/s points of the torque cap from stock toward the ceiling
  highway boost     0-100 %  moves the 25 and 27 m/s points the same way (the lookup blends between them)
  step up           3-4      torque increase per 10 ms frame
  step down         5-7      torque decrease per 10 ms frame
  smoothing         on/off   the curvature smoothing and crawl hold the angle harness uses (values.py); the angle
                    harness has its own switches for those and ignores this one

Every tune except the two FM Max ones stays at or below CEILING, the last limits from the 2026 R1T tuning work (p90-sized low/mid
cap, highway floored at stock + 10 %, rates 4/7). Going past stock sets RivianSafetyFlagsSP.EXTENDED_TORQUE, and the
panda then allows exactly the ceiling (rivian.h RIVIAN_EXTENDED_STEERING_LIMITS); without the flag it keeps the stock limits,
and so does the controller (for_drive), whatever the settings say. The panda's step down is always the ceiling's 7
there: once the driver's torque lowers its limit it refuses a slower release, so ext_controller releases at 7 in that case
(panda_driver_release) while a tune with a step down of 5 or 6 keeps its own step everywhere else.

FM Max has its own panda flag, RivianSafetyFlagsSP.FM_MAX_TORQUE, and its own panda limits; it is not an extended tune.
It keeps the stock scale (what a request of 1.0 means, so the loop gain below saturation is stock) and raises only the
cap: up to 580 at 9 m/s and below, back to stock from 17 m/s. The torque controller reaches the part above the scale by
asking for more than 1.0, up to `headroom` (controller_headroom).
FM Max v2 is Aggressive (scale, step down, low-pass) with FM Max's cap curve, fast ramp and high-angle factor on top, and
a third panda flag and set of limits, RivianSafetyFlagsSP.FM_MAX_V2_TORQUE.
One panda flag at most: any two of the three mean stock limits, in the panda and here (torque_flag).
FM Max is from FM Pilot (Frankie Malekian): its StarPilot port's TorqueTune("FM Max") and fm-dev-sync-a's
fm_torque_mode; the high curve's shape is from AdventurePilot 5270cbba (Uncle-Tony, MIT).
"""
from dataclasses import dataclass, replace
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

PRESET_STOCK, PRESET_HIGHWAY, PRESET_AGGRESSIVE, PRESET_CUSTOM, PRESET_FM_MAX, PRESET_FM_MAX_V2 = 0, 1, 2, 3, 4, 5

LOOKUP_BP = tuple(CarControllerParams.STEER_MAX_LOOKUP[0])  # 9, 13, 25, 27 m/s
STOCK_V = tuple(CarControllerParams.STEER_MAX_LOOKUP[1])    # 385, 350, 295, 275
CEILING_V = (440, 420, 325, 305)
LOW_POINTS = (0, 1)   # 9 and 13 m/s: the low-speed boost
HIGH_POINTS = (2, 3)  # 25 and 27 m/s: the highway boost
DELTA_UP_RANGE = (CarControllerParams.STEER_DELTA_UP, 4)        # 3-4
DELTA_DOWN_RANGE = (CarControllerParams.STEER_DELTA_DOWN, 7)    # 5-7
# low-pass on the requested torque for every extended tune and FM Max v2, rc (s) by speed (m/s): the 2026 aggressive tune's filter,
# which that tune was driven with. The torque controller's output is scaled by the cap, so a higher cap is also a
# higher loop gain; unfiltered, the extended tunes chatter at low and mid speed (seen at 11-16 m/s on Aggressive,
# 2026-12). Off from 20 m/s, where the cap barely moves. Never on FM Max: its loop gain is stock.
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
  low_pass: bool = False            # TORQUE_FILTER_RC on a tune that is not extended
  own_flag: int = 0                 # RivianSafetyFlagsSP bit of a tune with panda limits of its own, instead of the extended ones

  @property
  def lookup(self) -> tuple[tuple[float, ...], tuple[int, ...]]:
    """The scale curve: the torque a request of 1.0 means, by speed. Also the cap, unless `high` raises it."""
    v = []
    for i, (stock, ceiling) in enumerate(zip(STOCK_V, CEILING_V, strict=True)):
      boost = self.low_boost if i in LOW_POINTS else self.high_boost
      v.append(stock + round((ceiling - stock) * boost / 100))
    return LOOKUP_BP, tuple(v)

  @property
  def scale_code(self) -> int:
    """The scale curve as one number: 0 for stock's, a different one for every curve up to the ceiling. The learned torque
    values are kept by it (torqued)."""
    code = 0
    for value, stock, ceiling in zip(self.lookup[1], STOCK_V, CEILING_V, strict=True):
      code = code * (ceiling - stock + 1) + value - stock
    return code

  @property
  def extended(self) -> bool:
    """Needs the panda's extended limits: anything past stock torque or rates (smoothing alone does not)."""
    past_stock = self.low_boost or self.high_boost or self.delta_up != DELTA_UP_RANGE[0] or self.delta_down != DELTA_DOWN_RANGE[0]
    return bool(past_stock) and not self.fm_max

  @property
  def fm_max(self) -> bool:
    """One of the two FM Max tunes: panda limits of its own, and more than a request of 1.0 at low speed."""
    return self.own_flag != 0

  @property
  def safety_flag(self) -> int:
    """The RivianSafetyFlagsSP bit that gives the panda this tune's limits, 0 for the stock ones."""
    return self.own_flag or (RivianSafetyFlagsSP.EXTENDED_TORQUE if self.extended else 0)

  @property
  def filtered(self) -> bool:
    """The torque request goes through the low-pass (TORQUE_FILTER_RC)."""
    return self.extended or self.low_pass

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
# the whole ceiling, with the smoothing for the low-speed oscillation the faster rates make more visible
AGGRESSIVE = SteerTune(low_boost=100, high_boost=100, delta_up=DELTA_UP_RANGE[1], delta_down=DELTA_DOWN_RANGE[1], smoothing=True)
PRESETS = {
  PRESET_STOCK: STOCK,
  # the measured win from the tuning work: highway under-steer gone, nothing changed at low speed
  PRESET_HIGHWAY: SteerTune(high_boost=100),
  PRESET_AGGRESSIVE: AGGRESSIVE,
  # stock scale and rates, more torque and a faster ramp at low speed
  PRESET_FM_MAX: SteerTune(high=FM_MAX_HIGH_LOOKUP, delta_up_fast=5, high_angle_cap=1.0, own_flag=RivianSafetyFlagsSP.FM_MAX_TORQUE),
  # the same on top of Aggressive instead of stock
  PRESET_FM_MAX_V2: replace(AGGRESSIVE, high=FM_MAX_HIGH_LOOKUP, delta_up_fast=5, high_angle_cap=1.0, low_pass=True,
                            own_flag=RivianSafetyFlagsSP.FM_MAX_V2_TORQUE),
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


def custom(get: Callable[[str], Any]) -> SteerTune:
  """The Custom tune as its settings stand, clipped to the allowed ranges."""
  return SteerTune(
    low_boost=_clip(_int(get(PARAM_LOW_BOOST), 0), 0, 100),
    high_boost=_clip(_int(get(PARAM_HIGH_BOOST), 0), 0, 100),
    delta_up=_clip(_int(get(PARAM_DELTA_UP), DELTA_UP_RANGE[0]), *DELTA_UP_RANGE),
    delta_down=_clip(_int(get(PARAM_DELTA_DOWN), DELTA_DOWN_RANGE[0]), *DELTA_DOWN_RANGE),
    smoothing=_bool(get(PARAM_SMOOTHING)),
  )


def resolve(get: Callable[[str], Any]) -> SteerTune:
  """The tune the settings ask for. `get(key)` returns the stored value or None. The panda flag (sunnypilot interfaces)
  and the car controller (for_drive) both come from here."""
  preset = _int(get(PARAM_PRESET), PRESET_STOCK)
  return custom(get) if preset == PRESET_CUSTOM else PRESETS.get(preset, STOCK)


def torque_flag(safety_param: int) -> int:
  """The one torque limits flag set in the sunnypilot safety param. 0, the stock limits, when there is none or more than
  one: no set of limits contains the others, so the panda does the same (rivian.h)."""
  flags = safety_param & (RivianSafetyFlagsSP.EXTENDED_TORQUE | RivianSafetyFlagsSP.FM_MAX_TORQUE | RivianSafetyFlagsSP.FM_MAX_V2_TORQUE)
  return 0 if flags & (flags - 1) else flags


def for_drive(safety_param: int, get: Callable[[str], Any] | None) -> SteerTune:
  """The tune for a drive with this sunnypilot safety param (CP_SP.safetyParam): the settings' only when the panda has that
  tune's limits, otherwise stock torque and rates (the panda would refuse anything more). The car controller and the learned
  torque values (torqued) both take it from here."""
  if get is None:
    return STOCK
  tune = resolve(get)
  if tune.safety_flag and tune.safety_flag != torque_flag(safety_param):
    return SteerTune(smoothing=tune.smoothing)
  return tune


def for_controller(extended_allowed: bool, get: Callable[[str], Any] | None, fm_max_allowed: bool = False,
                   fm_max_v2_allowed: bool = False) -> SteerTune:
  """for_drive with the panda's flags given one by one."""
  return for_drive(RivianSafetyFlagsSP.EXTENDED_TORQUE * bool(extended_allowed) | RivianSafetyFlagsSP.FM_MAX_TORQUE * bool(fm_max_allowed) |
                   RivianSafetyFlagsSP.FM_MAX_V2_TORQUE * bool(fm_max_v2_allowed), get)


def controller_headroom(CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> Callable[[float], float]:
  """The largest torque request by vEgoRaw for this drive's torque controller: the FM Max tunes' headroom when card set
  their panda flag, 1.0 at every speed otherwise (several flags set mean stock limits, as in for_drive and the panda)."""
  if CP.brand == 'rivian' and CP.steerControlType == structs.CarParams.SteerControlType.torque:
    flag = torque_flag(CP_SP.safetyParam)
    for tune in PRESETS.values():
      if tune.fm_max and tune.own_flag == flag:
        return tune.headroom
  return lambda v_ego_raw: 1.0
