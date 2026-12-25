"""FM Pilot: what steers the Rivian in the angle modes, as the onroad wheel's color: green = angle, blue = torque.

Colors and the zero-torque rule from AdventurePilot (selfdrive/ui/sunnypilot/onroad/lateral_mode.py): the car code sends no
CAN torque while the rack follows its angle channel. Display only; stock torque mode keeps StarPilot's white wheel.
"""
from typing import Any

from opendbc.car.rivian.values import steer_mode_flags

ANGLE_RGB = (0x3a, 0xdb, 0x6d)
TORQUE_RGB = (0x4d, 0x9d, 0xff)
# zero torque this long before it reads as angle: no flicker when the torque crosses zero
ZERO_TORQUE_HOLD_NS = 170_000_000


class RivianWheelTint:
  def __init__(self) -> None:
    self._torque_ns: int | None = None

  def update(self, cp: Any, lateral_active: bool, car_output: Any, now_ns: int) -> tuple[int, int, int] | None:
    """Pass None for a stale or pre-drive carOutput: no color rather than an old one."""
    if (cp is None or cp.brand != 'rivian' or not any(steer_mode_flags(cp)) or not lateral_active or car_output is None):
      self._torque_ns = None
      return None
    if car_output.actuatorsOutput.torqueOutputCan != 0:
      self._torque_ns = now_ns
    if self._torque_ns is not None and 0 <= now_ns - self._torque_ns < ZERO_TORQUE_HOLD_NS:
      return TORQUE_RGB
    return ANGLE_RGB
