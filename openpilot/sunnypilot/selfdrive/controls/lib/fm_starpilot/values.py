"""
The set of saved steering values the controllers use: loading and StarPilot's limits on a whole set.

Copyright (c) 2018, Comma.ai, Inc.
Copyright (c) 2026, firestar5683 and StarPilot contributors
SPDX-License-Identifier: MIT

Ported for FM Pilot from its StarPilot port 947265cb7: starpilot/flm/manual_coordinates.py and offroad_surface.py.
"""
import json
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from types import MappingProxyType

import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot import value_table

APPLIED = "applied"
REFUSED = "refused"

# The torque tune the values were found on: latAccelFactor, latAccelOffset, friction. They are fractions of it.
BASIS = (2.8, 0.0, 0.07)

# The most these may add up to on one side, as fractions of the feedforward. StarPilot refuses the whole set beyond it. (Its other
# combined limit, on the friction threshold, can't be reached while the five friction_threshold values are 0.)
MAX_COMBINED = 0.25
COMBINED = ("ff_gain{side}", "turn_in_boost{side}", "unwind_taper{side}", "center_taper_max", "highway_center_taper_max", "curvy_turn_in_trim{side}",
            "curvy_unwind_floor_relief{side}", "curvy_unwind_extra_reduction{side}", "crawl_turn_in_ff_boost{side}")


@dataclass(frozen=True)
class SurfaceValues:
  """All 35 values in internal units (fractions), read as `values["ff_gain_left"]`. Give only the ones that aren't 0.
  Raises ValueError for a set StarPilot would refuse."""
  values: Mapping[str, float]

  def __post_init__(self):
    complete = dict.fromkeys(value_table.NAMES + value_table.FIXED_NAMES, 0.0)
    for name, value in self.values.items():
      if name in value_table.FIXED_NAMES:
        if value != 0:
          raise ValueError(f"{name} is fixed at 0")
      elif name not in value_table.BY_NAME:
        raise ValueError(f"unknown value {name}")
      elif value_table.clamp(name, value) != value:
        raise ValueError(f"{name} is outside its limits")
      complete[name] = float(value)
    for side in ("_left", "_right"):
      total = 0.0
      for name in COMBINED:  # added one by one as StarPilot does: a total of exactly 25 % depends on the rounding
        total += abs(complete[name.format(side=side)])
      if total > MAX_COMBINED:
        raise ValueError("the values together change the feedforward too much")
    object.__setattr__(self, "values", MappingProxyType(complete))

  def __getitem__(self, name: str) -> float:
    return self.values[name]

  @classmethod
  def between(cls, start: "SurfaceValues | None", end: "SurfaceValues | None", weight: float) -> "SurfaceValues":
    """weight of the way from start to end; None is all 0. Every limit holds between two sets that keep it, so it isn't checked again: a total
    of exactly 25 % could fail on rounding."""
    names = value_table.NAMES + value_table.FIXED_NAMES
    a, b = (dict.fromkeys(names, 0.0) if values is None else values.values for values in (start, end))
    values = object.__new__(cls)
    object.__setattr__(values, "values", MappingProxyType({name: a[name] + (b[name] - a[name]) * weight for name in names}))
    return values

  @classmethod
  def from_params(cls, get: Callable[[str], float | None], CP) -> tuple["SurfaceValues | None", str]:
    """The values saved in the settings and "applied", or None and "refused". A param that isn't set counts as its default."""
    if not _matches_basis(CP):
      return None, REFUSED
    try:
      values = {}
      for value in value_table.VALUES:
        percent = get(value.param_key)
        values[value.name] = value_table.clamp(value.name, value_table.to_internal(value.default_percent if percent is None else percent))
      return cls(values), APPLIED
    except (TypeError, ValueError):
      return None, REFUSED

  @classmethod
  def from_starpilot_export(cls, doc: dict) -> "SurfaceValues":
    """From StarPilot's exported tune file. Its `manual` rows hold the same numbers in percent, so they are not read."""
    return cls(json.loads(doc["recovery"]["manualProfile"])["values"])


def _matches_basis(CP) -> bool:
  if CP.brand != "rivian" or CP.lateralTuning.which() != "torque":
    return False
  tune = CP.lateralTuning.torque
  basis = (tune.latAccelFactor, tune.latAccelOffset, tune.friction)
  return all(np.float32(actual) == np.float32(expected) for actual, expected in zip(basis, BASIS, strict=True))  # CarParams holds float32
