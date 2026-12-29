"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import base64

import numpy as np

from opendbc.car.rivian import steer_tune
from opendbc.car.structs import car

from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD

RELAXED_MIN_BUCKET_POINTS = np.array([1, 200, 300, 500, 500, 300, 200, 1])

ALLOWED_CARS = ['toyota', 'hyundai', 'rivian', 'honda']


def torque_scale_code(CP: car.CarParams, CP_SP: custom.CarParamsSP, params: Params) -> int:
  """FM Pilot: what a normalized torque of 1.0 means on this drive, as a number. A Rivian's steering tune sets it, and the learned values only
  hold for the scale they were learned on. Taken from the same place as the car controller's tune (rivian/carcontroller.py). 0 is the stock
  scale, every other car, and no CP_SP (offline tools)."""
  if CP.brand != 'rivian' or CP_SP is None:
    return 0
  return steer_tune.for_drive(CP_SP.safetyParam, lambda key: params.get(key, return_default=True)).scale_code


class SavedTorqueSet:
  """FM Pilot: where a drive's learned values are saved, one set per torque scale, so each scale picks up where it left off.

  The stock scale (Stock, FM Max, every other car) uses AdventurePilot's LiveTorqueParameters, unchanged. Every other scale has an entry in one map: the
  same message in base64, under the restore key (car, its own torque values, scale), least recently saved first. A drive changes no entry but its own;
  past MAX_SETS the first one goes. A map or an entry that can't be read counts as not there."""
  STOCK_PARAM = "LiveTorqueParameters"
  MAP_PARAM = "FM_LiveTorqueParametersByScale"
  MAX_SETS = 6  # Highway, Aggressive and four Custom curves, up to about 380 kB each

  def __init__(self, params: Params, scale_code: int, restore_key: tuple):
    self._params = params
    self._name = "|".join(map(str, restore_key)) if scale_code else None  # None: the stock scale

  def _map(self) -> dict[str, str]:
    try:
      sets = self._params.get(self.MAP_PARAM)
    except Exception:
      sets = None
    return {name: data for name, data in sets.items() if isinstance(data, str)} if isinstance(sets, dict) else {}

  def get(self) -> bytes | None:
    if self._name is None:
      return self._params.get(self.STOCK_PARAM)
    try:
      return base64.b64decode(self._map()[self._name], validate=True)
    except (KeyError, ValueError):
      return None

  def put(self, data: bytes) -> None:
    if self._name is None:
      self._params.put(self.STOCK_PARAM, data)
      return
    sets = self._map()
    sets.pop(self._name, None)
    sets[self._name] = base64.b64encode(data).decode()
    self._params.put(self.MAP_PARAM, dict(list(sets.items())[-self.MAX_SETS:]))

  def remove(self) -> None:
    if self._name is None:
      self._params.remove(self.STOCK_PARAM)
      return
    sets = self._map()
    if sets.pop(self._name, None) is not None:
      self._params.put(self.MAP_PARAM, sets)


class TorqueEstimatorExt:
  def __init__(self, CP: car.CarParams):
    self.CP = CP
    self._params = Params()
    self.frame = -1

    self.enforce_torque_control_toggle = self._params.get_bool("EnforceTorqueControl")  # only during init
    self.use_params = self.CP.brand in ALLOWED_CARS and self.CP.lateralTuning.which() == 'torque'
    self.use_live_torque_params = self._params.get_bool("LiveTorqueParamsToggle")
    self.custom_torque_params = self._params.get_bool("CustomTorqueParams")
    self.torque_override_enabled = self._params.get_bool("TorqueParamsOverrideEnabled")
    self.min_bucket_points = RELAXED_MIN_BUCKET_POINTS
    self.factor_sanity = 0.0
    self.friction_sanity = 0.0
    self.offline_latAccelFactor = 0.0
    self.offline_friction = 0.0

  def initialize_custom_params(self, decimated=False):
    self.update_use_params()

    if self.enforce_torque_control_toggle:
      if self._params.get_bool("LiveTorqueParamsRelaxedToggle"):
        self.min_bucket_points = RELAXED_MIN_BUCKET_POINTS / (10 if decimated else 1)
        self.factor_sanity = 0.5 if decimated else 1.0
        self.friction_sanity = 0.8 if decimated else 1.0

      if self._params.get_bool("CustomTorqueParams"):
        self.offline_latAccelFactor = float(self._params.get("TorqueParamsOverrideLatAccelFactor", return_default=True))
        self.offline_friction = float(self._params.get("TorqueParamsOverrideFriction", return_default=True))

  def _update_params(self):
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.use_live_torque_params = self._params.get_bool("LiveTorqueParamsToggle")
      self.custom_torque_params = self._params.get_bool("CustomTorqueParams")
      self.torque_override_enabled = self._params.get_bool("TorqueParamsOverrideEnabled")

  def update_use_params(self):
    self._update_params()

    if self.enforce_torque_control_toggle:
      if self.custom_torque_params and self.torque_override_enabled:
        self.use_params = False
      else:
        self.use_params = self.use_live_torque_params

    self.frame += 1
