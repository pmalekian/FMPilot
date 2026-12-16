"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.cereal import custom
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode as SpeedLimitMode


def compare_cluster_target(v_cruise_cluster: float, target_set_speed: float, is_metric: bool) -> tuple[bool, bool]:
  speed_conv = CV.MS_TO_KPH if is_metric else CV.MS_TO_MPH
  v_cruise_cluster_conv = round(v_cruise_cluster * speed_conv)
  target_set_speed_conv = round(target_set_speed * speed_conv)

  req_plus = v_cruise_cluster_conv < target_set_speed_conv
  req_minus = v_cruise_cluster_conv > target_set_speed_conv

  return req_plus, req_minus


def speed_limit_follow_available(CP: car.CarParams) -> bool:
  """FM Pilot: EVPilot's Speed Limit Follow moves the set speed openpilot keeps for the Rivian (CarStateExt)."""
  return CP.brand == "rivian" and CP.openpilotLongitudinalControl


def set_speed_limit_assist_availability(CP: car.CarParams, CP_SP: custom.CarParamsSP, params: Params | None = None) -> bool:
  if params is None:
    params = Params()

  is_release = params.get_bool("IsReleaseSpBranch")
  disallow_in_release = CP.brand == "tesla" and is_release
  allowed = True

  # Rivian is allowed with openpilot longitudinal (issue #23): Assist runs in cap mode there, see SpeedLimitAssist.
  # Without openpilot longitudinal the check below blocks it, as on any car whose cruise speed the PCM owns.
  if disallow_in_release:
    allowed = False

  if not CP.openpilotLongitudinalControl and CP_SP.pcmCruiseSpeed:
    allowed = False

  # Not for an unrecognized (mock) car: one failed fingerprint must not downgrade the driver's setting
  if not allowed and CP.brand != "mock":
    if params.get("SpeedLimitMode", return_default=True) == SpeedLimitMode.assist:
      params.put("SpeedLimitMode", int(SpeedLimitMode.warning), block=True)

  # FM Pilot: "Follow" (EVPilot's Speed Limit Follow) is for the Rivian with openpilot longitudinal only
  if not speed_limit_follow_available(CP) and CP.brand != "mock":
    if params.get("SpeedLimitMode", return_default=True) == SpeedLimitMode.follow:
      params.put("SpeedLimitMode", int(SpeedLimitMode.warning), block=True)

  return allowed
