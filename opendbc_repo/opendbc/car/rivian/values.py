from dataclasses import dataclass, field
from enum import StrEnum, IntFlag
from types import SimpleNamespace

import numpy as np

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms, structs, uds
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import AngleSteeringLimitsVM
from opendbc.car.docs_definitions import CarHarness, CarDocs, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries, p16
from opendbc.car.vin import Vin


class WMI(StrEnum):
  RIVIAN_TRUCK = "7FC"
  RIVIAN_MPV = "7PD"


class ModelLine(StrEnum):
  R1T = "T"  # R1T 4-door Pickup Truck
  R1S = "S"  # R1S 4-door MPV


class ModelYear(StrEnum):
  N_2022 = "N"
  P_2023 = "P"
  R_2024 = "R"
  S_2025 = "S"
  T_2026 = "T"


@dataclass
class RivianCarDocs(CarDocs):
  package: str = "All"


@dataclass
class RivianPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: 'rivian_primary_actuator', Bus.radar: 'rivian_mando_front_radar_generated'})
  wmis: set[WMI] = field(default_factory=set)
  lines: set[ModelLine] = field(default_factory=set)
  years: set[ModelYear] = field(default_factory=set)


class RivianFlags(IntFlag):
  GEN2 = 1
  # FM Pilot (dual-intercept angle harness). Kept clear of the low bits: StarPilot refuses its stock AOL for an old
  # bridge flag (2), and any bit outside base_gen1's mask still reads as an unknown profile.
  # the external red panda on the front-object network (buses 4-6)
  DUAL_INTERCEPT = 1 << 8
  # FM Pilot steering modes (openpilot/starpilot/car/rivian/steering_settings.py), only with DUAL_INTERCEPT:
  # torque declared, the car code steers by angle and hands over to openpilot's torque
  STEER_TORQUE_ANGLE = 1 << 9
  # angle declared, the car code adds its own torque fallback for the hand-overs
  STEER_ANGLE = 1 << 10
  # FM Pilot torque tune, 2 bits (TORQUE_TUNES below)
  TUNE_0 = 1 << 11
  TUNE_1 = 1 << 12
  # FM Pilot: with StarPilot's AOL, a stalk-up click from idle toggles steering (AdventurePilot's Enhanced MADS)
  STALK_STEERING = 1 << 13


class RivianSafetyFlags(IntFlag):
  LONG_CONTROL = 1
  # FM Pilot: the red panda's config, mirror only: it may send just the 0x100/0x110 copies on the front-object network
  SECONDARY_TX = 2
  # FM Pilot: angle steering (0x100/0x110 replace the stock ACM's on bus 0, 0x390 checked). Not 4: StarPilot treats
  # param 4 as a foreign angle-bridge word and refuses its AOL for it.
  ANGLE_CONTROL = 32
  # FM Pilot torque tune, 2 bits: the panda's torque limits (rivian.h)
  TUNE_0 = 64
  TUNE_1 = 128
  # FM Pilot: the panda's AOL grants a lateral session on the driver's stalk-up click from idle (rivian_stock_aol.h)
  STALK_STEERING = 256


FM_FLAGS_MASK = (RivianFlags.DUAL_INTERCEPT | RivianFlags.STEER_TORQUE_ANGLE | RivianFlags.STEER_ANGLE | RivianFlags.TUNE_0 |
                 RivianFlags.TUNE_1 | RivianFlags.STALK_STEERING)
FM_SAFETY_MASK = (RivianSafetyFlags.ANGLE_CONTROL | RivianSafetyFlags.TUNE_0 | RivianSafetyFlags.TUNE_1 |
                  RivianSafetyFlags.STALK_STEERING)
TUNE_FLAG_SHIFT = 11
TUNE_SAFETY_SHIFT = 6


def base_gen1(CP) -> bool:
  """StarPilot's exact base GEN1 profile (it used to test CP.flags == 0), ignoring FM Pilot's own flags."""
  return (int(CP.flags) & ~int(FM_FLAGS_MASK)) == 0


def steer_mode_flags(CP) -> tuple[bool, bool]:
  """(torque + angle, angle + torque fallback); both False = stock torque."""
  return bool(CP.flags & RivianFlags.STEER_TORQUE_ANGLE), bool(CP.flags & RivianFlags.STEER_ANGLE)


def angle_mode(CP) -> bool:
  return bool(CP.flags & (RivianFlags.STEER_TORQUE_ANGLE | RivianFlags.STEER_ANGLE))


def torque_tune_index(CP) -> int:
  return (int(CP.flags) >> TUNE_FLAG_SHIFT) & 3


def torque_learning_flags(CP) -> int:
  """What the learned torque values (torqued) depend on: the tune scales what a normalized torque means, and in the angle
  modes the torque builds up and lets go under a wheel the angle holds, which bends the points."""
  return int(CP.flags) & int(RivianFlags.STEER_TORQUE_ANGLE | RivianFlags.STEER_ANGLE | RivianFlags.TUNE_0 | RivianFlags.TUNE_1)


def stock_safety_param(param: int) -> int:
  """The safety param without FM Pilot's bits: what StarPilot's own checks (AOL profiles) expect."""
  return int(param) & ~int(FM_SAFETY_MASK)


class CAR(Platforms):
  RIVIAN_R1 = RivianPlatformConfig(
    [
      RivianCarDocs("Rivian R1S 2022-24", video="https://youtu.be/dflSSGQwYNc", setup_video="https://youtu.be/uaISd1j7Z4U",
                    car_parts=CarParts.common([CarHarness.rivian_a])),
      # RivianCarDocs("Rivian R1S 2025", car_parts=CarParts.common([CarHarness.rivian_b])),
      RivianCarDocs("Rivian R1T 2022-24", video="https://youtu.be/dflSSGQwYNc", setup_video="https://youtu.be/uaISd1j7Z4U",
                    car_parts=CarParts.common([CarHarness.rivian_a])),
      # RivianCarDocs("Rivian R1T 2025", car_parts=CarParts.common([CarHarness.rivian_b])),
    ],
    CarSpecs(mass=3206., wheelbase=3.08, steerRatio=15.2),
    wmis={WMI.RIVIAN_TRUCK, WMI.RIVIAN_MPV},
    lines={ModelLine.R1T, ModelLine.R1S},
    years={ModelYear.N_2022, ModelYear.P_2023, ModelYear.R_2024, ModelYear.S_2025},
  )


def match_fw_to_car_fuzzy(live_fw_versions, vin, offline_fw_versions) -> set[str]:
  # Rivian VIN reference: https://www.rivianforums.com/forum/threads/rivian-vin-decoder.1546
  vin_obj = Vin(vin)
  line = vin_obj.vds[:1]
  year = vin_obj.vis[:1]

  candidates = set()
  for platform in CAR:
    if vin_obj.wmi in platform.config.wmis and line in platform.config.lines and year in platform.config.years:
      candidates.add(platform)

  return {str(c) for c in candidates}


RIVIAN_VERSION_REQUEST = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + \
  p16(0xf1a0)
RIVIAN_VERSION_RESPONSE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40])

FW_QUERY_CONFIG = FwQueryConfig(
  fw_version_regex=br"R1TS_v\d+\.\d+\.\d+\(\d+\),\d+\.\d+\.\d+\x00",
  requests=[
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, StdQueries.SUPPLIER_SOFTWARE_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, StdQueries.SUPPLIER_SOFTWARE_VERSION_RESPONSE],
      rx_offset=0x40,
      bus=0,
    ),
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, StdQueries.MANUFACTURER_ECU_HARDWARE_NUMBER_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, StdQueries.MANUFACTURER_ECU_HARDWARE_NUMBER_RESPONSE],
      rx_offset=0x40,
      bus=0,
      logging=True,
    ),
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, RIVIAN_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, RIVIAN_VERSION_RESPONSE],
      rx_offset=0x40,
      bus=0,
      logging=True,
    ),
  ],
  match_fw_to_car_fuzzy=match_fw_to_car_fuzzy,
)

GEAR_MAP = {
  0: structs.CarState.GearShifter.unknown,
  1: structs.CarState.GearShifter.park,
  2: structs.CarState.GearShifter.reverse,
  3: structs.CarState.GearShifter.neutral,
  4: structs.CarState.GearShifter.drive,
}


class CarControllerParams:
  # The R1T 2023 and R1S 2023 we tested on achieves slightly more lateral acceleration going left vs. right
  # and lateral acceleration falls linearly as speed decreases from 38 mph to 20 mph. These values are set
  # conservatively to reach a maximum of 3.0 m/s^2 turning left at 80 mph

  # These refer to turning left:
  # 250 is ~2.8 m/s^2 above 17 m/s, then linearly ramps to ~1.6 m/s^2 from 17 m/s to 9 m/s
  # TODO: it is theorized older models have different steering racks and achieve down to half the
  #  lateral acceleration referenced here at all speeds. detect this and ship a torque increase for those models
  STEER_MAX = 250  # 350 is intended to maintain lateral accel, not increase it
  STEER_MAX_LOOKUP = [9, 17], [350, 250]
  STEER_STEP = 1
  STEER_DELTA_UP = 3  # torque increase per refresh
  STEER_DELTA_DOWN = 5  # torque decrease per refresh
  STEER_DRIVER_ALLOWANCE = 100  # allowed driver torque before start limiting
  STEER_DRIVER_MULTIPLIER = 2  # weight driver torque
  STEER_DRIVER_FACTOR = 100

  ACCEL_MIN = -3.5  # m/s^2
  ACCEL_MAX = 2.0  # m/s^2

  # AdventurePilot (values.py): the VDM delivers a steady ~0.1-0.18 m/s^2 less than asked (uncompensated regen / creep
  # drag), so it brakes harder and accelerates weaker than openpilot wants. Added back by speed (m/s -> m/s^2); 0 near
  # standstill so the brake still holds at a stop.
  ACCEL_FF_DRAG_BP = [0.8, 3.0, 8.0, 13.0, 20.0, 30.0]
  ACCEL_FF_DRAG_V = [0.0, 0.17, 0.17, 0.12, 0.10, 0.08]
  STANDSTILL_HOLD_ACCEL = -0.2  # m/s^2, AdventurePilot's stop request (standstill_hold.py)

  # FM Pilot angle steering (dual-intercept harness). The VM limiter's lateral accel / jerk are the panda's
  # (steer_angle_cmd_checks_vm); the car code also keeps inside the rack's own envelopes (angle_steer.py).
  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    500,  # deg, STEER_ANGLE_MAX: the rack's own limit at low speed
    MAX_ANGLE_RATE=2.5,  # deg/10 ms frame (AdventurePilot)
  )

  def __init__(self, CP):
    pass


# FM Pilot torque tunes. scale: the torque the controller's 1.0 asks for (so it sets the loop gain); cap: the most
# torque sent (above scale only with FM Max's Headroom); the panda enforces the same caps and rates (rivian.h).
FAST_RAMP_MAX_SPEED = 25 * CV.MPH_TO_MS  # FM Max: torque builds faster below this
AP_LOOKUP = ([9., 13., 25., 27.], [385., 350., 295., 275.])  # AdventurePilot stock (AP values.py)
AP_EXTENDED_LOOKUP = ([9., 13., 25., 27.], [440., 420., 325., 305.])  # AdventurePilot's extended ceiling (AP steer_tune.py)
FM_MAX_CAP = 580
FM_MAX_HIGH_LOOKUP = ([9., 17., 25., 27.], [float(FM_MAX_CAP), 332., 295., 275.])  # FM Pilot steer_max_lookup_high(580)
# AdventurePilot's extended-tune low-pass on the requested torque, rc (s) by speed (m/s); off from 20 m/s (AP steer_tune.py)
TORQUE_FILTER_RC = ((5., 10., 20.), (0.2, 0.1, 0.0))


@dataclass(frozen=True)
class TorqueTune:
  name: str
  scale: tuple[list[float], list[float]]
  high: tuple[list[float], list[float]] | None  # Headroom: the cap is the larger of scale and this
  delta_up: int
  delta_up_fast: int  # below FAST_RAMP_MAX_SPEED
  delta_down: int
  filtered: bool
  high_angle_cap: float = 1.0  # of the cap past 90 deg of wheel (AdventurePilot: the rack is saturated there)

  def steer_scale(self, v_ego_raw: float) -> int:
    return round(float(np.interp(v_ego_raw, *self.scale)))

  def steer_cap(self, v_ego_raw: float) -> int:
    base = self.steer_scale(v_ego_raw)
    if self.high is None:
      return base
    return max(base, round(float(np.interp(v_ego_raw, *self.high))))

  def headroom(self, v_ego_raw: float) -> float:
    """The most the torque controller may request (1.0 = the scale curve): FM Max's Headroom, 1.0 otherwise."""
    return self.steer_cap(v_ego_raw) / max(self.steer_scale(v_ego_raw), 1)

  def limits(self, v_ego_raw: float) -> SimpleNamespace:
    """CarControllerParams-like limits for apply_driver_steer_torque_limits at this speed."""
    up = self.delta_up_fast if v_ego_raw < FAST_RAMP_MAX_SPEED else self.delta_up
    return SimpleNamespace(STEER_MAX=self.steer_cap(v_ego_raw), STEER_DELTA_UP=up, STEER_DELTA_DOWN=self.delta_down,
                           STEER_DRIVER_ALLOWANCE=CarControllerParams.STEER_DRIVER_ALLOWANCE,
                           STEER_DRIVER_MULTIPLIER=CarControllerParams.STEER_DRIVER_MULTIPLIER,
                           STEER_DRIVER_FACTOR=CarControllerParams.STEER_DRIVER_FACTOR)


TORQUE_TUNES = (
  TorqueTune("StarPilot", (list(CarControllerParams.STEER_MAX_LOOKUP[0]), list(CarControllerParams.STEER_MAX_LOOKUP[1])), None,
             CarControllerParams.STEER_DELTA_UP, CarControllerParams.STEER_DELTA_UP, CarControllerParams.STEER_DELTA_DOWN, False),
  TorqueTune("AdventurePilot", AP_LOOKUP, None, 3, 3, 5, False, 0.95),
  TorqueTune("AdventurePilot extended", AP_EXTENDED_LOOKUP, None, 4, 4, 7, True, 0.95),
  TorqueTune("FM Max", AP_LOOKUP, FM_MAX_HIGH_LOOKUP, 3, 5, 5, False),
)


def torque_tune(CP) -> TorqueTune:
  return TORQUE_TUNES[torque_tune_index(CP)]


DBC = CAR.create_dbc_map()
