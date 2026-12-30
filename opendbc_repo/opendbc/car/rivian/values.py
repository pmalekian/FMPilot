from dataclasses import dataclass, field
from enum import StrEnum, IntFlag, IntEnum

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms, structs, uds, ACCELERATION_DUE_TO_GRAVITY
from opendbc.car.docs_definitions import CarHarness, CarDocs, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries, p16
from opendbc.car.vin import Vin
from opendbc.car.lateral import AngleSteeringLimitsVM, ISO_LATERAL_ACCEL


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
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: 'rivian_primary_actuator', Bus.radar: 'rivian_mando_front_radar_generated',
                                                     Bus.alt: 'rivian_park_assist_can'})
  wmis: set[WMI] = field(default_factory=set)
  lines: set[ModelLine] = field(default_factory=set)
  years: set[ModelYear] = field(default_factory=set)


class RivianFlags(IntFlag):
  GEN2 = 1
  # angle-capable lateral hardware present (xnor extreme box, announced as 0x1310 on bus 1, or FM Pilot's
  # dual-intercept harness below)
  ANGLE_HARNESS = 2
  # FM Pilot: the dual-intercept angle harness, an external red panda carrying the front-object network on buses 4/6
  # instead of xnor's box (interface.py). Always set together with ANGLE_HARNESS.
  DUAL_INTERCEPT = 4


class RivianAngleSteerPhase(IntEnum):
  # UI phase for the angle-steering hold-to-confirm toggle. Written by CarController (card),
  # read by CarSpecificEventsSP (selfdrived) to emit the matching on-screen message.
  QUIET = 0                 # steady state (angle or forced-torque), no message
  HOLD_TO_DEACTIVATE = 1    # waiting for the driver to hold the wheel to switch to torque
  HOLD_TO_REACTIVATE = 2    # waiting for the driver to hold the wheel to re-enable angle
  DEACTIVATED = 3           # torque locked in ("using only torque steering")
  REACTIVATED = 4           # angle re-armed
  DEACTIVATE_TIMEOUT = 5    # no hold within 5s (chime)
  ACTIVATE_TIMEOUT = 6      # no hold within 5s (chime)
  DEACTIVATE_CANCELED = 7   # second tap aborted the pending deactivate
  ACTIVATE_CANCELED = 8     # second tap aborted the pending reactivate


class RivianHandoverMode(IntEnum):
  # FM Pilot: whose logic passes the wheel between angle and torque on the angle harness (FM_HandoverMode, fm_handover.py)
  STOCK = 0
  DD_ANGLE = 1
  EVPILOT = 2


class RivianReleaseReason(IntEnum):
  # FM Pilot, carStateSP.fmReleaseReason: what gave torque the wheel, kept until angle has it back
  NONE = 0                  # angle steers, or nothing does
  DRIVER = 1                # hands on the wheel and pressing (stock AdventurePilot and EVPilot, each with its own hands-on)
  IMPULSE = 2               # Angle-Torque Overlap's own release test (fm_overlap.py)
  RACK_DROPOUT = 3          # the EPAS stopped steering on angle, 15 frames
  FORCED_TORQUE = 4         # Always-Torque Below Speed, the wheel icon, or Steering Mode: Torque only
  START_ON_TORQUE = 5       # lateral started while the mode didn't allow angle yet
  DD_LEAN = 6               # DD-Angle: touched and a sustained push
  DD_YANK = 7               # DD-Angle: a short, hard pull with evidence of a hand
  DD_BACKSTOP = 8           # DD-Angle: over 4 Nm for longer
  DD_EPAS_HANDS_ON = 9      # DD-Angle: the EPAS reports a strong hand (EPAS_HandsOnLevel over 1)
  DD_LOW_SPEED_TOUCH = 10   # DD-Angle: a hand resting on the wheel at a crawl
  DD_HANDBACK_ABORTED = 11  # DD-Angle: a hand-back called off just before angle took over


class RivianOverlapState(IntEnum):
  # FM Pilot, carStateSP.fmOverlapState: what Angle-Torque Overlap is doing (fm_overlap.py)
  OFF = 0
  PRELOAD = 1    # torque builds up under the angle while the driver pushes, or comes back down
  WAITING = 2    # back on angle: the command stays at the wheel until the rack steers on it
  BLENDING = 3   # and then moves over to openpilot's angle. A push meanwhile shows as PRELOAD


class RivianSafetyFlags(IntFlag):
  LONG_CONTROL = 1
  # FM Pilot: the dual-intercept harness's external red panda (second safety config): it may send only the matching
  # 0x110/0x100 copies on the front-object network (rivian.h)
  SECONDARY_TX = 2
  # unlock the angle channel on the primary panda (0x110/0x100 TX + VM angle checks)
  ANGLE_CONTROL = 4


class CAR(Platforms):
  config: RivianPlatformConfig

  RIVIAN_R1 = RivianPlatformConfig(
    [
      RivianCarDocs("Rivian R1S 2022-24", video="https://youtu.be/dflSSGQwYNc", setup_video="https://youtu.be/uaISd1j7Z4U",
                    car_parts=CarParts.common([CarHarness.rivian_a])),
      RivianCarDocs("Rivian R1S 2025", car_parts=CarParts.common([CarHarness.rivian_b])),
      RivianCarDocs("Rivian R1T 2022-24", video="https://youtu.be/dflSSGQwYNc", setup_video="https://youtu.be/uaISd1j7Z4U",
                    car_parts=CarParts.common([CarHarness.rivian_a])),
      RivianCarDocs("Rivian R1T 2025", car_parts=CarParts.common([CarHarness.rivian_b])),
    ],
    CarSpecs(wheelbase=3.08, steerRatio=15.2),  # the R1S; an R1T gets R1T_WHEELBASE from its VIN
    wmis={WMI.RIVIAN_TRUCK, WMI.RIVIAN_MPV},
    lines={ModelLine.R1T, ModelLine.R1S},
    years={ModelYear.N_2022, ModelYear.P_2023, ModelYear.R_2024, ModelYear.S_2025},
  )


# The R1T and R1S share one platform. The R1T is the longer of the two: 3.45 m against the R1S's 3.08 m, and its
# learned steer ratio at 3.45 m (15.74, Gerrylum's R1T) matches the R1S's at 3.08 m (15.82), which confirms it.
# Only the vehicle model controlsd uses changes. The panda and the angle limits stay on the platform's 3.08 m.
R1T_WHEELBASE = 3.45


def is_r1t(vin: str) -> bool:
  """Only a VIN that plainly reads as an R1T (truck WMI and line T) counts. Anything else, including an unread
  VIN, keeps the platform's 3.08 m."""
  vin_obj = Vin(vin)
  return vin_obj.wmi == WMI.RIVIAN_TRUCK and vin_obj.vds[:1] == ModelLine.R1T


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

# Low-speed smoothing of the model's curvature request (drive_helpers): on with the angle harness unless its switches
# turn it off (FM_AngleLowSpeedSmoothing, FM_AngleCrawlHold: sunnypilot/car/interfaces.py), and on torque control when
# the steering tune turns it on (steer_tune.py). Speed-scheduled low-pass, delay-compensated in modeld, off by 8 m/s;
# crawl hold below ~7 mph, where the model's crawl curvature turned the wheel 30-35 deg at stops.
LAT_SMOOTH_SECONDS = 0.4
CRAWL_HOLD_SPEED = 3.0  # m/s

AVERAGE_ROAD_ROLL = 0.06  # ~3.4 degrees, 6% superelevation. higher actual roll lowers lateral acceleration


class CarControllerParams:
  # The R1T 2023 and R1S 2023 we tested on achieves slightly more lateral acceleration going left vs. right
  # and lateral acceleration falls linearly as speed decreases from 38 mph to 20 mph. These values are set
  # conservatively to reach a maximum of 3.0 m/s^2 turning left at 80 mph

  # These refer to turning left:
  # 250 is ~2.8 m/s^2 above 17 m/s, then linearly ramps to ~1.6 m/s^2 from 17 m/s to 9 m/s
  # TODO: it is theorized older models have different steering racks and achieve down to half the
  #  lateral acceleration referenced here at all speeds. detect this and ship a torque increase for those models
  STEER_MAX = 385  # peak of the lookup below
  # 4-point lookup keeps the highway cap at 275 (unchanged from old [385,275]) but
  # holds slightly elevated torque through the 13-25 m/s band. Earlier
  # [9,13,25,27]->[481,415,305,275] shape was too aggressive (jerky low speed,
  # oversteer at mid speed); this halves the mid-speed bump and reverts low speed
  # to original. Knee moved 17 -> 27 m/s so modest help extends through ~55 mph.
  STEER_MAX_LOOKUP = [9, 13, 25, 27], [385, 350, 295, 275]
  STEER_STEP = 1
  STEER_DELTA_UP = 3  # torque increase per refresh
  STEER_DELTA_DOWN = 5  # torque decrease per refresh
  STEER_DRIVER_ALLOWANCE = 100  # allowed driver torque before start limiting
  STEER_DRIVER_MULTIPLIER = 2  # weight driver torque
  STEER_DRIVER_FACTOR = 100

  # master split AngleSteeringLimits into v1 (rate) + VM (lateral-accel); Rivian
  # angle control uses the VM limiter (ext_controller.apply_steer_angle_limits_vm).
  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    500,  # deg, STEER_ANGLE_MAX
    MAX_LATERAL_ACCEL=ISO_LATERAL_ACCEL + (ACCELERATION_DUE_TO_GRAVITY * AVERAGE_ROAD_ROLL),  # ~3.6 m/s^2
    MAX_LATERAL_JERK=3.0 + (ACCELERATION_DUE_TO_GRAVITY * AVERAGE_ROAD_ROLL),  # ~3.6 m/s^3
    MAX_ANGLE_RATE=2.5,  # deg/10ms frame
  )

  ACCEL_MIN = -3.5  # m/s^2
  ACCEL_MAX = 2.0  # m/s^2

  # Feedforward accel offset that cancels the Rivian VDM's uncompensated regen/creep drag. Measured
  # aEgo - commanded accel on steady frames (routes c17ea97d 0000000b/00000002, ~17k frames) is a
  # consistent -0.10..-0.18 m/s^2 across regimes -> the truck brakes ~0.17 harder than asked and
  # accelerates ~0.15 weaker than asked, worst below ~10 m/s. Adding it back at the actuator flattens
  # the tracking bias (less over-braking, more willing accel) deterministically, without the noise a
  # feedback kp injects. Speed breakpoints (m/s) -> added accel (m/s^2); gated to 0 at/near standstill
  # so we still hold the brake at a stop, and only applied when longitudinally active.
  ACCEL_FF_DRAG_BP = [0.8, 3.0, 8.0, 13.0, 20.0, 30.0]
  ACCEL_FF_DRAG_V = [0.0, 0.17, 0.17, 0.12, 0.10, 0.08]

  def __init__(self, CP):
    pass


DBC = CAR.create_dbc_map()
