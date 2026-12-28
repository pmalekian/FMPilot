"""Park-only automatic use of the drive-state resolver on supported Teslas.

FM Pilot: and on the Rivian R1 (Gen 1), whose ignition signal (EPAS drive power) stays on in Park until the driver gets
out. It keeps StarPilot's TeslaParkOffroad setting, waits longer in Park (a restart takes about 10 s), and wakes on the
truck's own gear message.
"""

import time

from openpilot.starpilot.drive_state.resolver import Mode
from openpilot.starpilot.parked_evidence import PANDA_TTL_NS

PARAM = "TeslaParkOffroad"
PLATFORMS = frozenset(("TESLA_MODEL_3", "TESLA_MODEL_Y", "TESLA_MODEL_X"))
PARK_HOLD_NS = 3_000_000_000
WAKE_GEARS = (2, 4)
IDLE_AUTOPARK = (0, 1, 6, 8)
RIVIAN_PARK_HOLD_NS = 10_000_000_000
RIVIAN_GEAR = 0x150  # VDM_PropStatus, 50 Hz on the vehicle bus; VDM_Prndl_Status in the low nibble of byte 2
RIVIAN_WAKE_GEARS = (2, 3, 4)  # reverse, neutral, drive
# No valid gear for this long with the ignition on: return to normal operation instead of staying offroad blind
RIVIAN_GEAR_LOST_NS = 5_000_000_000


def rivian_supported(cp):
  if cp is None or cp.brand != "rivian" or cp.notCar:
    return False
  from opendbc.car.rivian.values import base_gen1
  return bool(base_gen1(cp))


def supported(cp):
  return rivian_supported(cp) or cp is not None and cp.brand == "tesla" and cp.carFingerprint in PLATFORMS and not cp.notCar


class TeslaParkOffroad:
  def __init__(self, params):
    self.params = params
    self.enabled = False
    self.rivian = False
    self.messages = None
    self.can = None
    self.park_since = None
    self.ignition_off_since = None
    self.wake_gear = None
    self.wake_gear_since = 0
    self.gear_counter = None
    self.gear_streak = 0
    self.autopark = None
    self.autopark_stamp = 0

  def refresh_preference(self):
    self.enabled = self.params.get_bool(PARAM)

  def _reset(self):
    self.park_since = self.ignition_off_since = None
    self.can = None
    self.wake_gear = self.gear_counter = None
    self.wake_gear_since = 0
    self.gear_streak = 0
    self.autopark = None
    self.autopark_stamp = 0

  def _entry_ready(self):
    from capnp.lib.capnp import KjException
    from openpilot.cereal import messaging
    from opendbc.car.structs import car

    if self.messages is None:
      self.messages = messaging.SubMaster(['carState', 'selfdriveState', 'carControl'])
    sm = self.messages
    sm.update(0)
    now = time.monotonic_ns()
    if not (sm.all_alive() and sm.all_valid()) or any(not 0 <= now - sm.logMonoTime[name] <= PANDA_TTL_NS for name in sm.services):
      return False
    cs, sd, cc = sm['carState'], sm['selfdriveState'], sm['carControl']
    if (not cs.canValid or cs.canTimeout or not cs.standstill or cs.gearShifter != car.CarState.GearShifter.park or
        sd.enabled or sd.active or cc.enabled or cc.latActive or cc.longActive):
      return False
    if self.park_since is not None and now - self.park_since < PARK_HOLD_NS:
      return True
    try:
      raw = self.params.get("CarParams")
      if raw and len(raw) < 1024 * 1024:
        with car.CarParams.from_bytes(raw) as cp:
          self.rivian = rivian_supported(cp)
          return supported(cp)
    except (KjException, OSError, RuntimeError, ValueError):
      return False
    return False

  def _rivian_wake_ready(self):
    from opendbc.car.rivian.riviancan import rivian_checksum
    from openpilot.cereal import messaging

    now = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    fresh = False
    for _ in range(24):
      msg = messaging.recv_one_or_none(self.can)
      if msg is None:
        break
      now = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
      if not msg.valid or not 0 <= now - msg.logMonoTime <= PANDA_TTL_NS:
        continue
      for f in msg.can:
        data = bytes(f.dat)
        if f.src != 0 or f.address != RIVIAN_GEAR or len(data) != 7 or rivian_checksum(RIVIAN_GEAR, None, data) != data[0]:
          continue
        gear, counter = data[2] & 15, data[1] & 15
        sequential = self.gear_counter is not None and counter == (self.gear_counter + 1) % 15
        self.gear_streak = min(self.gear_streak + 1, 2) if gear == self.wake_gear and sequential else 1
        self.wake_gear, self.gear_counter = gear, counter
        self.wake_gear_since = msg.logMonoTime
        fresh = True
    if self.wake_gear_since == 0:
      self.wake_gear_since = now
    lost = now - self.wake_gear_since >= RIVIAN_GEAR_LOST_NS
    return lost or fresh and self.wake_gear in RIVIAN_WAKE_GEARS and self.gear_streak == 2

  def _wake_ready(self):
    if self.rivian:
      return self._rivian_wake_ready()
    from openpilot.cereal import messaging

    # Card is stopped by the normal offroad transition. Use the live Tesla Party bus until it returns.
    now = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    gear_stamp = 0
    for _ in range(24):
      msg = messaging.recv_one_or_none(self.can)
      if msg is None:
        break
      now = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
      if not msg.valid or not 0 <= now - msg.logMonoTime <= PANDA_TTL_NS:
        continue
      for f in msg.can:
        addr, data = f.address, f.dat
        if f.src != 0 or addr not in (0x118, 0x286) or len(data) != 8:
          continue
        if ((addr & 255) + (addr >> 8) + sum(data[1:])) & 255 != data[0]:
          continue
        if addr == 0x118:
          gear, counter = data[2] >> 5, data[1] & 15
          sequential = self.gear_counter is not None and counter == (self.gear_counter + 1) % 16
          self.gear_streak = min(self.gear_streak + 1, 2) if gear == self.wake_gear and sequential else 1
          if gear != self.wake_gear:
            self.wake_gear_since = msg.logMonoTime
          self.wake_gear, self.gear_counter = gear, counter
          gear_stamp = msg.logMonoTime
        else:
          self.autopark = (data[3] >> 1) & 15
          self.autopark_stamp = msg.logMonoTime
    return (gear_stamp > 0 and self.wake_gear in WAKE_GEARS and self.gear_streak == 2 and
            now - gear_stamp <= PANDA_TTL_NS and self.wake_gear_since <= self.autopark_stamp <= now <= self.autopark_stamp + PANDA_TTL_NS and
            self.autopark in IDLE_AUTOPARK)

  def effective_mode(self, mode, *, started, ignition, panda_current, pandas):
    if not self.enabled or mode != Mode.AUTO:
      self._reset()
      self.messages = None
      return mode
    now = time.monotonic_ns()
    if self.can is not None:
      if panda_current and ignition:
        self.ignition_off_since = None
        # FM Pilot: the Rivian harness's external red panda can also report silent while it is unused
        passive = ("noOutput", "silent") if self.rivian else ("noOutput",)
        if self._wake_ready() and pandas and all(str(p.safetyModel) in passive and not p.controlsAllowed for p in pandas):
          self._reset()
          return mode
      elif panda_current:
        if self.ignition_off_since is None:
          self.ignition_off_since = now
        elif now - self.ignition_off_since >= 5_000_000_000:
          self._reset()
          return mode
      return Mode.OFFROAD
    if not (started and ignition and panda_current and self._entry_ready()):
      self.park_since = None
    elif self.park_since is None:
      self.park_since = now
    elif now - self.park_since >= (RIVIAN_PARK_HOLD_NS if self.rivian else PARK_HOLD_NS):
      from openpilot.cereal import messaging
      self.can = messaging.sub_sock('can')
      self.messages = None
      return Mode.OFFROAD
    return mode
