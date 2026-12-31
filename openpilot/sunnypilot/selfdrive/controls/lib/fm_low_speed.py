"""
FM Pilot: AdventurePilot's low-speed smoothing (FM_SmoothingMode) and crawl hold (FM_AngleCrawlHold) as settings that can change while driving.
CarParams has them as they were at the start of the drive. modeld and controlsd each keep one of these: the smoothing and the delay that goes
with it have to change together, so both ramp over the same time.
"""
from opendbc.car.rivian import fm_softness
from opendbc.car.rivian.values import CRAWL_HOLD_SPEED, LAT_SMOOTH_SECONDS, RivianFlags
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import read_setting

READ_PERIOD = 0.5  # s
RAMP_TIME = 1.0  # s, all of the smoothing in or out


class LowSpeedSettings:
  def __init__(self, CP, params, dt: float):
    self.params = params
    self.dt = dt
    self.live = CP.brand == 'rivian' and bool(CP.flags & RivianFlags.ANGLE_HARNESS)  # a tune's smoothing on the other harness stays CarParams'
    self.smooth_seconds = self.target = CP.lateralSmoothSeconds
    self.hold_speed = CP.lateralCrawlHoldSpeed
    self.read_frames = max(round(READ_PERIOD / dt), 1)
    self.frame = 0

  def update(self) -> None:
    """Once per frame."""
    if not self.live:
      return
    self.frame += 1
    if self.frame % self.read_frames == 0:
      self._read()
    step = LAT_SMOOTH_SECONDS * self.dt / RAMP_TIME
    self.smooth_seconds = min(max(self.target, self.smooth_seconds - step), self.smooth_seconds + step)

  def _read(self) -> None:
    mode = fm_softness.smoothing_mode(read_setting(self.params, fm_softness.PARAM_MODE))
    target = LAT_SMOOTH_SECONDS if mode == fm_softness.SmoothingMode.ADVENTUREPILOT else 0.0
    hold_speed = CRAWL_HOLD_SPEED if read_setting(self.params, "FM_AngleCrawlHold") else 0.0
    if abs(target - self.target) > 1e-3 or abs(hold_speed - self.hold_speed) > 1e-3:  # CarParams has float32
      cloudlog.warning(f"FM Pilot: low-speed smoothing {target} s, crawl hold below {hold_speed} m/s")
      self.target, self.hold_speed = target, hold_speed
