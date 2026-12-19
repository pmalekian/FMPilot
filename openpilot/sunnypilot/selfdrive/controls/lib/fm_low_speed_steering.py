"""FM Pilot: AdventurePilot's two slow-speed steering aids for the Rivian angle harness as settings that can be changed
while driving (FM original, on AdventurePilot's CarParams.lateralSmoothSeconds / lateralCrawlHoldSpeed and
drive_helpers.CrawlHold).

  Slow-Speed Steering Smoothing (FM_AngleLowSpeedSmoothing, on by default = AdventurePilot): the curvature low-pass of up
  to CarParams.lateralSmoothSeconds at a crawl, fading out by 8 m/s, delay-compensated.
  Crawl Hold While the Path Is Straight (FM_AngleCrawlHold, on by default = AdventurePilot): under
  CarParams.lateralCrawlHoldSpeed, while the model's plan is straight, the request replaced by a calm value (settles on
  the approach average, follows the planned path while moving, crossfades back to the request on the way out:
  AdventurePilot d2bfa70f2 + dbaf54f38, Logan Rossignol).

CarParams keep AdventurePilot's values for the whole drive; modeld reads the two settings once a second and applies them
here. Smoothing turned on or off moves the share of lateralSmoothSeconds in use (smooth_scale) by 1/20 a model frame, so
the filter's time constant and the delay compensation change over 1 s and the filtered request stays continuous (its
state is always the previous output). Crawl hold turned off while holding leaves through CrawlHold's own crossfade
(1 s, CRAWL_BLEND_OFF_S; the same fade as when the speed rises above the hold speed, 2 s, or the path bends, 0.5 s);
turned on, it starts holding from the current output and then follows the planned path like any hold. modeld publishes
both in modelDataV2SP (fmLatSmoothScale, fmCrawlHold) and controlsd delay-compensates with the same smooth_scale.
"""
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import CrawlHold, get_lat_smooth_seconds

SMOOTH_PARAM = "FM_AngleLowSpeedSmoothing"
CRAWL_PARAM = "FM_AngleCrawlHold"
READ_PERIOD_FRAMES = 20  # model frames: once a second at 20 Hz
SMOOTH_RAMP_SECONDS = 1.0

# modelDataV2SP.fmCrawlHold
CRAWL_NOT_REPORTED = 0  # logs from before this field, or a modelDataV2SP not from modeld
CRAWL_OFF = 1           # the setting is off (or the car has no crawl hold: CarParams.lateralCrawlHoldSpeed 0)
CRAWL_ON = 2            # on, not holding this frame
CRAWL_HOLDING = 3       # on and holding: the request was replaced by the hold's curvature this frame
CRAWL_RELEASING = 4     # leaving a hold: the output is a crossfade from the held value to the request (the setting
                        # turned off while holding, or, since AdventurePilot d2bfa70f2, speed back above the hold speed
                        # or the path bending)


def read_toggle(params, key: str) -> bool:
  """A BOOL setting that defaults on; unset or unreadable -> on (AdventurePilot's behaviour)."""
  try:
    value = params.get(key, return_default=True)
  except Exception:
    return True
  return True if value is None else bool(value)


def smooth_scale_from_model(md_sp, seen: bool, fallback: float) -> float:
  """controlsd: the smoothing share modeld used (modelDataV2SP), or fallback before modeld has reported it."""
  if seen and md_sp.fmCrawlHold != CRAWL_NOT_REPORTED:
    return float(md_sp.fmLatSmoothScale)
  return fallback


class FmLowSpeedSteering:
  def __init__(self, CP, params, dt: float = DT_MDL):
    self.params = params
    self.smooth_max = CP.lateralSmoothSeconds   # AdventurePilot's value, kept in CarParams (0 on every other car)
    self.hold_speed = CP.lateralCrawlHoldSpeed  # likewise
    self.crawl_hold = CrawlHold()
    self.ramp_step = dt / SMOOTH_RAMP_SECONDS
    self.frame = 0
    self.held = False  # the crawl hold replaced the request this frame, fully (holding) or partly (crossfading out)
    self.smooth_on = self.hold_on = True
    # FM Pilot Low-Speed Geometry (FM_LowSpeedGeometry, off by default; set by modeld_v2 each frame): while it is on it
    # replaces the crawl hold, so no hold starts and one in progress fades out as when the setting is turned off
    self.geometry_on = False
    self.read_params()
    self.smooth_scale = 1.0 if self.smooth_on else 0.0  # the drive starts with the stored setting, no ramp

  def read_params(self) -> None:
    self.smooth_on = read_toggle(self.params, SMOOTH_PARAM)
    self.hold_on = read_toggle(self.params, CRAWL_PARAM)

  def update(self) -> None:
    """Once per model frame, before lat_smooth_seconds: the settings once a second, then one ramp step."""
    if self.frame % READ_PERIOD_FRAMES == 0:
      self.read_params()
    self.frame += 1
    self.held = False
    target = 1.0 if self.smooth_on else 0.0
    self.smooth_scale = min(max(target, self.smooth_scale - self.ramp_step), self.smooth_scale + self.ramp_step)

  def lat_smooth_seconds(self, v_ego: float) -> float:
    return get_lat_smooth_seconds(v_ego, self.smooth_max * self.smooth_scale)

  def crawl(self, curvature: float, prev_curvature: float, v_ego: float, plan_x, plan_y, lat_active: bool) -> float:
    out = self.crawl_hold.update(curvature, prev_curvature, v_ego, plan_x, plan_y, self.hold_speed, lat_active,
                                 enabled=self.hold_on and not self.geometry_on)
    # weight: 1 while holding, falling to 0 over the crossfade out; anything above 0 means the hold is in the output
    self.held = self.crawl_hold.weight > 0.0
    return out

  @property
  def crawl_state(self) -> int:
    if self.held:
      return CRAWL_HOLDING if self.crawl_hold.holding else CRAWL_RELEASING
    if not self.hold_on or self.geometry_on or self.hold_speed <= 0.0:
      return CRAWL_OFF
    return CRAWL_ON

  def fill(self, md_sp) -> None:
    md_sp.fmLatSmoothScale = float(self.smooth_scale)
    md_sp.fmCrawlHold = self.crawl_state
