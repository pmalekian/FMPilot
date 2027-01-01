"""
FM Pilot: Hold the Wheel at a Stop (FM_HoldWheelAtStop, off by default).

Below 0.3 m/s the model's steering request is frozen at the last one from before the stop. A driver who straightens the wheel there gets it
turned back as soon as angle steers again (Dec 31, 2026: six times in one stop, from straight to 144 deg). With this on, once the driver
steers at a stop the request is the wheel where they leave it, as it is after switching steering off and on. From 0.3 m/s the model steers
again. Without a hand on the wheel nothing changes.
"""
from openpilot.common.realtime import DT_MDL

STOPPED_SPEED = 0.3  # m/s, where get_action_from_model freezes the request (MIN_LAT_CONTROL_SPEED)
FOLLOW_TIME = 1.0    # s after the last push in which the request still follows the wheel: it settles, and a hand leaves slowly


class WheelHold:
  def __init__(self):
    self.since_push = FOLLOW_TIME
    self.curvature: float | None = None

  def update(self, enabled: bool, lat_active: bool, v_ego: float, pressed: bool, measured: float) -> float | None:
    """Once per model frame. measured: the wheel's own curvature. Returns the request to send instead of the model's, or None."""
    # a push that began just before the stop counts
    self.since_push = 0.0 if pressed else min(self.since_push + DT_MDL, FOLLOW_TIME)
    if not enabled or not lat_active or v_ego > STOPPED_SPEED:
      self.curvature = None
    elif self.since_push < FOLLOW_TIME:
      self.curvature = float(measured)
    return self.curvature
