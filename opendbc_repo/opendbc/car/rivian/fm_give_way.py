"""
FM Pilot: Give Way to Your Hand (FM_GiveWay, off by default).

While torque steers and the driver pushes the wheel the other way, the torque request goes down with how hard they push. The panda's own rule
for the driver's torque lets a 1.6 Nm push still meet 250 to 500 counts (drives of Dec 31, 2026 and Jan 1, 2027; once steering right, away
from an oncoming car). It only ever takes torque away, and only torque against the hand. Assist Yield, for tightening a turn, stays as it is.

FM Pilot original (Jan 1, 2027).
"""
import math

import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.rivian.fm_driver_torque import DriverTorqueObserver

PARAM = "FM_GiveWay"
PUSH_BP = [1.0, 1.6]     # Nm of the driver's own: all of the request, none of it
PUSH_RC = 0.05           # s, low-pass on it
BACK_TIME = 0.5          # s until all of the request is back
SPEED_BP = [13.0, 16.0]  # m/s: streets, not the highway


class GiveWay:
  def __init__(self):
    self.enabled = False
    self.scale = 1.0
    self.observer = DriverTorqueObserver()
    self.push = 0.0      # Nm, positive left

  def update(self, CS) -> None:
    """Every frame."""
    if self.enabled:
      self.push += (self.observer.update(CS.out.steeringAngleDeg, CS.out.steeringTorque) - self.push) * DT_CTRL / (PUSH_RC + DT_CTRL)
    elif self.scale < 1.0 or self.push != 0.0:
      self.__init__()

  def shape(self, request: int, v_ego: float) -> int:
    """request in counts, positive left like the push."""
    if not self.enabled:
      return request
    against = request * self.push < 0.0
    wanted = float(np.interp(abs(self.push), PUSH_BP, [1.0, 0.0])) if against else 1.0
    wanted = max(wanted, float(np.interp(v_ego, SPEED_BP, [0.0, 1.0])))
    self.scale = min(wanted, self.scale + DT_CTRL / BACK_TIME)
    return int(math.copysign(round(abs(request) * self.scale), request)) if against else request
