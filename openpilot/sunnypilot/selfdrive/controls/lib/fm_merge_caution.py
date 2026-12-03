"""
FM Pilot: Merge Watch's planner side (FM_MergeWatch, on by default, Dec 2026). While the car code's Merge Watch
(opendbc/car/rivian/fm_merge_watch.py, fmCarState.rivianMergeCaution) sees a car close ahead drifting into the lane,
the planner stops accelerating: the acceleration target is capped, the cap easing from where it was down to zero at
CAP_DOWN (no step) and back up at CAP_UP once it clears. It never asks for braking: a target already below zero is
left as it is. selfdrived chimes once (fmMergeCaution). Without fresh camera data nothing changes.
"""
from openpilot.common.realtime import DT_MDL

PARAM = "FM_MergeWatch"
CAP_DOWN = 2.0   # m/s^2 per s
CAP_UP = 1.0     # m/s^2 per s
CAP_FREE = 4.0   # m/s^2: no cap
PARAMS_PERIOD_FRAMES = 100


class FmMergeCaution:
  def __init__(self, params=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.enabled = True
    self.frame = 0
    self.cap = CAP_FREE
    self.active = False
    self.read_params()

  def read_params(self) -> None:
    self.enabled = self.params.get_bool(PARAM)

  def update(self, fm, fresh: bool, a_target: float, a_prev: float, dt: float = DT_MDL) -> float:
    """a_target: the planner's acceleration target this frame; a_prev: last frame's output (the cap starts there)."""
    self.frame += 1
    if self.frame % PARAMS_PERIOD_FRAMES == 0:
      self.read_params()
    self.active = bool(self.enabled and fresh and fm.rivianMergeCaution)
    if self.active:
      start = max(min(self.cap, max(a_prev, 0.0)), 0.0) if self.cap >= CAP_FREE else self.cap
      self.cap = max(start - CAP_DOWN * dt, 0.0)
    else:
      self.cap = min(self.cap + CAP_UP * dt, CAP_FREE) if self.cap < CAP_FREE else CAP_FREE
    if a_target > 0.0 and a_target > self.cap:
      return max(self.cap, 0.0)
    return a_target
