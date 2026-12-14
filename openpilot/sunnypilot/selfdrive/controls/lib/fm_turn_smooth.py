"""
FM Pilot: Smooth the Turn Request (FM_TurnDesireSmooth, off by default, Dec 14 2026).

A turn desire pulse (the first one, or a repeat from any Repeat the Turn Desire choice) can step the model's curvature
request, and creeping with the blinker on can make it turn / not turn in small jerks. With this on, during a blinker
turn (modelDataV2SP.laneTurnDirection) the model's request goes through a very light low-pass (TAU, ~0.1 s of lag at
most, so the turn doesn't start late). It starts from the request itself (no step) and, when the turn desire ends,
keeps filtering until it has caught up with the request, then hands back. Only the model's request changes, before
Turn Follow, No Swing-Out and controlsd's limits. Logged nowhere new: compare carControl's curvature with
modelV2.action.desiredCurvature.
"""
from openpilot.common.realtime import DT_CTRL

PARAM = "FM_TurnDesireSmooth"
TAU = 0.1               # s
CAUGHT_UP = 1e-4        # 1/m: after the turn desire, the filter hands back once this close to the request
PARAMS_PERIOD_FRAMES = 50


class FmTurnSmooth:
  def __init__(self, params=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.enabled = False
    self.frame = 0
    self.x = None          # filtered request (1/m); None: not filtering
    self.read_params()

  def read_params(self) -> None:
    self.enabled = self.params.get_bool(PARAM)

  def update(self, desired_curvature: float, turn_sign: int, lat_active: bool, dt: float = DT_CTRL) -> float:
    """desired_curvature: the model's request (1/m); turn_sign: +1 right, -1 left, 0 no turn desire"""
    self.frame += 1
    if self.frame % PARAMS_PERIOD_FRAMES == 0:
      self.read_params()
    if not self.enabled or not lat_active:
      self.x = None
      return desired_curvature
    if self.x is None:
      if turn_sign == 0:
        return desired_curvature
      self.x = desired_curvature  # starts from the request: no step
      return desired_curvature
    self.x += (desired_curvature - self.x) * min(dt / (TAU + dt), 1.0)
    out = self.x
    if turn_sign == 0 and abs(self.x - desired_curvature) < CAUGHT_UP:
      self.x = None
    return out
