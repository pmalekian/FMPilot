"""FM Pilot: Blendful as the alternative to StarPilot's Lane Centering, one of them at a time.

controlsd applies both corrections, so it alone decides which one acts, whatever the saved settings say:
- Lane Centering wins when both settings are on. Restoring a backup from before Blendful then does what it says, and a
  stray Blendful value can never change how StarPilot's own feature drives.
- There is one applied Blendful correction and it is rate limited. Switching from Lane Centering, it takes over the
  curvature Lane Centering was adding, lets that go to zero and only then lets Blendful build. Switching to Lane
  Centering, Lane Centering waits until it has let go (`releasing`).
"""
from dataclasses import dataclass
import math

from openpilot.cereal import log
from openpilot.common.params import UnknownKeyName
from openpilot.common.realtime import DT_CTRL
from openpilot.starpilot.lateral.blendful import FADE_JERK, MIN_SPEED, MIN_SPEED_LOWEST, RELEASE_JERK, Blendful, lane_view, slew
from openpilot.starpilot.lateral.lane_centering import LaneCenteringSettings
from openpilot.starpilot.lateral.signal_turn import LOW_SPEED_MPS
from openpilot.starpilot.saved_source import read_saved

KEY = 'Blendful'
MIN_SPEED_KEY = 'BlendfulMinSpeedMps'
LANE_CENTERING_KEY = 'LaneCentering'
# Saving one On saves the other Off (the settings owner), and controlsd never lets both act.
EXCLUSIVE = {KEY: LANE_CENTERING_KEY, LANE_CENTERING_KEY: KEY}

STALE_RESET_S = 0.5  # model input missing this long: start over
TURN_DESIRE_PROB = 0.5
MAX_TICK_S = 0.05


@dataclass(frozen=True)
class BlendfulSettings:
  enabled: bool = False
  pause_on_signal: bool = True
  minimum_speed_mps: float = MIN_SPEED


def read_settings(params, lane_centering: LaneCenteringSettings) -> BlendfulSettings:
  """The saved choice after the exclusion: off while Lane Centering is on. An unreadable value is off or its default."""
  def raw(key):
    try:
      value, readable = read_saved(params, key, 64)
    except (OSError, UnknownKeyName):
      return b''
    return value if readable else b''

  minimum = raw(MIN_SPEED_KEY)
  try:
    speed = MIN_SPEED if minimum is None else float(minimum)
  except ValueError:
    speed = MIN_SPEED
  speed = min(max(speed, MIN_SPEED_LOWEST), MIN_SPEED) if math.isfinite(speed) else MIN_SPEED
  return BlendfulSettings(raw(KEY) == b'1' and raw('SafeMode') in (None, b'0') and not lane_centering.enabled,
                          raw('LaneCenteringPauseOnSignal') != b'0', speed)


class BlendfulHost:
  REFRESH_NS = 1_000_000_000

  def __init__(self, params, *, settings_reader=None):
    self.params = params
    self.settings_reader = settings_reader
    self.settings = BlendfulSettings()
    self.blendful = Blendful()
    self.last_refresh_ns: int | None = None
    self.last_tick_ns: int | None = None
    self.selected = False
    self.handover = False  # still letting go of Lane Centering's curvature
    self.correction = 0.0  # what controlsd adds, before its curvature limits
    self.target = 0.0
    self.model_ns = 0
    self.stale_s = 0.0
    self.reason = 'off'

  @property
  def releasing(self) -> bool:
    """Blendful is no longer chosen but hasn't let go yet: Lane Centering waits."""
    return not self.selected and self.correction != 0.0

  def _refresh(self, now_ns: int, lane_centering: LaneCenteringSettings) -> None:
    if self.settings_reader is not None:
      self.settings = self.settings_reader()
    elif self.last_refresh_ns is None or not 0 <= now_ns - self.last_refresh_ns < self.REFRESH_NS:
      self.settings = read_settings(self.params, lane_centering)
      self.last_refresh_ns = now_ns

  def _reset(self) -> None:
    self.blendful.reset()
    self.target = 0.0
    self.model_ns = 0
    self.stale_s = 0.0

  def _hold(self, model, v_ego: float, *, signal: bool, maneuver: bool, turning: bool) -> str:
    """Why Blendful may not act now, although it is chosen and steering is on."""
    if maneuver:
      return 'maneuver'
    if model.meta.laneChangeState != log.LaneChangeState.off:
      return 'lane_change'
    if turning:
      return 'turn_assist'
    # Below 20 mph a signal is a turn: AdventurePilot's turn desire makes Blendful let go there whatever the setting
    if signal and (self.settings.pause_on_signal or v_ego < LOW_SPEED_MPS):
      return 'turn_signal'
    desire = model.meta.desireState
    if len(desire) > int(log.Desire.turnRight) and desire[int(log.Desire.turnLeft)] + desire[int(log.Desire.turnRight)] > TURN_DESIRE_PROB:
      return 'turn_desire'
    return ''

  def update(self, model, *, now_ns: int, model_ns: int, lane_centering: LaneCenteringSettings, lane_applied: float, v_ego: float,
             lateral_active: bool, inputs_valid: bool, signal: bool = False, maneuver: bool = False, turning: bool = False) -> float:
    """One control tick. `lane_centering` is what Lane Centering uses this tick, `lane_applied` what it added last tick."""
    previous, self.last_tick_ns = self.last_tick_ns, now_ns
    dt = DT_CTRL if previous is None or not 0 < now_ns - previous <= MAX_TICK_S * 1e9 else (now_ns - previous) * 1e-9
    self._refresh(now_ns, lane_centering)
    selected = self.settings.enabled and not lane_centering.enabled
    if selected and not self.selected:
      self._reset()
      if self.correction == 0.0 and lane_applied != 0.0 and math.isfinite(lane_applied):
        self.correction, self.handover = lane_applied, True
    elif not selected and self.selected:
      self._reset()
    self.selected = selected
    self.blendful.min_speed = self.settings.minimum_speed_mps
    if not selected and self.correction == 0.0:
      self.reason = 'off'
      return 0.0
    if not lateral_active or not math.isfinite(v_ego):
      # Nothing steers: start from zero at the next engagement
      self._reset()
      self.correction, self.handover = 0.0, False
      self.reason = 'lateral_inactive' if selected else 'off'
      return 0.0

    if not selected or self.handover:
      self.reason = 'lane_centering_releasing' if selected else 'releasing'
      self.correction = slew(self.correction, 0.0, v_ego, dt, FADE_JERK)
      self.handover = self.handover and self.correction != 0.0
      return self.correction

    if not inputs_valid:
      self.reason = 'model_invalid'
      self.stale_s += dt
      if self.stale_s >= STALE_RESET_S:
        self.blendful.reset()
      self.target = 0.0
    else:
      self.stale_s = 0.0
      if model_ns != self.model_ns:
        self.model_ns = model_ns
        hold = self._hold(model, v_ego, signal=signal, maneuver=maneuver, turning=turning)
        view = None if hold else lane_view(model)
        curvature = float(model.action.desiredCurvature)
        if not math.isfinite(curvature):
          hold, view, curvature = 'model_invalid', None, 0.0
        self.target = self.blendful.update(view, v_ego, not hold, curvature)
        if not math.isfinite(self.target):
          self._reset()
        self.reason = (hold or ('no_lines' if view is None else
                                'below_minimum_speed' if v_ego < self.settings.minimum_speed_mps else 'active'))
    self.correction = slew(self.correction, self.target, v_ego, dt, RELEASE_JERK)
    return self.correction


def write_state(state, host: BlendfulHost, applied: float) -> None:
  """starpilotLateralState.blendful for the logs and the onroad lines; left out while Blendful has nothing to do."""
  if not host.selected and host.correction == 0.0:
    return
  core, out = host.blendful, state.blendful
  out.version = 1
  out.modelMonoTime = host.model_ns
  out.selected = host.selected
  out.active = host.reason == 'active'
  out.reason = host.reason
  out.targetCorrection = host.target
  out.requestedCorrection = host.correction
  out.appliedCorrection = applied
  out.trust = float(core.trust)
  out.goingAround = bool(core.going_around)
  out.leftProb = core.l_prob
  out.rightProb = core.r_prob
  out.laneWidth = float(core.lane_width.x)
  out.usualOffset = float(core.usual_offset.x)
  out.modelCurvature = core.model_curvature
  out.minimumSpeed = core.min_speed
