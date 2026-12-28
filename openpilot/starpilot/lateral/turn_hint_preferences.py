"""FM Pilot: the two turn hint toggles below 20 mph, for the cars low_speed_confidence covers (Rivian R1 Gen 1)."""
from dataclasses import dataclass

from openpilot.common.params import UnknownKeyName
from openpilot.starpilot.saved_source import read_saved

ON_SIGNAL_KEY = "TurnHintOnSignal"
REPEAT_KEY = "TurnHintRepeat"
REFRESH_NS = 1_000_000_000


@dataclass(frozen=True)
class TurnHintSettings:
  on_signal: bool = True  # the signal alone hints the turn; off: StarPilot's wait for the model's own forecast
  repeat: bool = False  # hint again every 3 s until the turn starts


def read_settings(params) -> TurnHintSettings:
  def boolean(key, default):
    try:
      raw, readable = read_saved(params, key, 8)
    except (OSError, UnknownKeyName):
      return default
    return raw == b"1" if readable and raw in (b"0", b"1") else default
  return TurnHintSettings(boolean(ON_SIGNAL_KEY, True), boolean(REPEAT_KEY, False))


class TurnHintPreference:
  """Read about once a second, never during a signal: a change applies from the next one."""
  def __init__(self, params):
    self.params = params
    self.settings = TurnHintSettings() if params is None else read_settings(params)
    self.last_read_ns = 0

  def sample(self, now_ns: int, *, signaling: bool) -> TurnHintSettings:
    if self.params is not None and not signaling and not 0 <= now_ns - self.last_read_ns < REFRESH_NS:
      self.settings, self.last_read_ns = read_settings(self.params), now_ns
    return self.settings
