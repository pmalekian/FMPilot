"""
When the Turn Assist settings take effect. Each reader takes a get_bool-like callable (Params().get_bool).

Ported from StarPilot via FM Pilot's StarPilot port 546ad3b68: starpilot/lateral/turn_initiation_preferences.py and
turn_hint_preferences.py. TurnAssistPreference is new: StarPilot read Turn Assist once at start.

Copyright (c) 2018, Comma.ai, Inc.
Copyright (c) 2026, firestar5683 and StarPilot contributors
SPDX-License-Identifier: MIT
"""
from dataclasses import dataclass

from openpilot.common.params import UnknownKeyName
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.torque_turn_assist import turn_assist_supported

TURN_ASSIST_KEY = "FM_TurnAssist"
TURN_HINT_KEY = "FM_TurnHint"
ON_SIGNAL_KEY = "FM_TurnHintOnSignal"
REPEAT_KEY = "FM_TurnHintRepeat"
REFRESH_NS = 1_000_000_000


def _read(get_bool, key: str, default: bool) -> bool:
  try:
    return bool(get_bool(key))
  except (OSError, UnknownKeyName):
    return default


class TurnAssistPreference:
  """FM_TurnAssist, for T1 and T2. Read about once a second and only with no signal and no maneuver, so neither on nor
  off changes a turn that is under way. Always off on a car the assist doesn't support."""
  def __init__(self, get_bool, cp):
    self.get_bool = get_bool
    self.supported = turn_assist_supported(cp)
    self.applied = self.supported and _read(get_bool, TURN_ASSIST_KEY, False)
    self.last_read_ns = 0

  def sample(self, now_ns: int, *, signaling: bool = False, maneuver_active: bool = False) -> bool:
    if self.supported and not signaling and not maneuver_active and not 0 <= now_ns - self.last_read_ns < REFRESH_NS:
      self.applied, self.last_read_ns = _read(self.get_bool, TURN_ASSIST_KEY, False), now_ns
    return self.applied


class TurnInitiationPreference:
  """FM_TurnHint, for T3 and T2. Off applies at the next read (about once a second), on only with no signal and no maneuver."""
  def __init__(self, get_bool):
    self.get_bool = get_bool
    self.last_read_ns = None
    self.requested = self.applied = False

  def sample(self, now_ns, *, signaling=False, maneuver_active=False):
    if type(now_ns) is not int or now_ns <= 0 or (self.last_read_ns is not None and now_ns < self.last_read_ns):
      self.last_read_ns = None
      self.requested = self.applied = False
      return False
    if self.last_read_ns is None or now_ns - self.last_read_ns >= REFRESH_NS:
      self.requested = _read(self.get_bool, TURN_HINT_KEY, False)
      self.last_read_ns = now_ns
    if not self.requested:
      self.applied = False
    elif not signaling and not maneuver_active:
      self.applied = True
    return self.applied


@dataclass(frozen=True)
class TurnHintSettings:
  on_signal: bool = True  # the signal alone hints the turn; off: StarPilot's wait for the model's own forecast
  repeat: bool = False  # hint again every 3 s until the turn starts


def read_settings(get_bool) -> TurnHintSettings:
  return TurnHintSettings(_read(get_bool, ON_SIGNAL_KEY, True), _read(get_bool, REPEAT_KEY, False))


class TurnHintPreference:
  """Read about once a second, never during a signal: a change applies from the next one."""
  def __init__(self, get_bool):
    self.get_bool = get_bool
    self.settings = TurnHintSettings() if get_bool is None else read_settings(get_bool)
    self.last_read_ns = 0

  def sample(self, now_ns: int, *, signaling: bool) -> TurnHintSettings:
    if self.get_bool is not None and not signaling and not 0 <= now_ns - self.last_read_ns < REFRESH_NS:
      self.settings, self.last_read_ns = read_settings(self.get_bool), now_ns
    return self.settings
