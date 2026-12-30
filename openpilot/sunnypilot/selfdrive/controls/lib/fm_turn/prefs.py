"""
When the turn settings take effect. Each reader takes a callable that returns a setting's value (read_setting with the Params bound).

Ported from StarPilot via FM Pilot's StarPilot port 546ad3b68: starpilot/lateral/turn_initiation_preferences.py and
turn_hint_preferences.py. TurnModePreference is new: StarPilot read Turn Assist once at start.

Copyright (c) 2018, Comma.ai, Inc.
Copyright (c) 2026, firestar5683 and StarPilot contributors
SPDX-License-Identifier: MIT
"""
from dataclasses import dataclass
from enum import IntEnum

from openpilot.common.params import UnknownKeyName
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.helpers import is_rivian

TURN_MODE_KEY = "FM_TurnMode"
TURN_HINT_KEY = "FM_TurnHint"
ON_SIGNAL_KEY = "FM_TurnHintOnSignal"
REPEAT_KEY = "FM_RepeatDesires"
REFRESH_NS = 1_000_000_000


class TurnMode(IntEnum):
  """FM_TurnMode"""
  OFF = 0  # AdventurePilot's own Lane Turn Desire, if that is on
  STARPILOT = 1  # StarPilot Turn Assist: torque assist, curvature ramps, and its hint with FM_TurnHint
  EVP_FOLLOW_PATH = 2  # EVPilot's hint and its steering to the model's planned path (evp_turn.py)


def _read(get, key: str, default: bool) -> bool:
  try:
    return bool(get(key))
  except (OSError, UnknownKeyName):
    return default


def _read_mode(get) -> TurnMode:
  try:
    return TurnMode(get(TURN_MODE_KEY))
  except (OSError, UnknownKeyName, ValueError):  # ValueError: a number that is no mode
    return TurnMode.OFF


class TurnModePreference:
  """FM_TurnMode. Read about once a second and only with no signal and no maneuver, so a change never reaches into a turn that is
  under way. Always off on a car that isn't a Rivian. modeld and controlsd each keep one."""
  def __init__(self, get, cp):
    self.get = get
    self.supported = is_rivian(cp)
    self.applied = _read_mode(get) if self.supported else TurnMode.OFF
    self.last_read_ns = 0

  def sample(self, now_ns: int, *, signaling: bool = False, maneuver_active: bool = False) -> TurnMode:
    if self.supported and not signaling and not maneuver_active and not 0 <= now_ns - self.last_read_ns < REFRESH_NS:
      self.applied, self.last_read_ns = _read_mode(self.get), now_ns
    return self.applied


class TurnInitiationPreference:
  """FM_TurnHint, for T3 and T2, both only in StarPilot Turn Assist mode. Off applies at the next read (about once a second), on only with
  no signal and no maneuver."""
  def __init__(self, get):
    self.get = get
    self.last_read_ns = None
    self.requested = self.applied = False

  def sample(self, now_ns, *, signaling=False, maneuver_active=False):
    if type(now_ns) is not int or now_ns <= 0 or (self.last_read_ns is not None and now_ns < self.last_read_ns):
      self.last_read_ns = None
      self.requested = self.applied = False
      return False
    if self.last_read_ns is None or now_ns - self.last_read_ns >= REFRESH_NS:
      self.requested = _read(self.get, TURN_HINT_KEY, False)
      self.last_read_ns = now_ns
    if not self.requested:
      self.applied = False
    elif not signaling and not maneuver_active:
      self.applied = True
    return self.applied


@dataclass(frozen=True)
class TurnHintSettings:
  on_signal: bool = True  # the signal alone hints the turn; off: StarPilot's wait for the model's own forecast
  repeat: bool = False  # FM_RepeatDesires: hint again every 3 s until the turn starts, in every turn mode


def read_settings(get) -> TurnHintSettings:
  return TurnHintSettings(_read(get, ON_SIGNAL_KEY, True), _read(get, REPEAT_KEY, False))


class TurnHintPreference:
  """Read about once a second, never during a signal: a change applies from the next one."""
  def __init__(self, get):
    self.get = get
    self.settings = TurnHintSettings() if get is None else read_settings(get)
    self.last_read_ns = 0

  def sample(self, now_ns: int, *, signaling: bool) -> TurnHintSettings:
    if self.get is not None and not signaling and not 0 <= now_ns - self.last_read_ns < REFRESH_NS:
      self.settings, self.last_read_ns = read_settings(self.get), now_ns
    return self.settings
