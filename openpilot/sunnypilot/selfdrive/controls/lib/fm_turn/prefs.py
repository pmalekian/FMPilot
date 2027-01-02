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

TURN_DESIRE_KEY = "FM_TurnDesire"
TURN_MODE_KEY = "FM_TurnMode"
ON_SIGNAL_KEY = "FM_TurnHintOnSignal"
REPEAT_KEY = "FM_RepeatDesires"
STOP_CHECK_KEY = "FM_TurnStopCheck"
SMOOTH_END_KEY = "FM_FollowPathSmoothEnd"
FINISH_TURN_KEY = "FM_FinishTurn"
REFRESH_NS = 1_000_000_000


class TurnDesire(IntEnum):
  """FM_TurnDesire: who tells the driving model about a signaled turn (the hint)."""
  OFF = 0
  LANE_TURN = 1  # AdventurePilot's Lane Turn Desire, in DesireHelper. On a Rivian this choice stands in for its LaneTurnDesire setting
  AUTOMATIC = 2  # StarPilot's Automatic Turn Initiation (turn_intent.py)


class TurnMode(IntEnum):
  """FM_TurnMode: the steering help in a signaled turn, whatever the hint."""
  OFF = 0
  STARPILOT = 1  # StarPilot Turn Assist: low-speed torque assist, and with a FM_TurnDesire its curvature ramps
  EVP_FOLLOW_PATH = 2  # EVPilot's steering to the model's planned path while the hint is on (evp_turn.py)


class RepeatDesires(IntEnum):
  """FM_RepeatDesires: when the hint goes out again while the signal stays on."""
  OFF = 0  # it doesn't
  STOCK = 1  # the hint's own rule: Lane Turn Desire every ~5 s, also in the turn; Automatic Turn Initiation every 3 s until the turn starts
  EVP = 2  # EVPilot's, for either: every 3 s until the turn starts, and none for a signal that comes on within 5 s after a turn


def _read(get, key: str, default: bool) -> bool:
  try:
    return bool(get(key))
  except (OSError, UnknownKeyName):
    return default


def _read_choice(get, key: str, choices, default):
  try:
    return choices(get(key))
  except (OSError, UnknownKeyName, ValueError):  # ValueError: a number that is no choice
    return default


class ChoicePreference:
  """FM_TurnDesire or FM_TurnMode. Read about once a second and only with no signal and no maneuver, so a change never reaches into a
  turn that is under way. Always 0 on a car that isn't a Rivian. modeld and controlsd each keep their own."""
  key: str
  choices: type[IntEnum]

  def __init__(self, get, cp):
    self.get = get
    self.supported = get is not None and is_rivian(cp)
    self.applied = self.read() if self.supported else self.choices(0)
    self.last_read_ns = 0

  def read(self):
    return _read_choice(self.get, self.key, self.choices, self.choices(0))

  def sample(self, now_ns: int, *, signaling: bool = False, maneuver_active: bool = False):
    if self.supported and not signaling and not maneuver_active and not 0 <= now_ns - self.last_read_ns < REFRESH_NS:
      self.applied, self.last_read_ns = self.read(), now_ns
    return self.applied


class TurnModePreference(ChoicePreference):
  key, choices = TURN_MODE_KEY, TurnMode


class TurnDesirePreference(ChoicePreference):
  key, choices = TURN_DESIRE_KEY, TurnDesire

  def __init__(self, get, cp):
    super().__init__(get, cp)
    if self.applied == TurnDesire.AUTOMATIC:
      self.applied = TurnDesire.OFF  # as on StarPilot: from the first moment without a signal, not in one that was on at the start


@dataclass(frozen=True)
class TurnHintSettings:
  on_signal: bool = True  # the signal alone hints the turn; off: StarPilot's wait for the model's own forecast
  repeat: RepeatDesires = RepeatDesires.STOCK
  stop_check: bool = False  # StarPilot's stop handling for Lane Turn Desire too, and with it for EVP Follow Path


def read_settings(get) -> TurnHintSettings:
  return TurnHintSettings(_read(get, ON_SIGNAL_KEY, True), _read_choice(get, REPEAT_KEY, RepeatDesires, RepeatDesires.STOCK),
                          _read(get, STOP_CHECK_KEY, False))


class TurnHintPreference:
  """Read about once a second, never during a signal: a change applies from the next one."""
  settings_type = TurnHintSettings
  read = staticmethod(read_settings)

  def __init__(self, get):
    self.get = get
    self.settings = self.settings_type() if get is None else self.read(get)
    self.last_read_ns = 0

  def sample(self, now_ns: int, *, signaling: bool):
    if self.get is not None and not signaling and not 0 <= now_ns - self.last_read_ns < REFRESH_NS:
      self.settings, self.last_read_ns = self.read(self.get), now_ns
    return self.settings


@dataclass(frozen=True)
class FollowPathSettings:
  """With FM_TurnMode 2, EVP Follow Path."""
  smooth_end: bool = False  # it lets go over the rest of the turn, not within 0.25 s
  finish_turn: bool = False  # finish_turn.py steers in right turns


def read_follow_path(get) -> FollowPathSettings:
  return FollowPathSettings(_read(get, SMOOTH_END_KEY, False), _read(get, FINISH_TURN_KEY, False))


class FollowPathPreference(TurnHintPreference):
  settings_type = FollowPathSettings
  read = staticmethod(read_follow_path)
