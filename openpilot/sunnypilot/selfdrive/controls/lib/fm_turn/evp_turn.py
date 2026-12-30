"""
EVPilot's turns: when a turn signal's hint goes to the driving model.

Copyright (c) 2020, Comma.ai, Inc.
SPDX-License-Identifier: MIT
Copyright (c) 2024, Haibin Wen, SUNNYPILOT LLC (custom MIT license, LICENSE.md):
"This software is licensed under a custom license requiring permission for use."

Ported for FM Pilot from EVPilot (evpilotgo/openpilot), dev 69daa3ad12:
- EvpTurnHint: selfdrive/controls/lib/desire_helper.py (d155c39bae, 4165d81ee9).
Its R1T wheelbase and steering ratio are the car's own here (CarParams), and the reason and count are new, for logs only.
"""
import math

from openpilot.cereal import custom
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.helpers import TurnHintReason

TurnDirection = custom.ModelDataV2SP.TurnDirection

# The model only sees a turn desire on its rising edge, and forgets it ~6.5 s later, so a turn signalled early (approaching, waiting at a
# light, lining up) is dropped before the truck gets there. Re-send it until the truck has actually turned: wheel near centre, and the
# heading hasn't changed TURN_STARTED_HEADING toward the signal yet. A pulse once the truck has turned reads as a request for another turn.
# Lining up before a turn moves the wheel 75-80 deg but the heading only ~5-15 deg. Early in a turn the heading lags the wheel, so the
# wheel limit is what keeps pulses out of a turn; the heading latch covers the wheel coming back to centre with the blinker still on.
TURN_REPULSE_MAX_ANGLE = 30.                # deg
TURN_REPULSE_INTERVAL = 60                  # model frames (3 s), keeps the pulse well under the ~6.5 s forget time
TURN_STARTED_HEADING = math.radians(30.)    # rad, latched until the turn desire ends
TURN_STARTED_ANGLE = 150.                   # deg, a wheel this far is a real turn (lining up reaches ~80), also latched
# After a completed turn (started latch tripped, then the blinker went off), a blinker that comes back on within TURN_COOLDOWN gets no turn
# desire for that whole blinker episode: on their route 2e5e/00000057 it sent the truck toward the next side street.
TURN_COOLDOWN = 5.                          # s


class EvpTurnHint:
  """In DesireHelper, one call each per model frame: admit() before the lane change logic, send() after it."""

  def __init__(self, cp):
    self.steer_ratio, self.wheelbase = cp.steerRatio, cp.wheelbase
    self.repeat = True  # FM_RepeatDesires. Off: the hint stays on, which the model sees once
    self.frames = 0  # since the last pulse
    self.started = False
    self.heading = 0.  # rad turned toward the signalled side since the turn desire came on
    self.cooldown = 0.  # s left in which a new blinker gets no turn desire
    self.suppressed = False  # this blinker episode came on during the cooldown
    self.prev_signalled = False
    # for logs only
    self.reason = TurnHintReason.OFF
    self.hints_sent = 0
    self.sending = False

  def admit(self, direction, carstate, enabled: bool):
    """direction: what the lane turn controller wants. enabled: its setting."""
    self.cooldown = max(0., self.cooldown - DT_MDL)
    signalled = direction != TurnDirection.none
    if not signalled:
      self.suppressed = False
    elif not self.prev_signalled and self.cooldown > 0.:
      self.suppressed = True
    self.prev_signalled = signalled

    if carstate.leftBlinker == carstate.rightBlinker:
      self.hints_sent = 0
    if not enabled:
      self.reason = TurnHintReason.OFF
    elif carstate.leftBlinker == carstate.rightBlinker:
      self.reason = TurnHintReason.NO_SIGNAL
    elif signalled:
      self.reason = TurnHintReason.AFTER_TURN
    else:
      blind_spot = carstate.leftBlindspot if carstate.leftBlinker else carstate.rightBlindspot
      self.reason = TurnHintReason.BLIND_SPOT if blind_spot else TurnHintReason.TOO_FAST
    return TurnDirection.none if self.suppressed else direction

  def send(self, direction, carstate, max_interval: int) -> bool:
    """direction: what admit() returned. max_interval: model frames after which it may have forgotten the hint. -> the hint goes out."""
    if direction == TurnDirection.none:
      if self.started:
        self.cooldown = TURN_COOLDOWN
      self.frames, self.started, self.heading, self.sending = 0, False, 0., False
      return False

    self.frames += 1
    turn_sign = 1. if direction == TurnDirection.turnLeft else -1.  # steering angle + = left
    yaw_rate = carstate.vEgo * math.tan(math.radians(carstate.steeringAngleDeg) / self.steer_ratio) / self.wheelbase
    self.heading += turn_sign * yaw_rate * DT_MDL
    if self.heading > TURN_STARTED_HEADING or abs(carstate.steeringAngleDeg) > TURN_STARTED_ANGLE:
      self.started = True
    before_turn = not self.started and abs(carstate.steeringAngleDeg) < TURN_REPULSE_MAX_ANGLE
    gap = self.repeat and self.frames >= min(max_interval, TURN_REPULSE_INTERVAL) and before_turn
    if gap:
      self.frames = 0  # one frame without it, so the next one is a fresh rising edge
    elif not self.sending:
      self.hints_sent += 1
    self.sending = not gap
    self.reason = TurnHintReason.ALREADY_SENT if gap else TurnHintReason.SENT
    return self.sending
