"""
FM_FinishTurn, with EVP Follow Path: carry on with a signaled right turn the driving model forgets half way.

Jan 1, 2027, 62--2 +34.6: a wide T junction without lines, the road to the right out of view. The model planned the turn, and with 10 to 17 deg
turned its plan went from 88 deg to 29 deg to go. Follow Path copies the plan, so the truck rolled on almost straight until the driver took over.

A ledger of the heading: degrees turned since the signal's hint + degrees the model still plans to turn. In a good turn the sum stays near 90 all
the way round (93 % or more in the three turns after that one). When it drops under BROKEN early in the turn, the request gets a floor of
an ordinary right turn, until the model is back, the turn is nearly done, or the driver says otherwise. Over 90 logged turns of 45 deg and more
(Dec 30 to Jan 1) it acts in the two the model forgot, 62--2 and 58--0.

It can't tell a forgotten turn from a plan dropped because something is in the way: the driver's hand or brake ends it, and it never brakes or
accelerates. Never above 7 m/s, never against a model that steers the other way, and not in left turns (oncoming traffic): those, and right turns
with the setting off, are only logged as what it would have done.

Curvature, heading and plan are positive right, the driver's torque positive left. 100 Hz, the ledger once per model frame.
"""
import math
from collections import deque
from enum import IntEnum

import numpy as np

from openpilot.common.realtime import DT_CTRL, DT_MDL

TOTAL = (65.0, 95.0)          # deg: less planned isn't a turn to finish; never more than that
TOTAL_HELD = 5                # model frames the plan must have held it
TOTAL_UNTIL = 12.0            # deg turned: what the model plans after that doesn't raise the total
KNOWN = 10                    # model frames the total must be known before it counts
BROKEN = 0.75                 # of the total. 0.70 picks the same two turns, 0.80 starts to act in others
BROKEN_FRAMES = 2
WINDOW = (4.0, 20.0)          # deg turned. Three lefts on roads that bend 50 to 60 deg drop at 27 to 29
MENDED = 0.9
MENDED_FRAMES = 6
MAX_TURNED, MAX_TIME = 45.0, 3.5  # deg and s on its own
CURVATURE = 0.095             # 1/m. The driver's untouched right turns 0.081 to 0.105 at 30 to 40 deg, the one over the curb 0.106 to 0.113
LAST = (5.0, 45.0)            # deg to go: nothing, all of it
SPEED = (5.0, 7.0)            # m/s: all of it, nothing
MIN_SPEED = 0.8               # m/s
MAX_LAT_ACCEL = 2.5           # m/s^2
RISE, FALL, LET_GO = 0.06, 0.15, 0.4  # 1/m per s. LET_GO: the driver, no signal or plan any more, or the model steering away
PUSH, PUSH_TIME = 1.0, 0.15   # Nm against the turn, s
STALE = 0.2                   # s without a model frame
EXIT_COUNTS_FROM = 30.0       # deg turned


class FinishState(IntEnum):
  """CarControlSP.fmFinishTurn"""
  IDLE = 0
  WATCHING = 1  # the total is known
  STEERING = 2
  WOULD = 3  # a left turn, or the setting is off


class FinishTurn:
  def __init__(self):
    self.frame_id = None
    self.age = 0.0  # s since the last model frame
    self.reset()

  def reset(self, direction: float = 0.0):
    self.direction = direction  # of the turn the model was told about
    self.heading = self.lowest = 0.0  # deg into the turn. The lowest: after a swing-out it counts from there
    self.planned = 0.0  # deg the model still wants to turn
    self.recent: deque[float] = deque(maxlen=TOTAL_HELD)
    self.total = 0.0  # deg, 0 = not known
    self.known = self.short = self.whole = 0  # model frames
    self.holding = self.over = False  # over: until the next signal
    self.let_go = False  # over, and quickly: the driver, or no signal or plan any more
    self.held_time = self.held_from = self.against = 0.0
    self.floor = 0.0  # 1/m into the turn

  @property
  def turned(self) -> float:
    return self.heading - self.lowest

  @property
  def exit_counts(self) -> bool:
    """For Follow Path. Pulling away from a stop the model's request collapses right at the start, and Follow Path took that for the end of the
    turn in 7 of 17 turns from under 2 m/s (58--0 would have been one)."""
    return self.direction <= 0.0 or self.turned >= EXIT_COUNTS_FROM

  def watch(self, direction: float, v_ego: float, measured: float, planned: float | None, frame_id: int) -> None:
    """Before Follow Path. direction: +1 right, -1 left, 0 no turn. measured: the truck's curvature. planned: the heading at the end of the
    model's plan, deg, None if there is none."""
    new = frame_id != self.frame_id
    self.frame_id, self.age = frame_id, 0.0 if new else self.age + DT_CTRL
    if direction == 0.0 or planned is None or not (math.isfinite(planned) and math.isfinite(measured)) or self.age > STALE:
      self.over = self.let_go = True  # what it adds goes first
      if self.direction != 0.0 and self.floor <= 0.0:
        self.reset()
      return
    if direction != self.direction:
      self.reset(direction)
    self.heading += math.degrees(self.direction * v_ego * measured) * DT_CTRL
    self.lowest = min(self.lowest, self.heading)
    if new:
      self._count(self.direction * planned)

  def _count(self, planned: float) -> None:
    self.planned, turned = planned, self.turned
    ledger = turned + planned
    self.recent.append(ledger)
    if turned < TOTAL_UNTIL and len(self.recent) == TOTAL_HELD and min(self.recent) >= TOTAL[0]:
      self.total = max(self.total, min(*self.recent, TOTAL[1]))
    self.known += self.total > 0.0
    if self.holding:
      self.held_time += DT_MDL
      self.whole = self.whole + 1 if ledger > MENDED * self.total else 0
      if self.whole >= MENDED_FRAMES:
        self.holding = False
      elif self.held_time > MAX_TIME or turned - self.held_from > MAX_TURNED:
        self.holding, self.over = False, True
    else:
      short = self.known >= KNOWN and WINDOW[0] <= turned <= WINDOW[1] and ledger < BROKEN * self.total
      self.short = self.short + 1 if short else 0

  def update(self, requested: float, v_ego: float, driver_torque: float, brake: bool) -> float:
    """After Follow Path. -> 1/m it adds to the request, positive right."""
    if self.direction == 0.0:
      return 0.0
    into = self.direction * requested
    self.against = self.against + DT_CTRL if self.direction * driver_torque > PUSH and self.turned > 0.0 else 0.0
    if self.against >= PUSH_TIME - 1e-6 or (brake and self.holding):
      self.over = self.let_go = True
    away = into <= 0.0
    if self.over:
      self.holding = False
    elif self.short >= BROKEN_FRAMES and not self.holding and not brake and not away:
      self.holding, self.held_time, self.held_from, self.whole, self.short = True, 0.0, self.turned, 0, 0

    target = 0.0
    if self.holding and not away and v_ego > MIN_SPEED:
      target = CURVATURE * float(np.interp(self.total - self.turned, LAST, [0.0, 1.0]) * np.interp(v_ego, SPEED, [1.0, 0.0]))
      target = min(target, MAX_LAT_ACCEL / max(v_ego, 1.0) ** 2)
    if target > self.floor:
      self.floor = min(target, max(self.floor, into) + RISE * DT_CTRL)
    else:
      self.floor = max(target, self.floor - (LET_GO if self.let_go or away else FALL) * DT_CTRL)
    return self.direction * max(self.floor - into, 0.0) if self.floor > 0.0 else 0.0

  def state(self, steers: bool) -> FinishState:
    if self.floor > 0.0:
      return FinishState.STEERING if steers else FinishState.WOULD
    return FinishState.WATCHING if self.total > 0.0 and not self.over else FinishState.IDLE
