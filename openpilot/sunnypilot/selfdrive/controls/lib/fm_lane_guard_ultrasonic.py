"""
FM Pilot: Lane Guard: Watch the Side Sensors (Rivian, off by default: FM_LaneGuardUltrasonics, a sub-option of Lane Guard).

Rivian's side ultrasonics (fmCarState: each side sensor's closest reading in the last 60 ms) measure the gap from the
body to something beside the truck. Once something has stayed within OBJECT_MARGIN on one side for PERSIST_T (misses up
to HOLD_T bridged; with the 60 ms window upstream, about 0.25 s of real echo), Lane Guard counts it like a road edge
with that margin (lane_guard.py: a push away, shaped by Lane Guard's own low-pass and jerk limit). The object is taken
to run along that side's trusted lane line, else its road edge, else the plan, so the gap ahead grows as the plan moves
away from it. The push never takes more than the room the model sees on the other side (its trusted lane line or road
edge, less Lane Guard's margins), and only BLIND_ROOM when it sees neither; and while an object is guarded, the other
side's lane line never pushes the body toward it, its road edge only to within Lane Guard's edge margin of it.
Paused with the lane lines (blinker, lane change, the second after); everything else (speed, driver steering) is Lane
Guard's.

Why these numbers (Dec 9 2026, 2.8 h above 18 mph in Dec 1-9 logs, scratch analysis): the side sensors report at highway
speed too, but nothing came within 0.6 m; within 0.8 m for 0.3 s only 7 short echoes (narrow streets, the curb or a
post on the right, which the model's road edge already had about 0.2 m further out); within 1.0 m about 25 an hour,
mostly curbs Lane Guard already guards. So this is a backstop for something physically close alongside (a barrier, a
parked car, a car drifting in), not a general bias. An echo shorter than PERSIST_T (a post or mailbox) has passed the
truck before steering could matter, so it is ignored.
FM Pilot original (319a9594d3), ported unchanged to AdventurePilot from FM Pilot c6f282951 (row 20).
"""
import math
from collections import deque

from openpilot.common.realtime import DT_CTRL

PARAM = "FM_LaneGuardUltrasonics"
OBJECT_MARGIN = 0.7  # m: something closer than this beside the body is pushed away from
PERSIST_T = 0.3      # s it must stay within the margin
HOLD_T = 0.15        # s an echo is held over missed frames
BLIND_ROOM = 0.15    # m the push may take when the model sees nothing on the other side
NONE_M = 5.1         # m, nothing seen (fm_car_state.PARK_NONE_M)
SIDES = (("parkFrontLeftSide", "parkRearLeftSide"), ("parkFrontRightSide", "parkRearRightSide"))


class SideGap:
  """Once something has been within OBJECT_MARGIN for PERSIST_T (misses up to HOLD_T bridged), the farthest of its last
  PERSIST_T of readings; NONE_M before that, and from HOLD_T after the last close reading."""

  def __init__(self, dt: float = DT_CTRL):
    self.persist_n = max(1, int(round(PERSIST_T / dt)))
    self.hold_n = int(round(HOLD_T / dt))
    self.recent: deque[float] = deque(maxlen=self.persist_n)
    self.reset()

  def reset(self) -> None:
    self.recent.clear()
    self.n = 0  # frame count
    self.start = 0  # frame the echo began
    self.last_close = -math.inf  # frame of the last close reading

  def update(self, reading: float) -> float:
    self.n += 1
    if reading < OBJECT_MARGIN:
      if self.n - self.last_close - 1 > self.hold_n:  # a new echo
        self.recent.clear()
        self.start = self.n
      self.last_close = self.n
      self.recent.append(reading)
    elif self.n - self.last_close > self.hold_n:
      self.recent.clear()
      return NONE_M
    # only up to the last close reading counts: misses are bridged, never counted as the echo
    return max(self.recent) if self.last_close - self.start + 1 >= self.persist_n else NONE_M


class UltrasonicObjects:
  """Per side, the body-to-object gap Lane Guard should guard (m), or None."""

  def __init__(self, dt: float = DT_CTRL):
    self.sides = (SideGap(dt), SideGap(dt))
    self.gaps: tuple[float | None, float | None] = (None, None)

  def reset(self) -> None:
    for s in self.sides:
      s.reset()
    self.gaps = (None, None)

  def update(self, fm, fresh: bool) -> tuple[float | None, float | None]:
    if not (fresh and fm.parkFresh):
      self.reset()
      return self.gaps
    out = []
    for side, keys in zip(self.sides, SIDES, strict=True):
      gap = side.update(min(float(getattr(fm, k)) for k in keys))
      out.append(gap if gap < OBJECT_MARGIN else None)
    self.gaps = (out[0], out[1])
    return self.gaps
