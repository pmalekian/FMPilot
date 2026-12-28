"""Keep the torque overlay alive: the panda's real-time limit, refused frames, and the EPAS's 90 degree lockout.

From AdventurePilot (torque_rt.py / ext_controller.py, AdventurePilotDev/AdventurePilot dev-a-src 5c571d789, MIT),
adapted to StarPilot's panda.

- Real-time limit: the panda refuses torque more than 125 from a reference it refreshes only every 250 ms, then zeroes
  its memory and refuses everything not near zero. FM Max's 5 per frame outruns that (130 in 26 frames), so every request
  is held within a margin of any torque the panda could be holding as its reference.
- Refused frames come back on bus 192: the panda has zeroed its memory, so the request restarts from zero.
- Past 90 degrees of wheel the EPAS latches ToiFlt and locks torque out if the request stays high for about 0.9 s.
  Releasing the request for 2 frames prevents it. The panda keeps its torque memory through such a release (rivian.h), so
  the torque resumes where it was instead of ramping up from zero.
"""
from collections import deque

from opendbc.car.lateral import common_fault_avoidance

TORQUE_RT_MAX_DELTA = 120  # the panda allows 125
HIST_FRAMES = 32  # the reference is at most one 250 ms interval (26 frames) old, plus a 2-frame release and margin

BLIP_ANGLE_DEG = 90
BLIP_AFTER_FRAMES = 89  # frames held high before a release (~0.9 s)
BLIP_FRAMES = 2


class TorqueGuard:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    """Torque isn't being sent: the next request starts from zero."""
    self.hist: deque[int] = deque([0] * HIST_FRAMES, maxlen=HIST_FRAMES)
    self.high_angle_frames = 0

  def limit(self, torque: int) -> int:
    upper = max(min(self.hist), 0) + TORQUE_RT_MAX_DELTA
    lower = min(max(self.hist), 0) - TORQUE_RT_MAX_DELTA
    return max(lower, min(upper, torque))

  def sent(self, torque: int) -> None:
    self.hist.append(torque)

  def blip(self, steering_angle: float) -> bool:
    """True on the frames where the request must be released. Call once per frame while torque is requested."""
    self.high_angle_frames, request = common_fault_avoidance(abs(steering_angle) >= BLIP_ANGLE_DEG, True, self.high_angle_frames,
                                                             BLIP_AFTER_FRAMES, BLIP_FRAMES)
    return not request
