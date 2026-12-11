from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_follow import SpeedLimitFollow, DENY_WINDOW
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

FollowState = custom.LongitudinalPlanSP.SpeedLimit.FollowState
PENDING = custom.OnroadEventSP.EventName.speedLimitFollowPending
MPH = CV.MPH_TO_MS


class Sim:
  def __init__(self, set_mph=55):
    self.f = SpeedLimitFollow()
    self.set_speed = set_mph * MPH
    self.applied = 0
    self.chimes = 0

  def step(self, limit_mph, seconds=DT_MDL, long_enabled=True, enabled=True):
    for _ in range(max(1, round(seconds / DT_MDL))):
      ev = EventsSP()
      was_pending = self.f.state == FollowState.pending
      self.f.update(enabled, long_enabled, self.set_speed, limit_mph * MPH, False, ev)
      if ev.has(PENDING) and not was_pending:
        self.chimes += 1
      if self.f.counter != self.applied:  # what the car port does
        self.applied = self.f.counter
        self.set_speed = self.f.target
    return self

  @property
  def set_mph(self):
    return round(self.set_speed / MPH)


def test_change_applies_after_the_window():
  s = Sim(55).step(45)
  assert s.f.state == FollowState.pending and s.chimes == 1 and s.set_mph == 55
  s.step(45, DENY_WINDOW - 0.5)
  assert s.set_mph == 55
  s.step(45, 1.0)
  assert s.set_mph == 45 and s.f.state == FollowState.idle and s.chimes == 1
  s.step(45, 10)  # nothing more for the same limit
  assert s.set_mph == 45 and s.chimes == 1


def test_up_and_down():
  s = Sim(45).step(55, DENY_WINDOW + 0.2)
  assert s.set_mph == 55
  s.step(35, DENY_WINDOW + 0.2)
  assert s.set_mph == 35 and s.chimes == 2


def test_click_in_the_window_denies_and_keeps_the_limit_alone():
  s = Sim(55).step(45, 2)
  s.set_speed = 56 * MPH  # driver clicks + on the wheel
  s.step(45, DENY_WINDOW + 5)
  assert s.set_mph == 56 and s.f.state == FollowState.idle and s.chimes == 1
  # a new limit is offered again
  s.step(65, DENY_WINDOW + 0.2)
  assert s.set_mph == 65 and s.chimes == 2


def test_new_limit_during_window_restarts():
  s = Sim(55).step(45, 3).step(35, 3)
  assert s.set_mph == 55 and s.f.state == FollowState.pending
  s.step(35, DENY_WINDOW)
  assert s.set_mph == 35


def test_already_at_the_limit_is_quiet():
  s = Sim(45).step(45, 10)
  assert s.chimes == 0 and s.set_mph == 45


def test_not_engaged_or_off_does_nothing():
  s = Sim(55).step(45, 10, long_enabled=False)
  assert s.chimes == 0 and s.set_mph == 55
  s = Sim(55).step(45, 10, enabled=False)
  assert s.chimes == 0 and s.set_mph == 55 and s.f.state == FollowState.off


def test_disengage_during_window_cancels_then_offers_again():
  s = Sim(55).step(45, 2).step(45, 1, long_enabled=False)
  assert s.set_mph == 55 and s.f.state == FollowState.idle
  s.step(45, DENY_WINDOW + 0.2)
  assert s.set_mph == 45 and s.chimes == 2


def test_no_limit():
  s = Sim(55).step(0, 10)
  assert s.chimes == 0 and s.set_mph == 55
