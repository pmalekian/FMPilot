from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import FOLLOW_DROP_WINDOW as DROP, FOLLOW_RAISE_WINDOW as RAISE
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_follow import SpeedLimitFollow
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
  s.step(45, DROP - 0.5)
  assert s.set_mph == 55
  s.step(45, 1.0)
  assert s.set_mph == 45 and s.f.state == FollowState.idle and s.chimes == 1
  s.step(45, 10)  # nothing more for the same limit
  assert s.set_mph == 45 and s.chimes == 1


def test_up_and_down():
  s = Sim(55).step(65, RAISE + 0.2)  # a highway raise applies on its own
  assert s.set_mph == 65
  s.step(35, DROP + 0.2)
  assert s.set_mph == 35 and s.chimes == 2


def test_click_in_the_window_denies_and_keeps_the_limit_alone():
  s = Sim(55).step(45, 1)
  s.set_speed = 56 * MPH  # driver clicks + on the wheel
  s.step(45, RAISE + 5)
  assert s.set_mph == 56 and s.f.state == FollowState.idle and s.chimes == 1
  # a new limit is offered again
  s.step(65, RAISE + 0.2)
  assert s.set_mph == 65 and s.chimes == 2


def test_new_limit_during_window_restarts():
  s = Sim(55).step(45, 2).step(35, 2)
  assert s.set_mph == 55 and s.f.state == FollowState.pending
  s.step(35, DROP)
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
  s = Sim(55).step(45, 1).step(45, 1, long_enabled=False)
  assert s.set_mph == 55 and s.f.state == FollowState.idle
  s.step(45, DROP + 0.2)
  assert s.set_mph == 45 and s.chimes == 2


def test_no_limit():
  s = Sim(55).step(0, 10)
  assert s.chimes == 0 and s.set_mph == 55


def test_lower_limit_waits_less_than_a_higher_one():
  s = Sim(55).step(45, DROP + 0.2)
  assert s.set_mph == 45
  s = Sim(55).step(65, DROP + 0.2)
  assert s.set_mph == 55  # a higher limit still waits the full window
  s.step(65, RAISE - DROP)
  assert s.set_mph == 65


def test_raise_below_50_needs_a_plus_click():
  s = Sim(35).step(45)
  assert s.f.state == FollowState.pending and s.f.confirm and s.chimes == 1
  s.step(45, 1)
  s.set_speed = 36 * MPH  # driver clicks + once
  s.step(45)
  assert s.set_mph == 45 and s.f.state == FollowState.idle


def test_raise_below_50_without_a_click_is_ignored():
  s = Sim(35).step(45, RAISE + 5)
  assert s.set_mph == 35 and s.f.state == FollowState.idle and s.chimes == 1
  s.step(45, 10)  # not asked again for the same limit
  assert s.set_mph == 35 and s.chimes == 1
  s.step(30, DROP + 0.2)  # a drop still applies on its own
  assert s.set_mph == 30


def test_raise_below_50_minus_click_keeps_yours():
  s = Sim(35).step(45, 1)
  s.set_speed = 34 * MPH
  s.step(45, RAISE + 1)
  assert s.set_mph == 34


def test_raise_into_or_out_of_town_needs_a_click():
  assert Sim(45).step(55).f.confirm      # set speed below 50
  assert Sim(55).step(45).f.confirm is False  # a drop never asks
  assert Sim(55).step(65).f.confirm is False  # both at or above 50: automatic


def test_quiet_mode_plays_the_raise_chime():
  from openpilot.cereal import custom
  from openpilot.sunnypilot.selfdrive.ui.quiet_mode import ALERTS_ALWAYS_PLAY
  sp = custom.SelfdriveStateSP.AudibleAlert
  assert sp.promptSpeedLimitRaise in ALERTS_ALWAYS_PLAY and sp.promptSingleHigh not in ALERTS_ALWAYS_PLAY
