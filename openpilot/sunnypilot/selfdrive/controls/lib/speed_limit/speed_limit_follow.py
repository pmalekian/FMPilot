"""
EVPilot: Speed Limit Follow (Rivian, openpilot longitudinal).

When the speed limit changes (the resolver's limit plus offset, so the Speed Limit Policy decides the sources), chime and
wait DENY_WINDOW seconds, then move the set speed to it. Any set-speed change in that window (a click on the right
steering wheel button) denies it: the set speed stays where the driver put it, and that limit is left alone until a
different one comes along.

sunnypilot's Speed Limit Assist asks the driver to confirm with cruise + / - button events, which the Rivian port doesn't
have (openpilot keeps the Rivian set speed itself, in CarStateExt), so on the Rivian Speed Limit Mode "Assist" runs this
instead.
"""
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

FollowState = custom.LongitudinalPlanSP.SpeedLimit.FollowState
EventNameSP = custom.OnroadEventSP.EventName

DENY_WINDOW = 5.  # s


class SpeedLimitFollow:
  def __init__(self):
    self.state = FollowState.off
    self.target = 0.      # m/s, pending or last applied set speed
    self.keep = 0.        # m/s, the set speed when the change came up
    self.counter = 0      # +1 per applied change, the car port acts on a new value
    self.timer = 0.
    self.handled = 0      # cluster-unit limit last applied or denied: not offered again until the limit changes

  def update(self, enabled: bool, long_enabled: bool, v_cruise: float, speed_limit: float, is_metric: bool,
             events_sp: EventsSP) -> None:
    """v_cruise: the current set speed, m/s. speed_limit: the limit plus offset, m/s, 0 for none."""
    if not enabled:
      self.state = FollowState.off
      self.timer = 0.
      return
    if self.state == FollowState.off:
      self.state = FollowState.idle

    conv = CV.MS_TO_KPH if is_metric else CV.MS_TO_MPH
    target = round(speed_limit * conv)
    current = round(v_cruise * conv)

    if not long_enabled or target <= 0:
      self.state = FollowState.idle
      self.timer = 0.
      return

    if self.state == FollowState.pending:
      if current != round(self.keep * conv):
        # the driver changed the set speed in the window: keep theirs, and leave this limit alone
        self.handled = round(self.target * conv)
        self.state = FollowState.idle
      elif target != round(self.target * conv):
        self._start(target, v_cruise, conv, events_sp)  # a different limit during the window: start over
      elif target == current:
        self.handled = target
        self.state = FollowState.idle
      else:
        self.timer = max(0., self.timer - DT_MDL)
        events_sp.add(EventNameSP.speedLimitFollowPending)
        if self.timer <= 0.:
          self.counter += 1
          self.handled = target
          self.state = FollowState.idle
      return

    if target != self.handled:
      if target == current:
        self.handled = target
      else:
        self._start(target, v_cruise, conv, events_sp)

  def _start(self, target: int, v_cruise: float, conv: float, events_sp: EventsSP) -> None:
    self.state = FollowState.pending
    self.target = target / conv
    self.keep = v_cruise
    self.timer = DENY_WINDOW
    events_sp.add(EventNameSP.speedLimitFollowPending)
