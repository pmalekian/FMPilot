"""
The Turn Desire setting in modeld, and StarPilot's turn signal hint (T3): which turn desire the driving model gets this frame.

Ported from StarPilot via FM Pilot's StarPilot port 546ad3b68: starpilot/navigation/intent.py, the signal path only. The
route guidance half and the Tesla Model Y restart case are left out. The reason and repeat count are new, for logs only.
AdventurePilot's Lane Turn Desire comes from DesireHelper; this only tells it whether it is in use, how it repeats, and when a stop
holds it off.

Copyright (c) 2018, Comma.ai, Inc.
Copyright (c) 2026, firestar5683 and StarPilot contributors
SPDX-License-Identifier: MIT
"""
import math

from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.evp_turn import EvpTurnHint, LaneTurnRule
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.helpers import (
  STOP_HOLD_MAX_SPEED, TurnHintReason, is_rivian, paired_clocks_ns, rolling_lat_active, steering_capable,
)
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.prefs import RepeatDesires, TurnDesire, TurnDesirePreference, TurnHintPreference
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.signal_turn import CONFIDENCE, LOW_SPEED_MPS, SignalTurnEvidence, low_speed_confidence

TurnDirection = custom.ModelDataV2SP.TurnDirection

# FM Pilot, Rivian R1 Gen 1 below 20 mph, FM_RepeatDesires: send the signal hint again until the turn starts (EVPilot / AdventurePilot's
# turn repeat).
REPEAT_NS = 3_000_000_000
EVP_REPEAT_NS = 2_925_000_000  # EVPilot counts frames: 59 with the hint, 1 without. In between two frames, for clock jitter
AFTER_TURN_NS = 5_000_000_000  # EVPilot's rule: a signal that comes on this soon after a turn gets no hint
REPEAT_MAX_ANGLE = 30.  # deg of wheel; more than this and the turn is under way
TURN_STARTED_ANGLE = 150.  # deg, latched for the rest of the signal
TURN_STARTED_HEADING = math.radians(30.)  # toward the signal, latched too
TURN_DONE_HEADING = math.radians(60.)  # this far round, a stop with the signal still on asks for no second turn


class StopLatch:
  """A stop asked for while the signal is on holds the hint off until that stop is completed, or the signal ends."""
  def __init__(self):
    self.hold = self.completed = False

  def reset(self):
    self.hold = self.completed = False

  def standing(self):
    self.hold, self.completed = False, True

  def update(self, *, signaling: bool, standstill: bool, stopping: bool):
    if not signaling:
      self.reset()
    elif standstill:
      self.standing()
    elif stopping:
      self.hold = True
    elif self.completed:
      # A completed stop may release after its final planner sample clears.
      self.reset()


class TurnIntent:
  def __init__(self, get=None, cp=None):
    self.cp = cp
    self.source_preference = TurnDesirePreference(get, cp)
    self.source = self.source_preference.applied
    self.evp_hint: EvpTurnHint | None = None  # for DesireHelper: send its lane turn desire by EVPilot's rule instead of AdventurePilot's
    self.steering_capable = is_rivian(cp) and steering_capable(cp)
    self.signal_model = SignalTurnEvidence(low_speed_confidence(cp))
    self.signal_hint = None
    self.hint_active = False
    self.turn_geometry = ((cp.steerRatio, cp.wheelbase) if low_speed_confidence(cp) < CONFIDENCE and
                          cp.steerRatio > 0 and cp.wheelbase > 0 else None)
    self.hint_preference = TurnHintPreference(get) if is_rivian(cp) else None
    self.on_signal_confidence = self.signal_model.low_speed_confidence
    self.repeat = RepeatDesires.STOCK
    self.stop_check = False
    if self.hint_preference is not None:
      self.apply_hint_settings(self.hint_preference.settings)
    self.repeat_key = None
    self.repeat_started = False
    self.repeat_heading = 0.
    self.repeat_ns = self.hint_ns = 0
    self.turned_ns = -AFTER_TURN_NS
    self.after_turn = False
    self.automatic_turn_enabled = False
    self.stop = StopLatch()
    self.turn_done = False  # FM_TurnStopCheck: stopped after the turn with the signal still on
    self.lane_turn_held = False
    # for logs only
    self.hint_reason = TurnHintReason.OFF
    self.sent_key = None
    self.hints_sent = 0
    self.lane_turn_reason = TurnHintReason.OFF
    self.lane_turn_sent = 0
    self.lane_turn_sending = False

  @property
  def hint_repeats(self) -> int:
    """Rising edges sent for this signal after the first, for logs only (UInt8)."""
    return min(max(self.hints_sent - 1, 0), 255)

  def select(self, sm, now_ns: int, current_desire, *, supported: bool, model_stop: bool):
    """Before the model runs."""
    try:
      cs = sm['carState']
      signaling, maneuver = bool(cs.leftBlinker or cs.rightBlinker), current_desire != log.Desire.none
      self.source = self.source_preference.sample(now_ns, signaling=signaling, maneuver_active=maneuver)
      if self.hint_preference is not None:
        self.apply_hint_settings(self.hint_preference.sample(now_ns, signaling=signaling))
      preferred = self.source == TurnDesire.AUTOMATIC
    except (AttributeError, KeyError, TypeError):
      preferred = False
    self.automatic_turn_enabled = bool(preferred and supported and self.steering_capable)
    continuing, self.hint_active = self.hint_active, False
    if not self.automatic_turn_enabled:
      self.hint_reason, self.sent_key, self.hints_sent = TurnHintReason.OFF, None, 0
      self.lane_turn_held = self.source == TurnDesire.LANE_TURN and self.stop_check and self.held_for_stop(sm, now_ns, model_stop)
      if not (self.source == TurnDesire.LANE_TURN and self.stop_check):
        self.stop.reset()
      if self.source == TurnDesire.LANE_TURN:  # what DesireHelper decided last frame is what goes to the model now
        self.hint_active = current_desire in (log.Desire.turnLeft, log.Desire.turnRight)
        self.hint_reason, self.hints_sent = self.lane_turn_reason, self.lane_turn_sent
      return current_desire
    self.lane_turn_held = False
    return self.signal_desire(sm, now_ns, current_desire, supported=supported, model_stop=model_stop, continuing=continuing)

  def observe(self, sm, model, *, model_ns, now_ns, now_boot_ns, valid, supported, clock_skew_ns=0, lane_change_state=None) -> bool:
    """After the model ran. True: a turn, so no lane change may start or stay pending (DesireHelper)."""
    return self.signal_model.observe(
      sm, model, model_ns=model_ns, now_ns=now_ns, now_boot_ns=now_boot_ns, valid=valid,
      enabled=bool(supported and self.steering_capable and self.automatic_turn_enabled),
      clock_skew_ns=clock_skew_ns, lane_change_state=lane_change_state)

  def observe_sent(self, sm, modelv2_send, *, supported, lane_change_state) -> bool:
    """observe() for modeld: the modelV2 message about to go out, at the current time."""
    now_ns, boot_ns, skew_ns = paired_clocks_ns()
    return self.observe(sm, modelv2_send.modelV2, model_ns=int(modelv2_send.logMonoTime), now_ns=now_ns, now_boot_ns=boot_ns,
                        valid=bool(modelv2_send.valid), supported=supported, clock_skew_ns=skew_ns, lane_change_state=lane_change_state)

  def fill_log(self, msg, desire, cs, dh) -> None:
    """The turn fields of modelDataV2SP, after DesireHelper ran. desire: what select() returned for this frame. All for logs, but
    fmTurnDirection is what EVP Follow Path acts on in controlsd."""
    msg.fmTurnHint = int(desire) if self.hint_active else 0
    msg.fmTurnHintReason = int(self.hint_reason)
    msg.fmTurnHintRepeats = self.hint_repeats
    msg.fmTurnDesire = int(self.source)
    msg.fmRepeatDesires = int(self.repeat)
    msg.fmTurnDirection = self.followed_turn(cs, dh.lane_turn_direction)
    msg.fmTurnStopHeld = bool(self.lane_turn_held and dh.lane_turn_controller.turn_direction != TurnDirection.none)
    if self.source == TurnDesire.LANE_TURN:
      self.note_lane_turn(cs, dh)

  def apply_hint_settings(self, settings):
    self.signal_model.low_speed_confidence = self.on_signal_confidence if settings.on_signal else CONFIDENCE
    self.repeat, self.stop_check = settings.repeat, settings.stop_check
    if not (self.source == TurnDesire.LANE_TURN and self.repeat == RepeatDesires.EVP):
      self.evp_hint = None
    elif self.evp_hint is None:
      self.evp_hint = EvpTurnHint(self.cp)

  @property
  def lane_turn_rule(self) -> LaneTurnRule:
    """For DesireHelper. On another car than a Rivian its own setting decides, as in AdventurePilot."""
    if not self.source_preference.supported:
      return LaneTurnRule()
    return LaneTurnRule(self.source == TurnDesire.LANE_TURN, self.repeat != RepeatDesires.OFF, self.evp_hint, self.lane_turn_held)

  def held_for_stop(self, sm, now_ns: int, model_stop: bool) -> bool:
    """FM_TurnStopCheck for Lane Turn Desire: no hint while the truck stands still, and none after a stop past the turn with the signal
    still on. Standstill only: StarPilot's stop latch (a stop that was asked for holds the hint until a completed stop) is not used here,
    because on a rolling stop it held the hint for the whole turn."""
    cs = sm['carState']
    signaling, before = cs.leftBlinker != cs.rightBlinker, self.repeat_key
    self.update_repeat(cs, now_ns)
    self.stop.update(signaling=signaling, standstill=cs.standstill, stopping=bool(model_stop or sm['longitudinalPlan'].shouldStop))
    same_signal = signaling and self.repeat_key == before
    self.turn_done = same_signal and (self.turn_done or (cs.standstill and self.repeat_heading >= TURN_DONE_HEADING))
    return bool(signaling and (self.turn_done or not rolling_lat_active(True, cs)))

  def note_lane_turn(self, cs, dh) -> None:
    """Why DesireHelper's lane turn desire goes out next frame or not, for logs only."""
    sending = dh.desire in (log.Desire.turnLeft, log.Desire.turnRight)
    if cs.leftBlinker == cs.rightBlinker:
      self.lane_turn_reason, self.lane_turn_sent = TurnHintReason.NO_SIGNAL, 0
    elif sending:
      self.lane_turn_reason = TurnHintReason.SENT
      self.lane_turn_sent += not self.lane_turn_sending
    elif dh.lane_turn_direction != TurnDirection.none:
      self.lane_turn_reason = TurnHintReason.ALREADY_SENT  # the one empty frame before a repeat
    elif dh.lane_turn_controller.turn_direction != TurnDirection.none:
      self.lane_turn_reason = TurnHintReason.STOP if self.lane_turn_held else TurnHintReason.AFTER_TURN
    else:
      blind_spot = cs.leftBlindspot if cs.leftBlinker else cs.rightBlindspot
      self.lane_turn_reason = TurnHintReason.BLIND_SPOT if blind_spot else TurnHintReason.TOO_FAST
    self.lane_turn_sending = sending

  def followed_turn(self, cs, lane_turn_direction):
    """The turn the model has been told about, for EVP Follow Path: EVPilot's own trigger is the lane turn direction, DesireHelper's. With
    StarPilot's hint: the signaled side once this signal had its hint, below 20 mph with no car in that blind spot. Not while the hint is
    held back for a stop, and after a stop not before it goes out again."""
    if self.source != TurnDesire.AUTOMATIC:
      return lane_turn_direction
    # the one empty frame before a repeat has no signal_hint
    told = self.signal_hint[1] == cs.leftBlinker if self.signal_hint is not None else self.hint_reason == TurnHintReason.ALREADY_SENT
    if (not self.automatic_turn_enabled or not told or cs.leftBlinker == cs.rightBlinker or cs.standstill or self.hint_reason == TurnHintReason.STOP or
        cs.vEgo >= LOW_SPEED_MPS or (cs.leftBlindspot if cs.leftBlinker else cs.rightBlindspot)):
      return TurnDirection.none
    return TurnDirection.turnLeft if cs.leftBlinker else TurnDirection.turnRight

  def update_repeat(self, cs, now_ns: int):
    """Latch that this signal's turn has started, so finishing it with the signal still on asks for no second one."""
    if self.turn_geometry is None:
      return
    key = None if cs.leftBlinker == cs.rightBlinker else bool(cs.leftBlinker)
    if key != self.repeat_key:
      if self.repeat_started:
        self.turned_ns = now_ns
      self.after_turn = key is not None and now_ns - self.turned_ns < AFTER_TURN_NS
      self.repeat_key, self.repeat_started, self.repeat_heading, self.repeat_ns = key, False, 0., now_ns
    if key is None:
      return
    dt = min(max(0, now_ns - self.repeat_ns) * 1e-9, .1)
    self.repeat_ns = now_ns
    ratio, wheelbase = self.turn_geometry
    yaw_rate = cs.vEgo * math.tan(math.radians(cs.steeringAngleDeg) / ratio) / wheelbase  # positive left, like the angle
    self.repeat_heading += (yaw_rate if key else -yaw_rate) * dt
    if self.repeat_heading > TURN_STARTED_HEADING or abs(cs.steeringAngleDeg) > TURN_STARTED_ANGLE:
      self.repeat_started = True

  def repeat_due(self, cs, now_ns: int) -> bool:
    interval = EVP_REPEAT_NS if self.repeat == RepeatDesires.EVP else REPEAT_NS
    return bool(self.repeat != RepeatDesires.OFF and self.turn_geometry is not None and not self.repeat_started and cs.vEgo < LOW_SPEED_MPS and
                abs(cs.steeringAngleDeg) < REPEAT_MAX_ANGLE and now_ns - self.hint_ns >= interval)

  def signal_desire(self, sm, now_ns, current_desire, *, supported, model_stop, continuing=False):
    self.hint_reason = TurnHintReason.NOT_READY
    try:
      cs, cc, device, plan = (sm[name] for name in ('carState', 'carControl', 'deviceState', 'longitudinalPlan'))
      signaling = bool(cs.leftBlinker or cs.rightBlinker)
      if cs.leftBlinker == cs.rightBlinker:
        self.hint_reason, self.sent_key, self.hints_sent = TurnHintReason.NO_SIGNAL, None, 0
      self.update_repeat(cs, now_ns)
      if self.turn_geometry is not None and signaling and cs.standstill and cs.canValid and not cs.canTimeout:
        # FM Pilot: before the checks below, because the Rivian doesn't steer at a standstill. Missing the stop, a stop
        # request still on when steering came back held the hint off for the rest of the signal.
        if self.repeat_heading < TURN_DONE_HEADING:
          self.signal_hint = None
        self.stop.standing()
      lat_active = rolling_lat_active(cc.latActive, cs)
      if cc.latActive and not lat_active and cs.leftBlinker != cs.rightBlinker:
        self.hint_reason = TurnHintReason.STOP
      if (not supported or not self.steering_capable or not self.automatic_turn_enabled or
          current_desire != log.Desire.none or not lat_active or
          not cs.canValid or cs.canTimeout or str(cs.gearShifter) != 'drive' or
          not math.isfinite(cs.vEgo) or (cs.vEgo >= 20 * CV.MPH_TO_MS and cs.steeringPressed) or
          not device.started):
        return current_desire
      for service, age in (('carState', 100_000_000), ('carControl', 100_000_000),
                           ('longitudinalPlan', 150_000_000), ('deviceState', 2_000_000_000)):
        stamp = sm.logMonoTime[service]
        if (not sm.valid[service] or not sm.alive[service] or
            not 0 < device.startedMonoTime <= stamp <= now_ns <= stamp + age):
          return current_desire
      if not device.startedMonoTime <= plan.modelMonoTime <= sm.logMonoTime['longitudinalPlan']:
        return current_desire
      if not signaling or (cs.standstill and self.repeat_heading < TURN_DONE_HEADING):
        self.signal_hint = None
      self.stop.update(signaling=signaling, standstill=cs.standstill, stopping=bool(model_stop or plan.shouldStop))
      if self.stop.hold or cs.standstill or cs.vEgo <= 0.1 or cs.leftBlinker == cs.rightBlinker:
        if cs.leftBlinker != cs.rightBlinker:
          self.hint_reason = TurnHintReason.STOP
        return current_desire
      if self.repeat == RepeatDesires.EVP and self.after_turn:
        self.hint_reason = TurnHintReason.AFTER_TURN
        return current_desire
      # A signal alone can make the model steer across a straight road. Check the
      # independent forecast after processing stops, even below lane-change speed.
      if not self.signal_model.current(sm, now_ns):
        # the evidence refuses a blind spot too, before the check below can see it
        self.hint_reason = TurnHintReason.BLIND_SPOT if (cs.leftBlindspot if cs.leftBlinker else cs.rightBlindspot) else TurnHintReason.FORECAST
        return current_desire
      # The plan can already be slowing to a crawl before shouldStop asserts.
      self.hint_reason = TurnHintReason.PLAN_SLOWING
      if not plan.speeds:
        return current_desire
      end_speed = plan.speeds[len(plan.speeds) - 1]
      if not math.isfinite(end_speed) or end_speed < min(cs.vEgo, STOP_HOLD_MAX_SPEED):
        return current_desire
      blindspot = cs.leftBlindspot if cs.leftBlinker else cs.rightBlindspot
      if blindspot:
        self.hint_reason = TurnHintReason.BLIND_SPOT
        return current_desire
      # The model consumes rising edges. Don't pulse again if the same signal's forecast flickers.
      key = (device.startedMonoTime, cs.leftBlinker)
      self.hint_reason = TurnHintReason.ALREADY_SENT
      if self.signal_hint == key:
        due = self.repeat_due(cs, now_ns)
        if continuing and due:
          self.signal_hint = None  # one frame without it, so the next is a fresh rising edge
          return current_desire
        if not continuing and not due:
          return current_desire
      if not continuing:
        self.hint_ns = now_ns
        self.hints_sent = self.hints_sent + 1 if key == self.sent_key else 1
        self.sent_key = key
      self.hint_reason = TurnHintReason.SENT
      self.signal_hint = key
      self.hint_active = True
      return log.Desire.turnLeft if cs.leftBlinker else log.Desire.turnRight
    except (KeyError, AttributeError, TypeError, ValueError):
      pass
    return current_desire
