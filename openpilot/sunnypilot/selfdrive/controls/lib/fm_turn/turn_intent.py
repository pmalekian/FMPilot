"""
The turn settings in modeld, and StarPilot's turn signal hint (T3): which turn desire the driving model gets this frame.

Ported from StarPilot via FM Pilot's StarPilot port 546ad3b68: starpilot/navigation/intent.py, the signal path only. The
route guidance half and the Tesla Model Y restart case are left out. The reason and repeat count are new, for logs only.
EVPilot's hint and AdventurePilot's come from DesireHelper; this only tells it which one is in use.

Copyright (c) 2018, Comma.ai, Inc.
Copyright (c) 2026, firestar5683 and StarPilot contributors
SPDX-License-Identifier: MIT
"""
import math

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.evp_turn import EvpTurnHint
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.helpers import (
  STOP_HOLD_MAX_SPEED, TurnHintReason, is_rivian, paired_clocks_ns, rolling_lat_active, steering_capable,
)
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.prefs import TurnHintPreference, TurnInitiationPreference, TurnMode, TurnModePreference
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.signal_turn import CONFIDENCE, LOW_SPEED_MPS, SignalTurnEvidence, low_speed_confidence

# FM Pilot, Rivian R1 Gen 1 below 20 mph, FM_RepeatDesires (off by default): send the signal hint again until the turn starts
# (EVPilot / AdventurePilot's turn repeat).
REPEAT_NS = 3_000_000_000
REPEAT_MAX_ANGLE = 30.  # deg of wheel; more than this and the turn is under way
TURN_STARTED_ANGLE = 150.  # deg, latched for the rest of the signal
TURN_STARTED_HEADING = math.radians(30.)  # toward the signal, latched too
TURN_DONE_HEADING = math.radians(60.)  # this far round, a stop with the signal still on asks for no second turn


class TurnIntent:
  def __init__(self, get=None, cp=None):
    self.cp = cp
    self.mode_preference = TurnModePreference(get, cp) if get is not None else None
    self.mode = TurnMode.OFF if self.mode_preference is None else self.mode_preference.applied
    self.evp_hint: EvpTurnHint | None = None  # for DesireHelper: send its lane turn desire by EVPilot's rule instead of AdventurePilot's
    self.guidance = TurnInitiationPreference(get) if get is not None else None
    self.steering_capable = is_rivian(cp) and steering_capable(cp)
    self.signal_model = SignalTurnEvidence(low_speed_confidence(cp))
    self.signal_hint = None
    self.hint_active = False
    self.turn_geometry = ((cp.steerRatio, cp.wheelbase) if low_speed_confidence(cp) < CONFIDENCE and
                          cp.steerRatio > 0 and cp.wheelbase > 0 else None)
    self.hint_preference = TurnHintPreference(get) if is_rivian(cp) else None
    self.on_signal_confidence = self.signal_model.low_speed_confidence
    self.repeat_hint = False
    if self.hint_preference is not None:
      self.apply_hint_settings(self.hint_preference.settings)
    self.repeat_key = None
    self.repeat_started = False
    self.repeat_heading = 0.
    self.repeat_ns = self.hint_ns = 0
    self.automatic_turn_enabled = False
    self.signal_stop_hold = False
    self.signal_stop_completed = False
    # for logs only
    self.hint_reason = TurnHintReason.OFF
    self.sent_key = None
    self.hints_sent = 0

  @property
  def hint_repeats(self) -> int:
    """Rising edges sent for this signal after the first, for logs only (UInt8)."""
    return min(max(self.hints_sent - 1, 0), 255)

  def select(self, sm, now_ns: int, current_desire, *, supported: bool, model_stop: bool, waiting_for_lane: bool = False):
    """Before the model runs. waiting_for_lane only served route guidance."""
    try:
      cs = sm['carState']
      signaling, maneuver = bool(cs.leftBlinker or cs.rightBlinker), current_desire != log.Desire.none
      if self.mode_preference is not None:
        self.mode = self.mode_preference.sample(now_ns, signaling=signaling, maneuver_active=maneuver)
      if self.hint_preference is not None:
        self.apply_hint_settings(self.hint_preference.sample(now_ns, signaling=signaling))
      preferred = self.guidance.sample(now_ns, signaling=signaling, maneuver_active=maneuver) if self.guidance is not None else False
    except (AttributeError, KeyError, TypeError):
      preferred = False
    self.automatic_turn_enabled = bool(preferred and self.mode == TurnMode.STARPILOT and supported and self.steering_capable)
    continuing, self.hint_active = self.hint_active, False
    if not self.automatic_turn_enabled:
      self.signal_stop_hold = self.signal_stop_completed = False
      self.hint_reason, self.sent_key, self.hints_sent = TurnHintReason.OFF, None, 0
      if self.evp_hint is not None:  # what DesireHelper decided last frame is what goes to the model now
        self.hint_active = current_desire in (log.Desire.turnLeft, log.Desire.turnRight)
        self.hint_reason, self.hints_sent = self.evp_hint.reason, self.evp_hint.hints_sent
      return current_desire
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

  def fill_log(self, msg, desire) -> None:
    """The fmTurnHint fields of modelDataV2SP. desire: what select() returned for this frame."""
    msg.fmTurnHint = int(desire) if self.hint_active else 0
    msg.fmTurnHintReason = int(self.hint_reason)
    msg.fmTurnHintRepeats = self.hint_repeats
    msg.fmTurnMode = int(self.mode)
    msg.fmRepeatDesires = self.repeat_hint

  def apply_hint_settings(self, settings):
    self.signal_model.low_speed_confidence = self.on_signal_confidence if settings.on_signal else CONFIDENCE
    self.repeat_hint = settings.repeat
    self.choose_rule()

  def choose_rule(self):
    """EVP Follow Path has EVPilot's rule. AdventurePilot's Lane Turn Desire keeps its own constant repeat, or with FM_RepeatDesires gets
    EVPilot's rule too."""
    if self.mode == TurnMode.EVP_FOLLOW_PATH or (self.mode == TurnMode.OFF and self.repeat_hint):
      if self.evp_hint is None:
        self.evp_hint = EvpTurnHint(self.cp)
      self.evp_hint.repeat = self.repeat_hint
    else:
      self.evp_hint = None

  def update_repeat(self, cs, now_ns: int):
    """Latch that this signal's turn has started, so finishing it with the signal still on asks for no second one."""
    if self.turn_geometry is None:
      return
    key = None if cs.leftBlinker == cs.rightBlinker else bool(cs.leftBlinker)
    if key != self.repeat_key:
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
    return bool(self.repeat_hint and self.turn_geometry is not None and not self.repeat_started and cs.vEgo < LOW_SPEED_MPS and
                abs(cs.steeringAngleDeg) < REPEAT_MAX_ANGLE and now_ns - self.hint_ns >= REPEAT_NS)

  def signal_desire(self, sm, now_ns, current_desire, *, supported, model_stop, continuing=False):
    if self.guidance is None:
      return current_desire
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
        self.signal_stop_hold, self.signal_stop_completed = False, True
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
      if not signaling:
        self.signal_stop_hold = self.signal_stop_completed = False
      elif cs.standstill:
        self.signal_stop_hold = False
        self.signal_stop_completed = True
      elif model_stop or plan.shouldStop:
        self.signal_stop_hold = True
      elif self.signal_stop_completed:
        # A completed stop may release after its final planner sample clears.
        self.signal_stop_hold = self.signal_stop_completed = False
      if self.signal_stop_hold or cs.standstill or cs.vEgo <= 0.1 or cs.leftBlinker == cs.rightBlinker:
        if cs.leftBlinker != cs.rightBlinker:
          self.hint_reason = TurnHintReason.STOP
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
