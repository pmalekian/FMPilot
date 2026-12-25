"""Rivian BASE GEN1: successful ordinary engagement owns lateral intent."""
from opendbc.car import structs
from opendbc.car.rivian.stock_aol import qualified, temporary_restriction
from openpilot.starpilot.aol.policy import AolVehiclePolicy
from openpilot.starpilot.aol.intent import AolCardIntent, AOL_TOGGLE, ButtonType
from openpilot.selfdrive.car.cruise import CRUISE_LONG_PRESS


def policy_for(cp):
  admitted = qualified(cp)
  return AolVehiclePolicy(intent_supported=admitted, settings_supported=admitted, runtime_supported=admitted,
    normal_runtime_supported=admitted, ordinary_axis_ack_required=qualified(cp, marked_only=True),
    explicit_latch=admitted, lkas_button_supported=False, alternative_experience_addition=32 if admitted else 0)


def native_profile_supported(model, param):
  # FM Pilot: the angle and torque-tune bits (dual-intercept harness) don't change the AOL profile
  from opendbc.car.rivian.values import stock_safety_param
  return model == int(structs.CarParams.SafetyModel.rivian) and stock_safety_param(param) in (0, 1)


def native_accepts_cp(cp, model, param):
  return qualified(cp, marked_only=True) and native_profile_supported(model, param) and param == cp.safetyConfigs[0].safetyParam


def native_latch_rejected(cp, native):
  return qualified(cp, marked_only=True) and native.requestedLateral and not native.lateralAllowed


def retain_on_native_denial(cp, native, state):
  return temporary_restriction(cp, state)


def native_long_withdrawal_supported(cp, state):
  """FM Pilot: the panda's LONG bit needs both pedals released (rivian_stock_aol.h rivian_aol_permission); its LAT grant
  doesn't. It sees a pedal before card does and pandad reports it every 100 ms, so a LONG-only denial is the driver's
  pedal or cruise going off, not a lost permission. The pedals aren't required here: they may not have arrived yet."""
  return bool(cp.brand == 'rivian' and cp.openpilotLongitudinalControl and qualified(cp, marked_only=True) and
    state.canValid and not state.canTimeout and state.cruiseState.available and
    state.gearShifter == structs.CarState.GearShifter.drive and
    not state.steerFaultTemporary and not state.steerFaultPermanent and not state.accFaulted and
    not state.doorOpen and not state.seatbeltUnlatched and not state.vehicleSensorsInvalid and not state.steeringDisengage)


LONG_DENIAL_LIMIT_NS = 1_000_000_000


def long_denial_expired(owner, cp, state, native, requested, *, enabled, driver_override, now_ns):
  """FM Pilot: bound on the classification above, as Tesla Pre-AP's. A LONG request the panda keeps denying for 1 s with
  LAT granted and no driver input is not a pedal, and becomes the lost-permission fault it was before."""
  denied = bool(enabled and native is not None and requested.desired_longitudinal and native.requestedLongitudinal and
                not native.longitudinalAllowed and native.requestedLateral and native.lateralAllowed and
                not driver_override and native_long_withdrawal_supported(cp, state))
  if not denied:
    owner.rivian_long_denied_since_ns = 0
    return False
  since = getattr(owner, 'rivian_long_denied_since_ns', 0) or now_ns
  owner.rivian_long_denied_since_ns = since
  return now_ns - since >= LONG_DENIAL_LIMIT_NS


def retain_rack_pause_intent(feedback, sm, cp, cs, axis, stamp, now_ns, *, latched, producer):
  """FM Pilot: keep the armed steering intent through a rack torque pause (ToiFlt / ToiUnavailable), whatever the pedals
  and cruise do meanwhile. StarPilot's own path (temporary_steering.py) covers only a coasting pause without cruise; with
  the gas or brake down the latch cleared for good. The panda drops its grants while the rack reports the pause and gives
  them back by itself (rivian_stock_aol.h toi_ok), and its report comes every 100 ms, so the intent is also kept for one
  report's lifetime after the pause. Intent only: no output, permission, lease or healthy baseline is granted or renewed."""
  from openpilot.cereal import log
  from openpilot.starpilot.aol.runtime import AXIS_MAX_AGE_NS, SAFETY_MAX_AGE_NS
  from openpilot.starpilot.aol.transport_pause import _configured_transport_native, cp_identity
  try:
    paused_ns = feedback.rivian_rack_pause_ns
    recovering = not cs.steerFaultTemporary
    feedback.rivian_rack_pause_ns = 0
    if (recovering and not 0 <= now_ns - paused_ns <= SAFETY_MAX_AGE_NS or
        not qualified(cp, marked_only=True) or not latched or feedback.cp != cp_identity(cp) or
        feedback.failed or feedback.paused or feedback.pending_event or feedback.retention_started_ns or
        feedback.source_retention_started_ns or not feedback.ever_lateral_active or not feedback.lateral_inventory or
        not feedback.session or str(axis.sessionId) != feedback.session or str(axis.faultSessionId) != feedback.session or
        str(axis.faultReason) != 'none' or not axis.nativeAcknowledged and axis.lateralActive or
        not producer or producer != feedback.availability_producer or
        str(axis.intentProducerSessionId) != producer or int(axis.intentIntegrityEpoch) != feedback.availability_epoch or
        not 0 < axis.sourceCarStateMonoTime <= stamp <= now_ns or now_ns - axis.sourceCarStateMonoTime > AXIS_MAX_AGE_NS or
        not cs.canValid or cs.canTimeout or cs.steerFaultPermanent or cs.accFaulted or cs.vehicleSensorsInvalid or
        cs.steeringDisengage or cs.doorOpen or cs.seatbeltUnlatched or cs.buttonEvents or
        not cs.cruiseState.available or cs.gearShifter != structs.CarState.GearShifter.drive):
      return False
    event_ns = int(sm.logMonoTime['onroadEvents'])
    names = log.OnroadEvent.EventName
    if (not sm.seen['onroadEvents'] or not sm.valid['onroadEvents'] or not sm.alive['onroadEvents'] or
        not 0 < event_ns <= now_ns or now_ns - event_ns > 1_500_000_000 or
        any(e.immediateDisable or e.softDisable and e.name != names.steerTempUnavailable or
            e.userDisable and e.name not in (names.pedalPressed, names.pcmDisable) for e in sm['onroadEvents'])):
      return False
    native = _configured_transport_native(sm, cp, feedback.session, now_ns, require_longitudinal=False,
                                          allow_restricted_lateral=True)
    if (native is None or not native.pandaInventory or native.observedMonoTime < feedback.lateral_native_ns or
        (native.pandaSerial, tuple(p.hardwareSerial for p in native.pandaInventory)) != feedback.lateral_inventory):
      return False
    if recovering and native.requestedLateral and native.lateralAllowed and axis.lateralActive:
      return False  # steering again: the ordinary checks take over
    feedback.rivian_rack_pause_ns = paused_ns if recovering else now_ns
    return True
  except (AttributeError, KeyError, IndexError, TypeError, ValueError, OverflowError):
    return False


def ordinary_axis_request_allowed(cp, state):
  return qualified(cp, marked_only=True) and state.canValid and not state.canTimeout and not state.steerFaultPermanent


class RivianStockCardIntent(AolCardIntent):
  observe_stock_engagement = True

  def __init__(self, settings, *, stalk_steering=False):
    super().__init__(settings, explicit_latch=True, lkas_button_supported=False)
    self.cancel_held = False
    self.cancel_ticks = 0
    # FM Pilot stalk steering: carstate turns a stalk-up click from idle into lkas; it toggles the lateral latch
    self.stalk_steering = stalk_steering
    self.stalk_held = False

  def _stalk_toggle(self, CS, *, now_ns, fault_active):
    """On: the same arming a full engagement does; the panda's own grant comes from the same stalk click. Off: the
    latch clears like a cancel."""
    if self.allowed_latch and not self.pause_lateral:
      self._record_latch_clear('stalk_toggle')
      self.allowed_latch = False
      self._withdraw_full_engagement()
    elif (self.settings.enabled and not fault_active and CS.canValid and not CS.canTimeout and
          CS.gearShifter == structs.CarState.GearShifter.drive and not CS.cruiseState.enabled and
          CS.cruiseState.available and not CS.steerFaultPermanent and not CS.steerFaultTemporary and
          not CS.accFaulted and not CS.doorOpen and not CS.steeringDisengage):
      self.allowed_latch = True
      self.pause_lateral = False
      self._last_latch_edge_ns = now_ns

  def _cancel_action(self, action):
    if action == AOL_TOGGLE and self.settings.enabled:
      if self.allowed_latch:
        self._record_latch_clear('configured_cancel_toggle')
      self.allowed_latch = not self.allowed_latch
      self.pause_lateral = not self.allowed_latch
      if not self.allowed_latch:
        self._withdraw_full_engagement()
    else:
      self._perform(action)

  controller_aol_action = _cancel_action

  def update(self, CS, **kwargs):
    # The stalk UP_1 producer owns these actions. No availability/Main edge
    # is converted into a button, and no received cancel echo can arm a session.
    events = [structs.CarState.ButtonEvent(**event.to_dict()) for event in CS.buttonEvents
              if event.type != ButtonType.cancel and not (self.stalk_steering and event.type == ButtonType.lkas)]
    for event in CS.buttonEvents:
      if event.type == ButtonType.cancel:
        if event.pressed:
          self.cancel_held, self.cancel_ticks = True, 0
          if not any(self.settings.cancel_actions):
            self._record_latch_clear('physical_cancel')
            self.allowed_latch = False
            self._withdraw_full_engagement()
        elif self.cancel_held:
          if 0 < self.cancel_ticks < CRUISE_LONG_PRESS:
            self._cancel_action(self.settings.cancel_actions[0])
          self.cancel_held, self.cancel_ticks = False, 0
    if not CS.canValid or CS.canTimeout:
      self.cancel_held, self.cancel_ticks = False, 0
    super().update(self._with_button_events(CS, events), **kwargs)
    if self.stalk_steering:
      for event in CS.buttonEvents:
        if event.type != ButtonType.lkas:
          continue
        fresh = bool(event.pressed and not self.stalk_held)
        self.stalk_held = bool(event.pressed)
        if fresh:
          self._stalk_toggle(CS, now_ns=kwargs.get('now_ns', 0), fault_active=bool(kwargs.get('fault_active')))
      if not CS.canValid or CS.canTimeout:
        self.stalk_held = False
    if self.cancel_held:
      self.cancel_ticks += 1
      if self.cancel_ticks == CRUISE_LONG_PRESS:
        self._cancel_action(self.settings.cancel_actions[1])
      elif self.cancel_ticks == CRUISE_LONG_PRESS * 5:
        self._cancel_action(self.settings.cancel_actions[2])



def create_intent(cp, settings):
  from opendbc.car.rivian.values import RivianFlags
  return RivianStockCardIntent(settings, stalk_steering=bool(cp.flags & RivianFlags.STALK_STEERING))


def retained_brake_lateral_intent(cp, cs, sm, feedback, owner, *, now_ns, producer):
  """Join one native-first FULL -> LAT brake occurrence; preserve intent only."""
  from openpilot.cereal import log
  from openpilot.starpilot.aol.panda_slots import authority_config
  from openpilot.starpilot.aol.runtime import AXIS_MAX_AGE_NS, SAFETY_MAX_AGE_NS
  from openpilot.starpilot.aol.transport_pause import cp_identity, independent_lateral_health
  try:
    if (not qualified(cp, marked_only=True) or not cp.openpilotLongitudinalControl or
        owner is None or not owner.allowed_latch or not owner.settings.enabled or owner.pause_lateral or
        feedback.cp != cp_identity(cp) or feedback.failed or feedback.paused or feedback.pending_event or
        feedback.retention_started_ns or feedback.source_retention_started_ns or
        not feedback.session or not producer or producer != feedback.availability_producer or
        not cs.canValid or cs.canTimeout or not cs.brakePressed or cs.gasPressed or cs.regenBraking or
        not cs.cruiseState.available or cs.steerFaultTemporary or cs.steerFaultPermanent or
        cs.accFaulted or cs.doorOpen or cs.seatbeltUnlatched or cs.steeringDisengage or cs.buttonEvents or
        cs.gearShifter != structs.CarState.GearShifter.drive):
      return False
    axis = sm['aolAxisState']
    stamp = int(sm.logMonoTime['aolAxisState'])
    previous = feedback.signature
    if (not sm.seen['aolAxisState'] or not sm.valid['aolAxisState'] or not sm.alive['aolAxisState'] or
        not axis.qualified or axis.sessionId != feedback.session or axis.faultSessionId != feedback.session or
        str(axis.faultReason) != 'none' or str(axis.mode) != 'combined' or not axis.nativeAcknowledged or
        not axis.lateralActive or not axis.longitudinalActive or not axis.desiredLateral or not axis.desiredLongitudinal or
        axis.intentProducerSessionId != producer or axis.intentIntegrityEpoch != feedback.availability_epoch or
        not 0 < axis.sourceCarStateMonoTime <= stamp == axis.observedMonoTime < now_ns <= axis.validUntilMonoTime or
        now_ns - axis.sourceCarStateMonoTime > AXIS_MAX_AGE_NS or
        axis.validUntilMonoTime - stamp > AXIS_MAX_AGE_NS or
        previous is None or previous[0] != feedback.session or previous[5] != 'none' or previous[7] != feedback.session or
        not all(previous[index] for index in (9, 10, 11, 12, 13)) or
        previous[14] != producer or previous[15] != feedback.availability_epoch or
        axis.sequence < feedback.sequence or
        not 0 < feedback.healthy_feedback_ns <= now_ns or now_ns - feedback.healthy_feedback_ns > AXIS_MAX_AGE_NS):
      return False
    native = independent_lateral_health(sm, cp, cs, feedback.session, now_ns)
    if (native is None or not native.pandaInventory or not native.requestedLongitudinal or native.longitudinalAllowed or
        native.observedMonoTime < stamp or now_ns - native.observedMonoTime > SAFETY_MAX_AGE_NS or
        (native.pandaSerial, tuple(p.hardwareSerial for p in native.pandaInventory)) != feedback.healthy_inventory or
        # the red panda's mirror config follows cruise too, but it owns nothing (panda_slots.py)
        any(p.controlsAllowed for index, p in enumerate(native.pandaInventory) if authority_config(cp, index))):
      return False
    event_ns = int(sm.logMonoTime['onroadEvents'])
    if (not sm.seen['onroadEvents'] or not sm.valid['onroadEvents'] or not sm.alive['onroadEvents'] or
        not 0 < event_ns <= now_ns or now_ns - event_ns > 1_500_000_000):
      return False
    return all(not e.immediateDisable and not e.softDisable and
      (not e.userDisable or e.name in (log.OnroadEvent.EventName.pedalPressed, log.OnroadEvent.EventName.pcmDisable))
      for e in sm['onroadEvents'])
  except (AttributeError, KeyError, IndexError, TypeError, ValueError, OverflowError):
    return False
