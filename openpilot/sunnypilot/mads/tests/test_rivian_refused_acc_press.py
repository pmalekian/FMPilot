"""
Rivian: a refused ACC press never turns MADS on (EVPilot 8061a601c).

card turns an ACC press openpilot hid from the ACM, or one the ACM declined, into a one-frame buttonEnable plus a
NO_ENTRY reason, so selfdrived shows why nothing happened. selfdrived lets buttonEnable reach its own state machine only
with a NO_ENTRY event, and removes it again before MADS. MADS drops several NO_ENTRY reasons (pedalPressed,
wrongCruiseMode, cruiseDisabled, preEnableStandstill, brakeHold), so with Unified Engagement Mode on it would see a bare
enable and turn lateral on, e.g. for a press hidden from the ACM because the brake was held.
"""
from openpilot.cereal import custom, log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake
from openpilot.sunnypilot.mads.tests.test_mads_steering_mode import make_car_state, make_mads

State = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
EventName = log.OnroadEvent.EventName


def _step(mocker, brand, events):
  """Run SelfdriveD.step with this frame's events; return (buttonEnable seen by selfdrived's and by MADS's machine)."""
  sd = mocker.MagicMock()
  sd.CP.brand = brand
  sd.CP.passive = False
  sd.CP.notCar = False
  sd.initialized = True
  sd.events = Events()
  sd.update_events.side_effect = lambda CS: [sd.events.add(e) for e in events]
  seen = {}

  def state_machine_update(ev):
    seen['selfdrive'] = ev.has(EventName.buttonEnable)
    return False, False
  sd.state_machine.update.side_effect = state_machine_update
  sd.mads.update.side_effect = lambda CS: seen.__setitem__('mads', sd.events.has(EventName.buttonEnable))
  SelfdriveD.step(sd)
  return seen['selfdrive'], seen['mads']


class TestRivianRefusedAccPress(OpenpilotTestCase):
  def test_refused_press_shows_no_entry_but_never_reaches_mads(self, mocker):
    assert _step(mocker, 'rivian', [EventName.buttonEnable, EventName.belowEngageSpeed]) == (True, False)
    assert _step(mocker, 'rivian', [EventName.buttonEnable, EventName.carNotReady]) == (True, False)

  def test_press_without_a_reason_reaches_neither(self, mocker):
    assert _step(mocker, 'rivian', [EventName.buttonEnable]) == (False, False)

  def test_other_brands_unchanged(self, mocker):
    assert _step(mocker, 'hyundai', [EventName.buttonEnable]) == (True, True)
    assert _step(mocker, 'hyundai', [EventName.buttonEnable, EventName.belowEngageSpeed]) == (True, True)

  def test_why_mads_must_not_see_it(self, mocker):
    # MADS off, Unified Engagement Mode on, selfdrived disengaged, brake held: openpilot's NO_ENTRY reason is pedalPressed,
    # which MADS drops, so a buttonEnable left in would turn MADS lateral on
    for button_enable, expected in ((True, State.enabled), (False, State.disabled)):
      mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
      mads.unified_engagement_mode = True
      sd.events.add(EventName.pedalPressed)
      if button_enable:
        sd.events.add(EventName.buttonEnable)
      mads.update(make_car_state(brake_pressed=True, v_ego=5.0))
      assert mads.state_machine.state == expected
