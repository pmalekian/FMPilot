"""
Rivian: accTurnedOffByCar, the alert when the stock ACM leaves ACC on its own while openpilot was engaged.
carstate sets carFaultedNonCritical on that frame; CarSpecificEventsSP turns it into the alert only if openpilot was
engaged (after openpilot disengages first, its own spoofed cancel ends ACC the same way). From EVPilot a84cb5f49.
"""
import pytest

from openpilot.cereal import custom
from opendbc.car import structs
from openpilot.common.constants import CV
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.car import car_specific
from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
from opendbc.sunnypilot.car.rivian.values import RivianFlagsSP

EventNameSP = custom.OnroadEventSP.EventName
GearShifter = structs.CarState.GearShifter


class FakeParams:
  def get(self, key, return_default=False):
    return {"MadsMinEngageSpeed": 0, "MadsSteeringMode": 0, "RivianAngleSteerPhase": 0}[key]

  def get_bool(self, key):
    return False


def _make(monkeypatch, brand='rivian', enhanced=True):
  monkeypatch.setattr(car_specific, "Params", FakeParams)
  CP = structs.CarParams.new_message()
  CP.brand = brand
  CP_SP = structs.CarParamsSP()
  if enhanced:
    CP_SP.flags |= RivianFlagsSP.ENHANCED_MADS.value
  return CarSpecificEventsSP(CP, CP_SP)


def _exit(ev, enabled, flagged=True):
  CS = structs.CarState.new_message()
  CS.gearShifter = GearShifter.drive
  CS.vEgo = 67 * CV.MPH_TO_MS
  CS.carFaultedNonCritical = flagged
  return ev.update(CS, Events(), enabled)


@pytest.mark.parametrize("enhanced", [True, False])
def test_alert_while_engaged(monkeypatch, enhanced):
  assert _exit(_make(monkeypatch, enhanced=enhanced), enabled=True).has(EventNameSP.accTurnedOffByCar)


def test_no_alert_when_openpilot_disengaged_first(monkeypatch):
  assert not _exit(_make(monkeypatch), enabled=False).has(EventNameSP.accTurnedOffByCar)


def test_no_alert_without_flag(monkeypatch):
  assert not _exit(_make(monkeypatch), enabled=True, flagged=False).has(EventNameSP.accTurnedOffByCar)


def test_other_brands_ignore_the_flag(monkeypatch):
  assert not _exit(_make(monkeypatch, brand='toyota', enhanced=False), enabled=True).has(EventNameSP.accTurnedOffByCar)


def test_enabled_defaults_to_false(monkeypatch):
  # callers that don't pass the engaged state (AP's own tests) never see the alert
  CS = structs.CarState.new_message()
  CS.carFaultedNonCritical = True
  assert not _make(monkeypatch).update(CS, Events()).has(EventNameSP.accTurnedOffByCar)


def test_alert_defined():
  from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP, ET
  assert ET.PERMANENT in EVENTS_SP[EventNameSP.accTurnedOffByCar]
