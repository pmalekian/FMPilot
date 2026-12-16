"""
carFaultedNonCritical on Rivian: set for one frame when the stock ACM leaves ACC with no driver input in the 0.5 s
before (seen on EVPilot drives at 67 and 74 mph). From EVPilot a84cb5f49.
"""
import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.rivian.carstate import ACM_SELF_EXIT_LOOKBACK_FRAMES
from opendbc.car.rivian.interface import CarInterface
from opendbc.car.rivian.values import CAR, DBC

IDLE, UP_1, DOWN_1 = 0, 1, 3
DRIVE, PARK = 4, 1


class Truck:
  def __init__(self):
    CP = CarInterface.get_non_essential_params(CAR.RIVIAN_R1)
    CP.openpilotLongitudinalControl = True
    self.CI = CarInterface(CP, structs.CarParamsSP())
    self.packer = CANPacker(DBC[CAR.RIVIAN_R1][Bus.pt])
    self.frame = 0

  def step(self, acc=True, brake=False, stalk=IDLE, gear=DRIVE, kph=100.):
    c = self.frame % 15
    msgs = [
      self.packer.make_can_msg("ESP_Status", 0, {"ESP_Vehicle_Speed": kph, "ESP_Status_Counter": c}),
      self.packer.make_can_msg("iBESP2", 0, {"iBESP2_BrakePedalApplied": int(brake), "iBESP2_AliveCounter": c}),
      self.packer.make_can_msg("VDM_PropStatus", 0, {"VDM_Prndl_Status": gear, "VDM_PropStatus_Counter": c}),
      self.packer.make_can_msg("VDM_AdasSts", 0, {"VDM_UserAdasRequest": stalk, "VDM_AdasFaultStatus": 1, "VDM_AdasStatus_Counter": c}),
      self.packer.make_can_msg("ACM_Status", 2, {"ACM_FeatureStatus": int(acc), "ACM_Status_Counter": c}),
      self.packer.make_can_msg("IndicatorLights", 1, {d: 2 for d in ("RearDriverDoor", "FrontPassengerDoor", "DriverDoor", "RearPassengerDoor")}
                               | {"counter": c}),
    ]
    self.frame += 1
    CS, _ = self.CI.update([(int(self.frame * 1e7), [CanData(a, d, b) for a, d, b in msgs])])
    return CS


def _cruise(truck, frames=2 * ACM_SELF_EXIT_LOOKBACK_FRAMES, **kw):
  for _ in range(frames):
    CS = truck.step(acc=True, **kw)
    assert not CS.carFaultedNonCritical
  return CS


class TestAcmSelfExit:
  def test_self_exit_flags_one_frame(self):
    truck = Truck()
    CS = _cruise(truck)
    assert CS.cruiseState.enabled and CS.gearShifter == structs.CarState.GearShifter.drive and not CS.doorOpen
    assert truck.step(acc=False).carFaultedNonCritical
    assert not truck.step(acc=False).carFaultedNonCritical

  @pytest.mark.parametrize("cause", ["brake", "stalk_up", "stalk_down"])
  def test_driver_exit_not_flagged(self, cause):
    truck = Truck()
    _cruise(truck)
    kw = {"brake": {"brake": True}, "stalk_up": {"stalk": UP_1}, "stalk_down": {"stalk": DOWN_1}}[cause]
    truck.step(acc=True, **kw)  # the input shows on CAN 20-30 ms before the ACM leaves ACC
    truck.step(acc=True, **kw)
    assert not truck.step(acc=False, **kw).carFaultedNonCritical

  def test_input_within_lookback_not_flagged(self):
    truck = Truck()
    _cruise(truck)
    truck.step(acc=True, stalk=UP_1)
    _cruise(truck, frames=ACM_SELF_EXIT_LOOKBACK_FRAMES - 2)
    assert not truck.step(acc=False).carFaultedNonCritical

  def test_input_before_lookback_flagged(self):
    truck = Truck()
    _cruise(truck)
    truck.step(acc=True, brake=True)
    _cruise(truck, frames=ACM_SELF_EXIT_LOOKBACK_FRAMES)
    assert truck.step(acc=False).carFaultedNonCritical

  def test_standstill_not_flagged(self):
    truck = Truck()
    _cruise(truck, kph=0.)
    assert not truck.step(acc=False, kph=0.).carFaultedNonCritical
