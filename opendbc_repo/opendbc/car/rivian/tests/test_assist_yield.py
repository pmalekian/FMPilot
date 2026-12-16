"""FM Pilot "Let Me Tighten Slow Turns" (FM_TorqueAssistYield, off by default): EVPilot's torque yield (85ed55f62, MIT),
tests ported from EVPilot / FM Pilot c6f282951 onto AdventurePilot's ExternalController."""
import sys
import types
from types import SimpleNamespace
from unittest import mock

from opendbc.car import Bus, structs
from opendbc.car.rivian.carcontroller import CarController
from opendbc.car.rivian.ext_controller import ExternalController, ASSIST_YIELD_MAX_SPEED
from opendbc.car.rivian.interface import CarInterface
from opendbc.car.rivian.tests.test_harness_configs import _mock_cs
from opendbc.car.rivian.values import CAR


def _cp():
  fp = {i: {} for i in range(8)}
  fp[0][0x321] = 7
  fp[1][0x1310] = 8
  return CarInterface.get_params(CAR.RIVIAN_R1, fp, [], alpha_long=False, is_release=False, docs=False)


def make_cs(angle, driver_torque, pressed, v=4.0):
  out = SimpleNamespace(steeringAngleDeg=angle, steeringTorque=driver_torque, steeringPressed=pressed,
                        vEgoRaw=v, vEgo=v, aEgo=0.0, steeringRateDeg=0.0)
  return SimpleNamespace(out=out, eac_status=1, eac_error_code=0, hands_on_level=2)


def run_torque(cs, actuator_torque, desired_angle, frames=80, start_torque=None, enabled=True):
  erc = ExternalController(_cp())
  erc.assist_yield = enabled
  erc.torque_active = True
  actuators = SimpleNamespace(torque=actuator_torque)
  erc.apply_torque_last = start_torque if start_torque is not None else 0
  history = []
  for _ in range(frames):
    erc._update_torque(cs, actuators, desired_angle)
    history.append(erc.apply_torque_last)
  return history


class TestAssistYield:
  # positive angle and torque = left

  def test_yields_when_driver_tightens_left_turn(self):
    # wheel at 400 deg, openpilot wants 250, driver pushing left: no torque pulling right
    hist = run_torque(make_cs(400, 2.5, True), -0.5, 250, start_torque=-125)
    assert hist[-1] == 0
    assert all(t <= 0 for t in hist)  # ramps toward 0, never flips to push
    assert hist[1] > hist[0] or hist[0] == 0  # fades through the rate limiter, no step

  def test_yields_when_driver_tightens_right_turn(self):
    hist = run_torque(make_cs(-420, -2.0, True), 0.5, -230, start_torque=125)
    assert hist[-1] == 0

  def test_still_resists_driver_unwinding(self):
    # driver pulling the wheel back out of a left turn: openpilot keeps steering into the turn
    hist = run_torque(make_cs(150, -2.5, True), 0.5, 250)
    assert hist[-1] > 0

  def test_still_helps_when_wheel_short_of_target(self):
    # driver pushing left but wheel short of what openpilot wants: openpilot pushes left too
    hist = run_torque(make_cs(150, 2.5, True), 0.5, 250)
    assert hist[-1] > 0

  def test_pulls_back_once_driver_lets_go(self):
    hist = run_torque(make_cs(400, 0.3, False), -0.5, 250)
    assert hist[-1] < 0

  def test_no_yield_at_highway_speed(self):
    # highway behaviour is left to the existing driver-torque limiter
    assert not ExternalController._driver_assisting_turn(make_cs(40, 2.5, True, v=ASSIST_YIELD_MAX_SPEED + 5), 20)

  def test_no_yield_near_centre(self):
    assert not ExternalController._driver_assisting_turn(make_cs(20, 2.5, True), 5)

  def test_yield_engages_in_logged_turn(self):
    # route c17ea97dc5472650/0000009c seg 0 @31.4 s: wheel -397, openpilot wants -218, driver torque -2.7
    assert ExternalController._driver_assisting_turn(make_cs(-397, -2.7, True, v=3.1), -218)


def test_off_by_default():
  # FM_TorqueAssistYield off (the default): the torque still pulls back against the driver, exactly as AdventurePilot
  assert ExternalController(_cp()).assist_yield is False
  hist = run_torque(make_cs(400, 2.5, True), -0.5, 250, start_torque=-125, enabled=False)
  assert hist[-1] < 0
  # identical to AdventurePilot's call with no desired angle at all
  erc = ExternalController(_cp())
  erc.torque_active = True
  erc.apply_torque_last = -125
  ref = []
  for _ in range(80):
    erc._update_torque(make_cs(400, 2.5, True), SimpleNamespace(torque=-0.5))
    ref.append(erc.apply_torque_last)
  assert ref == hist


class _Params:
  def __init__(self, values):
    self.values = values

  def get(self, key, return_default=False):
    return self.values.get(key, {"RivianAngleSteerMinSpeed": 0}.get(key))

  def get_bool(self, key):
    return bool(self.values.get(key, key == "RivianEnableAngleSteering"))

  def put(self, key, value):
    pass

  def put_bool(self, key, value):
    pass


def test_carcontroller_polls_the_toggle():
  fake = types.ModuleType("openpilot.common.params")
  values = {}
  fake.Params = lambda: _Params(values)
  with mock.patch.dict(sys.modules, {"openpilot.common.params": fake}):
    controller = CarController({Bus.pt: "rivian_primary_actuator"}, _cp(), structs.CarParamsSP())
  cc = structs.CarControl().as_reader()
  cs = _mock_cs(_cp())
  controller.update(cc, structs.CarControlSP(), cs, 0)
  assert controller.erc.assist_yield is False
  values["FM_TorqueAssistYield"] = True
  for _ in range(100):
    controller.update(cc, structs.CarControlSP(), cs, 0)
  assert controller.erc.assist_yield is True
