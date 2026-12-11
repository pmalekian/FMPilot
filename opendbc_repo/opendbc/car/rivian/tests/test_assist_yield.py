from types import SimpleNamespace

from opendbc.car.rivian.ext_controller import ExternalController, ASSIST_YIELD_MAX_SPEED


def make_cs(angle, driver_torque, pressed, v=4.0):
  out = SimpleNamespace(steeringAngleDeg=angle, steeringTorque=driver_torque, steeringPressed=pressed,
                        vEgoRaw=v, vEgo=v, aEgo=0.0, steeringRateDeg=0.0)
  return SimpleNamespace(out=out, eac_status=1, eac_error_code=0, hands_on_level=2)


def run_torque(cs, actuator_torque, desired_angle, frames=80, start_torque=None, enabled=True):
  erc = ExternalController()
  erc.assist_yield = enabled
  erc.torque_active = True
  actuators = SimpleNamespace(torque=actuator_torque, steeringAngleDeg=desired_angle)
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
  # FM Pilot: FM_TorqueAssistYield off (the default): the torque still pulls back against the driver
  assert ExternalController().assist_yield is False
  hist = run_torque(make_cs(400, 2.5, True), -0.5, 250, start_torque=-125, enabled=False)
  assert hist[-1] < 0
