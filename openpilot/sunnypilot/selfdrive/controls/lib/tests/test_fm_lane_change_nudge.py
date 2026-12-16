"""FM Pilot: openpilot #39549 in DesireHelper, a wheel press held through engage is not a lane-change nudge."""
from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode


def _cs(pressed: bool):
  cs = log.Event.new_message(carState={}).carState
  cs.vEgo = 25.0
  cs.leftBlinker = True
  cs.steeringPressed = pressed
  cs.steeringTorque = 2.0 if pressed else 0.0  # positive = left, toward the blinker
  return cs


def _dh():
  dh = DesireHelper()
  dh.alc.update_params = lambda: None
  dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
  dh.lane_turn_controller.update_params = lambda: None
  return dh


def _run(dh, frames):
  for lat_active, pressed in frames:
    dh.update(_cs(pressed), lat_active, 0.0)
  return dh.lane_change_state


def test_press_held_through_engage_is_not_a_nudge():
  dh = _dh()
  state = _run(dh, [(False, True)] * 5 + [(True, True)] * 20)
  assert state == LaneChangeState.preLaneChange


def test_new_press_after_engage_is_a_nudge():
  dh = _dh()
  state = _run(dh, [(False, True)] * 5 + [(True, True)] * 5 + [(True, False)] * 3 + [(True, True)] * 2)
  assert state == LaneChangeState.laneChangeStarting


def test_press_started_after_engage_is_a_nudge():
  dh = _dh()
  state = _run(dh, [(True, False)] * 5 + [(True, True)] * 2)
  assert state == LaneChangeState.laneChangeStarting
