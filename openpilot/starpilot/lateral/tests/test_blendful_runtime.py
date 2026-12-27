"""FM Pilot: only one of Lane Centering and Blendful ever acts, and switching between them is smooth."""
from contextlib import contextmanager
import os
from pathlib import Path
from unittest import mock

import numpy as np
import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.honda.interface import CarInterface as HondaCarInterface
from opendbc.car.honda.values import CAR as HONDA
from openpilot.cereal import log, messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.controlsd import Controls
from openpilot.starpilot.lateral.blendful import FADE_JERK, RELEASE_JERK
from openpilot.starpilot.lateral.blendful_runtime import KEY, LANE_CENTERING_KEY, MIN_SPEED_KEY, BlendfulHost, BlendfulSettings, read_settings, write_state
from openpilot.starpilot.lateral.lane_centering import LaneCenteringSettings
from openpilot.starpilot.lateral.lane_feedback import SERVICE, direction, feedback_message
from openpilot.starpilot.lateral.lane_runtime import read_settings as read_lane
from openpilot.starpilot.lateral.live_preferences import LiveSteeringPreferences
from openpilot.starpilot.lateral.tests import test_lane_runtime as fixture
from openpilot.starpilot.lateral.tests.test_blendful import frame, message

NOW, TICK = 1_000_000_000, 10_000_000
OFF, ON = LaneCenteringSettings(), LaneCenteringSettings(enabled=True)


def road(center=0.5, *, lane_change=False, turn=0.0, curvature=0.0002):
  """Both lines clear, the lane's center to the right (+) of the model's straight path."""
  model = message(frame(center=center))
  model.laneLineStds = [1.0, 0.1, 0.1, 1.0]
  model.position.yStd = [0.1] * 33
  model.action.desiredCurvature = curvature
  model.meta.desireState = [1.0 - turn, turn] + [0.0] * 6
  if lane_change:
    model.meta.laneChangeState = log.LaneChangeState.preLaneChange
  return model


# --- the saved choice

@pytest.mark.parametrize("lane, blendful, safe, expected", [
  (None, None, None, False), (None, b"1", None, True), (b"0", b"1", b"0", True), (b"1", b"1", None, False), (b"1", b"0", None, False),
  (b"0", b"broken", None, False), (b"0", b"1", b"1", False), (b"0", b"1", b"broken", False)])
def test_at_most_one_is_chosen_from_any_saved_values(tmp_path, lane, blendful, safe, expected):
  params = Params(str(tmp_path))
  for key, raw in ((LANE_CENTERING_KEY, lane), (KEY, blendful), ("SafeMode", safe)):
    if raw is not None:
      Path(params.get_param_path(key)).write_bytes(raw)
  centering = read_lane(params)
  assert read_settings(params, centering).enabled is expected
  assert not (centering.enabled and expected)
  current = LiveSteeringPreferences(params).current
  assert current.blendful.enabled is expected and not (current.lane_centering.enabled and current.blendful.enabled)


@pytest.mark.parametrize("raw, expected", [(None, 5.0), (b"0.3", 0.3), (b"2.7", 2.7), (b"0.0", 0.3), (b"9", 5.0), (b"nan", 5.0), (b"x", 5.0)])
def test_minimum_speed_is_bounded(tmp_path, raw, expected):
  params = Params(str(tmp_path))
  assert params.get_default_value(MIN_SPEED_KEY) == 5.0 and params.get_default_value(KEY) is False
  if raw is not None:
    Path(params.get_param_path(MIN_SPEED_KEY)).write_bytes(raw)
  assert read_settings(params, OFF).minimum_speed_mps == pytest.approx(expected)


# --- the host

class Drive:
  def __init__(self, **settings):
    self.settings = BlendfulSettings(**{"enabled": True, **settings})
    self.host = BlendfulHost(None, settings_reader=lambda: self.settings)
    self.tick = 0

  def run(self, seconds, *, v=20.0, lane=OFF, lane_applied=0.0, model=None, active=True, valid=True, **kw):
    model = road() if model is None else model
    out = []
    for _ in range(round(seconds * 100)):
      now = NOW + self.tick * TICK
      out.append(self.host.update(model, now_ns=now, model_ns=NOW + self.tick // 5 * 5 * TICK, lane_centering=lane,
                                  lane_applied=lane_applied, v_ego=v, lateral_active=active, inputs_valid=valid, **kw))
      self.tick += 1
    return np.array(out) * v ** 2


def rates(values, start=0.0):
  return np.diff(np.concatenate(([start], values))) * 100


def test_off_is_exactly_zero():
  drive = Drive(enabled=False)
  assert np.all(drive.run(1.0) == 0.0) and drive.host.blendful.trust == 0.0 and drive.host.reason == "off"


def test_builds_smoothly_between_model_frames():
  drive = Drive()
  push = drive.run(6.0)
  assert push[-1] > 0.05 and drive.host.reason == "active"
  assert np.abs(rates(push)).max() <= 0.5 + 1e-6  # 100 Hz ramp, no 20 Hz steps
  assert drive.host.correction == pytest.approx(drive.host.target)


@pytest.mark.parametrize("change, reason", [
  ({"signal": True}, "turn_signal"), ({"maneuver": True}, "maneuver"), ({"turning": True}, "turn_assist"),
  ({"model": road(lane_change=True)}, "lane_change"), ({"model": road(turn=0.9)}, "turn_desire"),
  ({"v": 4.0}, "below_minimum_speed"), ({"valid": False}, "model_invalid")])
def test_lets_go_smoothly_and_comes_back(change, reason):
  drive = Drive()
  before = drive.run(6.0)[-1] / 400
  push = drive.run(6.0, **change)
  v = change.get("v", 20.0)
  assert drive.host.reason == reason
  assert push[-1] == pytest.approx(0.0, abs=1e-4)
  assert np.abs(rates(push, before * v ** 2)).max() <= RELEASE_JERK + 1e-6
  again = drive.run(6.0)
  assert again[-1] > 0.05 and np.abs(rates(again)).max() <= 0.5 + 1e-6


def test_signal_pause_can_be_turned_off_but_a_turn_still_counts():
  drive = Drive(pause_on_signal=False)
  assert drive.run(6.0, signal=True)[-1] > 0.05
  assert drive.run(6.0, signal=True, model=road(turn=0.9))[-1] == pytest.approx(0.0, abs=1e-4)


def test_a_signal_below_20_mph_always_lets_go():
  drive = Drive(pause_on_signal=False)
  drive.run(6.0, v=8.0)
  assert drive.host.correction > 0.0
  drive.run(6.0, v=8.0, signal=True)
  assert drive.host.correction == pytest.approx(0.0, abs=1e-4) and drive.host.reason == "turn_signal"


def test_each_engagement_starts_from_zero():
  drive = Drive()
  drive.run(6.0)
  assert np.all(drive.run(0.1, active=False) == 0.0)
  assert abs(drive.run(0.01)[0]) <= 0.5 * 0.01 + 1e-9


def test_takes_over_lane_centerings_curvature():
  drive = Drive(enabled=False)
  drive.run(0.1, lane=ON, lane_applied=-0.0008)
  drive.settings = BlendfulSettings(enabled=True)
  push = drive.run(3.0, lane_applied=-0.0008)
  assert push[0] == pytest.approx(-0.32, abs=0.006)  # no step from what Lane Centering was adding
  zero = np.flatnonzero(push == 0.0)[0]
  assert np.all(push[:zero] < 0) and np.abs(rates(push, -0.32)).max() <= FADE_JERK + 1e-6
  assert push[-1] > 0.0  # and then Blendful's own


def test_lane_centering_waits_for_the_release():
  drive = Drive()
  start = drive.run(6.0)[-1]
  push = drive.run(2.0, lane=ON)
  assert np.all(np.diff(push) <= 0) and np.abs(rates(push, start)).max() <= FADE_JERK + 1e-6
  assert push[-1] == 0.0 and not drive.host.releasing


# --- controlsd

@contextmanager
def controls(*, aol=False, **saved):
  with OpenpilotPrefix(), mock.patch.dict(os.environ, {"AOL_REPLAY_RUNTIME": "1" if aol else "0", "REPLAY": "1"}), \
       mock.patch("openpilot.selfdrive.controls.controlsd.messaging.PubMaster"):
    params = Params()
    if aol:
      cp = HondaCarInterface.get_params(HONDA.HONDA_CIVIC_BOSCH, gen_empty_fingerprint(), [], True, False, False)
      cp.safetyConfigs[-1].safetyParam |= 0x20
      params.put("CarParams", cp.to_bytes(), block=True)
    else:
      fixture.publish_corolla_params(params)
    for key, value in saved.items():
      params.put(key, value, block=True)
    yield params, Controls()


def step(owner, tick, model=None, **kw):
  with mock.patch.object(fixture, "model", return_value=road() if model is None else model):
    fixture.feed(owner, NOW + tick * TICK, tick, **kw)
  command, _ = owner.state_control()
  return command


def test_controls_add_it_to_the_command_and_only_one_acts():
  with controls(Blendful=True) as (params, owner):
    seen = set()
    previous = None
    for tick in range(1500):
      if tick == 500:
        params.put_bool("LaneCentering", True, block=True)  # both saved on, by hand: Lane Centering wins
      elif tick == 1000:
        params.put_bool("LaneCentering", False, block=True)
      step(owner, tick)
      lane = owner.last_lane_centering_result.correction if owner.last_lane_centering_result is not None else 0.0
      assert lane == 0.0 or owner.blendful_host.correction == 0.0
      assert owner.lane_centering_applied == 0.0 or owner.blendful_applied == 0.0
      total = lane + owner.blendful_host.correction
      if tick > 20:  # past the engagement ramp
        assert owner.desired_curvature == pytest.approx(0.0002 + total, abs=1e-9)
        if not owner.blendful_host.handover:
          assert owner.blendful_applied == pytest.approx(owner.blendful_host.correction, abs=1e-9)
      if previous is not None:
        assert abs(total - previous) * 400 * 100 <= 1.0 + 1e-6  # Lane Centering's own rate limit; Blendful's are lower
      previous = total
      if lane:
        seen.add("lane")
      if owner.blendful_host.correction:
        seen.add("releasing" if owner.blendful_host.releasing else "handover" if owner.blendful_host.handover else "blendful")
      if tick == 499:
        assert owner.blendful_applied > 0.0001
      if tick == 999:
        assert lane > 0.0001 and owner.blendful_host.correction == 0.0
    assert seen == {"lane", "blendful", "releasing", "handover"}
    assert owner.blendful_host.reason == "active" and owner.blendful_applied > 0.0001


def test_controls_act_with_steering_only():
  with controls(aol=True, Blendful=True) as (_, owner):
    for tick in range(300):
      command = step(owner, tick, active=False, enabled=False, aol_lat_only=True)
    assert command.latActive and not command.enabled and not command.longActive
    assert owner.blendful_applied > 0.0001
    for tick in range(300, 306):
      command = step(owner, tick, active=False, enabled=False)
    assert not command.latActive and owner.blendful_host.correction == 0.0


@pytest.mark.parametrize("lane", [False, True])
def test_off_leaves_controls_unchanged(lane):
  runs = []
  for host in (True, False):
    with controls(Blendful=False, LaneCentering=lane) as (_, owner):
      if not host:
        owner.blendful_host = None
      out = []
      for tick in range(400):
        command = step(owner, tick, signal=100 <= tick < 160, override=200 <= tick < 220, speed=20.0 if tick < 300 else 4.0)
        out.append((command.actuators.curvature, command.actuators.torque, owner.desired_curvature, owner.lane_centering_applied))
      assert not host or owner.blendful_host.reason == "off"
      runs.append(out)
  assert runs[0] == runs[1]


def test_state_is_logged_and_drawn():
  drive = Drive()
  drive.run(6.0)
  now = NOW
  sm = messaging.SubMaster([SERVICE, "carControl", "modelV2"], frequency=20)
  sm.update_msgs(now / 1e9, [])
  for applied, expected in ((0.0003, 1), (-0.0003, -1), (0.0, 0), (float("nan"), 0)):
    now += 50_000_000
    event = feedback_message(None, 0.0, True, model_mono_time=now, car_control_mono_time=now, valid=True)
    write_state(event.starpilotLateralState, drive.host, applied)
    event.logMonoTime = now
    control = messaging.new_message("carControl", valid=True, logMonoTime=now)
    control.carControl.latActive = True
    model = messaging.new_message("modelV2", valid=True, logMonoTime=now)
    sm.update_msgs(now / 1e9, [event.as_reader(), control.as_reader(), model.as_reader()])
    assert direction(sm, now, 0) == expected
  state = sm[SERVICE].blendful
  assert state.version == 1 and state.selected and state.active and state.reason == "active"
  assert state.trust > 0.9 and state.requestedCorrection > 0 and state.laneWidth == pytest.approx(3.5) and state.minimumSpeed == 5.0
  event = feedback_message(None, 0.0, True, model_mono_time=now, car_control_mono_time=now, valid=True)
  write_state(event.starpilotLateralState, Drive(enabled=False).host, 0.0)
  assert not event.starpilotLateralState._has("blendful")
