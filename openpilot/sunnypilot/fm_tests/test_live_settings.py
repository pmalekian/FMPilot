"""Settings changed while driving: what applies at once, what waits until openpilot isn't steering, and that neither steps the steering."""
import numpy as np
import pytest

from opendbc.car.rivian import fm_softness
from opendbc.car.rivian.values import RivianHandoverMode
from openpilot.selfdrive.controls.lib.drive_helpers import CrawlHold
from openpilot.sunnypilot.fm_tests import truck
from openpilot.sunnypilot.fm_tests.controls_bench import ControlsBench
from openpilot.sunnypilot.selfdrive.controls.lib.fm_low_speed import LowSpeedSettings
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.live_settings import ValuesRamp
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.values import SurfaceValues

FM_MAX_V2 = {'RivianEnableAngleSteering': True, 'RivianSteerTune': 5}
MODES = [(mode, overlap) for mode in RivianHandoverMode for overlap in (False, True)]


def make(settings=None, **kw):
  settings = {**FM_MAX_V2, **(settings or {})}
  t = truck.Truck(truck.DUAL, settings, controlsd=ControlsBench(settings=settings), strict_rack=True, **kw)
  return t


def put(t, **settings):
  for key, value in settings.items():
    t.params.put(key, value, block=True)


def run(t, frames, **kw):
  for i in range(frames):
    t.erc = t.ci.CC.erc  # a new Handover Mode is a new controller
    t.lac = t.controlsd.controls.LaC
    t.step(**{k: v(i) if callable(v) else v for k, v in kw.items()})
  t.erc, t.lac = t.ci.CC.erc, t.controlsd.controls.LaC
  return t


@pytest.mark.parametrize('before', MODES)
@pytest.mark.parametrize('after', MODES)
def test_a_new_handover_waits_until_steering_is_off_and_then_drives_on(before, after):
  if before == after:
    pytest.skip('no change')
  t = make({'FM_HandoverMode': int(before[0]), 'FM_AngleTorqueOverlap': before[1]}, speed=12.0)
  run(t, 200, curvature=0.004)
  first = t.erc
  put(t, FM_HandoverMode=int(after[0]), FM_AngleTorqueOverlap=after[1])
  run(t, 200, curvature=0.004)
  assert t.erc is first and t.erc.angle_active
  run(t, 40, curvature=0.004, lat=False)
  assert t.erc is first  # not yet
  run(t, 60, curvature=0.004, lat=False)
  assert t.erc is not first and t.erc.handover_mode == after[0] and hasattr(t.erc, 'push_impulse') == after[1]
  assert t.erc.tune is first.tune
  # and it steers: angle, a driver who takes the wheel, and back
  run(t, 200, curvature=0.004)
  assert t.erc.angle_active and t.eac == 2
  run(t, 100, curvature=0.004, driver=5.0, hands=True)
  assert t.erc.torque_active
  run(t, 400, curvature=0.004)
  assert t.erc.angle_active
  assert t.refused == []
  # the rack latches an error if this changes twice within a quarter of a second
  changes = np.flatnonzero(np.diff(t.feature_status))
  assert len(changes) < 2 or min(np.diff(changes)) > 25


def test_the_drivers_hands_and_faults_go_over_to_the_new_controller():
  t = make({'FM_HandoverMode': 0}, speed=12.0)
  run(t, 100, lat=False)
  put(t, FM_HandoverMode=2)
  t.ci.CC.erc.toi_dropout_warn_hold = 300
  old = t.ci.CC.erc
  run(t, 60, lat=False)
  assert t.erc is not old and t.erc.observer is not None
  assert t.erc.hands_off_frames > 100 and t.erc.toi_dropout_warn_hold > 200 and t.erc.rate_budget is old.rate_budget


def test_yield_and_smoothing_report_change_while_steering():
  t = make({'FM_AssistYield': False, 'FM_TorqueSmoothingNotLimit': False})
  run(t, 60)
  put(t, FM_AssistYield=True, FM_TorqueSmoothingNotLimit=True)
  first = t.erc
  run(t, 60)
  assert t.erc is first and t.erc.assist_yield and t.erc.smoothing_not_limit


@pytest.mark.parametrize('before,after', [(1, 2), (2, 1), (2, 0), (0, 2)])
def test_softness_switches_without_a_step(before, after):
  wave = lambda i: 0.03 * np.sin(i / 25)  # noqa: E731
  settings = {'FM_SmoothingMode': before, 'FM_SoftnessLevel': 3}
  plain, t = make(settings, speed=3.0), make(settings, speed=3.0)
  run(plain, 600, curvature=wave)
  run(t, 200, curvature=wave)
  put(t, FM_SmoothingMode=after)
  run(t, 400, curvature=lambda i: wave(i + 200))
  assert (t.erc.softness is not None) == (after == 2)
  steps = [np.abs(np.diff(x.trace()['angle_command'])).max() for x in (plain, t)]
  assert steps[1] < steps[0] * 1.5 + 0.1
  assert t.refused == []


def test_softness_keeps_its_filter_when_the_level_changes():
  soft = fm_softness.AngleSoftness(1)
  soft.reset(10.0)
  soft.update(2.0, 20.0)
  x = soft.filter.x
  assert fm_softness.follow_setting(soft, 3, True, 0.0) is soft and soft.level == 3 and soft.filter.x == x
  soft.held_back = 5.0
  assert fm_softness.follow_setting(soft, None, True, 0.0) is soft  # still holds something back
  assert fm_softness.follow_setting(soft, None, False, 0.0) is None


def test_low_speed_smoothing_ramps_and_crawl_hold_follows():
  t = make({'FM_SmoothingMode': 1, 'FM_AngleCrawlHold': False})
  live = LowSpeedSettings(t.CP.as_reader(), t.params, 0.05)
  assert live.smooth_seconds == pytest.approx(0.4) and live.hold_speed == 0
  put(t, FM_SmoothingMode=0, FM_AngleCrawlHold=True)
  seen = []
  for _ in range(40):
    live.update()
    seen.append(live.smooth_seconds)
  assert live.hold_speed == 3.0 and seen[-1] == 0.0 and np.abs(np.diff(seen)).max() <= 0.4 * 0.05 + 1e-6


def test_crawl_hold_switched_off_while_holding_lets_go_gently():
  hold, x = CrawlHold(), np.linspace(0, 20, 33)
  out = 0.0
  for _ in range(40):
    out = hold.update(0.0, out, 1.0, x, x * 0, 3.0, True)
  seen = [out]
  for _ in range(60):
    seen.append(hold.update(0.05, seen[-1], 1.0, x, x * 0, 0.0, True))
  assert max(np.diff(seen)) < 0.05 / 30 and seen[-1] == pytest.approx(0.05)


@pytest.mark.parametrize('before,after,name', [(0, 1, 'starPilot'), (1, 0, 'stock')])
def test_a_new_steering_controller_waits_until_steering_is_off(before, after, name):
  t = make({'FM_SteerController': before, 'RivianEnableAngleSteering': False}, speed=15.0)
  curve = 0.003
  run(t, 300, curvature=curve)
  c, first = t.controlsd.controls, t.lac
  put(t, FM_SteerController=after)
  run(t, 300, curvature=curve)
  assert t.lac is first
  run(t, 80, curvature=curve, lat=False)
  assert t.lac is not first and c.fm_steer_controller == name
  assert t.lac.torque_params.latAccelFactor == first.torque_params.latAccelFactor
  run(t, 300, curvature=curve)
  assert t.refused == [] and t.trace()['torque'][-1] != 0


def test_saved_values_come_in_over_a_second():
  t = make({'FM_SteerController': 1, 'FM_SteerValuesApply': False, 'RivianEnableAngleSteering': False}, speed=15.0)
  run(t, 200, curvature=0.003)
  first, c = t.lac, t.controlsd.controls
  assert t.lac.values is None and c.fm_values_status == 'off'
  put(t, FM_SteerValuesApply=True, FM_SteerVal_ff_gain_left=10.0, FM_SteerVal_ff_gain_right=10.0)
  seen = []
  for _ in range(400):
    run(t, 1, curvature=0.003)
    seen.append(0.0 if t.lac.values is None else t.lac.values['ff_gain_left'])
  assert t.lac is first and c.fm_values_status == 'applied'
  assert seen[-1] == pytest.approx(0.10) and max(np.diff(seen)) < 0.0025
  put(t, FM_SteerValuesApply=False)
  run(t, 400, curvature=0.003)
  assert t.lac.values is None and c.fm_values_status == 'off'


def test_the_ramp_holds_at_the_combined_limit():
  a = SurfaceValues({'ff_gain_left': 0.25})
  b = SurfaceValues({'turn_in_boost_left': 0.10, 'unwind_taper_left': 0.15})
  ramp = ValuesRamp(a, 0.01)
  ramp.aim(b)
  for _ in range(50):
    middle = ramp.update()
  assert middle['ff_gain_left'] == pytest.approx(0.125)
  ramp.aim(None)  # a change on the way goes on from there
  assert ramp.update()['ff_gain_left'] == pytest.approx(0.125, abs=0.002)
  for _ in range(100):
    last = ramp.update()
  assert last is None


def test_the_torque_tune_stays_for_the_drive():
  t = make()
  run(t, 60)
  tune = t.erc.tune
  put(t, RivianSteerTune=0, FM_HandoverMode=1)
  run(t, 150, lat=False)
  assert t.erc.handover_mode == RivianHandoverMode.DD_ANGLE and t.erc.tune is tune
