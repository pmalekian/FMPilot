"""Wobble damping (FM_WobbleDamping) and DD Softness (FM_SmoothingMode 2), both from DD-Angle-Fix 7abea60c7c, against DD's own code."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from opendbc.car.rivian.fm_softness import AngleSoftness
from opendbc.car.vehicle_model import VehicleModel
from openpilot.sunnypilot.fm_tests import mode_digests, truck, turn_forks as F
from openpilot.sunnypilot.fm_tests.controls_bench import ControlsBench
from openpilot.sunnypilot.fm_tests.test_closed_loop import TUNES, check, own_params, settings  # noqa: F401
from openpilot.sunnypilot.selfdrive.controls.lib.fm_wobble_damping import WobbleDamping

WANTED = F.recorded()
MPH = 0.44704
LAWS = {'v1': {'FM_SteerController': 0, 'TorqueControlTune': 1.0}, 'v0': {'FM_SteerController': 0, 'TorqueControlTune': 0.0}}


def test_wobble_damping_is_dds():
  truck.write_settings({})
  vm, d = VehicleModel(truck.build_car()[0].as_reader()), WobbleDamping(0.01)
  d.enabled = True
  weights = []
  for i, (v, wheel, k) in enumerate(zip(*F.wobble_inputs(), strict=True)):
    raw_error, raw_ff, error, ff = WANTED['wobble'][i]
    got = d.update(NS(vEgo=float(v), steeringAngleDeg=float(wheel)), vm, truck.Lp(0.0, 0.0, 15.2, 1.0), float(k), raw_error, raw_ff)
    assert got == pytest.approx((error, ff), abs=1e-7), i
    weights.append(d.weight)
  assert max(weights) == 1 and min(weights) == 0 and 0.2 < np.mean(weights) < 0.9


def weave(law, on, mph, *, wheel=0.0, extra=None):
  """The wheel swings 1.5 deg at 3 Hz about a steady curve: how much the torque request swings, and the log field."""
  v = mph * MPH
  bench = ControlsBench(settings={**LAWS.get(law, {'FM_SteerController': 1}), 'FM_WobbleDamping': on, **(extra or {})})
  k = -math.radians(wheel) / 15.2 / 3.08
  asked, weight = [], []
  for i in range(900):
    cc, _ = bench.step(v=v, angle=wheel + 1.5 * math.sin(2 * math.pi * 3 * i / 100), curvature=k, returned=0.0 if not asked else asked[-1])
    asked.append(cc.actuators.torque)
    weight.append(bench.logged().fmWobbleDamping)
  return np.ptp(asked[600:]), weight[-1]


@pytest.mark.parametrize('law', LAWS)
def test_a_weave_at_20_mph(law):
  (off, zero), (on, weight) = (weave(law, x, 20) for x in (False, True))
  print(law, f'{on / off:.0%} of the swing left')
  assert zero == 0 and weight == 1 and 0.25 < on / off < 0.5


@pytest.mark.parametrize('mph,weight', [(8, 0.0), (12, 1.0), (39, 1.0), (42.4, 0.5), (46, 0.0)])
def test_speeds(mph, weight):
  assert weave('v1', True, mph)[1] == pytest.approx(weight, abs=0.05)


def test_not_in_a_turn_and_not_with_starpilot_tuned():
  assert weave('v1', True, 20, wheel=70.0)[1] == 0  # past 60 deg of wheel
  assert weave('starpilot', True, 20) == weave('starpilot', False, 20)
  # as a turn builds: 40 deg of wheel in 1 s
  bench, seen = ControlsBench(settings={**LAWS['v1'], 'FM_WobbleDamping': True}), []
  for i in range(700):
    angle = float(np.interp(i, [400, 500], [0, 40]))
    late = float(np.interp(i, [410, 510], [0, 40]))
    bench.step(v=20 * MPH, angle=late, curvature=-math.radians(angle) / 15.2 / 3.08)
    seen.append((angle, bench.logged().fmWobbleDamping))
  assert all(w == 0 for a, w in seen if 24 < a < 39) and seen[399][1] == 1 and seen[-1][1] == 1


# --- DD Softness ------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize('level', [1, 2, 3])
def test_softness_is_dds(level):
  s, got = AngleSoftness(level), []
  for i, (v, wanted, torque) in enumerate(zip(*F.softness_inputs(), strict=True)):
    if torque:
      s.reset(round(float(F.softness_inputs()[1][max(i - 10, 0)]), 1))
      got.append(s.filter.x)
    else:
      got.append(s.update(float(v), float(wanted)))
  np.testing.assert_allclose(got, WANTED[f'softness/{level}'], atol=1e-9)


def test_heavier_is_softer_and_gone_by_19_mph():
  behind = [np.abs(AngleSoftness(level).update(2.0, 5.0) - 5.0) for level in (1, 2, 3)]
  assert behind[0] < behind[1] < behind[2]
  assert AngleSoftness(3).update(8.4, 5.0) == 5.0 and AngleSoftness(9).level == 2  # an unknown level is Medium


@pytest.mark.parametrize('overlap', [False, True], ids=['', 'overlap'])
@pytest.mark.parametrize('level', [1, 3])
@pytest.mark.parametrize('mode', [0, 1, 2])
def test_softness_closed_loop(mode, level, overlap):
  """Random grabs, dropouts and speeds with it on: nothing refused."""
  held = []
  for tune, seed in (('stock', 1), ('fm_max_v2', 2)):
    t = truck.Truck(truck.DUAL, settings(tune, FM_HandoverMode=mode, FM_AngleTorqueOverlap=overlap, FM_SmoothingMode=2, FM_SoftnessLevel=level), speed=8.0,
                    strict_rack=True, free_wheel=True)
    assert t.CP.lateralSmoothSeconds == 0 and t.erc.softness.level == level
    for _ in mode_digests.random_drive(t, seed):
      held.append(abs(t.ci.CS.handover_log['fmSoftness']))
      assert t.ci.CS.handover_log['fmSoftnessLevel'] == level and (t.erc.angle_active or not held[-1])
    check(t, tune, f'{mode} {level} {overlap}', resumes=mode == 1)
  assert max(held) > 0.2


def test_softness_leaves_torque_alone():
  """Torque only: the same as no smoothing at all."""
  runs = []
  for mode in (0, 2):
    t = truck.Truck(truck.DUAL, settings('stock', mode='torque', FM_SmoothingMode=mode), speed=5.0)
    t.run(600, speed=5.0, curvature=lambda i: 0.03 * math.sin(i / 60))
    runs.append(np.array(t.log))
  assert np.array_equal(*runs)


@pytest.mark.parametrize('stored', [3, 99, -1])
def test_an_unknown_smoothing_is_adventurepilots(stored):
  truck.write_settings({'FM_SmoothingMode': stored})
  CP, _, ci = truck.build_car()
  assert CP.lateralSmoothSeconds == pytest.approx(0.4) and ci.CC.erc.softness is None
