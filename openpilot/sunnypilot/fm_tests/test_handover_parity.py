"""The two ported hand-over modes decide what their forks decide, frame by frame, on scripted drivers (handover_bench.py has
how the forks' decisions were recorded). Compared: who steers, DD-Angle's hand-back in preparation, its held target and its
resumed torque, EVPilot's hands-on and when its torque yields (Assist Yield). How much torque or angle is sent is not: that part was not ported.
"""
import math

import numpy as np
import pytest

from opendbc.car.rivian import fm_handover, fm_handover_dd, fm_handover_evp, steer_tune
from opendbc.car.rivian.ext_controller import driver_assisting_turn
from opendbc.car.rivian.interface import CarInterface
from opendbc.car.rivian.values import RivianFlags, RivianHandoverMode as Mode
from openpilot.sunnypilot.fm_tests import handover_bench as bench

MODES = {'dd': Mode.DD_ANGLE, 'evp': Mode.EVPILOT}


class Angle:
  """The forks get the wanted angle from controlsd, this tree works it out from curvature: hand it the same number."""
  def __init__(self):
    self.wanted = 0.0

  def get_steer_from_curvature(self, *_):
    return math.radians(self.wanted)


def controller(mode, tune=steer_tune.STOCK, **kw):
  CP = CarInterface.get_non_essential_params('RIVIAN_R1')
  CP.flags = int(RivianFlags.ANGLE_HARNESS | RivianFlags.DUAL_INTERCEPT)  # Gen 1, as his: the touch sensor counts
  c = fm_handover.controller(CP, tune, mode, **kw)
  c.VM = Angle()
  return c


def replay(name, seed, c):
  """This tree's decisions while the recorded ones drive the world, and the recorded ones."""
  want, sent = bench.recorded(name, seed)
  got = {k: np.zeros(bench.FRAMES, bool) for k in bench.BITS}

  def update(i, CS, lateral, actuators):
    actuators.curvature = 0.0
    c.VM.wanted = actuators.steeringAngleDeg
    hands = getattr(c, 'driver', None)
    carried, held = getattr(c, 'carry_run', 0), getattr(hands, 'force_hold_frames', 0)
    c.update(CS, lateral, actuators)
    decided = bench.decisions(c)
    decided['frozen'] = getattr(hands, 'force_hold_frames', 0) > held
    decided['resumed'], decided['hands_on'] = getattr(c, 'carry_run', 0) > carried, name == 'evp' and bool(c.hands_on)
    decided['yields'] = name == 'evp' and driver_assisting_turn(CS, actuators.steeringAngleDeg)
    for k, v in decided.items():
      got[k][i] = v
    # the angle sent differs on purpose (their softness and rate limits stayed behind) and the next frame's pull detector
    # compares the wheel with it: go on from the fork's
    if want['angle'][i]:
      c.apply_angle_last = float(sent[i])
    return {k: bool(want[k][i]) for k in bench.BITS}, float(sent[i])
  bench.run(seed, update)
  return got, want


@pytest.mark.parametrize('seed', bench.SEEDS)
@pytest.mark.parametrize('name', MODES)
def test_same_decisions(name, seed):
  c = controller(MODES[name])
  handed_back = []  # torque, and frames since the last release, whenever angle takes over
  if name == 'dd':
    c._inside_panda_limit = lambda CS: True  # the one check added to who steers
    opened = c._open_carry
    c._open_carry = lambda CS, sign: (handed_back.append((c.apply_torque_last, c.rt_limiter.frames_since_blip)), opened(CS, sign))
  got, want = replay(name, seed, c)
  for k in bench.BITS:
    differs = np.flatnonzero(got[k] != want[k])
    if k == 'resumed':
      # DD-Angle resumes there and this tree doesn't: right after a 2-frame release past 90 deg (the other added check), or
      # the torque, which isn't the fork's, was passing through zero
      assert not got[k][differs].any() and len(differs) <= sum(blip < 28 or abs(torque) < 25 for torque, blip in handed_back), differs
      assert len(differs) <= 1
      continue
    assert not len(differs), f'{k}: {len(differs)} frames, first {differs[:5]}'


@pytest.mark.parametrize('name,least', [('dd', {'preparing': 1500, 'frozen': 1500, 'resumed': 50}), ('evp', {'hands_on': 20000, 'yields': 500})])
def test_the_script_makes_them_decide(name, least):
  runs = [bench.recorded(name, seed)[0] for seed in bench.SEEDS]
  assert sum(np.count_nonzero(np.diff(r['torque'].astype(int))) for r in runs) > 300
  for r in runs:
    assert 0.1 < r['angle'].mean() < 0.9 and not (r['angle'] & r['torque']).any()
  for k, n in least.items():
    assert sum(r[k].sum() for r in runs) >= n, k


@pytest.mark.parametrize('name,module,least', [('dd', fm_handover_dd, 60), ('evp', fm_handover_evp, 15)])
def test_same_constants(name, module, least):
  """Some limits the scripts hardly ever reach. Everything both files name the same has the same value."""
  theirs = bench.recorded_constants(name)
  ours = {k: v for k, v in vars(module).items() if k in theirs}
  assert len(ours) >= least and {k: theirs[k] for k in ours} == ours


def test_the_modes_differ():
  """Stock in the forks' worlds decides otherwise, so the comparison above can fail."""
  for name in MODES:
    got, want = replay(name, 1, controller(Mode.STOCK))
    assert (got['torque'] != want['torque']).mean() > 0.02
