"""The last cleanup before the first drive. The angle-limit warning (erc.angle_saturated -> steerSaturated) goes by the angle openpilot
wants since e717ed9d1a, not by the one the DD-Angle hand-over eases it from after angle got the wheel back; and nothing uses the names
8af200b782 removed."""
import re
from pathlib import Path

import numpy as np
import pytest

from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.rivian import ext_controller as ext
from openpilot.sunnypilot.fm_tests import mode_digests, truck
from openpilot.sunnypilot.fm_tests.test_closed_loop import own_params, settings  # noqa: F401


class Judge:
  """Next to the car port's own warning: the same rule on the eased angle, the old way."""
  def __init__(self, mode, overlap, speed):
    self.t = truck.Truck(truck.DUAL, settings('fm_max_v2', FM_HandoverMode=mode, FM_AngleTorqueOverlap=overlap), speed=speed, strict_rack=True,
                         free_wheel=True)
    erc, self.eased, self.count, self.warned, self.before = self.t.erc, None, 0, [], []
    target, update = erc._angle_target, erc._update_angle

    def spy_target(CS, angle):
      self.eased = target(CS, angle)
      return self.eased

    def spy_update(CS, lat_active, angle, lat_accel):
      self.eased = None
      update(CS, lat_active, angle, lat_accel)
      v = CS.out.vEgoRaw
      most = min(float(np.interp(v, ext.EPAS_FW_MAX_ANGLE_BP, ext.EPAS_FW_MAX_ANGLE_V)) * ext.EPAS_FW_ANGLE_MARGIN,
                 get_max_angle_vm(max(v, 1.0), erc.VM_safety, ext.CCP))
      over = self.eased is not None and abs(lat_accel) > ext.ANGLE_SAT_MIN_LAT_ACCEL and abs(self.eased) > most
      self.count = self.count + 1 if over else 0
      self.warned.append(bool(erc.angle_saturated))
      self.before.append(self.count >= ext.ANGLE_SAT_FRAMES)
    erc._angle_target, erc._update_angle = spy_target, spy_update

  def results(self):
    return np.array(self.warned), np.array(self.before)


def past_the_limit(mode, overlap, speed, curvature, side, push=1):
  """A turn tighter than angle can follow; he takes the wheel in it and lets go."""
  j = Judge(mode, overlap, speed)
  j.t.run(1200, speed=speed, curvature=lambda i: side * curvature if 100 <= i < 1100 else 0.0, driver=lambda i: side * push * 3.0 if 420 <= i < 500 else 0.0,
          hands=lambda i: 100 * (390 <= i < 500))
  return j


def starts(x):
  return np.flatnonzero(np.diff(np.r_[False, x].astype(int)) > 0) / 100


@pytest.mark.parametrize('overlap', [False, True], ids=['', 'overlap'])
@pytest.mark.parametrize('mode', [0, 1, 2])
@pytest.mark.parametrize('speed,curvature,push', [(3.6, 0.19, 1), (4.0, 0.17, -1), (5.0, 0.117, 1), (5.9, 0.0858, 1)])
def test_the_warning_past_the_angle_limit(speed, curvature, push, mode, overlap):
  for side in (1, -1):
    j = past_the_limit(mode, overlap, speed, curvature, side, push)
    now, before = j.results()
    angle = starts(j.t.trace()['angle_active'] > 0)
    assert before.any() and not (before & ~now).any() and not j.t.refused  # never lost, at any frame
    if mode == 1:  # he gets angle back in the turn, and the warning 0.3 s later, not after the easing
      assert len(angle) == len(starts(now)) == len(starts(before)) == 2 and starts(now)[1] - angle[1] == pytest.approx(0.29, abs=0.02)
      assert 0.1 < starts(before)[1] - starts(now)[1] < 0.8 and starts(now)[0] == starts(before)[0]
    else:
      assert np.array_equal(now, before)


@pytest.mark.parametrize('overlap', [False, True], ids=['', 'overlap'])
@pytest.mark.parametrize('mode', [0, 1, 2])
def test_no_warning_without_a_turn_past_it(mode, overlap):
  j = Judge(mode, overlap, 8.0)
  for _ in mode_digests.random_drive(j.t, 1):
    pass
  assert not np.any(j.results())


def test_nothing_uses_what_was_removed():
  root = Path(__file__).parents[3]
  files = [f for d in ('openpilot/sunnypilot', 'openpilot/selfdrive', 'opendbc_repo/opendbc/car/rivian', 'opendbc_repo/opendbc/sunnypilot/car')
           for f in (root / d).rglob('*.py') if f != Path(__file__)]
  assert len(files) > 300
  assert [str(f) for f in files if re.search(r'\bfm_headroom\b|\bwaiting_for_lane\b', f.read_text(errors='ignore'))] == []
