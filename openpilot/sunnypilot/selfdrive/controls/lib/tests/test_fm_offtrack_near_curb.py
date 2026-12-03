"""FM Pilot: Off-Tracking Only Near a Curb (rivian_offtrack.py) and card's park fields."""
import re
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.rivian_offtrack import (RivianOfftrack, offtrack_curvature, NEAR_PARAM,
                                                                          NEAR_FULL_M, NEAR_NONE_M)

REPO = Path(__file__).resolve().parents[6]
K = 0.1  # 10 m right turn


class FakeParams:
  def __init__(self, near=True, gain=1.0):
    self.v = {"RivianOfftrackCompensationEnabled": True, "RivianOfftrackCompensationGain": gain, NEAR_PARAM: near}

  def get_bool(self, k):
    return bool(self.v.get(k))

  def get(self, k, return_default=False):
    return self.v.get(k)


def offtrack(near=True, gain=1.0):
  o = RivianOfftrack(SimpleNamespace(wheelbase=3.08, brand="rivian"), FakeParams(near, gain))
  o.get_params()
  return o


def fm(rear_left=5.1, rear_right=5.1, fresh=True):
  return SimpleNamespace(parkFresh=fresh, parkRearLeft=rear_left, parkRearRight=rear_right)


def run(o, n, k=K, f=None, fresh=True):
  out = None
  for _ in range(n):
    out = o.update(k, True, f, fresh)
  return out


def test_off_by_default_and_off_widens_as_set():
  keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
  assert re.search(rf'"{NEAR_PARAM}", {{PERSISTENT \\| BACKUP, BOOL, "0"}}', keys)
  assert run(offtrack(near=False), 10, f=fm()) == pytest.approx(offtrack_curvature(K, 3.08, 1.0))


def test_no_curb_no_widening():
  assert run(offtrack(), 300, f=fm()) == pytest.approx(K)


def test_curb_on_the_inside_widens_fully_and_smoothly():
  o = offtrack()
  full = offtrack_curvature(K, 3.08, 1.0)
  outs = [o.update(K, True, fm(rear_right=NEAR_FULL_M - 0.1), True) for _ in range(100)]
  assert outs[-1] == pytest.approx(full)
  steps = [abs(b - a) for a, b in zip(outs, outs[1:], strict=False)]
  assert max(steps) < abs(K - full) / 20  # no step: the weight ramps
  half = run(offtrack(), 300, f=fm(rear_right=(NEAR_FULL_M + NEAR_NONE_M) / 2))
  assert full < half < K


def test_only_the_inside_counts():
  assert run(offtrack(), 300, f=fm(rear_left=0.3)) == pytest.approx(K)  # right turn, curb on the left
  assert run(offtrack(), 300, k=-K, f=fm(rear_left=0.3)) == pytest.approx(offtrack_curvature(-K, 3.08, 1.0))


def test_without_sensor_data_widens_as_set():
  full = offtrack_curvature(K, 3.08, 1.0)
  assert run(offtrack(), 10, f=fm(fresh=False)) == pytest.approx(full)
  assert run(offtrack(), 10, f=fm(), fresh=False) == pytest.approx(full)
  assert run(offtrack(), 10, f=None) == pytest.approx(full)


def test_card_fill_park():
  from openpilot.cereal import custom
  from openpilot.selfdrive.car.card import fill_park
  msg = custom.FmCarState.new_message()
  fill_park(msg, {"PAM_RearRightSide": 0.9, "PAM_RearRightCorner": 0.7, "PAM_RearLeftSide": 0.0, "PAM_RearLeftCorner": 5.1,
                  "PAM_FrontLeftSide": 1.2, "PAM_FrontLeftCorner": 2.0, "PAM_FrontRightSide": 5.1, "PAM_FrontRightCorner": 5.1})
  assert msg.parkFresh
  assert msg.parkRearRight == pytest.approx(0.7) and msg.parkRearLeft == pytest.approx(5.1)  # raw 0 ignored
  assert msg.parkFrontLeft == pytest.approx(1.2)
  empty = custom.FmCarState.new_message()
  fill_park(empty, {})
  assert not empty.parkFresh


def test_controlsd_passes_fmcarstate():
  src = (REPO / "openpilot" / "selfdrive" / "controls" / "controlsd.py").read_text()
  assert "'fmCarState'" in src and "self.rivian_offtrack.update(new_desired_curvature, CC.latActive, self.sm['fmCarState']" in src
