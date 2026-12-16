"""FM Pilot Blendful Minimum Speed (FM_BlendfulMinSpeed, blendful.py): the default is AdventurePilot's 5.0 m/s, exactly;
FM Pilot's 0.3 m/s (FM c6f282951's tests, adapted) keeps Blendful centering in slow traffic."""
from pathlib import Path

import numpy as np
import pytest

from openpilot.sunnypilot.modeld_v2.blendful import MIN_SPEED, MIN_SPEED_FM, Blendful, min_speed_from_param
from openpilot.sunnypilot.modeld_v2.tests.test_blendful import drive, frame

REPO = Path(__file__).resolve().parents[4]


def run(bf, speeds, center=0.5):
  return [bf.update(frame(center=center), v, True, 0.0) for v in speeds]


def test_default_is_adventurepilots():
  assert MIN_SPEED == 5.0 and MIN_SPEED_FM == 0.3
  assert Blendful().min_speed == MIN_SPEED
  assert min_speed_from_param(5.0) == MIN_SPEED
  keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
  assert '{"FM_BlendfulMinSpeed", {PERSISTENT | BACKUP, FLOAT, "5.0"}}' in keys


@pytest.mark.parametrize("value, expected", [(0.3, 0.3), (2.7, 2.7), (5.0, 5.0), (0.0, 0.3), (-1, 0.3), (9.0, 5.0),
                                             (None, 5.0), ("x", 5.0), (float("nan"), 5.0), (float("inf"), 5.0)])
def test_param_is_clipped(value, expected):
  assert min_speed_from_param(value) == pytest.approx(expected)


def test_default_matches_the_unchanged_class_bit_for_bit():
  # a Blendful with min_speed MIN_SPEED (the default) against one forced to it: identical over a speed sweep through it
  rng = np.random.default_rng(1)
  a, b = Blendful(), Blendful(min_speed=MIN_SPEED)
  for _ in range(600):
    f = frame(center=rng.uniform(-1, 1), plan=rng.uniform(-0.5, 0.5))
    v = rng.uniform(0, 12)
    assert a.update(f, v, True, 0.0) == b.update(f, v, True, 0.0)


@pytest.mark.parametrize("v", [1.0, 2.0, 4.0])  # about 2, 4.5 and 9 mph
def test_fm_value_works_in_slow_traffic(v):
  stock = Blendful()
  drive(stock, 5.0, v=v, center=0.5)
  assert stock.trust == 0.0 and stock.curvature == 0.0  # AdventurePilot's: off below 5 m/s
  bf = Blendful(min_speed=MIN_SPEED_FM)
  push = drive(bf, 5.0, v=v, center=0.5)
  assert bf.trust > 0.9
  assert push[-1] > 0.0 and bf.curvature > 0.0  # toward the lane center


def test_a_set_minimum_between():
  bf = Blendful(min_speed=2.7)
  drive(bf, 5.0, v=3.0, center=0.5)
  assert bf.trust > 0.9
  out = np.array(run(bf, [2.0] * 100))
  assert bf.trust == 0.0 and abs(out[-1]) < 1e-6  # below it: fades out


def test_reset_keeps_the_setting():
  bf = Blendful(min_speed=MIN_SPEED_FM)
  drive(bf, 2.0, v=10.0, center=0.5)
  bf.update(frame(center=0.5), 10.0, True, 0.0, enabled=False)  # toggled off: reset
  assert bf.curvature == 0.0 and bf.min_speed == MIN_SPEED_FM
  drive(bf, 5.0, v=1.0, center=0.5)
  assert bf.trust > 0.9


def test_stopping_resets_and_pulling_away_rebuilds():
  bf = Blendful(min_speed=MIN_SPEED_FM)
  drive(bf, 5.0, v=2.0, center=0.5)
  start = bf.curvature
  out = np.array(run(bf, [0.0] * 40))  # stopped 2 s
  assert bf.trust == 0.0
  assert np.all(np.diff(np.abs(out)) <= 1e-12) and abs(out[-1]) < 0.05 * abs(start)
  bf.update(frame(center=0.5), 1.0, True, 0.0)
  assert bf.trust < 0.1  # trust ramps back up, no jump on pull-away
  drive(bf, 5.0, v=1.0, center=0.5)
  assert bf.trust > 0.9


def test_modeld_reads_the_param():
  src = (REPO / "openpilot" / "sunnypilot" / "modeld_v2" / "modeld.py").read_text()
  assert 'blendful.min_speed = blendful_min_speed_from_param(params.get("FM_BlendfulMinSpeed", return_default=True))' in src
