"""The panda refusing what openpilot thinks it may do, on the owner's harness: two pandas, the red one (second safety config) a mirror
that never allows anything. Against clean AdventurePilot, without the red panda, it is in test_stock_equivalence.py."""
import numpy as np
import pytest

from openpilot.sunnypilot.fm_tests import truck
from openpilot.sunnypilot.fm_tests.mismatch_bench import PATTERNS, refused, steering_only, with_cruise
from openpilot.sunnypilot.fm_tests.test_closed_loop import own_params  # noqa: F401

HIS = {'harness': truck.DUAL, 'second': False}


def test_the_mirror_never_counts():
  assert steering_only(refused(1000), **HIS)[0] == -1
  assert steering_only(refused(1000), **HIS)[1].max() == 0
  assert with_cruise(refused(1000), np.ones(1000, bool), **HIS).max() == 0


def test_nor_does_it_hide_the_internal_panda():
  """A mismatch that lasts drops steering after 200 steps, 2.0 s, and the mirror's own refusal doesn't get in the way of paying back."""
  assert steering_only(PATTERNS['sustained'], **HIS)[0] == 499
  dropped, counter = steering_only(PATTERNS['come_and_go'], **HIS)
  assert dropped == 319 and counter[289] == 190 and counter[299] == 180
  assert with_cruise(refused(400, (100, 400)), np.ones(400, bool), **HIS)[299] == 200


def test_an_ordinary_second_panda_still_counts():
  """Another harness with two pandas that both gate steering (no angle harness: its second config isn't a mirror)."""
  assert steering_only(refused(400), harness=truck.XNOR, second=False)[0] == 199


@pytest.mark.parametrize('length,drops', [(199, False), (200, True), (201, True)])
def test_the_exact_step(length, drops):
  assert (steering_only(refused(600, (50, 50 + length)), **HIS)[0] == 249) == drops


@pytest.mark.parametrize('bad,good,after', [(190, 10, 220), (60, 40, 760), (55, 45, None), (50, 50, None), (10, 90, None), (10, 11_990, None)])
def test_refusing_part_of_the_time(bad, good, after):
  """Steps refused and allowed, again and again, for up to 100 s (a bad sample every 2 min for longer). Half of the time or less never
  drops steering, more than that does sooner or later: at 55 % after about 16 s."""
  steps = 40_000 if good > 1000 else 10_000
  allowed = refused(steps, *((i, i + bad) for i in range(0, steps, bad + good)))
  dropped, counter = steering_only(allowed, **HIS)
  if (bad, good) == (55, 45):
    assert 1400 < dropped < 1700
  elif after is None:
    assert dropped == -1 and counter.max() <= bad and counter[bad + good - 1::bad + good].max() == 0
  else:
    assert abs(dropped + 1 - after) <= 40
