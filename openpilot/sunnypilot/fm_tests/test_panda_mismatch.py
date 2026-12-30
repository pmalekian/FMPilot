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
  """A mismatch that lasts drops steering after 200 steps, 2.0 s, and the mirror's own refusal doesn't get in the way of the reset."""
  assert steering_only(PATTERNS['sustained'], **HIS)[0] == 499
  dropped, counter = steering_only(PATTERNS['come_and_go'], **HIS)
  assert dropped == -1 and counter.max() == 190 and counter[299] == 0
  assert with_cruise(refused(400, (100, 400)), np.ones(400, bool), **HIS)[299] == 200


def test_an_ordinary_second_panda_still_counts():
  """Another harness with two pandas that both gate steering (no angle harness: its second config isn't a mirror)."""
  assert steering_only(refused(400), harness=truck.XNOR, second=False)[0] == 199


@pytest.mark.parametrize('length,drops', [(199, False), (200, True), (201, True)])
def test_the_exact_step(length, drops):
  assert (steering_only(refused(600, (50, 50 + length)), **HIS)[0] == 249) == drops


def test_a_mismatch_of_1_9_s_at_a_time_goes_on_for_ever():
  """The other side of the reset, for the record: steering stays on in openpilot while the panda blocks it 95 % of the time. Nothing
  wrong is sent, and nothing tells the driver either."""
  allowed = refused(20_000, *((i, i + 190) for i in range(0, 20_000, 200)))
  assert allowed.mean() == pytest.approx(0.05) and steering_only(allowed, **HIS)[0] == -1
