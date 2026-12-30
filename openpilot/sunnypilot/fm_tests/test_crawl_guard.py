"""Crawl Guard (FM_CrawlGuard, from EVPilot): below 1 m/s a plan to brake never comes out as throttle. Off is
test_stock_equivalence.py."""
import numpy as np
import pytest

from opendbc.car.rivian.values import CarControllerParams as CCP
from openpilot.sunnypilot.fm_tests import long_forks, truck
from openpilot.sunnypilot.fm_tests.controls_bench import ControlsBench
from openpilot.sunnypilot.fm_tests.planner_bench import crawl
from openpilot.sunnypilot.fm_tests.test_closed_loop import own_params  # noqa: F401


@pytest.fixture(autouse=True)
def stored(own_params):  # noqa: F811
  truck.write_settings({})


def stop(i, v):
  """Down from 3 m/s, then the last bit of braking."""
  return -0.8 if v > 1.2 else -0.13


def test_the_creep_it_is_for():
  """A truck that brakes 0.3 harder than asked down to 1 m/s builds up a positive integral: a plan of -0.13 comes out as throttle, and
  it rolls on."""
  off, on = (crawl(stop, speed=4.0, brakes_harder=0.3, fades=True, frames=1200, guard=guard) for guard in (False, True))
  low = lambda x: (x[:, 2] < 1.0) & (x[:, 2] > 0.3) & (x[:, 1] < 0)  # noqa: E731
  assert 0.005 < off[low(off), 0].max() < 0.2
  assert on[low(on), 0].max() <= -0.13 + 1e-9 and (on[low(on), 3] <= 1e-9).all()
  rolled = [x[:, 2].sum() * 0.01 for x in (off, on)]
  assert rolled[1] < rolled[0] - 0.3


@pytest.mark.parametrize('seed', range(4))
def test_same_as_evpilot(seed):
  want = long_forks.recorded()[f'crawl/{seed}']
  got = crawl(long_forks.crawl_plan(seed), speed=2.5, brakes_harder=0.2, frames=1200, guard=True)
  np.testing.assert_allclose(got[:, :4], want, atol=1e-12)
  guarded = (got[:, 1] < 0) & (got[:, 2] < 1.0) & (got[:, 2] >= 0.3)
  assert guarded.any() and (got[guarded, 0] <= got[guarded, 1] + 1e-9).all()


def test_only_there():
  """Above 1 m/s, or with a plan to speed up, it does nothing."""
  for plan in (lambda i, v: -0.5 if v > 1.6 else 0.05, lambda i, v: 0.3 if i > 200 else 0.0):
    off, on = (crawl(plan, speed=2.0, brakes_harder=0.2, guard=guard, frames=400) for guard in (False, True))
    assert np.array_equal(off[:, :4], on[:, :4]) and not on[:, 4].any()


def test_log_bit():
  x = crawl(stop, speed=3.0, brakes_harder=0.3, guard=True)
  acted = x[:, 4] > 0
  first = int(np.flatnonzero(acted)[0])
  assert 0.9 < x[first, 2] < 1.0 and not acted[:first].any()  # as soon as it crawls
  assert acted[first:][x[first:, 2] >= 0.3].all() and not acted[-1]  # until it stops


def test_the_setting_reaches_the_controller():
  bench = ControlsBench(settings={'FM_CrawlGuard': False})
  for i in range(900):
    if i == 100:
      bench.controls.params.put_bool('FM_CrawlGuard', True, block=True)
    bench.step(v=5.0)
    assert not bench.controls.LoC.crawl_guard or i >= 100
    assert not bench.logged().fmCrawlGuard
  assert bench.controls.LoC.crawl_guard


def test_what_the_car_port_adds_afterwards():
  """The Rivian's drag compensation comes after the guard: nothing up to 0.8 m/s, 0.015 m/s^2 at 1 m/s, under the smallest plan it
  could turn round by far."""
  added = [float(np.interp(v, CCP.ACCEL_FF_DRAG_BP, CCP.ACCEL_FF_DRAG_V)) for v in (0.0, 0.3, 0.8, 1.0)]
  assert added[:3] == pytest.approx([0, 0, 0], abs=1e-9) and added[3] == pytest.approx(0.015, abs=0.002)
