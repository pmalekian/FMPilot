"""latency.py: the first-order lag, the FOPDT fit on synthetic plants (it must give back the dead time, time constant,
gain and bias it was built with, through masks with gaps), the held mask and the vehicle-model wheel angle."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import latency as lt


def test_first_order_step():
  u = np.zeros(400)
  u[100:] = 1.0
  tau = 0.2
  y = lt.first_order(u, tau)
  assert y[99] == pytest.approx(0.0, abs=1e-9)
  # exact discrete step: y[n0 + k] = 1 - a^(k + 1); at k + 1 = tau / dt it is 1 - 1/e
  assert y[100 + int(tau / lt.DT) - 1] == pytest.approx(1 - math.exp(-1), abs=2e-5)  # impulse response cut at 12 tau
  assert y[-1] == pytest.approx(1.0, abs=1e-6)
  assert np.array_equal(lt.first_order(u, 0.0), u)


def test_first_order_starts_at_rest():
  u = np.full(300, 2.5)
  assert np.allclose(lt.first_order(u, 0.3), 2.5)


def _plant(u, dead, tau, gain, bias, noise, rng):
  d = int(round(dead / lt.DT))
  f = lt.first_order(u, tau)
  y = gain * np.concatenate((np.full(d, f[0]), f[:len(f) - d])) + bias
  return y + noise * rng.standard_normal(len(y))


def _input(n, rng):
  # smooth random steering-like input (band-limited noise plus steps)
  u = lt.first_order(rng.standard_normal(n), 0.4) * 0.05
  u += np.repeat(rng.choice([-0.02, 0.0, 0.03], n // 500 + 1), 500)[:n]
  return u


@pytest.mark.parametrize("dead,tau,gain,bias", [
  (0.17, 0.12, 0.9, 0.001),
  (0.30, 0.25, 1.05, -0.002),
  (0.05, 0.0, 1.0, 0.0),
  (0.0, 0.40, 0.8, 0.0),
])
def test_fopdt_recovers_parameters(dead, tau, gain, bias):
  rng = np.random.default_rng(7)
  n = 30000
  u = _input(n, rng)
  y = _plant(u, dead, tau, gain, bias, 2e-4, rng)
  mask = np.ones(n, dtype=bool)
  for s in rng.integers(0, n - 300, 25):  # gaps
    mask[s:s + 300] = False
  r = lt.fit_fopdt(u, y, mask)
  assert r['dead'] == pytest.approx(dead, abs=0.011)
  assert r['tau'] == pytest.approx(tau, abs=0.015)
  assert r['eff'] == pytest.approx(dead + tau, abs=0.012)
  assert r['gain'] == pytest.approx(gain, rel=0.02)
  assert r['bias'] == pytest.approx(bias, abs=5e-4)
  assert r['r2'] > 0.98
  assert r['seconds'] == pytest.approx(mask[int(lt.DEAD_GRID.max()):].sum() * lt.DT, abs=0.6)


def test_fopdt_too_few_samples():
  u = np.zeros(1000)
  mask = np.zeros(1000, dtype=bool)
  mask[700:720] = True
  assert lt.fit_fopdt(u, u, mask) is None


def test_held_for():
  m = np.array([0, 1, 1, 1, 0, 1, 1, 1, 1, 1], dtype=bool)
  assert lt.held_for(m, 3).tolist() == [False, False, False, True, False, False, False, True, True, True]
  assert lt.held_for(m, 1).tolist() == m.tolist()


def test_wheel_from_curvature_signs():
  # curvature + right, wheel + left
  assert lt.wheel_from_curvature(0.0) == 0.0
  w = lt.wheel_from_curvature(0.1)
  assert w < 0
  assert w == pytest.approx(-15.2 * math.degrees(math.atan(0.308)), rel=1e-9)
  assert lt.wheel_from_curvature(-0.1) == pytest.approx(-w)


def test_bands_and_zoh():
  assert [lt.band_name(lo, hi) for lo, hi in lt.BANDS] == ["0-3", "3-6", "6-10", "10-16", "16-25", "25+"]
  ts = np.array([0.0, 0.05, 0.10])
  xs = np.array([1.0, 2.0, 3.0])
  got = lt.zoh(ts, xs, np.array([-0.01, 0.0, 0.049, 0.05, 0.2]))
  assert np.isnan(got[0])
  assert got[1:].tolist() == [1.0, 1.0, 2.0, 3.0]


def test_concat_routes_gap_is_invalid():
  a = {"valid": np.ones(5, dtype=bool), "x": np.arange(5.0)}
  b = {"valid": np.ones(3, dtype=bool), "x": np.arange(3.0)}
  c = lt.concat_routes([a, b], pad_s=0.02)
  assert c["valid"].tolist() == [True] * 5 + [False] * 2 + [True] * 3 + [False] * 2
  assert c["x"][5:7].tolist() == [4.0, 4.0]


def test_fopdt_trim_ignores_rate_limited_bursts():
  # a plant with 0.03 s dead time, 0.04 s tau, plus 1 % of samples where a rate limit holds the output far off
  rng = np.random.default_rng(11)
  n = 30000
  u = _input(n, rng) * 300
  y = _plant(u, 0.03, 0.04, 1.0, 0.0, 0.05, rng)
  for s in rng.integers(1000, n - 100, 6):
    y[s:s + 50] += np.linspace(60, 0, 50)   # the output lags a big step for 0.5 s
  mask = np.ones(n, dtype=bool)
  plain = lt.fit_fopdt(u, y, mask)
  robust = lt.fit_fopdt(u, y, mask, trim=0.02)
  assert robust['eff'] == pytest.approx(0.07, abs=0.015)
  assert robust['trimmed'] == pytest.approx(0.02, abs=0.005)
  assert plain['trimmed'] == 0.0
  assert abs(robust['eff'] - 0.07) <= abs(plain['eff'] - 0.07) + 1e-9


def test_context_margin():
  n = 1000
  S = {"blink": np.zeros(n), "kc": np.zeros(n)}
  S["kc"][500:510] = 0.05
  c = lt.context_masks(S)
  assert c["turns"][500 - int(lt.TURN_MARGIN / lt.DT)] and c["turns"][509 + int(lt.TURN_MARGIN / lt.DT)]
  assert not c["turns"][100] and c["straight"][100]
  assert (c["turns"] ^ c["straight"]).all()


def test_l1_delay_pure():
  rng = np.random.default_rng(5)
  u = _input(20000, rng)
  y = _plant(u, 0.12, 0.0, 1.0, 0.0, 1e-4, rng)
  assert lt.l1_delay(u, y, np.ones(len(u), dtype=bool)) == pytest.approx(0.12, abs=1e-9)
