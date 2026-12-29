#!/usr/bin/env python3
"""Golden vectors for Blendful with a lowered minimum speed, from the StarPilot port's own Blendful.

  python openpilot/sunnypilot/modeld_v2/tests/tools/gen_sp_blendful.py <StarPilot checkout at 947265cb7>

One 40 s drive at 0 to 9 m/s (and a stretch at 15) with random lane lines. Writes ../fixtures/sp_blendful.vec.
"""
import sys
import types
from pathlib import Path

import numpy as np

HERE, SOURCE = Path(__file__).resolve().parent, Path(sys.argv[1]).resolve()
sys.dont_write_bytecode = True
sys.path[:0] = [str(SOURCE / p) for p in ('', 'opendbc_repo', 'msgq_repo', 'rednose_repo', 'tinygrad_repo', 'panda')]
sys.modules['openpilot.common.params'] = types.SimpleNamespace(Params=lambda *a: None, UnknownKeyName=KeyError)

from openpilot.starpilot.lateral.blendful import X_IDXS, Blendful, LaneView


def main():
  n, rng = 800, np.random.default_rng(11)
  t = np.arange(n) / 20
  hold = lambda low, high, every: np.repeat(rng.uniform(low, high, n // every + 1), every)[:n]  # noqa: E731
  x = {'v': np.interp(t, [0, 4, 6, 14, 16, 24, 26, 30, 33, 40], [0.0, 1.2, 0.4, 5.6, 4.4, 9.0, 15.0, 15.0, 2.0, 0.0]) + 0.05 * np.sin(t * 9),
           'k': 0.02 * np.sin(t / 3) * (t > 8), 'center': hold(-0.6, 0.6, 60), 'plan': hold(-0.3, 0.3, 90), 'width': hold(3.0, 4.2, 100),
           'left': np.where(hold(0, 1, 50) < 0.25, 0.05, 0.9), 'right': np.where(hold(0, 1, 70) < 0.2, 0.1, 0.85), 'std': hold(0.05, 0.35, 40),
           'active': ~((t > 17) & (t < 18.5))}
  x['v'] = np.maximum(x['v'], 0)
  store = {k: v if v.dtype == bool else v.astype(np.float64) for k, v in x.items()}
  for min_speed in (5.0, 2.7, 0.6, 0.3):
    bf, out = Blendful(min_speed=min_speed), []
    for i in range(n):
      road = x['k'][i] * X_IDXS ** 2 / 2
      half = x['width'][i] / 2
      view = LaneView(np.array([road + x['center'][i] - half, road + x['center'][i] + half]), np.full((2, len(X_IDXS)), x['std'][i]),
                      np.array([x['left'][i], x['right'][i]]), X_IDXS.copy(), road + x['plan'][i] * np.clip(X_IDXS / 10, 0, 1))
      out.append((bf.update(view, float(x['v'][i]), bool(x['active'][i]), float(x['k'][i])), bf.trust))
    store[f'out/{min_speed}'] = np.array(out)
  with open(HERE.parent / 'fixtures' / 'sp_blendful.vec', 'wb') as f:  # not .npz: .gitattributes would send that to an LFS server we can't write to
    np.savez_compressed(f, **store)
  print({k: float(np.abs(v[:, 0]).max()) for k, v in store.items() if k.startswith('out')})


if __name__ == '__main__':
  main()
