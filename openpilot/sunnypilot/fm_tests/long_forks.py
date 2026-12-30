"""Set Speed Assist and the crawl guard as EVPilot dev 69daa3ad12 has them, on inputs from a seed. Only EVPilot's outputs are stored;
its two files come straight from git:

  python openpilot/sunnypilot/fm_tests/long_forks.py <repo with the commit>
"""
import subprocess
import sys
import types
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np

EVP = '69daa3ad12'
FIXTURE = Path(__file__).parent / 'fixtures/long_forks.vec'
FRAMES, SEEDS = 3000, (0, 2)


def assist_inputs(seed):
  """Per frame: sm, the model's request, the cruise ramp, the curve slowdown, comma's boost. The model never asks for less than the
  truck does on the frame speed control engages: there this tree's engage grace has its own floor."""
  rng, engaged = np.random.default_rng(seed), False
  x = {}
  for i in range(FRAMES):
    if i % 25 == 0:
      x = {'v': float(rng.choice((1.5, rng.uniform(0, 35)))), 'a_ego': float(rng.uniform(-1.5, 1)), 'cruise': float(rng.uniform(-0.5, 2)),
           'a': float(rng.choice((rng.uniform(-0.6, 0.6), rng.uniform(-2, 1.5)))), 'lat': float(rng.choice((0.0, rng.uniform(0, 1.5)))),
           'stop': bool(rng.random() < 0.05), 'curve': float(rng.choice((0.0, 0.0, 0.0, -0.2))), 'boosted': float(rng.choice((0.0, 0.15, 0.4))),
           'personality': int(rng.integers(3))}
    enabled = (i // 60) % 5 != 0
    model = x['a'] + 0.1 * np.sin(i / 9)
    if enabled and not engaged:
      model = max(model, x['a_ego'])
    engaged = enabled
    sm = {'carState': NS(vEgo=x['v'], aEgo=x['a_ego']), 'selfdriveState': NS(enabled=enabled, personality=NS(raw=x['personality'])),
          'modelV2': NS(action=NS(shouldStop=x['stop'], desiredCurvature=x['lat'] / max(x['v'], 0.1) ** 2)), 'radarState': NS(leadOne=NS(present=False))}
    yield sm, float(model), x['cruise'], x['curve'], x['boosted']


def crawl_plan(seed):
  rng = np.random.default_rng(seed)
  steps = rng.uniform(-1.2, 0.3, 40)
  return lambda i, v: float(steps[(i // 50) % 40]) if v > 1.3 else float(-0.05 - 0.2 * abs(np.sin(i / 60 + seed)) + 0.12 * (seed % 2) * (i % 400 > 330))


def load(repo, path, name, patches=None):
  source = subprocess.run(['git', '-c', 'gc.auto=0', '-c', 'maintenance.auto=false', '-C', repo, 'show', f'{EVP}:{path}'], capture_output=True, text=True,
                          check=True).stdout
  m = types.ModuleType(name)
  sys.modules[name] = m
  exec(compile(source, name, 'exec'), m.__dict__)
  for k, v in (patches or {}).items():
    setattr(m, k, v)
  return m


def record(repo):
  from openpilot.selfdrive.controls.lib import longcontrol
  from openpilot.sunnypilot.fm_tests import planner_bench
  lib, out = 'openpilot/sunnypilot/selfdrive/controls/lib', {}
  assist = load(repo, f'{lib}/set_speed_assist.py', 'evp_set_speed_assist', {'Params': lambda: NS(get_bool=lambda _: True)})
  for seed in SEEDS:
    a = assist.SetSpeedAssist()
    out[f'assist/{seed}'] = np.array([a.update(*x) for x in assist_inputs(seed)])
  theirs, ours = load(repo, 'openpilot/selfdrive/controls/lib/longcontrol.py', 'evp_longcontrol'), longcontrol.LongControl
  longcontrol.LongControl = theirs.LongControl  # planner_bench.crawl takes it from there
  try:
    for seed in range(4):
      out[f'crawl/{seed}'] = planner_bench.crawl(crawl_plan(seed), speed=2.5, brakes_harder=0.2, frames=1200)[:, :4]
  finally:
    longcontrol.LongControl = ours
  with open(FIXTURE, 'wb') as f:
    np.savez_compressed(f, **out)
  print(FIXTURE.stat().st_size)


def recorded():
  with open(FIXTURE, 'rb') as f:
    return dict(np.load(f))


if __name__ == '__main__':
  record(sys.argv[1])
