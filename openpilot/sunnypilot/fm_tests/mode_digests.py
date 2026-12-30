"""What every hand-over mode puts on the bus with Angle-Torque Overlap off, as one SHA-256 per drive. Recorded once at the commit
before the overlap was written:

  python openpilot/sunnypilot/fm_tests/mode_digests.py openpilot/sunnypilot/fm_tests/fixtures/modes_4ce8894660.json

An intended change to a mode needs a new recording, from a commit whose own tests pass.
"""
import hashlib
import json
import os
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np

from openpilot.sunnypilot.fm_tests import drives, truck

TUNES = {'stock': 0, 'fm_max_v2': 5}
RANDOM = tuple(f'random_{seed}' for seed in range(4))
CASES = tuple(f'{mode}/{tune}/{name}' for mode in (0, 1, 2) for tune in TUNES for name in (*drives.DRIVES, *RANDOM))


def random_drive(t, seed):
  """Grabs, pushes, resting hands, signals, dropouts and speeds at random."""
  rng = np.random.default_rng(seed)
  speed, bend, driver, hands, left, right = 8.0, 0.0, 0.0, 0, False, False
  for i in range(2500):
    if i % 40 == 0:
      driver = float(rng.choice((0.0, 0.0, 0.0, rng.uniform(-6, 6), rng.uniform(-2, 2))))
      hands = int(rng.choice((0, 0, 100, 60))) if driver else 0
    if i % 150 == 0:
      speed, bend = float(rng.choice((3, 6, 10, 16, 25))), float(rng.uniform(-1.2, 1.2))
      left, right = bool(rng.random() < 0.2), bool(rng.random() < 0.2)
    v = t.speed + float(np.clip(speed - t.speed, -0.03, 0.025))
    t.step(speed=v, curvature=bend / max(v, 3.0) ** 2, driver=driver, hands=hands, left=left, right=right, epas_dead=rng.random() < 0.0005,
           lat=not 1200 <= i < 1240, level=2 if 1800 <= i < 1806 else 1)
    yield i


def digest(case, **settings):
  mode, tune, name = case.split('/')
  options, extra, *_ = drives.DRIVES.get(name, ({'speed': 8.0}, {}))
  folder, kept = tempfile.mkdtemp(prefix='fm-digest-', dir='/dev/shm' if os.path.isdir('/dev/shm') else None), os.environ.get('PARAMS_ROOT')
  os.environ['PARAMS_ROOT'] = folder + '/params'  # one store per drive: the car port writes to it
  try:
    t = truck.Truck(truck.DUAL, {**extra, 'FM_HandoverMode': int(mode), 'RivianSteerTune': TUNES[tune], **settings}, panda=False, strict_rack=True, **options)
    sha = hashlib.sha256()
    for _ in drives.drive(t, name) if name in drives.DRIVES else random_drive(t, int(name[-1])):
      for a, d, b in t.sends:
        sha.update(b'%d %d ' % (a, b) + bytes(d))
      sha.update(np.float32([t.out.torque, t.out.torqueOutputCan, t.out.steeringAngleDeg]).tobytes())
    return sha.hexdigest()
  finally:
    os.environ.pop('PARAMS_ROOT') if kept is None else os.environ.__setitem__('PARAMS_ROOT', kept)
    shutil.rmtree(folder, ignore_errors=True)


if __name__ == '__main__':
  Path(sys.argv[1]).write_text(json.dumps({case: digest(case) for case in CASES}, indent=0) + '\n')
