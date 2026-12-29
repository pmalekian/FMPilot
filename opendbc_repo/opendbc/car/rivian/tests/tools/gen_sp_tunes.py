#!/usr/bin/env python3
"""FM Max as the StarPilot port defines it (TorqueTune in values.py, limits in rivian.h), as numbers over speed.

  python opendbc_repo/opendbc/car/rivian/tests/tools/gen_sp_tunes.py <StarPilot checkout at 947265cb7>

Writes ../data/sp_fm_max_tune.json.
"""
import json
import re
import sys
from pathlib import Path

HERE, SOURCE = Path(__file__).resolve().parent, Path(sys.argv[1]).resolve()
sys.dont_write_bytecode = True
sys.path[:0] = [str(SOURCE), str(SOURCE / 'opendbc_repo')]

from opendbc.car.rivian.values import TORQUE_TUNES


def panda(name):
  source = (SOURCE / 'opendbc_repo/opendbc/safety/modes/rivian.h').read_text()
  block = re.search(r'TorqueSteeringLimits ' + name + r' = \{(.*?)\n  \};', source, re.S).group(1)
  field = lambda key: re.search(r'\.' + key + r' = ([^,]+),', block).group(1)  # noqa: E731
  x, y = re.search(r'\.max_torque_lookup = \{\s*\{([^}]*)\},\s*\{([^}]*)\}', block).groups()
  fast, slow = re.fullmatch(r'rivian_fast_ramp \? (\d+) : (\d+)', field('max_rate_up')).groups()
  return dict(max_torque=int(field('max_torque')), lookup=[[float(v) for v in s.split(',')] for s in (x, y)], up_fast=int(fast), up=int(slow),
              down=int(field('max_rate_down')), rt_delta=int(field('max_rt_delta')), driver_multiplier=int(field('driver_torque_multiplier')),
              driver_allowance=int(field('driver_torque_allowance')),
              fast_ramp_below=float(re.search(r'RIVIAN_FAST_RAMP_MAX_SPEED\s+([\d.]+)', source).group(1)))


tune = next(t for t in TORQUE_TUNES if t.name == 'FM Max')
speeds = [round(i * 0.25, 2) for i in range(161)]
out = dict(source='StarPilot port 947265cb7', speed=speeds, scale=[tune.steer_scale(v) for v in speeds], cap=[tune.steer_cap(v) for v in speeds],
           headroom=[tune.headroom(v) for v in speeds], up=[tune.limits(v).STEER_DELTA_UP for v in speeds], down=tune.delta_down, filtered=tune.filtered,
           high_angle_cap=tune.high_angle_cap, panda=panda('RIVIAN_FM_MAX_STEERING_LIMITS'))
(HERE.parent / 'data' / 'sp_fm_max_tune.json').write_text(json.dumps(out, separators=(',', ':')) + '\n')
print(json.dumps({k: v for k, v in out.items() if not isinstance(v, list)}))
