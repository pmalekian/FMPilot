#!/usr/bin/env python3
"""Golden vectors for StarPilot's low-speed curvature: the max(2.5, v)^2 action floor and the creep turn correction.

  python openpilot/sunnypilot/modeld_v2/tests/tools/gen_sp_low_speed_curvature.py <StarPilot export of 546ad3b68>

The two functions are taken out of its selfdrive/modeld/modeld.py by name (importing that file needs a comma), the lines
around them (when the correction may act, what is remembered) are repeated in `drive` below. 20 Hz crawl turns, made up.
Writes ../fixtures/sp_low_speed_curvature.vec: `<script>/in/<name>` per frame, `<script>/out` = OUTPUTS per frame.

What each output is, for the port:
  floored     ModelDataV2.action.desiredCurvature after the floor, before the correction; the only one that feeds back
              into the next frame's prev_action
  correction  what is added to the published modelV2.action.desiredCurvature
  state       the correction's memory (without the speed fade), 0 whenever it may not act
  published   floored + correction
"""
import ast
import math
import sys
import types
from pathlib import Path

import numpy as np

HERE, SOURCE = Path(__file__).resolve().parent, Path(sys.argv[1]).resolve()
sys.dont_write_bytecode = True
sys.path[:0] = [str(SOURCE / p) for p in ('', 'opendbc_repo', 'msgq_repo', 'rednose_repo', 'tinygrad_repo', 'panda')]
sys.modules['openpilot.common.params'] = types.SimpleNamespace(Params=lambda *a: None, UnknownKeyName=KeyError)

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.drive_helpers import should_stop, smooth_value
from openpilot.selfdrive.modeld.constants import LAT_SMOOTH_SECONDS
from openpilot.starpilot.lateral.model_turn_assist import _plan_circle_curvature

N, DT = 33, 0.05
INPUTS = ('v', 'a_ego', 'action', 'stop', 'lat', 'pressed', 'brake', 'standstill', 'left', 'right', 'invalid', 'reverse', 'plan_x', 'plan_y')
OUTPUTS = ('floored', 'correction', 'state', 'published')


def functions():
  wanted, tree = ('get_action_from_model', 'creep_turn_correction'), ast.parse((SOURCE / 'openpilot/selfdrive/modeld/modeld.py').read_text())
  space = {'math': math, 'np': np, 'log': log, 'smooth_value': smooth_value, 'should_stop': should_stop, 'LAT_SMOOTH_SECONDS': LAT_SMOOTH_SECONDS,
               '_plan_circle_curvature': _plan_circle_curvature}
  keep = [n for n in tree.body if (isinstance(n, ast.FunctionDef) and n.name in wanted) or
          (isinstance(n, ast.Assign) and getattr(n.targets[0], 'id', '') in ('LONG_SMOOTH_SECONDS', 'MIN_LAT_CONTROL_SPEED') and
           isinstance(n.value, ast.Constant))]
  exec(compile(ast.Module(keep, []), 'modeld.py', 'exec'), space)
  return space['get_action_from_model'], space['creep_turn_correction'], space['MIN_LAT_CONTROL_SPEED']


def drive(x):
  get_action, correct, slowest = functions()
  previous, state, departure, rows = log.ModelDataV2.Action(), 0.0, False, []
  for i in range(len(x['v'])):
    v = float(x['v'][i])
    action = get_action({'action': np.array([[x['action'][i], 0.0]], dtype=np.float32)}, previous, 0.3, 0.3, v)
    before, previous = previous.desiredCurvature, action
    model = log.ModelDataV2.new_message()
    model.action, model.position.x, model.position.y = action, x['plan_x'][i].tolist(), x['plan_y'][i].tolist()
    model.action.shouldStop = bool(x['stop'][i])
    floored, correction = model.action.desiredCurvature, 0.0
    allowed = (x['lat'][i] and not (x['invalid'][i] or x['standstill'][i] or x['pressed'][i] or x['brake'][i] or x['reverse'][i]))
    if slowest < v < 2.5 and allowed:
      departure |= v <= 1.0
      accel, left, right = float(x['a_ego'][i]), bool(x['left'][i]), bool(x['right'][i])
      departing = departure and accel > 0.5 and math.isfinite(accel) and not (left and right) and (int(right) - int(left)) * floored >= 0.0
      correction, state = correct(model, v, state, departure_from=before if departing else None)
    else:
      state, departure = 0.0, False
    model.action.desiredCurvature += correction
    rows.append((floored, correction, state, model.action.desiredCurvature))
  return np.array(rows, dtype=np.float64)


# --- scripts: time in seconds, curvature positive right -----------------------------------------------------------------
def at(t, *points):
  return np.interp(t, [p[0] for p in points], [p[1] for p in points])


def between(t, *spans):
  return np.any([(t >= a) & (t < b) for a, b in spans], axis=0) if spans else np.zeros(len(t), bool)


def build(seconds, v, action, bend, length=None, **flags):
  """bend: curvature of the model's path. length: how far the path reaches (its default grows with speed). action: the
  model's raw lateral acceleration, which the floor turns into curvature."""
  t = np.arange(round(seconds / DT)) * DT
  x = {k: between(t, *flags.get(k, ())) for k in INPUTS if k not in ('v', 'a_ego', 'action', 'plan_x', 'plan_y')}
  x['lat'] = ~between(t, *flags.get('lat', ()))  # spans where lateral is off
  x['v'] = at(t, *v)
  x['a_ego'] = np.gradient(x['v'], DT) if 'a_ego' not in flags else at(t, *flags['a_ego'])
  x['action'], k = at(t, *action), at(t, *bend)
  reach = np.maximum(x['v'] * 6.0, 2.5) if length is None else at(t, *length)
  s = reach[:, None] * np.linspace(0, 1, N) ** 2
  turn = np.where(np.abs(k) < 1e-6, 1e-6, k)[:, None]
  heading = np.clip(s * turn, -1.5, 1.5)
  x['plan_x'], x['plan_y'] = np.sin(heading) / turn, (1 - np.cos(heading)) / turn
  return {k: v if v.dtype == bool else v.astype(np.float32) for k, v in x.items()}


def scripts():
  pull_away = ((0, 0), (1, 0), (3, 1.8), (5, 3.2), (6, 4))
  yield 'from_a_stop_left', build(6, pull_away, ((0, -.02), (2, -.05), (4, -.35), (6, -.6)), ((0, -.03), (2, -.08), (6, -.11)), left=[(0, 6)])
  yield 'from_a_stop_right', build(6, pull_away, ((0, .02), (2, .05), (4, .35), (6, .6)), ((0, .03), (2, .08), (6, .11)), right=[(0, 6)])
  yield 'hard_pull_away', build(5, ((0, .2), (1, .6), (3, 2.4), (5, 4)), ((0, -.02), (5, -.05)), ((0, -.05), (5, -.1)), left=[(0, 5)])
  yield 'hard_pull_away_signal_other_way', build(5, ((0, .2), (1, .6), (3, 2.4), (5, 4)), ((0, -.02), (5, -.05)), ((0, -.05), (5, -.1)), right=[(0, 5)])
  yield 'hard_pull_away_hazards', build(5, ((0, .2), (1, .6), (3, 2.4), (5, 4)), ((0, .02), (5, .05)), ((0, .05), (5, .1)), left=[(0, 5)], right=[(0, 5)])
  yield 'steady_crawl', build(10, ((0, .4), (3, 1), (6, 1.7), (10, 2.3)), ((0, .1), (3, .3), (6, .1), (10, .3)), ((0, .06), (10, .1)))
  yield 'into_the_turn_from_speed', build(8, ((0, 6), (4, 2.6), (6, 1.5), (8, 1.4)), ((0, 0), (3, -.3), (8, -.4)), ((0, 0), (3, -.06), (8, -.1)))
  yield 'straight_plan', build(6, ((0, .8), (6, 2.2)), ((0, .05), (3, -.05), (6, .05)), ((0, 0), (6, 0)))
  yield 'turn_ends_in_straight_plan', build(6, ((0, 1.2), (6, 1.8)), ((0, .3), (3, .3), (3.1, .05), (6, .03)), ((0, .09), (3, .09), (3.1, 0), (6, 0)))
  yield 'plan_bends_the_other_way', build(6, ((0, 1.2), (6, 1.8)), ((0, .2), (6, .2)), ((0, .08), (2, .08), (3, -.08), (6, -.08)))
  yield 'request_flips_side', build(6, ((0, 1), (6, 2)), ((0, .3), (2, .3), (3, -.3), (6, -.3)), ((0, .09), (2, .09), (3, -.09), (6, -.09)))
  yield 'weak_plan', build(8, ((0, 1), (8, 1.5)), ((0, .05), (8, .05)), ((0, 0), (8, .05)))
  yield 'short_plan', build(6, ((0, 1), (6, 1.2)), ((0, .2), (6, .2)), ((0, .09), (6, .09)), length=((0, 3), (3, .6), (6, 3)))
  yield 'hands_brake_lateral', build(12, ((0, 1.2), (12, 1.6)), ((0, .25), (12, .25)), ((0, .09), (12, .09)),
                                     pressed=[(2, 2.5)], brake=[(4, 4.5)], lat=[(6, 6.5)],
                                     invalid=[(8, 8.1)], reverse=[(9, 9.5)], standstill=[(10.5, 10.6)])
  yield 'stopping', build(6, ((0, 2.4), (4, .2), (6, 0)), ((0, .25), (6, .1)), ((0, .08), (6, .05)), stop=[(2, 6)])
  yield 'speed_edges', build(8, ((0, .25), (1, .35), (2, .6), (4, 2.1), (5, 2.45), (6, 2.55), (7, 2.4), (8, 2.6)), ((0, .3), (8, .3)), ((0, .1), (8, .1)))
  yield 'no_request', build(3, ((0, 1), (3, 2)), ((0, 0), (3, 0)), ((0, .09), (3, .09)))


def main():
  store = {'outputs': np.array(OUTPUTS)}
  for name, x in scripts():
    out = drive(x)
    for k, v in x.items():
      store[f'{name}/in/{k}'] = v
    store[f'{name}/out'] = out
    ap = x['action'] / np.maximum(1.0, x['v']) ** 2
    acting = np.count_nonzero(out[:, 1])
    print(f"{name:34s} correction up to {np.abs(out[:, 1]).max():.4f} on {acting:3d} of {len(out)} frames, request up to {np.abs(out[:, 3]).max():.3f}, "
          + f"with AP's floor {np.abs(ap).max():.3f}")
  path = HERE.parent / 'fixtures' / 'sp_low_speed_curvature.vec'
  with open(path, 'wb') as f:  # not .npz: .gitattributes would send that to an LFS server we can't write to
    np.savez_compressed(f, **store)
  print(path.stat().st_size // 1024, 'KB')


if __name__ == '__main__':
  main()
