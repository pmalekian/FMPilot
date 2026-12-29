"""This tree's side of the parity tests: a generated Rivian (no truck data), controllers, and the stored vectors."""
import functools
import json
from pathlib import Path

import numpy as np

from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.rivian.values import CAR
from opendbc.car.structs import car
from opendbc.car.vehicle_model import VehicleModel
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.tests import sp_vectors as V

FIXTURES = Path(__file__).parent / 'fixtures'
CI = interfaces[CAR.RIVIAN_R1]


def car_params(dual_intercept=True, xnor=False, alpha_long=False, change=None):
  """(CarParams reader, CarParamsSP). change(CP) edits the builder first."""
  fp = gen_empty_fingerprint()
  fp[0][0x321] = 7  # SCCM_WheelTouch: Gen 1
  if dual_intercept:
    fp[4][0x100] = 8
  if xnor:
    fp[1][0x1310] = 8
  args = CAR.RIVIAN_R1, fp, [], alpha_long, False, False
  CP = CI.get_params(*args)
  CP_SP = CI.get_params_sp(CP, *args)
  if change is not None:
    change(CP)
  return CP.as_reader(), CP_SP


def interface(CP, CP_SP):
  return CI(CP, CP_SP)


@functools.cache
def load(name):
  with np.load(FIXTURES / name) as f:
    return {k: f[k] for k in f.files}


def meta(data):
  return json.loads(str(data['meta']))


def inputs(data, prefix, n):
  return {k: np.unpackbits(data[prefix + k])[:n].astype(bool) if k in V.BOOLS else data[prefix + k] for k in V.INPUTS}


def scenario(name):
  data = load('sp_controller.vec')
  return inputs(data, f'in/{name}/', int(data[f'n/{name}']))


def expected(name, mode, values, tune):
  data = load('sp_controller.vec')
  key = f'out/{name}/{mode}/{values}/{tune}'
  return dict(zip(V.OUTPUTS, data[meta(data)['same'].get(key, key)], strict=True))


def update(controller, active, cs, vm, params, safety_limited, curvature, curvature_limited, delay):
  """AP's argument list; StarPilot's has no calibrated_pose."""
  return controller.update(active, cs, vm, params, safety_limited, curvature, None, curvature_limited, delay)


def drive(controller, CP, x, torque_params=(), call=update):
  m = meta(load('sp_controller.vec'))
  return V.run(controller, call, VehicleModel(CP), car.CarState.new_message, x, steer_ratio=m['steer_ratio'], stiffness=m['stiffness'],
               torque_params=torque_params)


def assert_same(got, want, what='', tol=1e-6, keys=V.OUTPUTS):
  for k in keys:
    diff = np.abs(got[k] - want[k])
    # stored as float32: allow for that rounding on values far from 1 (P at a crawl)
    limit = tol + 1.2e-7 * np.abs(want[k])
    bad = np.flatnonzero(~(diff <= limit))
    assert bad.size == 0, f'{what} {k}: {bad.size} frames differ, first {bad[0]}: {got[k][bad[0]]:.8f} != {want[k][bad[0]]:.8f}, max {np.nanmax(diff):.2e}'


def params_getter(values, **others):
  """values: name -> internal fraction. Answers like Params.get with the default filled in: percent, zero when not given."""
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot import value_table
  stored = {value_table.BY_NAME[n].param_key: v * 100.0 for n, v in values.items()}
  stored = {**dict.fromkeys(value_table.PARAM_KEYS, 0.0), 'FM_SteerValuesApply': True, **stored, **others}
  return lambda key, *a, **k: stored[key]
