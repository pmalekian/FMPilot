#!/usr/bin/env python3
"""Golden vectors for the StarPilot Tuned controller and the saved steering values: runs StarPilot's own code.

  python openpilot/sunnypilot/selfdrive/controls/lib/fm_starpilot/tests/tools/gen_sp_controller.py <StarPilot checkout>

The checkout is FM Pilot's StarPilot port at 947265cb7 (branch fm-sp/dual-angle). Its compiled extensions may be built
for the comma, so Params is stubbed and nothing here touches messaging. CarParams come from the car interface with a
made-up fingerprint: no truck data goes into the fixtures. Nothing from this repo is imported except sp_vectors.py.
Writes ../fixtures/sp_controller.vec, sp_values.vec and sp_values_limits.json.
"""
import json
import math
import sys
import types
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SOURCE = Path(sys.argv[1]).resolve()
sys.dont_write_bytecode = True
sys.path[:0] = [str(SOURCE / p) for p in ('', 'opendbc_repo', 'msgq_repo', 'rednose_repo', 'tinygrad_repo', 'panda')] + [str(HERE.parent)]
_params = types.ModuleType('openpilot.common.params')
_params.Params, _params.UnknownKeyName = (lambda *a: None), KeyError
sys.modules['openpilot.common.params'] = _params

from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.rivian.steering_config import apply_steering_settings
from opendbc.car.structs import car
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.starpilot.flm.manual_coordinates import ManualCoordinates, ManualEffects, context
from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES
from openpilot.starpilot.flm.canonical_surface_adapter import DEADBANDS, NAMES, WINDOWS, coordinate_bounds

import sp_vectors as V

AP_STOCK, FM_MAX = 1, 3  # StarPilot's torque tune indexes
STEER_RATIO, STIFFNESS = 15.0, 1.05
# Frankie's nine saved values, from his Dec 29 export (numbers only, the hashes are blanked)
EXPORT = json.loads((HERE.parent / 'fixtures' / 'starpilot_export.json').read_text())
FRANKIE = {n: v for n, v in json.loads(EXPORT['recovery']['manualProfile'])['values'].items() if v}


def car_params(tune):
  fp = gen_empty_fingerprint()
  fp[0][0x321] = 7
  fp[4][0x100] = 8
  CI = interfaces['RIVIAN_R1']
  return apply_steering_settings(CI.get_params('RIVIAN_R1', fp, [], False, False, False), 1, tune).as_reader()


def controller(mode, tune, values=None, turn_assist=False):
  CP = car_params(tune)
  c = LatControlTorque(CP, interfaces['RIVIAN_R1'](CP), V.DT, controller_mode=mode, turn_assist=turn_assist)
  if values:
    c.manual_flm_effects = ManualEffects(profile(CP, mode, values))
  return c, CP


def profile(CP, mode, values):
  """The "accepted findings" path, the one Frankie's nine values use: every non-zero value is in `automatic`. For the
  standard law the same profile is labelled `standard`, or StarPilot refuses to load it."""
  complete = tuple((n, float(values.get(n, 0.0))) for n in ROUTE_NAMES)
  automatic = tuple(n for n, v in complete if v != 0)
  return ManualCoordinates(context(CP, mode, recovered=True), complete, '', automatic)


def drive(mode, tune, x, values=None, turn_assist=False, torque_params=()):
  c, CP = controller(mode, tune, values, turn_assist)
  call = lambda c, active, cs, vm, p, safety, k, limited, delay: c.update(active, cs, vm, p, safety, k, limited, delay)  # noqa: E731
  return V.run(c, call, VehicleModel(CP), car.CarState.new_message, x, steer_ratio=STEER_RATIO, stiffness=STIFFNESS, torque_params=torque_params)


# --- inputs -----------------------------------------------------------------------------------------------------------
def finish(x, rng, lag=8, gain=0.93, noise=0.05):
  """The wheel follows the request late and a little short, with noise: tracking errors of both signs."""
  n = len(x['v_ego'])
  for k in V.FLOATS:
    x.setdefault(k, np.zeros(n))
  for k in V.BOOLS:
    x.setdefault(k, np.zeros(n, bool))
  x['a_ego'] = np.gradient(x['v_ego'], V.DT)
  x['v_ego_raw'] = x['v_ego'] + 0.03 * np.sin(np.arange(n) / 37.0) * np.minimum(x['v_ego'], 1.0)
  vm = VehicleModel(car_params(AP_STOCK))
  vm.update_params(STIFFNESS, STEER_RATIO)
  late = np.concatenate([np.zeros(lag), x['curvature'][:-lag]]) * gain
  wander = np.convolve(rng.normal(0, 1, n + 24), np.ones(25) / 5, 'valid') * noise
  x['angle'] = np.array([math.degrees(vm.get_steer_from_curvature(-k, max(v, 0.1), r)) for k, v, r in zip(late, x['v_ego'], x['roll'], strict=True)]) \
    + x['offset'] + wander
  return {k: np.asarray(x[k], dtype=np.float32 if k in V.FLOATS else bool) for k in V.INPUTS}


def spans(n, *pairs):
  out = np.zeros(n, bool)
  for a, b in pairs:
    out[a:b] = True
  return out


def curvature(lat_accel, v, limit=0.1):
  return np.clip(lat_accel / np.maximum(v, 2.0) ** 2, -limit, limit)


def city():
  """0.5 to 16 m/s and back: turns, a driver press and release in a turn, safety- and curvature-limited stretches."""
  n = 3600
  s, rng = np.arange(n) * V.DT, np.random.default_rng(1)
  v = 0.5 + 7.75 * (1 - np.cos(2 * np.pi * s / 18.0))
  lat = 1.5 * np.sin(s / 1.9) + 0.5 * np.sin(s * 2.3)
  return finish({'v_ego': v, 'curvature': curvature(lat, v), 'roll': 0.02 * np.sin(s / 6.0), 'offset': np.full(n, -0.45), 'delay': np.full(n, 0.298),
                     'active': ~spans(n, (0, 40)), 'pressed': spans(n, (900, 1050), (2300, 2312), (3100, 3300)), 'driver': 2.0 * np.sin(s),
                     'safety_limited': spans(n, (600, 700), (1040, 1100), (2600, 2900)),
                     'curvature_limited': spans(n, (1500, 1600), (2850, 3000))}, rng)


def highway():
  """15 to 35 m/s: gentle curves crossing center, crowned and banked road, live torque values changing on the way."""
  n = 3600
  s, rng = np.arange(n) * V.DT, np.random.default_rng(2)
  v = 25.0 - 10.0 * np.cos(2 * np.pi * s / 36.0)
  lat = 1.1 * np.sin(s / 2.7) * (0.35 + 0.65 * np.sin(s / 11.0) ** 2) + 0.12 * np.sin(s * 3.1)
  return finish({'v_ego': v, 'curvature': curvature(lat, v), 'roll': 0.04 * np.sin(s / 9.0) - 0.015, 'offset': np.full(n, 0.8), 'delay': np.full(n, 0.35),
                     'active': ~spans(n, (0, 10)), 'safety_limited': spans(n, (3000, 3100)), 'curvature_limited': spans(n, (3300, 3350))}, rng, lag=14)


def engage():
  """Inactive to active and back, short and long, while turning; the learned delay sweeps 0.15 to 0.7 s."""
  n = 3000
  s, rng = np.arange(n) * V.DT, np.random.default_rng(3)
  v = 10.0 + 8.0 * np.sin(s / 4.0)
  lat = 1.8 * np.sin(s / 1.4)
  active = ~spans(n, (0, 100), (700, 701), (1200, 1350), (1360, 1365), (2100, 2500), (2700, 2710))
  return finish({'v_ego': v, 'curvature': curvature(lat, v), 'roll': np.full(n, 0.01), 'offset': np.full(n, 0.2), 'delay': 0.425 - 0.275 * np.cos(s / 4.5),
                     'active': active, 'pressed': spans(n, (1330, 1400), (2095, 2200)), 'driver': np.full(n, -1.5)}, rng, lag=20, gain=0.8)


def saturated():
  """Requests past what the wheel follows: the output reaches the limit, headroom's or 1.0, at 2 to 28 m/s."""
  n = 2400
  s, rng = np.arange(n) * V.DT, np.random.default_rng(4)
  v = 2.0 + 26.0 * s / s[-1]
  lat = 4.5 * np.sin(s / 1.3)
  return finish({'v_ego': v, 'curvature': curvature(lat, v, 0.15), 'roll': np.full(n, -0.01), 'offset': np.zeros(n), 'delay': np.full(n, 0.2),
                     'active': np.ones(n, bool)}, rng, lag=30, gain=0.75)


def turns():
  """Turn Assist: signalled crawls into turns with maneuver frames, and a driver winding the wheel past what the model
  asks, still accelerating (driver_limit), left then right."""
  n = 2000
  _s, rng = np.arange(n) * V.DT, np.random.default_rng(5)
  phase = np.arange(n) % 1000
  side = np.where((np.arange(n) // 1000) % 2 == 0, -1.0, 1.0)  # -1 left (curvature positive right)
  v = np.interp(phase, [0, 80, 700, 1000], [0.4, 0.6, 3.6, 4.6])
  past = phase >= 600
  k = side * np.interp(phase, [0, 60, 300, 520, 600, 660, 1000], [0.0, 0.01, 0.09, 0.05, 0.02, 0.025, 0.015])
  x = {'v_ego': v, 'curvature': k, 'roll': np.zeros(n), 'offset': np.full(n, 0.3), 'delay': np.full(n, 0.298), 'active': np.ones(n, bool),
           'left': side < 0, 'right': side > 0, 'maneuver': (phase > 30) & (phase < 560), 'pressed': past & (phase < 900),
           'driver': np.where(past, -side * 2.5, 0.0)}  # steering torque is positive left
  x = finish(x, rng, lag=25, gain=0.7)
  x['a_ego'] = np.full(n, 0.6, np.float32)
  # the driver winds the wheel on into the signalled side
  wound = -side * np.interp(phase, [0, 600, 900, 1000], [0, 150, 330, 320])
  x['angle'] = np.where(past, wound, x['angle']).astype(np.float32)
  return x


def value_profile():
  """Unlimited, through every speed window the values act in: 0.6 to 35 m/s in curves with both signs of jerk, then 3.9 to
  35 m/s nearly straight. Only there is friction off its limit, where the deadbands act."""
  curves, straight = 2200, 1100
  n = curves + straight
  s, rng = np.arange(n) * V.DT, np.random.default_rng(6)
  v = np.interp(s, [0, 2, 5, 9, 13, 18, 22, 22.01, 24, 27, 33], [0.6, 1.6, 4.0, 9.0, 16.0, 25.0, 35.0, 3.9, 4.9, 10.0, 35.0])
  lat = np.where(np.arange(n) < curves, np.interp(v, [0.6, 3.0, 6.0, 35.0], [0.06, 0.5, 1.2, 1.0]) * np.sin(2 * np.pi * s / 1.7), 0.03 * np.sin(s * 2.5))
  return finish({'v_ego': v, 'curvature': np.clip(lat / v ** 2, -0.12, 0.12), 'roll': np.full(n, 0.01), 'offset': np.zeros(n), 'delay': np.full(n, 0.298),
                     'active': ~spans(n, (0, 5), (curves, curves + 5))}, rng, lag=2, gain=0.99, noise=0.02)


SAME: dict[str, str] = {}
SCENARIOS = {f.__name__: f for f in (city, highway, engage, saturated, turns)}
TORQUE_PARAMS = {'highway': [(1000, 2.62, 0.05, 0.081), (2000, 2.95, -0.04, 0.064), (2800, 2.8, 0.0, 0.07)],
                 'engage': [(1250, 2.7, 0.02, 0.09)]}


def pack(store, name, out, keys=V.OUTPUTS):
  """Stored once when an earlier run of the same scenario gave exactly the same output (`same` maps the name to it)."""
  data = np.stack([out[k] for k in keys]).astype(np.float32)
  twin = next((k for k, v in store.items() if k.startswith('out/' + name.split('/')[1]) and np.array_equal(v, data)), None)
  if twin is None:
    store[name] = data
  else:
    SAME[name] = twin


def bounds_cases():
  """Every value alone at each static bound. Where the bound does nothing by itself (a deadband past its physical limit
  drops all five; the curvy windows only move other values), a second case that does act."""
  for name in NAMES:
    for bound in coordinate_bounds(name):
      if bound != 0:
        yield f'{name}@{bound:.6f}', {name: bound}
  small = dict(zip(DEADBANDS, (0.008, 0.02, 0.03, 0.04, 0.06), strict=True))
  for name, value in small.items():
    yield f'{name}@{value:.6f}', {name: value}
  yield 'low_speed_angle_assist_max_torque@0.100000', {'low_speed_angle_assist_max_torque': 0.1}
  for name in WINDOWS:
    helpers = ('curvy_turn_in_trim_left', 'curvy_turn_in_trim_right') if 'trim' in name else (
      'curvy_unwind_floor_relief_left', 'curvy_unwind_floor_relief_right', 'curvy_unwind_extra_reduction_left', 'curvy_unwind_extra_reduction_right')
    base = dict.fromkeys(helpers, 0.1)
    yield f'{name}+helpers@0', dict(base)
    for bound in coordinate_bounds(name):
      yield f'{name}+helpers@{bound:.6f}', {**base, name: bound}


def random_values(rng, scale):
  out = {}
  for name in NAMES:
    if rng.random() < 0.6:
      low, high = coordinate_bounds(name)
      steps = np.arange(math.ceil(low / 0.0025), math.floor(high / 0.0025) + 1) * 0.0025
      out[name] = round(round(float(rng.choice(steps)) * scale / 0.0025) * 0.0025, 4)
  return {k: v for k, v in out.items() if v}


def accepted(mode, values):
  try:
    profile(car_params(AP_STOCK), mode, values).validate()
    return True
  except ValueError:
    return False


def main():
  fixtures = HERE.parent / 'fixtures'
  meta = {'source': 'StarPilot port 947265cb7', 'steer_ratio': STEER_RATIO, 'stiffness': STIFFNESS, 'inputs': list(V.INPUTS), 'outputs': list(V.OUTPUTS),
              'torque_params': TORQUE_PARAMS, 'frankie': FRANKIE}
  CP = car_params(FM_MAX)
  tune = CP.lateralTuning.torque
  meta['car'] = {'wheelbase': CP.wheelbase, 'steer_ratio': CP.steerRatio, 'center_to_front': CP.centerToFront,
                 'tire_front_per_mass': CP.tireStiffnessFront / CP.mass,
                     'tire_rear_per_mass': CP.tireStiffnessRear / CP.mass, 'lat_accel_factor': tune.latAccelFactor, 'lat_accel_offset': tune.latAccelOffset,
                     'friction': tune.friction, 'deadzone_deg': tune.steeringAngleDeadzoneDeg, 'min_steer_speed': CP.minSteerSpeed,
                     'steer_limit_timer': CP.steerLimitTimer}

  store = {}
  for name, make in SCENARIOS.items():
    x = make()
    for k, v in x.items():
      store[f'in/{name}/{k}'] = v if v.dtype != bool else np.packbits(v)
    store[f'n/{name}'] = np.array(len(x['v_ego']))
    live, assist = TORQUE_PARAMS.get(name, ()), name == 'turns'
    for mode in ('starpilot', 'standard'):
      for values_name, values in (('none', None), ('frankie', FRANKIE)):
        for tune_name, index in (('stock', AP_STOCK), ('fm_max', FM_MAX)):
          out = drive(mode, index, x, values, assist, live)
          pack(store, f'out/{name}/{mode}/{values_name}/{tune_name}', out)
        plain = drive(mode, 0, x, values, assist, live)  # any tune without headroom: same torque request
        assert np.array_equal(plain['torque'], drive(mode, AP_STOCK, x, values, assist, live)['torque'])
      if assist:  # the same drive without the Turn Assist object
        pack(store, f'out/{name}/{mode}/none/stock_no_assist', drive(mode, AP_STOCK, x, None, False, live))
      else:  # the object alone, no maneuver, nobody steering into a signal: no difference
        assert np.array_equal(drive(mode, AP_STOCK, x, None, True, live)['torque'], drive(mode, AP_STOCK, x, None, False, live)['torque'])
  store['meta'] = np.array(json.dumps({**meta, 'same': SAME}))
  with open(fixtures / 'sp_controller.vec', 'wb') as f:  # not .npz: .gitattributes would send that to an LFS server we can't write to
    np.savez_compressed(f, **store)

  x = value_profile()
  store = {f'in/{k}': v if v.dtype != bool else np.packbits(v) for k, v in x.items()}
  store['n'] = np.array(len(x['v_ego']))
  report, keep = {}, ('torque', 'f')
  base = {mode: drive(mode, AP_STOCK, x) for mode in ('starpilot', 'standard')}
  for mode in base:
    pack(store, f'base/{mode}', base[mode], keep)
  cases = dict(bounds_cases())
  rng = np.random.default_rng(7)
  while sum(k.startswith('mix') for k in cases) < 6:
    values = random_values(rng, 0.12)
    if accepted('starpilot', values):
      cases[f'mix{sum(k.startswith("mix") for k in cases)}'] = values
  cases['frankie'] = FRANKIE
  names = list(cases)
  for mode in base:
    outs = [drive(mode, AP_STOCK, x, cases[k]) for k in names]
    store[f'out/{mode}'] = np.stack([np.stack([o[k] for k in keep]) for o in outs]).astype(np.float32)
    for k, o in zip(names, outs, strict=True):
      report.setdefault(k, {})[mode] = float(np.abs(o['torque'] - base[mode]['torque']).max())
  store['cases'] = np.array(json.dumps({k: cases[k] for k in names}))
  store['effect'] = np.array(json.dumps(report))  # largest change of the torque request against no values
  store['meta'] = np.array(json.dumps({**meta, 'outputs': list(keep)}))
  with open(fixtures / 'sp_values.vec', 'wb') as f:  # not .npz: .gitattributes would send that to an LFS server we can't write to
    np.savez_compressed(f, **store)

  # which sets StarPilot refuses as a whole (combined limits); sums right on a limit are left out
  rows, rng = [], np.random.default_rng(8)
  while len(rows) < 160:
    values = random_values(rng, float(rng.choice([0.1, 0.2, 0.3, 0.6, 1.0])))
    totals = [sum(abs(values.get(p + '_' + side, 0)) for p in ('ff_gain', 'turn_in_boost', 'unwind_taper', 'curvy_turn_in_trim', 'curvy_unwind_floor_relief',
              'curvy_unwind_extra_reduction', 'crawl_turn_in_ff_boost')) + values.get('center_taper_max', 0) + values.get('highway_center_taper_max', 0)
              for side in ('left', 'right')]
    if min(abs(t - 0.25) for t in totals) > 1e-6:
      ok = accepted('starpilot', values)
      if sum(r['accepted'] == ok for r in rows) < 80:
        rows.append({'values': values, 'accepted': ok})
  (fixtures / 'sp_values_limits.json').write_text(json.dumps(
    {'bounds': {n: list(coordinate_bounds(n)) for n in NAMES}, 'sets': rows}, separators=(',', ':')) + '\n')

  # Not testable alone, by StarPilot's own rules: a deadband at its static bound is past its physical limit at every speed
  # here, and a curvy window only moves values that are zero. Their "+helpers" / smaller cases do act.
  idle = {k for k, v in report.items() if min(v.values()) == 0}
  expected = {f'{n}@{coordinate_bounds(n)[1]:.6f}' for n in DEADBANDS} | {f'{n}@{b:.6f}' for n in WINDOWS for b in coordinate_bounds(n)}
  assert idle == expected, idle ^ expected
  for k, v in report.items():
    print(f'{k:60s} starpilot {v["starpilot"]:.5f}  standard {v["standard"]:.5f}{"   <-- NO EFFECT" if min(v.values()) == 0 else ""}')
  for f in sorted(fixtures.iterdir()):
    print(f.name, f.stat().st_size // 1024, 'KB')


if __name__ == '__main__':
  main()
