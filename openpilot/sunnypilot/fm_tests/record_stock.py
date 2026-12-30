#!/usr/bin/env python3
"""What stock AdventurePilot does, frame by frame: CarParams, the frames on the bus, both stock torque controllers,
Blendful, DesireHelper and controlsd's curvature path, with every setting at its default.

  PARAMS_ROOT=<empty dir> PYTHONPATH=<a tree> python .../fm_tests/record_stock.py <out file>

PYTHONPATH decides which tree is recorded; the scripts come from this folder. The clean base is recorded once into
fixtures/stock_7176ee58a.vec; test_stock_equivalence.py records this tree and compares. Two
processes, two stores: nothing saved on this computer and nothing of the other tree gets in (PLAN 6.1).
"""
import hashlib
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[0] = str(HERE)  # truck and drives as plain modules, whichever tree is under test

import controls_bench
import drives
import mismatch_bench
import modeld_bench
import planner_bench
import torqued_bench
import truck

from opendbc.car.structs import car
from opendbc.car.vehicle_model import VehicleModel
from openpilot.cereal import log
from openpilot.common.params import Params


def frames_of(sends, bus_filter=lambda bus: True):
  return [(a, b, bytes(d)) for a, d, b in sends if bus_filter(b)]


def record_drives(out, harness, names, tag):
  for name in names:
    options, settings, *_ = drives.DRIVES[name]
    t = truck.Truck(harness, settings, panda=False, **options)
    index, data, extra = [], bytearray(), []
    for i in drives.drive(t, name):
      for a, b, d in frames_of(t.sends, lambda bus: bus < 4):
        index.append((i, a, b, len(d)))
        data += d
      if harness == truck.DUAL:
        extra.append([(a, b, d) for a, b, d in frames_of(t.sends, lambda bus: bus >= 4)])
    index = np.array(index, dtype=np.uint16)
    digest = np.frombuffer(bytes(data), dtype=np.uint8)
    out[f'can/{tag}/{name}/index'], out[f'can/{tag}/{name}/data'] = index, digest
    # the numbers behind them, to say what changed when bytes differ; reported torque goes to controlsd, not the bus
    out[f'can/{tag}/{name}/trace'] = np.array(t.log, dtype=np.float32)
    if harness == truck.DUAL:
      out[f'copies/{name}'] = check_copies(t, name, extra)
    for key in ('RivianForceTorqueSteer', 'RivianAngleSaturated', 'RivianEnableAngleSteering', 'RivianForceTorqueSteerReq', 'RivianAngleSteerMinSpeed'):
      Params().remove(key)


def check_copies(t, name, extra):
  """Dual-intercept: number of frames whose bus 4 traffic is exactly 0x110 and 0x100, and nothing on another bus."""
  return np.array([len(extra), sum(sorted((a, b) for a, b, _ in e) == [(0x100, 4), (0x110, 4)] for e in extra)])


def record_car_params(out):
  for harness in (truck.TORQUE, truck.XNOR, truck.DUAL):
    for alpha_long in (False, True):
      truck.write_settings({})
      CP, CP_SP, _ = truck.build_car(harness, alpha_long)
      sp = {k: getattr(CP_SP, k) for k in ('flags', 'safetyParam', 'pcmCruiseSpeed')}
      out[f'car/{harness}/{int(alpha_long)}'] = np.array(json.dumps({'CP': CP.to_dict(), 'CP_SP': sp}, sort_keys=True, default=str))


def controller_inputs(n=4000):
  s, rng = np.arange(n) / 100, np.random.default_rng(3)
  v = np.maximum(17.0 - 17.0 * np.cos(2 * np.pi * s / 40.0) + 0.3 * np.sin(s * 3), 0.0)
  k = np.clip((1.5 * np.sin(s / 1.7) + 0.4 * np.sin(s * 2.9)) / np.maximum(v, 2.0) ** 2, -0.1, 0.1)
  return {'v': v, 'k': k, 'angle': -np.degrees(np.concatenate([np.zeros(15), k[:-15]]) * 3.08 * 15.2 * (1 + v ** 2 * 0.0018)) + rng.normal(0, 0.05, n),
              'roll': 0.03 * np.sin(s / 5), 'offset': 0.5 * np.sin(s / 30), 'pressed': (s % 11 > 9.5),
              'safety': (s % 13 > 12), 'limited': (s % 17 > 16.5), 'active': (s % 19 > 0.6)}


def record_controllers(out):
  x = controller_inputs()
  for name, v0 in (('v1', None), ('v0', 0.0)):
    truck.write_settings({} if v0 is None else {'TorqueControlTune': v0})
    CP, CP_SP, CI = truck.build_car(truck.XNOR)
    lac, vm, rows = truck.build_controller(CP, CP_SP, CI), VehicleModel(CP.as_reader()), []
    cs = car.CarState.new_message(gearShifter='drive', canValid=True)
    for i in range(len(x['v'])):
      cs.vEgo = cs.vEgoRaw = float(x['v'][i])
      cs.steeringAngleDeg, cs.steeringPressed = float(x['angle'][i]), bool(x['pressed'][i])
      if i == 2000:
        lac.update_torque_parameters(2.65, 0.03, 0.08)
        lac.extension.update_limits()
      if not x['active'][i]:
        lac.reset()
      torque, _, state = lac.update(bool(x['active'][i]), cs, vm, truck.Lp(float(x['roll'][i]), float(x['offset'][i]), 15.2, 1.0), bool(x['safety'][i]),
                                    float(x['k'][i]), None, bool(x['limited'][i]), 0.35)
      rows.append((torque, state.p, state.i, state.d, state.f, state.output, state.desiredLateralAccel, state.saturated, lac.steer_max))
    out[f'controller/{name}'] = np.array(rows, dtype=np.float64)
    out[f'controller/{name}/class'] = np.array(type(lac).__module__)
    Params().remove('TorqueControlTune')


def record_blendful(out):
  from openpilot.sunnypilot.modeld_v2.blendful import Blendful, X_IDXS
  rng, n = np.random.default_rng(4), 1200
  hold = lambda low, high, every: np.repeat(rng.uniform(low, high, n // every + 1), every)[:n]  # noqa: E731
  v, k = np.interp(np.arange(n), [0, 200, 400, 700, 1200], [0, 5.5, 4.0, 25, 3]), 0.004 * np.sin(np.arange(n) / 80)
  center, plan, width, std, left = hold(-.6, .6, 60), hold(-.3, .3, 90), hold(3, 4.2, 100), hold(.05, .4, 40), hold(0, 1, 50)
  bf, rows = Blendful(), []
  for i in range(n):
    road, half = k[i] * X_IDXS ** 2 / 2, width[i] / 2
    lines, stds, probs, path = np.zeros((1, 4, 33, 2)), np.ones((1, 4, 33, 2)), np.zeros((1, 8)), np.zeros((1, 33, 3))
    lines[0, 1, :, 0], lines[0, 2, :, 0] = road + center[i] - half, road + center[i] + half
    stds[0, 1:3, :, 0], probs[0, 3], probs[0, 5] = std[i], left[i], 0.9
    path[0, :, 0], path[0, :, 1] = X_IDXS, road + plan[i]
    model = {'lane_lines': lines, 'lane_lines_stds': stds, 'lane_lines_prob': probs, 'plan': path}
    rows.append((bf.update(model, float(v[i]), not 500 <= i < 520, float(k[i]), enabled=not 900 <= i < 930), bf.trust, bf.lane_width.x))
  out['blendful'] = np.array(rows)


def fresh_presses(pressed, active):
  """The presses that start with lateral on, for as long as both last: what openpilot #39549 leaves of them."""
  out, counts, before = np.zeros_like(pressed), False, False
  for i in range(len(pressed)):
    counts = bool(pressed[i] and active[i] and (counts or not before))
    before = bool(pressed[i])
    out[i] = pressed[i] if counts else 0
  return out


def record_desire(out):
  """Signals, presses, speeds and lane-change odds at random, with Lane Turn Desire off (default) and on. desire_fresh: the same
  without the presses held since before lateral came on."""
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
  for lane_turn in (False, True):
    Params().put_bool('LaneTurnDesire', lane_turn, block=True)
    rng, n = np.random.default_rng(5), 6000
    hold = lambda choices, every, rng=rng, n=n: np.repeat(rng.choice(choices, n // every + 1), every)[:n]  # noqa: E731
    left, right, v = hold([0, 0, 1], 90), hold([0, 0, 0, 1], 110), hold([3., 8., 8.8, 9.2, 15., 28.], 130)
    pressed, active, prob, spot = hold([-2., 0., 0., 2.], 25), hold([1, 1, 1, 1, 0], 200), hold([0., .01, .3, .9], 30), hold([0, 0, 0, 1], 150)
    for name, press in (('desire', pressed), ('desire_fresh', fresh_presses(pressed, active))):
      helper, rows = DesireHelper(), []
      for i in range(n):
        cs = SimpleNamespace(vEgo=float(v[i]), leftBlinker=bool(left[i]), rightBlinker=bool(right[i]),
                             steeringPressed=bool(press[i]), steeringTorque=float(press[i]),
                             leftBlindspot=bool(spot[i]), rightBlindspot=False, brakePressed=False)
        helper.update(cs, bool(active[i]), float(prob[i]))
        rows.append((int(helper.desire), int(helper.lane_change_state), int(helper.lane_change_direction), int(helper.lane_turn_direction)))
      out[f'{name}/{int(lane_turn)}'] = np.array(rows, dtype=np.uint8)
  Params().remove('LaneTurnDesire')


def record_controlsd(out):
  """Controls.state_control and publish on made-up messages: which curvature and torque leave controlsd."""
  n, rows = 2400, []
  x, bench = controller_inputs(n), controls_bench.ControlsBench(truck.XNOR)
  for i in range(n):
    CC, state = bench.step(v=x['v'][i], angle=x['angle'][i], curvature=x['k'][i], pressed=x['pressed'][i], left=700 <= i < 1100, right=1500 <= i < 1700,
                           lat=x['active'][i])
    c = bench.controls
    rows.append((CC.actuators.curvature, CC.actuators.torque, CC.latActive, c.desired_curvature, c.curvature, state.output, c.steer_limited_by_safety))
  out['controlsd'] = np.array(rows, dtype=np.float64)


def record_modeld(out):
  """modeld_v2's main loop over a drive with signals at every speed, a lane change, stops and Blendful on: what the network
  gets as desire and what leaves modeld."""
  n, rng = 2400, np.random.default_rng(12)
  t = np.arange(n) / 20
  hold = lambda choices, every: np.repeat(rng.choice(choices, n // every + 1), every)[:n]  # noqa: E731
  v = np.interp(t, [0, 10, 25, 40, 50, 60, 64, 75, 90, 100, 120], [0, 4, 14, 26, 9, 0, 0, 5, 12, 2, 7])
  k = 0.6 * np.sin(t / 3) / np.maximum(v, 2.5) ** 2 * (v > 0.1)
  arc = np.maximum(v, 0.8)[:, None] * np.linspace(0, 10, 33)
  row = np.array([0.4, 0.3, 0.1, 0.1, 0.1, 0, 0, 0])
  x = {'v': v, 'a_ego': np.gradient(v, 0.05), 'action': 0.6 * np.sin(t / 3) + rng.normal(0, 0.05, n), 'left': hold([0, 0, 1], 80) > 0,
       'right': hold([0, 0, 0, 1], 100) > 0, 'pressed': hold([0, 0, 1], 30) > 0, 'driver': hold([-2.0, 2.0], 30), 'brake': hold([0, 0, 0, 1], 60) > 0,
       'left_blindspot': hold([0, 0, 0, 1], 90) > 0, 'lat': hold([1, 1, 1, 0], 120) > 0, 'plan_stop': (t > 55) & (t < 64), 'model_stop': (t > 56) & (t < 64),
       'wheel': -np.degrees(k * 3.08 * 15.2), 'plan_x': arc, 'plan_y': k[:, None] * arc ** 2 / 2, 'desire_pred': np.tile(row, (n, 4, 1))}
  known = [k.decode() if isinstance(k, bytes) else k for k in Params().all_keys()]
  lane_turn = {'LaneTurnDesire': True, **({'FM_TurnDesire': 1} if 'FM_TurnDesire' in known else {})}  # on a Rivian that is where it is chosen
  for name, settings in (('default', {}), ('blendful', {'Blendful': True}), ('lane_turn', lane_turn)):
    r = modeld_bench.run(x, settings, harness=truck.XNOR)
    out[f'modeld/{name}'] = np.array([(d, m.action.desiredCurvature, m.action.shouldStop, m.meta.laneChangeState.raw, m.meta.laneChangeDirection.raw,
                                       s.laneTurnDirection.raw, s.blendfulCurvature, g.action.desiredCurvature)
                                      for d, m, s, g in zip(r.desire, r.model, r.sp, r.driving, strict=True)], dtype=np.float64)
    for key in settings:
      Params().remove(key)


def record_planner(out):
  """plannerd's planner with a clear road, a lead and at random, as set at the factory and with Model Speed Boost; controlsd's
  longitudinal controller down to a crawl."""
  for name in planner_bench.DRIVES:
    out[f'planner/{name}'] = np.array(planner_bench.drive(name).log, np.float64)
  boost = {'ModelSpeedBoost': 10, 'ModelSpeedBoostMinSpeed': 0, 'ModelSpeedBoostMaxSpeed': 90}
  out['planner/speed_boost'] = np.array(planner_bench.drive('free_road', boost).log, np.float64)
  Params().remove('ModelSpeedBoost')
  plan = lambda i, v: -0.8 if v > 1.2 else -0.13  # noqa: E731
  for harder in (-0.2, 0.0, 0.25):
    out[f'longcontrol/{harder}'] = planner_bench.crawl(plan, speed=3.0, brakes_harder=harder)[:, :4]


def record_torqued(out):
  """torqued's main loop on a default install: a drive that learns, then one that picks its values up again. The published
  numbers, the saved message (without the time in its envelope) and useParams, which controlsd acts on."""
  from openpilot.cereal import log as capnp_log
  params, rows = Params(), []
  for seconds, factor in ((420, 2.45), (30, 2.45)):
    sent = torqued_bench.drive(harness=truck.XNOR, seconds=seconds, factor=factor)
    rows += [(*torqued_bench.learned(m), m.version, m.useParams, m.valid, m.calPerc) for m in sent]
    with capnp_log.Event.from_bytes(params.get('LiveTorqueParameters')) as saved:
      message = saved.lateralTorqueParameters.as_builder().to_bytes()  # 170 kB of points: their digest is enough
      out[f'torqued/saved/{seconds}'] = np.frombuffer(hashlib.sha256(message).digest(), np.uint8)
  out['torqued/published'] = np.array(rows, dtype=np.float64)
  for key in ('LiveTorqueParameters', 'CarParamsPrevRoute'):
    params.remove(key)


def main():
  out = {}
  record_car_params(out)
  record_drives(out, truck.XNOR, drives.DRIVES, 'angle')
  record_drives(out, truck.TORQUE, ['steady', 'override', 'faults'], 'torque')
  record_controllers(out)
  record_blendful(out)
  record_desire(out)
  record_controlsd(out)
  record_modeld(out)
  record_torqued(out)
  record_planner(out)
  mismatch_bench.record(out)
  from opendbc.car.rivian.values import RivianFlags
  if hasattr(RivianFlags, 'DUAL_INTERCEPT'):
    record_drives(out, truck.DUAL, drives.DRIVES, 'dual')
  assert all(math.isfinite(v) for k, a in out.items() if a.dtype.kind == 'f' for v in (float(np.min(a)), float(np.max(a)))), 'not finite'
  with open(sys.argv[1], 'wb') as f:  # never .npz: .gitattributes would send it to an LFS server we can't write to
    np.savez_compressed(f, **out)
  print(len(out), 'records', hashlib.sha256(b''.join(out[k].tobytes() for k in sorted(out) if k.endswith('/data'))).hexdigest()[:16])


if __name__ == '__main__':
  assert log is not None
  main()
