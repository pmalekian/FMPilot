"""What the forks themselves do, for the settings taken from them: EVPilot dev 69daa3ad12's turn hint and plan following, DD-Angle-Fix
7abea60c7c's wobble damping and angle softness. Only their outputs are stored; their files come straight from git:

  python openpilot/sunnypilot/fm_tests/turn_forks.py <repo with both commits>
"""
import math
import subprocess
import sys
import types
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np

FIXTURE = Path(__file__).parent / 'fixtures/turn_forks.vec'
EVP, DD = '69daa3ad12', '7abea60c7c'
MPH = 0.44704


# --- signalled drives, 20 Hz ----------------------------------------------------------------------------------------------
def signalled(name):
  """name: <case>/<left or right>/<mph>. Arrays per model frame."""
  case, side, mph = name.split('/')
  sign, v0 = 1 if side == 'left' else -1, float(mph) * MPH
  n = {'circle': 900, 'wait': 600}.get(case, 420)
  t = np.arange(n) / 20
  signal, wheel, v = (t > 1) & (t < 14), np.zeros(n), np.full(n, v0)
  turn = lambda start, stop, top: np.interp(t, [start, start + 1.5, stop - 1.5, stop], [0, top, top, 0])  # noqa: E731
  if case == 'turn':  # lines up, turns, unwinds with the signal still on for a while
    wheel = 70 * np.exp(-((t - 4) / 0.8) ** 2) + turn(7, 12, 230)
  elif case == 'soon_again':  # off after the turn, on again 2 s later, then 6 s after that signal
    wheel, signal = turn(2, 7, 230), ((t > 1) & (t < 7.5)) | ((t > 9.5) & (t < 12)) | (t > 18.2)
  elif case == 'wait':  # signalled long before, straight on
    signal, wheel = t > 1, 12 * np.sin(t)
  elif case == 'circle':
    signal, wheel = t > 1, np.interp(t, [3, 4.5], [0, 260])
  elif case == 'three_blinks':  # gone in the middle of the turn
    signal, wheel = (t > 1) & (t < 3.5), turn(2.5, 8, 230)
  elif case == 'stop':
    v, wheel = np.interp(t, [0, 3, 6, 10, 14], [v0, v0, 0, 0, v0]), turn(11, 16, 230)
    signal = (t > 1) & (t < 17)
  elif case == 'fast':  # through the speed where the hint starts
    v = np.interp(t, [0, 4, 9, 14], [25 * MPH, 25 * MPH, v0, v0])
  return {'v': v, 'left': signal & (sign > 0), 'right': signal & (sign < 0), 'wheel': sign * wheel, 't': t}


CASES = ('turn', 'soon_again', 'wait', 'circle', 'three_blinks', 'stop', 'fast')
HINTS = [f'{case}/{side}/{mph}' for case in CASES for side in ('left', 'right') for mph in (5, 12, 18)]


def car_state(x, i):
  return NS(vEgo=float(x['v'][i]), leftBlinker=bool(x['left'][i]), rightBlinker=bool(x['right'][i]), steeringAngleDeg=float(x['wheel'][i]),
            leftBlindspot=False, rightBlindspot=False, steeringPressed=False, steeringTorque=0.0, brakePressed=False, standstill=float(x['v'][i]) < 0.01)


def hints(helper, x, update):
  rows = []
  for i in range(len(x['v'])):
    update(helper, car_state(x, i))
    rows.append((int(helper.desire), int(helper.lane_turn_direction)))
  return np.array(rows, np.uint8)


# --- plan following, 100 Hz -----------------------------------------------------------------------------------------------
PATHS, PATH_FRAMES = (0, 1, 2), 3000


def path_inputs(seed):
  """Per frame: the request, speed, direction (0 none, 1 left, 2 right), whether it may act, the plan's curvature or None."""
  rng, k, plan = np.random.default_rng(seed), 0.0, 0.0
  for i in range(PATH_FRAMES):
    if i % 150 == 0:
      direction, v = int(rng.choice((0, 1, 1, 2, 2))), float(rng.uniform(0, 9))
      sign = {0: rng.choice((-1, 1)), 1: -1, 2: 1}[direction]
      top, ahead, active, gone = sign * rng.uniform(0, 0.2), rng.uniform(-0.5, 3), bool(rng.random() < 0.9), bool(rng.random() < 0.05)
    k += (top * np.sin(np.pi * (i % 150) / 150) - k) * 0.1
    plan += (k * ahead + rng.normal(0, 0.01) - plan) * 0.3
    yield float(k), v, direction, active, None if gone else float(plan)


# --- the wheel's weave and DD's softness, 100 Hz ----------------------------------------------------------------------------
WOBBLE_FRAMES, SOFT_FRAMES = 2400, 3000


def wobble_inputs():
  """Per frame: speed, wheel, wanted curvature."""
  t = np.arange(WOBBLE_FRAMES) / 100
  v = np.interp(t, [0, 3, 8, 14, 18, 24], [3, 6, 9, 18.5, 21, 8])
  k = 0.004 * np.sin(t / 1.1) * (9 / v) ** 2 + 0.02 * np.exp(-((t - 6) / 0.7) ** 2) + 0.03 * np.exp(-((t - 22) / 0.5) ** 2)
  wheel = -np.degrees(np.concatenate([np.zeros(12), k[:-12]]) * 3.08 * 15.2) + 1.2 * np.sin(2 * np.pi * 3 * t) + 14 * ((t > 11) & (t < 11.6))
  return v, wheel, k


def softness_inputs():
  t = np.arange(SOFT_FRAMES) / 100
  v = np.interp(t, [0, 8, 15, 22, 30], [0.5, 3, 5, 9, 2])
  wanted = 25 * np.sin(t * 1.3) + 90 * np.exp(-((t - 12) / 1.5) ** 2) + np.repeat(np.random.default_rng(2).normal(0, 1.5, SOFT_FRAMES // 5), 5)
  return v, wanted, (t < 0.2) | ((t > 5) & (t < 5.4))  # torque steers at first and once more


# --- recording ------------------------------------------------------------------------------------------------------------
def load(repo, commit, path, name, imports=None):
  source = subprocess.run(['git', '-c', 'gc.auto=0', '-c', 'maintenance.auto=false', '-C', repo, 'show', f'{commit}:{path}'], capture_output=True, text=True,
                          check=True).stdout
  m, kept = types.ModuleType(name), {k: sys.modules.get(k) for k in imports or {}}
  sys.modules.update({name: m, **(imports or {})})
  try:
    exec(compile(source, name, 'exec'), m.__dict__)
  finally:
    for k, v in kept.items():
      sys.modules.pop(k) if v is None else sys.modules.__setitem__(k, v)
  return m


def record(repo):
  import openpilot.cereal
  from openpilot.common.params import Params
  from openpilot.sunnypilot.fm_tests import truck
  from openpilot.sunnypilot.fm_tests.handover_bench import load_fork
  truck.write_settings({'LaneTurnDesire': True})
  Params().put_bool('LaneTurnDesire', True, block=True)
  out, lib = {}, 'openpilot/sunnypilot/selfdrive/controls/lib'
  lane_turn = load(repo, EVP, f'{lib}/lane_turn_desire.py', 'evp_lane_turn_desire')
  helper = load(repo, EVP, 'openpilot/selfdrive/controls/lib/desire_helper.py', 'evp_desire_helper',
                {'openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire': lane_turn})
  for name in HINTS:
    out[f'hint/{name}'] = hints(helper.DesireHelper(), signalled(name), lambda h, cs: h.update(cs, True, 0.0))
  gain = load(repo, EVP, f'{lib}/lane_turn_gain.py', 'evp_lane_turn_gain')
  for seed in PATHS:
    g = gain.LaneTurnGain()
    out[f'path/{seed}'] = np.array([g.update(*x) for x in path_inputs(seed)])

  # DD's V0 law with nothing after its PID: what goes into the damping and what the PID gets
  from opendbc.car.vehicle_model import VehicleModel
  CP, CP_SP, CI = truck.build_car(truck.DUAL)
  truck._KEEP.append(CI.CC._params)
  extension = NS(LatControlTorqueExt=lambda *a: NS(update_override_torque_params=lambda _: False, reset_history=lambda: None, prepare_pid=lambda: False,
                                                   update=lambda *a: (a[5], a[-1])))
  v0 = load(repo, DD, 'sunnypilot/selfdrive/controls/lib/latcontrol_torque_v0.py', 'dd_latcontrol_torque_v0',
            {'cereal': openpilot.cereal, 'openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_ext': extension})
  lac, vm, rows = v0.LatControlTorque(CP.as_reader(), CP_SP, CI, 0.01), VehicleModel(CP.as_reader()), []
  raw, got = {}, {}

  def spy(filter_, name):
    real = filter_.update
    filter_.update = lambda x: (raw.__setitem__(name, x), real(x))[1]
  spy(lac.steady_error_filter, 'error')
  spy(lac.steady_ff_filter, 'ff')
  pid = lac.pid.update
  lac.pid.update = lambda error, *a, feedforward=0.0, **kw: (got.update(error=error, ff=feedforward), pid(error, *a, feedforward=feedforward, **kw))[1]
  for v, wheel, k in zip(*wobble_inputs(), strict=True):
    lac.update(True, NS(vEgo=float(v), steeringAngleDeg=float(wheel), steeringPressed=False, steeringRateDeg=0.0), vm, truck.Lp(0.0, 0.0, 15.2, 1.0), False,
               float(k), None, False, 0.3)
    rows.append((raw['error'], raw['ff'], got['error'], got['ff']))
  out['wobble'] = np.array(rows)

  fork = load_fork(repo, 'dd')
  v, wanted, torque = softness_inputs()
  for level in (1, 2, 3):
    c, rows = fork.ExternalController(CP), []
    c.angle_softness, c.angle_active = level, True
    for i in range(SOFT_FRAMES):
      cs = NS(out=NS(vEgoRaw=float(v[i]), aEgo=0.0, steeringAngleDeg=round(float(wanted[max(i - 10, 0)]), 1), steeringRateDeg=0.0, steeringTorque=0.0),
              eac_status=2 if c.angle_active else 1, eac_error_code=0)
      c.torque_active, c.feature_status, c.feat_held = bool(torque[i]), 2, 100
      c._update_angle(cs, True, NS(steeringAngleDeg=float(wanted[i]), torque=0.0))
      rows.append(c.angle_filter.x)
    out[f'softness/{level}'] = np.array(rows)
  with open(FIXTURE, 'wb') as f:
    np.savez_compressed(f, **out)
  print(FIXTURE.stat().st_size, {k: v.shape for k, v in out.items() if '/' not in k or 'soft' in k or 'path' in k})


def recorded():
  with open(FIXTURE, 'rb') as f:
    return dict(np.load(f))


if __name__ == '__main__':
  assert math.pi
  record(sys.argv[1])
