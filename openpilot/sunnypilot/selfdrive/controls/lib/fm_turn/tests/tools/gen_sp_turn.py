#!/usr/bin/env python3
"""Golden vectors for Turn Assist and the turn hint: runs StarPilot's own classes over ../scenario.py.

  python openpilot/sunnypilot/selfdrive/controls/lib/fm_turn/tests/tools/gen_sp_turn.py <StarPilot export>

The export is commit 546ad3b68 of FM Pilot's StarPilot port (the installed 947265cb7 plus the hint toggles):
  git archive 546ad3b68 | tar -x -C <dir>
Params is stubbed with a folder of files, CarParams come from the car interface with a made-up fingerprint.
Writes ../fixtures/sp_turn.vec.
"""
import json
import sys
import tempfile
import time
import types
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SOURCE = Path(sys.argv[1]).resolve()
sys.dont_write_bytecode = True
sys.path[:0] = [str(SOURCE / p) for p in ('', 'opendbc_repo', 'msgq_repo', 'rednose_repo', 'tinygrad_repo', 'panda')] + [str(HERE.parent)]


class FileParams:
  def __init__(self, folder):
    self.folder = Path(folder)

  def get_param_path(self, key=''):
    return str(self.folder / key)


_params = types.ModuleType('openpilot.common.params')
_params.Params, _params.UnknownKeyName = FileParams, KeyError
sys.modules['openpilot.common.params'] = _params

from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.rivian.steering_config import apply_steering_settings
from opendbc.car.structs import car
from opendbc.car.vehicle_model import VehicleModel
from openpilot.cereal import log
from openpilot.starpilot.lateral.torque_turn_assist import TorqueTurnAssist
from openpilot.starpilot.lateral.turn_initiation_preferences import TurnInitiationPreference
from openpilot.starpilot.lateral.turn_unlock import TurnUnlock
from openpilot.starpilot.navigation.intent import TurnIntent

import scenario as S


def car_params():
  fp = gen_empty_fingerprint()
  fp[0][0x321] = 7
  fp[4][0x100] = 8
  return apply_steering_settings(interfaces['RIVIAN_R1'].get_params('RIVIAN_R1', fp, [], False, False, False), 1, 3).as_reader()


def modules(folder, on_signal, repeat, automatic):
  for key, value in (('TurnHintOnSignal', on_signal), ('TurnHintRepeat', repeat), ('AutomaticTurnInitiation', automatic)):
    (Path(folder) / key).write_bytes(b'1' if value else b'0')
  params, CP = FileParams(folder), car_params()
  intent, preference = TurnIntent(params, CP), TurnInitiationPreference(params)

  def clock(now_ns):
    time.monotonic_ns = lambda: now_ns
    time.clock_gettime_ns = lambda _: now_ns + S.BOOT_OFFSET_NS

  def observe(intent, sm, model, **timing):
    return intent.signal_model.observe(sm, model, valid=True, enabled=bool(intent.steering_capable and intent.automatic_turn_enabled), **timing)
  return types.SimpleNamespace(
    intent=intent, unlock=TurnUnlock(), assist=TorqueTurnAssist(CP), vm=VehicleModel(CP), clock=clock, observe=observe,
    gear=car.CarState.new_message(gearShifter='drive').gearShifter,
    lane_state=lambda changing: log.LaneChangeState.laneChangeStarting if changing else log.LaneChangeState.off,
    automatic=lambda now_ns, signaling, maneuver: preference.sample(now_ns, signaling=signaling, maneuver_active=maneuver))


def main():
  store, seen, same = {}, {}, {}
  real = time.monotonic_ns, time.clock_gettime_ns
  for name in S.NAMES:
    for setting, flags in S.SETTINGS.items():
      with tempfile.TemporaryDirectory() as folder:
        out = S.run(S.script(name), modules(folder, *flags))
      for k, v in out.items():
        key, data = f'{name}/{setting}/{k}', v.astype(np.uint8 if k in ('unlocked', 'desire', 'evidence') else np.float32)
        twin = next((o for o in store if o.startswith(name + '/') and o.endswith('/' + k) and np.array_equal(store[o], data)), None)
        if twin is None:
          store[key] = data
        else:
          same[key] = twin
      sent = int(np.count_nonzero(np.diff(np.concatenate([[0], out['desire']])) > 0))
      seen[f'{name}/{setting}'] = {'hints': sent, 'evidence': int(out['evidence'].sum()), 'unlocked': int(out['unlocked'].sum()),
                                       'ramp': float(np.abs(out['curvature'] - np.repeat(S.script(name)['request'][::S.MODEL_STEPS], S.MODEL_STEPS)).max()),
                                       'assist': float(np.abs(out['added']).max()),
                                       'driver_limit': float(np.abs(out['limited'] - out['torque']).max())}
  time.monotonic_ns, time.clock_gettime_ns = real
  # torque_turn_assist alone over its whole range: wanted and actual wheel angle, speed, output
  assist, CP = TorqueTurnAssist(car_params()), car_params()
  vm, grid = VehicleModel(CP), []
  cs = car.CarState.new_message(gearShifter='drive', canValid=True)
  for v in (0.03, 0.1, 0.9, 1.8, 2.7, 3.6, 4.4, 6.0, 9.0):
    for curvature in (-0.12, -0.05, -0.012, 0.0, 0.012, 0.05, 0.12):
      for angle in (-400.0, -120.0, -20.0, 0.0, 20.0, 120.0, 400.0):
        for output in (-1.4, -0.6, 0.0, 0.3, 1.0, 1.45):
          cs.vEgo, cs.steeringAngleDeg = v, angle
          lp = types.SimpleNamespace(roll=0.01, angleOffsetDeg=0.5)
          grid.append((v, curvature, angle, output, assist.apply(cs, vm, lp, curvature, output, 1.5)))
  store['apply_grid'] = np.array(grid, dtype=np.float64)
  store['seen'], store['same'] = np.array(json.dumps(seen)), np.array(json.dumps(same))
  (HERE.parent / 'fixtures').mkdir(exist_ok=True)
  with open(HERE.parent / 'fixtures' / 'sp_turn.vec', 'wb') as f:  # not .npz: .gitattributes would send that to an LFS server we can't write to
    np.savez_compressed(f, **store)
  for k, v in seen.items():
    print(f'{k:48s}', v)
  print((HERE.parent / 'fixtures' / 'sp_turn.vec').stat().st_size // 1024, 'KB')


if __name__ == '__main__':
  main()
