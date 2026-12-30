"""Hand-over decisions, side by side with the forks the modes come from: DD-Angle-Fix 7abea60c7c and EVPilot dev 69daa3ad12.

World makes up a truck and a driver from a seed (sustained pushes, pulls, resting hands, a wheel shaking under the servo, rack
dropouts, lateral off and on) and moves the wheel by what the hand-over logic decided the frame before. Record the forks' own
decisions in it (their ext_controller.py straight from git, nothing of theirs is stored here):

  python openpilot/sunnypilot/fm_tests/handover_bench.py <repo with both commits>

test_handover_parity.py then puts this tree's controllers in the same world, driven by the recorded decisions.
"""
import ast
import json
import math
import subprocess
import sys
import types
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np

FIXTURE = Path(__file__).parent / 'fixtures/handover_forks.vec'
FORKS = {'dd': '7abea60c7c', 'evp': '69daa3ad12'}
SEEDS, FRAMES = (1, 2, 3, 4, 5, 6), 15000
BITS = ('angle', 'torque', 'preparing', 'frozen', 'resumed', 'hands_on', 'yields')  # what a fork decided this frame
CALIBRATION = 100


class World:
  """step(decided) -> the car state, the lateral request and the actuators of the next frame. Only rng.random() is used."""
  def __init__(self, seed):
    self.random = np.random.default_rng(seed).random
    self.n = 0
    self.speed = self.speed_to = 8.0
    self.wheel = self.desired = self.desired_to = 0.0
    self.wheel_seen = [0.0] * 4
    self.force = self.force_to = 0.0
    self.touch = 0.0
    self.act_left, self.act, self.next_act, self.was_angle = 0, 'none', None, False
    self.eac, self.eac_wait, self.dead, self.error = 1, 0, 0, 0
    self.off, self.level, self.pressed_cnt = 30, 0, 0
    self.slew = 0.5

  def pick(self, *options):
    return options[int(self.random() * len(options))]

  def between(self, low, high):
    return low + (high - low) * self.random()

  def _driver(self):
    if self.act_left <= 0:
      self.act = self.next_act or self.pick('none', 'none', 'none', 'rest', 'lean', 'push', 'yank', 'yank', 'yank', 'shake', 'slide')
      self.next_act = None
      self.act_left = int({'yank': self.between(2, 16), 'none': self.between(60, 300), 'rest': self.between(40, 300),
                           'shake': self.between(20, 80)}.get(self.act, self.between(15, 200)))
      self.side = self.pick(-1, 1)
      self.size = {'none': 0.0, 'rest': self.between(0.1, 0.8), 'lean': self.between(0.9, 2.3), 'push': self.pick(1.5, 2.5, 3.2, 5.0),
                   'yank': self.between(2.2, 6.0), 'shake': self.between(2.0, 6.0), 'slide': self.between(0.5, 1.2)}[self.act]
      # a hand is 0.7 (DD-Angle) or 0.9 of the calibration; less, or nothing, is a hand the sensor hardly sees
      self.held = 0.0 if self.act in ('none', 'shake') else self.pick(0.0, self.between(0.1, 0.6), self.between(0.5, 1.3), self.between(0.95, 2.0), 3.5)
      self.period = self.between(8, 40)
      if self.act == 'yank' and self.random() < 0.5:  # and the wheel was already going where he pulls
        self.desired_to, self.slew = self.desired + self.side * self.between(5, 40), 0.4
        self.act_left += 12
    self.act_left -= 1
    side = self.side * (math.sin(self.n / self.period) if self.act == 'shake' else 1)
    self.force += ((side * self.size) - self.force) * (0.6 if self.act in ('yank', 'shake') else 0.2)
    self.touch += (self.held - self.touch) * (0.5 if self.act != 'slide' or self.random() < 0.9 else -0.5)

  def step(self, decided, command):
    """decided: what the hand-over logic did the frame before. command: the angle it sent (read only while it steers on angle)."""
    self.n += 1
    if decided['angle'] and not self.was_angle and self.random() < 0.6:  # takes the wheel right back
      self.next_act, self.act_left = self.pick('push', 'yank', 'shake'), int(self.between(0, 25))
    self.was_angle = decided['angle']
    self._driver()
    if self.n % 400 == 0:
      self.speed_to = self.pick(1.0, 3.0, 4.4, 6.0, 9.0, 14.0, 20.0, 29.0)
    accel = max(-3.0, min(2.5, self.speed_to - self.speed))
    self.speed = max(self.speed + accel * 0.01, 0.0)
    if self.random() < 0.006:
      most = min(math.degrees(2.5 / max(self.speed, 2.0) ** 2 * 3.08 * 15.2), 300.0)
      self.desired_to, self.slew = (self.random() * 2 - 1) * self.pick(0.05, 0.4, 1.0) * most, self.pick(0.05, 0.3, 1.5)
    self.desired += max(-self.slew, min(self.slew, self.desired_to - self.desired))
    # the wheel follows the angle command while the rack takes it, else the request and the hand
    if decided['angle'] and self.eac == 2:
      self.wheel += max(-3.0, min(3.0, (command - self.wheel) * 0.25)) + self.force * 0.05
    else:
      self.wheel += max(-3.0, min(3.0, (self.desired - self.wheel) * 0.04)) + self.force * 0.15
    self.wheel_seen = [*self.wheel_seen[1:], round(self.wheel, 1)]
    # the rack
    self.dead = self.dead - 1 if self.dead > 0 else int(self.between(4, 40)) if self.random() < 0.0006 else 0
    self.error = self.error - 1 if self.error > 0 else int(self.between(4, 200)) if self.random() < 0.0003 else 0
    if self.dead:
      self.eac, self.eac_wait = 0, 0
    elif decided['angle']:
      self.eac_wait += 1
      self.eac = 2 if self.eac_wait > 3 else 1
    else:
      self.eac, self.eac_wait = 1, 0
    self.off = self.off - 1 if self.off > 0 else int(self.between(3, 120)) if self.random() < 0.0008 else 0
    self.level = self.level - 1 if self.level > 0 else 12 if self.random() < 0.0003 else 0

    torque = round(self.force + (self.random() - 0.5) * 0.3, 2)
    self.pressed_cnt = max(0, min(self.pressed_cnt + (1 if abs(torque) > 1.0 else -1), 10))
    capacitive = int(max(0.0, self.touch * CALIBRATION + (self.random() - 0.5) * 6))
    out = NS(steeringAngleDeg=self.wheel_seen[-1], steeringRateDeg=(self.wheel_seen[-1] - self.wheel_seen[0]) / 0.03, steeringTorque=torque,
             steeringPressed=self.pressed_cnt > 5, vEgoRaw=self.speed, vEgo=self.speed, aEgo=accel, brakePressed=False,
             cruiseState=NS(enabled=self.n % 3000 > 700))
    CS = NS(out=out, eac_status=self.eac, eac_error_code=9 if self.error else 0, hands_on_level=2 if self.level else 1, toi_flt=0,
            toi_active=decided['torque'], toi_fault=False, sccm_wheel_touch=self.sensor(capacitive))
    gap = self.desired - self.wheel
    actuators = NS(steeringAngleDeg=round(self.desired, 2) + 0.0033, torque=round(max(-1.0, min(1.0, self.desired * 0.01 + gap * 0.05)), 3))
    return CS, self.off == 0, actuators

  def sensor(self, value):
    return {'SCCM_WheelTouch_Calibration': CALIBRATION, 'SCCM_WheelTouch_CapacitiveValue': value & 0xFF, 'SCCM_WheelTouch_ResistiveValue': value >> 8}


def decisions(c):
  """The same names in both forks."""
  return {'angle': bool(c.angle_active), 'torque': bool(c.torque_active), 'preparing': bool(getattr(c, 'handoff_torque', False)),
          'hands_on': bool(getattr(c, 'hands_on', False))}


def run(seed, update, frames=FRAMES):
  """update(CS, lateral, actuators) -> (decisions, the angle sent)."""
  world, decided, command = World(seed), dict.fromkeys(BITS, False), 0.0
  for i in range(frames):
    CS, lateral, actuators = world.step(decided, command)
    decided, command = update(i, CS, lateral, actuators)


# --- recording ------------------------------------------------------------------------------------------------------------
CAR = 'opendbc_repo/opendbc/car'


def load_fork(repo, name):
  """The fork's ExternalController with the fork's own lateral limits, filters and constants."""
  def show(path):
    return subprocess.run(['git', '-C', repo, 'show', f'{FORKS[name]}:{CAR}/{path}'], capture_output=True, text=True, check=True).stdout

  def module(source, title, patches):
    m = types.ModuleType(title)
    kept = {k: sys.modules.get(k) for k in patches}
    sys.modules.update(patches)
    sys.modules[title] = m
    try:
      exec(compile(source, title, 'exec'), m.__dict__)
    finally:
      for k, v in kept.items():
        sys.modules.pop(k) if v is None else sys.modules.__setitem__(k, v)
    return m
  lateral = module(show('lateral.py'), f'{name}_lateral', {})
  filters = module(show('common/filter_simple.py'), f'{name}_filters', {})
  # of values.py only what CarControllerParams needs: the rest registers cars
  body = ast.parse(show('rivian/values.py')).body
  keep = [x for x in body if isinstance(x, (ast.Import, ast.ImportFrom)) or (isinstance(x, ast.ClassDef) and x.name == 'CarControllerParams') or
          (isinstance(x, ast.Assign) and x.targets[0].id == 'AVERAGE_ROAD_ROLL')]
  values = module(ast.unparse(ast.Module(keep, [])), f'{name}_values', {'opendbc.car.lateral': lateral})
  from opendbc.car.rivian import values as ours
  for k, v in vars(ours).items():  # the truck itself is this tree's
    values.__dict__.setdefault(k, v)
  source = show('rivian/ext_controller.py')
  # its CarInterface (the panda's vehicle) is this tree's: 3.08 m, not EVPilot's 3.45
  return module(source, f'{name}_ext_controller', {'opendbc.car.lateral': lateral, 'opendbc.car.common.filter_simple': filters,
                                                   'opendbc.car.rivian.values': values})


def record(repo):
  from opendbc.car.rivian.interface import CarInterface
  arrays = {}
  for name in FORKS:
    fork = load_fork(repo, name)
    CP = CarInterface.get_non_essential_params('RIVIAN_R1')
    constants = {k: v for k, v in vars(fork).items() if k.isupper() and isinstance(v, (int, float, list))}
    arrays[f'{name}_constants'] = np.array(json.dumps(constants, sort_keys=True))
    for seed in SEEDS:
      c = fork.ExternalController(CP) if name == 'dd' else fork.ExternalController()
      bits, sent = {k: [] for k in BITS}, []

      def update(i, CS, lateral, actuators, c=c, bits=bits, sent=sent, name=name):
        w = CS.sccm_wheel_touch
        if name == 'dd':  # DD's DBC: one 12-bit signal
          w = {**w, 'SCCM_WheelTouch_CapacitiveValue': w['SCCM_WheelTouch_CapacitiveValue'] + 256 * (w['SCCM_WheelTouch_ResistiveValue'] & 0xF),
               'SETME_X52': w['SCCM_WheelTouch_Calibration']}
          CS.sccm_wheel_touch = w
        carried, held = getattr(c, 'carry_run', 0), getattr(c, 'force_hold_frames', 0)
        c.update(CS, lateral, actuators)
        decided = decisions(c)
        decided['resumed'] = getattr(c, 'carry_run', 0) > carried
        decided['frozen'] = getattr(c, 'force_hold_frames', 0) > held
        decided['yields'] = name == 'evp' and bool(c._driver_assisting_turn(CS, actuators.steeringAngleDeg))
        for k in BITS:
          bits[k].append(decided[k])
        sent.append(round(c.apply_angle_last * 100) if decided['angle'] else 0)
        return decided, sent[-1] / 100
      run(seed, update)
      arrays[f'{name}_{seed}_bits'] = np.packbits(np.array([bits[k] for k in BITS]), axis=1)
      arrays[f'{name}_{seed}_sent'] = np.diff(np.array(sent, dtype=np.int32), prepend=0).astype(np.int32)
      b = {k: np.array(v) for k, v in bits.items()}
      print(name, seed, {k: int(v.sum()) for k, v in b.items()}, 'switches', int(np.abs(np.diff(b['torque'].astype(int))).sum()))
  with open(FIXTURE, 'wb') as f:
    np.savez_compressed(f, **arrays)
  print(FIXTURE.stat().st_size)


def recorded_constants(name):
  with open(FIXTURE, 'rb') as f:
    return json.loads(str(np.load(f)[f'{name}_constants']))


def recorded(name, seed):
  with open(FIXTURE, 'rb') as f:
    data = np.load(f)
    bits = np.unpackbits(data[f'{name}_{seed}_bits'], axis=1, count=FRAMES).astype(bool)
    return dict(zip(BITS, bits, strict=True)), np.cumsum(data[f'{name}_{seed}_sent']) / 100


if __name__ == '__main__':
  record(sys.argv[1])
