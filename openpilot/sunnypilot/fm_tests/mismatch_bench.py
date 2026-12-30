"""What happens when the panda and openpilot disagree on whether steering is allowed: the real MADS class with its state machine, and
selfdrived's own data_sample, one 10 ms step at a time. Imports only what clean AdventurePilot has (record_stock.py)."""
from types import SimpleNamespace
from unittest import mock

import numpy as np

try:
  from openpilot.sunnypilot.fm_tests import truck
except ImportError:  # record_stock.py in another tree
  import truck


def pandas(CP, allowed, second=None):
  """The internal panda, and with second the other one: allowed or not."""
  model = CP.safetyConfigs[0].safetyModel
  states = [allowed] if second is None else [allowed, second]
  return [SimpleNamespace(controlsAllowed=bool(x), controlsAllowedLateral=bool(x), safetyModel=model) for x in states]


def steering_only(allowed, *, harness=truck.XNOR, second=None):
  """MADS steers without cruise. allowed: per step, whether the panda allows lateral. The step on which steering drops, or -1, and the
  counter after every step."""
  from openpilot.cereal import custom
  from openpilot.selfdrive.selfdrived.events import Events
  from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
  from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
  from opendbc.car.structs import car
  params = truck.write_settings({'Mads': True})
  CP, CP_SP, ci = truck.build_car(harness)
  truck._KEEP.extend((params, ci.CC._params))
  sd = SimpleNamespace(CP=CP, CP_SP=CP_SP, params=params, events=Events(), events_sp=EventsSP(), enabled=False, enabled_prev=False, initialized=True,
                       CS_prev=car.CarState.new_message(), sm={'pandaStates': []}, state_machine=SimpleNamespace(state=0, current_alert_types=[]))
  mads, cs = ModularAssistiveDrivingSystem(sd), car.CarState.new_message(vEgo=20.0, gearShifter='drive', canValid=True)
  mads.state_machine.state = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState.enabled
  mads.enabled = mads.active = True
  counter = []
  for i, ok in enumerate(allowed):
    sd.sm['pandaStates'] = pandas(CP, ok, second)
    sd.events.clear()
    sd.events_sp.clear()
    sd.state_machine.current_alert_types.clear()
    mads.update(cs)
    counter.append(mads.lateral_mismatch_counter)
    if not mads.active:
      return i, np.array(counter)
  return -1, np.array(counter)


def with_cruise(allowed, enabled, *, harness=truck.XNOR, second=None):
  """selfdrived's own counter, for openpilot engaged with cruise. The count after every step; at 200 it disengages."""
  from openpilot.selfdrive.selfdrived import selfdrived
  truck.write_settings({})
  CP, _, ci = truck.build_car(harness)
  truck._KEEP.append(ci.CC._params)

  class SM(dict):
    frame = 0

    def update(self, _):
      self.frame += 1
  sd = SimpleNamespace(CP=CP, sm=SM(), car_state_sock=None, CS_prev=None, initialized=True, enabled=False, mismatch_counter=0)
  counter = []
  with mock.patch.object(selfdrived.messaging, 'recv_one', lambda _: None):
    for ok, on in zip(allowed, enabled, strict=True):
      sd.enabled, sd.sm['pandaStates'] = bool(on), pandas(CP, ok, second)
      selfdrived.SelfdriveD.data_sample(sd)
      counter.append(sd.mismatch_counter)
  return np.array(counter)


def refused(steps, *spans):
  allowed = np.ones(steps, bool)
  for start, stop in spans:
    allowed[start:stop] = False
  return allowed


# pandaStates comes at 10 Hz: one bad sample is 10 steps
PATTERNS = {
  'sustained': refused(1000, (300, 1000)),
  'just_under': refused(1000, (300, 499)),
  'isolated': refused(30_000, *((i, i + 10) for i in range(500, 30_000, 1000))),  # one bad sample every 10 s
  'come_and_go': refused(1000, (100, 290), (300, 490), (500, 690)),  # 1.9 s refused, 0.1 s allowed, and again
}


def record(out):
  rng = np.random.default_rng(7)
  for name, allowed in PATTERNS.items():
    dropped, counter = steering_only(allowed)
    out[f'mismatch/{name}/dropped'], out[f'mismatch/{name}/counter'] = np.array([dropped]), counter.astype(np.int32)
  allowed, enabled = np.repeat(rng.random(600) < 0.8, 10), np.repeat(rng.random(30) < 0.8, 200)
  out['mismatch/with_cruise'] = with_cruise(allowed, enabled).astype(np.int32)
