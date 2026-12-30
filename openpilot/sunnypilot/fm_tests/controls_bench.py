"""controlsd's real Controls object on made-up messages, without the message queue: state_control and publish, one 10 ms step
at a time. Like truck.py it imports only what clean AdventurePilot has, so record_stock.py can run it there."""
import contextlib
import time
from types import SimpleNamespace
from unittest import mock

import numpy as np

try:
  from openpilot.sunnypilot.fm_tests import truck
except ImportError:  # record_stock.py in another tree: this folder's own truck.py
  import truck


START_NS, BOOT_NS = 100_000_000_000, 5_000_000_000


@contextlib.contextmanager
def clock(now):
  """now: () -> ns. What the processes read as time."""
  with mock.patch.multiple(time, monotonic=lambda: now() * 1e-9, monotonic_ns=now, clock_gettime_ns=lambda _: now() + BOOT_NS):
    yield


class FakeSM(dict):
  def __init__(self, messaging, services):
    super().__init__({s: getattr(messaging.new_message(s, 0) if s == 'onroadEvents' else messaging.new_message(s), s) for s in services})
    self.valid, self.alive = dict.fromkeys(services, True), dict.fromkeys(services, True)
    self.updated, self.seen = dict.fromkeys(services, False), dict.fromkeys(services, True)
    self.recv_frame, self.logMonoTime, self.recv_time = (dict.fromkeys(services, 0) for _ in range(3))
    self.valid['lateralManeuverPlan'] = False

  def all_checks(self, service_list=None):
    return True


class ControlsBench:
  LIVE_DELAY = 0.3

  def __init__(self, harness=truck.DUAL, settings=None, alpha_long=False):
    import openpilot.cereal.messaging as messaging
    from openpilot.cereal import custom
    from openpilot.selfdrive.controls import controlsd
    params = truck.write_settings(settings or {})
    self.CP, CP_SP, _ = truck.build_car(harness, alpha_long)
    params.put('CarParams', self.CP.to_bytes(), block=True)
    params.put('CarParamsSP', custom.CarParamsSP.new_message(flags=int(CP_SP.flags), safetyParam=int(CP_SP.safetyParam)).to_bytes(), block=True)
    self.controls = c = controlsd.Controls()
    services = list(c.sm.data) if hasattr(c.sm, 'data') else list(c.sm.services)
    self.sm = c.sm = FakeSM(messaging, services)
    self.sent = {}
    c.pm = SimpleNamespace(send=lambda service, msg: self.sent.__setitem__(service, msg))
    c.lat_delay, self.i, self.applied = self.LIVE_DELAY, 0, [0.0, 0.0]
    self.sm['selfdriveState'].enabled = self.sm['selfdriveState'].active = True
    self.sm['vehicleParameters'].stiffnessFactor, self.sm['vehicleParameters'].steerRatio = 1.0, 15.2
    self.sm['lateralDelay'].lateralDelay = self.LIVE_DELAY
    self.sm['longitudinalPlan'].speeds = [10.0] * 17

  def step(self, *, v, angle=0.0, curvature=0.0, pressed=False, left=False, right=False, lat=True, clip=0.4, returned=None, car_state=None,
           model=None, plan_stop=False, model_sp=None, plan_accel=None):
    """clip: the most torque the car port gives back, to have safety-limited stretches. returned: carOutput's torque itself.
    car_state, model, model_sp: whole messages, instead of the few fields above. plan_accel: longitudinalPlan.aTarget."""
    sm, c, cs = self.sm, self.controls, self.sm['carState']
    cs.vEgo = cs.vEgoRaw = float(v)
    cs.steeringAngleDeg, cs.steeringPressed, cs.canValid, cs.gearShifter = float(angle), bool(pressed), True, 'drive'
    cs.leftBlinker, cs.rightBlinker, cs.standstill = bool(left), bool(right), bool(v < 0.01)
    if car_state is not None:
      sm['carState'] = car_state
    if model is not None:
      sm['modelV2'] = model
    else:
      sm['modelV2'].action.desiredCurvature, sm['modelV2'].frameId = float(curvature), self.i // 5
    if model_sp is not None:
      sm['modelDataV2SP'] = model_sp
    if plan_accel is not None:
      sm['longitudinalPlan'].aTarget = float(plan_accel)
    sm['longitudinalPlan'].shouldStop = bool(plan_stop)
    for service in sm:
      sm.logMonoTime[service], sm.recv_frame[service] = START_NS + self.i * 10 ** 7, self.i
    sm['selfdriveStateSP'].mads.available, sm['selfdriveStateSP'].mads.active = True, bool(lat)
    # carOutput arrives with carState and is what card made of the request two frames back (truck.py has the order)
    sm['carOutput'].actuatorsOutput.torque = float(np.clip(self.applied[-2], -clip, clip)) if returned is None else returned
    with clock(lambda: START_NS + self.i * 10 ** 7):
      CC, state = c.state_control()
      c.publish(CC, state)
      c.get_params_sp(sm)
    self.applied.append(CC.actuators.torque)
    self.i += 1
    return CC, state

  def logged(self):
    """carControlSP of the last step."""
    self.controls.run_ext(self.sm, self.controls.pm)
    return self.sent['carControlSP'].carControlSP
