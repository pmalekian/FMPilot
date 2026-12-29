"""controlsd's real Controls object on made-up messages, without the message queue: state_control and publish, one 10 ms step
at a time. Like truck.py it imports only what clean AdventurePilot has, so record_stock.py can run it there."""
from types import SimpleNamespace

import numpy as np

try:
  from openpilot.sunnypilot.fm_tests import truck
except ImportError:  # record_stock.py in another tree: this folder's own truck.py
  import truck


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

  def __init__(self, harness=truck.DUAL, settings=None):
    import openpilot.cereal.messaging as messaging
    from openpilot.cereal import custom
    from openpilot.selfdrive.controls import controlsd
    params = truck.write_settings(settings or {})
    self.CP, CP_SP, _ = truck.build_car(harness)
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

  def step(self, *, v, angle=0.0, curvature=0.0, pressed=False, left=False, right=False, lat=True, clip=0.4, returned=None):
    """clip: the most torque the car port gives back, to have safety-limited stretches. returned: carOutput's torque itself."""
    sm, c, cs = self.sm, self.controls, self.sm['carState']
    cs.vEgo = cs.vEgoRaw = float(v)
    cs.steeringAngleDeg, cs.steeringPressed, cs.canValid, cs.gearShifter = float(angle), bool(pressed), True, 'drive'
    cs.leftBlinker, cs.rightBlinker, cs.standstill = bool(left), bool(right), bool(v < 0.01)
    sm['modelV2'].action.desiredCurvature, sm['modelV2'].frameId = float(curvature), self.i // 5
    for service in sm:
      sm.logMonoTime[service], sm.recv_frame[service] = 10 ** 10 + self.i * 10 ** 7, self.i
    sm['selfdriveStateSP'].mads.available, sm['selfdriveStateSP'].mads.active = True, bool(lat)
    # carOutput arrives with carState and is what card made of the request two frames back (truck.py has the order)
    sm['carOutput'].actuatorsOutput.torque = float(np.clip(self.applied[-2], -clip, clip)) if returned is None else returned
    CC, state = c.state_control()
    c.publish(CC, state)
    self.applied.append(CC.actuators.torque)
    self.i += 1
    return CC, state
