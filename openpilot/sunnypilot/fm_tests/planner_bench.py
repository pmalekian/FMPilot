"""plannerd's real LongitudinalPlanner, lead MPC included, on made-up messages: 20 Hz, a truck that follows the plan with a lag, a lead
that drives its own speed. Imports only what clean AdventurePilot has, so record_stock.py can run it there.

A script is a function of (frame, truck speed, truck accel) returning what differs from ROAD.
"""
from types import SimpleNamespace

import numpy as np

try:
  from openpilot.sunnypilot.fm_tests import truck
  from openpilot.sunnypilot.fm_tests.controls_bench import FakeSM
except ImportError:  # record_stock.py in another tree: this folder's own files
  import truck
  from controls_bench import FakeSM

DT = 0.05
# model: m/s^2 the driving model asks for. gap, lead_v: None without a lead. curvature: 1/m of the model's action
ROAD = {'model': 0.0, 'stop': False, 'curvature': 0.0, 'yaw_rate': 0.0, 'set_speed': 25.0, 'personality': 1, 'enabled': True, 'gas': False,
        'lateral_only': False, 'gap': None, 'lead_v': 0.0, 'manual': 0.0, 'force_decel': False}
KEYS = ('a_target', 'should_stop', 'source', 'v', 'a', 'a_cruise', 'e2e')


class PlannerBench:
  def __init__(self, settings=None, *, speed=20.0, accel=0.0, harness=truck.XNOR):
    import openpilot.cereal.messaging as messaging
    from openpilot.selfdrive.modeld.constants import ModelConstants
    from openpilot.common.gps import get_gps_location_service
    from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
    self.params = truck.write_settings(settings or {})
    self.CP, self.CP_SP, ci = truck.build_car(harness, alpha_long=True)
    truck._KEEP.extend((self.params, ci.CC._params))
    self.planner = LongitudinalPlanner(self.CP, self.CP_SP)
    truck._KEEP.append(getattr(self.planner, 'params', None))
    self.sm = FakeSM(messaging, ['carControl', 'carState', 'controlsState', 'radarState', 'modelV2', 'selfdriveState', 'vehicleParameters', 'liveMapDataSP',
                                 'carStateSP', 'selfdriveStateSP', get_gps_location_service(self.params)])
    self.t = np.array(ModelConstants.T_IDXS)
    self.v, self.a, self.gap, self.i, self.sent, self.log = speed, accel, None, 0, {}, []
    self.pm = SimpleNamespace(send=lambda service, msg: self.sent.__setitem__(service, msg))

  def step(self, **now):
    x, sm, m = {**ROAD, **now}, self.sm, self.sm['modelV2']
    v, a = self.v, self.a
    cs = sm['carState']
    cs.vEgo = cs.vEgoRaw = cs.vEgoCluster = float(v)
    cs.aEgo, cs.vCruise, cs.vCruiseCluster = float(a), float(x['set_speed'] * 3.6), float(x['set_speed'] * 3.6)
    cs.gasPressed, cs.standstill, cs.canValid = bool(x['gas']), bool(v < 0.01), True
    cs.cruiseState.enabled = bool(x['enabled'])
    controlled = x['enabled'] and not x['gas']
    sm['controlsState'].longControlState, sm['controlsState'].forceDecel = 'pid' if controlled else 'off', bool(x['force_decel'])
    sm['selfdriveState'].enabled = sm['selfdriveState'].active = bool(x['enabled'])
    sm['selfdriveState'].personality = int(x['personality'])
    sm['carControl'].enabled, sm['carControl'].longActive, sm['carControl'].cruiseControl.override = bool(x['enabled']), bool(controlled), bool(x['gas'])
    sm['carControl'].latActive = bool(x['enabled'] or x['lateral_only'])
    # the model's own plan holds its request
    speeds = np.maximum(v + float(np.nan_to_num(x['model'])) * self.t, 0.0)
    m.position.t = m.velocity.t = m.acceleration.t = m.orientationRate.t = self.t.tolist()
    m.position.x = np.concatenate([[0.0], np.cumsum((speeds[1:] + speeds[:-1]) / 2 * np.diff(self.t))]).tolist()
    m.velocity.x, m.acceleration.x = speeds.tolist(), np.full(33, float(np.nan_to_num(x['model']))).tolist()
    m.orientationRate.z = np.full(33, float(x['yaw_rate'])).tolist()
    m.action.desiredAcceleration, m.action.shouldStop, m.action.desiredCurvature = float(x['model']), bool(x['stop']), float(x['curvature'])
    if len(m.leadsV3) != 3:
      m.init('leadsV3', 3)
    # the lead: a gap in the script puts one there, afterwards it drives lead_v
    self.gap = None if x['gap'] is None else x['gap'] if self.gap is None else max(self.gap + (x['lead_v'] - v) * DT, 0.5)
    for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
      there = self.gap is not None and lead is not None
      for name in ('status', 'present'):
        if hasattr(lead, name):
          setattr(lead, name, there)
      lead.dRel, lead.vLead, lead.vLeadK, lead.vRel = float(self.gap or 0.0), float(x['lead_v']), float(x['lead_v']), float(x['lead_v'] - v)
      lead.aLeadK, lead.aLeadTau, lead.modelProb = 0.0, 1.5, 0.95 * there
    for lead in m.leadsV3:
      lead.prob, lead.t = 0.95 * (self.gap is not None), [0.0, 2.0, 4.0, 6.0, 8.0, 10.0]
      lead.x, lead.v = [float((self.gap or 0.0) + x['lead_v'] * t) for t in range(0, 12, 2)], [float(x['lead_v'])] * 6
      lead.a, lead.y = [0.0] * 6, [0.0] * 6
    for service in sm:
      sm.logMonoTime[service], sm.recv_frame[service], sm.updated[service] = 10 ** 9 + self.i * 50_000_000, self.i, True
    sm.frame = self.i
    self.planner.sla.update_buttons(sm['selfdriveStateSP'].buttonsReleaseToggle)
    self.planner.update(sm)
    self.planner.publish(sm, self.pm)
    plan = self.sent['longitudinalPlan'].longitudinalPlan
    self.log.append((plan.aTarget, plan.shouldStop, plan.longitudinalPlanSource.raw, v, a, float(self.planner.a_cruise), float(x['model'])))
    wanted = plan.aTarget if controlled else x['manual']
    self.a += (wanted - self.a) * DT / 0.3
    self.v = max(self.v + self.a * DT, 0.0)
    if self.v == 0.0:
      self.a = 0.0
    self.i += 1
    return plan

  def run(self, frames, script=None, **fixed):
    for _ in range(frames):
      self.step(**{**fixed, **(script(self.i, self.v, self.a) if script else {})})
    return self

  def trace(self):
    return dict(zip(KEYS, np.array(self.log, float).T, strict=True))


# --- drives for the comparison with clean AdventurePilot --------------------------------------------------------------------
def free_road(i, v, a):
  """Engage, a set speed that changes, a model that slows, a curve, a stop, a gas override."""
  return {'enabled': i >= 20, 'set_speed': 25.0 if i < 500 else 15.0, 'personality': (i // 300) % 3, 'gas': 700 <= i < 740,
          'model': 0.6 if i < 200 else -0.8 if i < 260 else 0.3 if i < 900 else -1.2, 'stop': i > 980 and v < 1.0,
          'curvature': 0.004 if 560 <= i < 640 else 0.0, 'yaw_rate': 0.2 if 560 <= i < 640 else 0.0}


def behind_a_lead(i, v, a):
  """A lead that brakes to a stop, waits and leaves, then one that cuts in."""
  lead = float(np.interp(i, [0, 200, 350, 450, 600, 1000], [20, 20, 0, 0, 14, 22]))
  return {'gap': 45.0 if i < 700 or i >= 800 else None, 'lead_v': lead, 'model': float(np.clip(0.3 * (lead + 1 - v), -2, 1)), 'set_speed': 27.0,
          'personality': (i // 250) % 3, 'enabled': i >= 5}


def random_road(seed):
  rng, x = np.random.default_rng(seed), {}

  def script(i, v, a):
    if i % 30 == 0:
      x.update(model=float(rng.uniform(-2.0, 1.5)), curvature=float(rng.choice((0.0, 0.0, rng.uniform(-0.01, 0.01)))), personality=int(rng.integers(3)),
               set_speed=float(rng.uniform(10, 32)), stop=bool(rng.random() < 0.05), gas=bool(rng.random() < 0.08), enabled=bool(rng.random() < 0.9),
               gap=float(rng.uniform(15, 60)) if rng.random() < 0.4 else None, lead_v=float(max(v + rng.uniform(-4, 4), 0)))
    return x
  return script


DRIVES = {'free_road': (free_road, 1200), 'behind_a_lead': (behind_a_lead, 1000), 'random_0': (random_road(0), 1500), 'random_1': (random_road(1), 1500)}


def drive(name, settings=None, **kw):
  script, frames = DRIVES[name]
  return PlannerBench(settings, **kw).run(frames, script)


# --- the longitudinal controller ----------------------------------------------------------------------------------------------
def crawl(plan, *, speed, guard=False, brakes_harder=0.0, fades=False, frames=600):
  """controlsd's LongControl at 100 Hz with the Rivian's gains on a truck that brakes brakes_harder m/s^2 more than it is asked to.
  fades: only above 1 m/s, as regen goes. plan(i, v): the plan's accel. Returns request, plan, speed, integral and the guard's log bit per frame."""
  from opendbc.car.structs import car
  from openpilot.selfdrive.controls.lib.longcontrol import LongControl
  CP, CP_SP, ci = truck.build_car(truck.XNOR, alpha_long=True)
  truck._KEEP.append(ci.CC._params)
  c, cs = LongControl(CP.as_reader(), CP_SP), car.CarState.new_message()
  if guard:
    c.crawl_guard = True
  v, a, rows = speed, 0.0, []
  for i in range(frames):
    cs.vEgo, cs.aEgo, target = float(v), float(a), float(plan(i, v))
    cs.cruiseState.standstill = bool(v < 0.01)
    # the planner's own rule for stopping (drive_helpers.should_stop) is below 0.3 m/s
    out = float(c.update(True, cs, target, v < 0.3 and target < 0.1, (-3.5, 2.0)))
    rows.append((out, target, v, c.pid.i, float(getattr(c, 'crawl_guard_acted', False))))
    harder = v > 1.0 or (out < 0 and not fades)
    a += ((out - (brakes_harder if harder else 0.0)) - a) * 0.01 / 0.25
    v = max(v + a * 0.01, 0.0)
  return np.array(rows)
