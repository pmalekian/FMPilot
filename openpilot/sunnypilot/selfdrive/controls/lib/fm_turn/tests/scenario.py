"""Shared by the Turn Assist vector generator (StarPilot 546ad3b68) and the parity tests: scripted scenarios and the
100 Hz / 20 Hz loop that feeds TurnIntent, SignalTurnEvidence, TurnUnlock and TorqueTurnAssist the way modeld and
controlsd do. The classes come from the caller, so both sides run exactly the same frames. Only numpy, no repo imports.

The wheel follows the script, not the output: a parity check, not a drive.
"""
import math
from types import SimpleNamespace as NS

import numpy as np

MPH = 0.44704
START_NS = 100_000_000_000
DRIVE_NS = 1_000_000_000
BOOT_OFFSET_NS = 5_000_000_000
STEP_NS, MODEL_STEPS = 10_000_000, 5
HARD_CONFIRM = 0.003  # CURVATURE_HOLD_CONFIRM_MIN
NONE, TURN_LEFT, TURN_RIGHT, LANE_LEFT, LANE_RIGHT = 0, 1, 2, 3, 4  # log.Desire


def track(t, *points):
  """Piecewise linear through (time, value)."""
  return np.interp(t, [p[0] for p in points], [p[1] for p in points])


def on(t, *spans):
  out = np.zeros(len(t), bool)
  for a, b in spans:
    out |= (t >= a) & (t < b)
  return out


def base(seconds):
  t = np.arange(int(seconds * 100)) / 100
  z, f = np.zeros(len(t)), np.zeros(len(t), bool)
  return t, {'v': z + 10.0, 'wheel': z.copy(), 'request': z.copy(), 'plan_k': z.copy(), 'turn_prob': z.copy(), 'opposite': z.copy(), 'lane_prob': z.copy(),
                 'left': f.copy(), 'right': f.copy(), 'left_blindspot': f.copy(), 'right_blindspot': f.copy(), 'pressed': f.copy(),
                 'driver': z.copy(), 'brake': f.copy(),
                 'stop': f.copy(), 'model_stop': f.copy(), 'lat': ~f, 'lane_change': f.copy(), 'invalid': f.copy()}


def mirrored(x):
  """The same drive to the other side."""
  y = dict(x)
  y['left'], y['right'] = x['right'], x['left']
  y['left_blindspot'], y['right_blindspot'] = x['right_blindspot'], x['left_blindspot']
  for k in ('wheel', 'request', 'plan_k', 'driver'):
    y[k] = -x[k]
  return y


# All to the left: curvature positive right, wheel and driver torque positive left.
def stop_then_turn():
  """Signal 5 s before a stop, plan asking to stop, 2 s standing, then the turn. The usual one."""
  t, x = base(20)
  x['v'] = track(t, (0, 9), (3, 9), (7, 0), (9, 0), (12, 3.5), (15, 5), (20, 9))
  x['left'] = on(t, (2, 16))
  x['stop'] = x['model_stop'] = on(t, (3.5, 9.2))
  x['turn_prob'] = track(t, (0, 0), (2, .3), (4, .7), (13, .9), (15, .3), (16, 0))
  x['request'] = -track(t, (0, 0), (9, 0), (10, .006), (12, .06), (14, .08), (16, 0), (20, 0))
  x['plan_k'] = -track(t, (0, 0), (8, .02), (9.5, .08), (14, .1), (16, 0), (20, 0))
  x['wheel'] = track(t, (0, 0), (9.5, 0), (12, 120), (14, 300), (16.5, 10), (20, 0))
  return x


def stop_flicker():
  """The stop request flickers while pulling away; the signal stays on through a second stop after the turn."""
  t, x = base(24)
  x['v'] = track(t, (0, 6), (3, 0), (4, 0), (8, 4), (12, 5), (15, 0), (17, 0), (20, 5), (24, 8))
  x['left'] = on(t, (1, 22))
  x['stop'] = on(t, (1.5, 4.2), (4.5, 4.7), (13, 17.1))
  x['model_stop'] = on(t, (1.6, 4.4), (13.1, 17.0))
  x['turn_prob'] = track(t, (0, .1), (4, .8), (11, .8), (12, .1), (24, .1))
  x['request'] = -track(t, (0, 0), (4, 0), (6, .03), (8, .09), (11, .06), (13, 0), (24, 0))
  x['plan_k'] = -track(t, (0, 0), (3, .05), (10, .1), (13, 0), (24, 0))
  x['wheel'] = track(t, (0, 0), (5, 5), (9, 330), (12, 20), (24, 0))
  return x


def rolling_turn():
  """No stop: 12 to 4 m/s, turning in without ever reaching a crawl, plan tightening."""
  t, x = base(16)
  x['v'] = track(t, (0, 13), (3, 12), (7, 3.6), (8, 3.5), (12, 4.2), (16, 9))
  x['left'] = on(t, (2, 13))
  x['turn_prob'] = track(t, (0, .1), (4, .65), (6, .85), (12, .9), (13, .2), (16, 0))
  x['request'] = -track(t, (0, 0), (6.5, 0), (7.5, .004), (9, .009), (10, .02), (11, .05), (12.5, .03), (13.5, 0), (16, 0))
  x['plan_k'] = -track(t, (0, 0), (6, .02), (8, .06), (11, .12), (13, .02), (14, 0), (16, 0))
  x['wheel'] = track(t, (0, 0), (7, 4), (9, 45), (11, 200), (13.5, 10), (16, 0))
  return x


def pause_in_turn():
  """Slows inside the turn and resumes: the resume ramp."""
  t, x = base(16)
  x['v'] = track(t, (0, 8), (3, 4), (5, 1.2), (6, 1.0), (10, 3.8), (13, 5), (16, 8))
  x['left'] = on(t, (1, 13.5))
  x['turn_prob'] = track(t, (0, .4), (2, .8), (12, .9), (13, .2), (16, 0))
  x['request'] = -track(t, (0, 0), (2, .01), (4, .03), (6, .025), (9, .04), (11, .07), (13, .02), (14, 0), (16, 0))
  x['plan_k'] = -track(t, (0, .02), (3, .09), (11, .12), (13, .02), (16, 0))
  x['wheel'] = track(t, (0, 0), (4, 100), (6, 90), (11, 260), (14, 10), (16, 0))
  return x


def signal_without_turn():
  """Signals and goes straight: no forecast, no curve (pulling over, a late lane change)."""
  t, x = base(14)
  x['v'] = track(t, (0, 12), (5, 8), (14, 7))
  x['left'] = on(t, (2, 10))
  x['turn_prob'] = np.full(len(t), .05)
  x['lane_prob'] = track(t, (0, 0), (6, 0), (6.5, .5), (9, .5), (9.5, 0), (14, 0))
  return x


def model_leans_the_other_way():
  t, x = base(10)
  x['v'] = track(t, (0, 6), (10, 5))
  x['left'] = on(t, (1.5, 8))
  x['opposite'] = np.full(len(t), .5)
  return x


def blind_spot():
  """A car in the blind spot when the signal comes on, gone, and back in the turn."""
  t, x = base(14)
  x['v'] = track(t, (0, 8), (4, 3), (6, .5), (7, .5), (11, 4), (14, 6))
  x['left'] = on(t, (1.5, 12))
  x['left_blindspot'] = on(t, (1, 4), (8, 8.6))
  x['right_blindspot'] = on(t, (5, 14))
  x['turn_prob'] = track(t, (0, .7), (10, .9), (12, .1), (14, 0))
  x['request'] = -track(t, (0, 0), (6, .001), (8, .008), (10, .04), (12, .01), (14, 0))
  x['plan_k'] = -track(t, (0, .02), (6, .06), (10, .1), (13, 0), (14, 0))
  x['wheel'] = track(t, (0, 0), (7, 5), (10, 150), (13, 5), (14, 0))
  return x


def hazards():
  """Both blinkers, then one, then the other."""
  t, x = base(12)
  x['v'] = np.full(len(t), 5.0)
  x['left'], x['right'] = on(t, (1.5, 6)), on(t, (3, 9))
  x['turn_prob'] = np.full(len(t), .7)
  return x


def fast_signal():
  """20 to 31 mph: needs the forecast and braking; the driver pressing above 20 mph holds it off."""
  t, x = base(14)
  x['v'] = track(t, (0, 14.5), (4, 13), (8, 9.2), (11, 8), (14, 7.5))
  x['left'] = on(t, (1.5, 12))
  x['turn_prob'] = track(t, (0, .3), (3, .55), (4, .7), (14, .8))
  x['pressed'] = on(t, (5, 6.5), (10, 11))
  x['driver'] = np.where(x['pressed'], 1.8, 0.0)
  return x


def long_wait():
  """Signal on for 11 s at walking pace before the turn starts: a repeat falls due every 3 s until the wheel is round."""
  t, x = base(20)
  x['v'] = track(t, (0, 7), (3, 4), (12, 3.2), (16, 4), (20, 7))
  x['left'] = on(t, (1.5, 17))
  x['turn_prob'] = track(t, (0, .1), (11, .3), (13, .8), (16, .3), (20, 0))
  x['request'] = -track(t, (0, 0), (11, .002), (13, .04), (15, .08), (17, 0), (20, 0))
  x['plan_k'] = -track(t, (0, 0), (10, .01), (13, .09), (16, .02), (17, 0), (20, 0))
  x['wheel'] = track(t, (0, 0), (5, 0), (6, 40), (7, 40), (8, 0), (12, 8), (15, 320), (17, 10), (20, 0))
  return x


def driver_confirms():
  """The driver starts the turn by hand and lets go; later winds the wheel past what the model asks."""
  t, x = base(16)
  x['v'] = track(t, (0, 5), (2, .6), (4, .7), (9, 3.4), (13, 4.2), (16, 6))
  x['left'] = on(t, (1.5, 14))
  x['pressed'] = on(t, (4, 5.2), (9, 12))
  x['driver'] = np.where(x['pressed'], 2.2, 0.0)
  x['turn_prob'] = track(t, (0, .2), (4, .7), (13, .9), (16, 0))
  x['request'] = -track(t, (0, 0), (4, .01), (7, .07), (9, .03), (12, .02), (14, 0), (16, 0))
  x['plan_k'] = -track(t, (0, .02), (5, .08), (12, .1), (14, 0), (16, 0))
  x['wheel'] = track(t, (0, 0), (4, 10), (6, 120), (9, 180), (12, 380), (15, 10), (16, 0))
  return x


def interrupted():
  """Lateral dropped, a brake press, a fault frame and a lane change, each inside a turn."""
  t, x = base(16)
  x['v'] = track(t, (0, 4), (2, .5), (3, .5), (9, 3.8), (16, 4.2))
  x['left'] = on(t, (1.2, 14))
  x['lat'] = ~on(t, (4, 4.5))
  x['brake'] = on(t, (6, 6.4))
  x['invalid'] = on(t, (8, 8.1))
  x['lane_change'] = on(t, (10, 11))
  x['turn_prob'] = track(t, (0, .5), (3, .8), (13, .9), (16, 0))
  x['request'] = -track(t, (0, 0), (3, .004), (5, .012), (8, .03), (12, .05), (14, 0), (16, 0))
  x['plan_k'] = -track(t, (0, .02), (3, .07), (12, .11), (14, 0), (16, 0))
  x['wheel'] = track(t, (0, 0), (4, 15), (8, 90), (12, 200), (15, 5), (16, 0))
  return x


SCRIPTS = (stop_then_turn, stop_flicker, rolling_turn, pause_in_turn, signal_without_turn, model_leans_the_other_way, blind_spot, hazards,
           fast_signal, long_wait, driver_confirms, interrupted)
# (hint on the signal alone, repeat, automatic initiation)
SETTINGS = {'on_signal': (True, False, True), 'repeat': (True, True, True), 'forecast': (False, False, True), 'forecast_repeat': (False, True, True),
            'manual': (True, False, False)}


def script(name):
  side = name.removeprefix('right_')
  x = next(f for f in SCRIPTS if f.__name__ == side)()
  return x if side == name else mirrored(x)


NAMES = tuple(prefix + f.__name__ for f in SCRIPTS for prefix in ('', 'right_'))


class SubMaster(dict):
  """The slice of SubMaster the code reads."""
  SERVICES = ('carState', 'carControl', 'deviceState', 'longitudinalPlan', 'modelV2')

  def __init__(self):
    self.valid, self.alive = dict.fromkeys(self.SERVICES, True), dict.fromkeys(self.SERVICES, True)
    self.logMonoTime, self.recv_time = {}, {}

  def put(self, service, message, now_ns):
    self[service], self.logMonoTime[service], self.recv_time[service] = message, now_ns, now_ns * 1e-9


def forecast(x, i):
  """desirePrediction: 4 horizons of 8, each summing to 1. In float32, like everything modelV2 carries: several checks sit
  right on a scripted value."""
  left = bool(x['left'][i]) or not x['right'][i]
  turn, away, lane = float(x['turn_prob'][i]), float(x['opposite'][i]), float(x['lane_prob'][i])
  row = [0.0] * 8
  row[TURN_LEFT if left else TURN_RIGHT] = turn
  row[TURN_RIGHT if left else TURN_LEFT] = away * (1 - turn)
  row[LANE_LEFT if left else LANE_RIGHT] = lane * (1 - turn) * (1 - away)
  row[NONE] = 1.0 - sum(row)
  return np.float32(row).tolist() * 4


def plan_path(curvature, speed):
  """33 points over 10 s of the model's path: an arc, y positive right like curvature."""
  s = max(speed, 0.8) * np.linspace(0, 10, 33) + np.linspace(0, 6, 33)
  if abs(curvature) < 1e-6:
    return np.float32(s).tolist(), (0.0 * s).tolist()
  heading = np.clip(s * curvature, -1.6, 1.6)
  return np.float32(np.sin(heading) / curvature).tolist(), np.float32((1 - np.cos(heading)) / curvature).tolist()


def run(x, modules, *, turn_assist=True):
  """One drive. modules: intent (TurnIntent), unlock (TurnUnlock), assist (TorqueTurnAssist), vm, gear ('drive'),
  lane_state(bool), observe(intent, sm, model, **timing), automatic(now_ns, signaling, maneuver) and clock(now_ns), which
  sets what the code under test reads as time. Everything StarPilot's modeld.py and controlsd.py do around the classes is
  repeated here; TurnUnlock is fed lateral as off at a stop, as it was on StarPilot's Rivian."""
  n = len(x['v'])
  accel = np.gradient(x['v'], 0.01)
  out = {k: np.zeros(n) for k in ('unlocked', 'curvature', 'added', 'torque', 'limited')}
  out |= {k: np.zeros(n // MODEL_STEPS + 1) for k in ('desire', 'evidence')}
  sm, m = SubMaster(), modules
  vm_params = NS(roll=0.0, angleOffsetDeg=0.0, steerRatio=15.2, stiffnessFactor=1.0)
  model = None
  for i in range(n):
    now = START_NS + i * STEP_NS
    m.clock(now)
    v, k = float(np.float32(x['v'][i])), i // MODEL_STEPS
    standstill = v < 0.01
    moving = not (standstill or v <= 0.3)
    lat = bool(x['lat'][i]) and moving
    cs = NS(vEgo=v, vEgoRaw=v, aEgo=float(np.float32(accel[i])), standstill=standstill, leftBlinker=bool(x['left'][i]), rightBlinker=bool(x['right'][i]),
            leftBlindspot=bool(x['left_blindspot'][i]), rightBlindspot=bool(x['right_blindspot'][i]), steeringPressed=bool(x['pressed'][i]),
            steeringTorque=float(x['driver'][i]), steeringAngleDeg=float(np.float32(x['wheel'][i])), steeringRateDeg=0.0, brakePressed=bool(x['brake'][i]),
            gasPressed=False, canValid=not x['invalid'][i], canTimeout=False, steeringDisengage=False, steerFaultTemporary=bool(x['invalid'][i]),
            steerFaultPermanent=False, gearShifter=m.gear)
    sm.put('carState', cs, now)
    sm.put('carControl', NS(latActive=lat), now)
    sm.put('deviceState', NS(started=True, startedMonoTime=DRIVE_NS), now)
    stop = bool(x['stop'][i])
    if i % MODEL_STEPS == 0:
      sm.put('longitudinalPlan', NS(shouldStop=stop, speeds=[v, max(0.0, v - 1.0) if stop else v + 1.0], modelMonoTime=now), now)
      was_stopping = bool(x['model_stop'][max(i - MODEL_STEPS, 0)])
      out['desire'][k] = int(m.intent.select(sm, now, LANE_LEFT if x['lane_change'][i] else NONE, supported=True, model_stop=was_stopping))
      px, py = plan_path(float(x['plan_k'][i]), v)
      state = m.lane_state(bool(x['lane_change'][i]))
      model = NS(timestampEof=now + BOOT_OFFSET_NS, frameId=k + 1, position=NS(x=px, y=py),
                 action=NS(shouldStop=bool(x['model_stop'][i]), desiredCurvature=float(np.float32(x['request'][i]))),
                 meta=NS(desirePrediction=forecast(x, i), laneChangeState=state))
      sm.put('modelV2', model, now)
      out['evidence'][k] = m.observe(m.intent, sm, model, model_ns=now, now_ns=now, now_boot_ns=now + BOOT_OFFSET_NS, lane_change_state=state)

    # controlsd (StarPilot 546ad3b68 controlsd.py state_control)
    direction = int(cs.rightBlinker) - int(cs.leftBlinker)
    measured = -m.vm.calc_curvature(math.radians(cs.steeringAngleDeg), v, 0.0)
    valid = cs.canValid and not cs.steerFaultTemporary
    if not valid:
      m.unlock.reset()
    unlocked = m.unlock.sample(cs, valid=valid, lateral_active=lat, curvature=measured,
                               driver_confirmed=bool(direction and not standstill and cs.steeringPressed and cs.steeringTorque * direction < 0 and
                                                     measured * direction > HARD_CONFIRM))
    automatic = m.automatic(now, bool(cs.leftBlinker or cs.rightBlinker), bool(x['lane_change'][i]))
    resume = m.unlock.slow_turn or m.unlock.measured_turn
    ready = m.unlock.permits(unlocked=unlocked or resume, automatic=automatic, lateral_ready=lat and not cs.steeringPressed,
                             stopping=model.action.shouldStop or sm['longitudinalPlan'].shouldStop, driver_braking=cs.brakePressed,
                             blindspot=cs.leftBlindspot if direction < 0 else cs.rightBlindspot)
    ramps = bool(automatic and turn_assist and v > 0.1 * MPH)
    admitted, request = ready and unlocked, model.action.desiredCurvature
    if m.unlock.departure:
      request = m.unlock.departure_curvature(cs, model, request, admitted=bool(admitted and ramps))
    admitted = admitted and not m.unlock.rolling_turn
    if resume or m.unlock.resume_count:
      request = m.unlock.resume_curvature(cs, model, request, admitted=bool(ready and ramps and request == model.action.desiredCurvature))
    out['unlocked'][i], out['curvature'][i] = unlocked, request

    # the torque controller's place: a plain proportional request, in the controller's internal sign (positive right)
    internal = max(-1.4, min(1.4, 6.0 * (request - measured)))
    if turn_assist and lat and admitted and direction * request > 0.0:
      before, internal = internal, m.assist.apply(cs, m.vm, vm_params, request, internal, 1.5)
      out['added'][i] = internal - before
    out['torque'][i] = -internal
    out['limited'][i] = m.assist.driver_limit(lat, cs, m.vm, vm_params, request, -internal) if turn_assist else -internal
  return out
