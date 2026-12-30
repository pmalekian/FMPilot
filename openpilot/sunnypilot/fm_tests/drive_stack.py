"""Everything between the model and the wheel in one drive: modeld_v2's main loop, controlsd's Controls object, the car port and the
real panda code. modeld runs first, on the script's speed, signals and plan, then its messages go through the rest at 100 Hz with the
wheel free to follow. A second round gives modeld the wheel that came out of the first. For the owner's truck: angle harness and
longitudinal kit.
"""
import numpy as np

from openpilot.sunnypilot.fm_tests import modeld_bench, truck
from openpilot.sunnypilot.fm_tests.controls_bench import ControlsBench

HZ = 20
# what is on the truck (Frankie, Dec 30, 2026, after the first two drives). The saved values are at their defaults, his nine
FIRST_DRIVE = {
  'RivianEnableAngleSteering': True, 'RivianSteerTune': 5, 'FM_TorqueSmoothingNotLimit': True, 'FM_SteerController': 1, 'FM_SteerValuesApply': True,
  'FM_SmoothingMode': 1, 'FM_AngleCrawlHold': False, 'FM_HandoverMode': 1, 'FM_AngleTorqueOverlap': True, 'FM_AssistYield': True, 'FM_TurnDesire': 1,
  'FM_TurnMode': 2, 'FM_RepeatDesires': 2, 'FM_TurnStopCheck': True, 'FM_StarPilotLowSpeedCurvature': False, 'Blendful': True, 'FM_BlendfulMinSpeed': 0.6,
  'FM_BlendfulTurnRelease': True, 'FM_SetSpeedAssist': True, 'FM_SetSpeedAssistEngageGrace': True, 'FM_CrawlGuard': True, 'FM_WobbleDamping': False,
  'RivianEnhancedMads': True, 'RivianResumeEnabled': True, 'RivianAngleSteerMinSpeed': 0,
}


def script(seconds, *, v, k=0.0, plan=None, left=None, right=None, stop=None, lane=0.0, turn=None):
  """At 20 Hz, from functions of the time in s. k: the curvature the model asks for, plan: the one its plan bends with (positive
  right). lane: how far the lane's middle is to the right. turn: the model's own probability of a turn to the signaled side."""
  t = np.arange(int(seconds * HZ)) / HZ
  f = lambda x, default=0.0: np.array([float(x(a)) if callable(x) else float(default if x is None else x) for a in t])  # noqa: E731
  speed, wanted, bend = f(v), f(k), f(k if plan is None else plan)
  arc = np.maximum(speed, 0.8)[:, None] * np.linspace(0, 10, 33)
  lefts, rights = f(left) > 0, f(right) > 0
  turning = np.zeros((len(t), 2))
  turning[lefts, 0], turning[rights, 1] = f(turn)[lefts], f(turn)[rights]
  forecast = np.zeros((len(t), 4, 8))
  forecast[:, :, 1], forecast[:, :, 2], forecast[:, :, 0] = turning[:, :1], turning[:, 1:], 1 - turning.sum(1)[:, None]
  return {'t': t, 'v': speed, 'a_ego': np.gradient(speed, 1 / HZ), 'action': wanted * np.maximum(speed, 1.0) ** 2, 'plan_k': bend, 'plan_x': arc,
          'plan_y': np.clip(bend[:, None] * arc ** 2 / 2, -60, 60), 'left': lefts, 'right': rights, 'plan_stop': f(stop) > 0, 'model_stop': f(stop) > 0,
          'lane_center': f(lane), 'turn_state': turning, 'desire_pred': forecast, 'wheel': np.zeros(len(t))}


class Drive:
  """run(): the truck after the drive, .rows with controlsd's and modeld's log fields of every 100 Hz frame."""
  def __init__(self, x, settings=None, *, driver=None, hands=None, rounds=2, **kw):
    self.x, self.settings, self.driver, self.hands = x, {**FIRST_DRIVE, **(settings or {})}, driver or (lambda t: 0.0), hands or (lambda t: 0)
    for _ in range(rounds):
      self.model = modeld_bench.run({k: v for k, v in self.x.items() if k != 't'}, self.settings)
      self.drive(**kw)
      wheel = self.t.trace()['angle'][::5][:len(self.x['v'])]
      self.x = {**self.x, 'wheel': np.concatenate([wheel[:1], wheel[:-1]])}

  def drive(self, **kw):
    x, n = self.x, len(self.x['v'])
    options = {'speed': float(x['v'][0]), 'strict_rack': True, 'free_wheel': True, 'alternative_experience': 1024, 'alpha_long': True, **kw}
    self.t = t = truck.Truck(truck.DUAL, self.settings, controlsd=ControlsBench(settings=self.settings, alpha_long=True), **options)
    v = np.interp(np.arange(n * 5) / 100, x['t'], x['v'])
    accel, self.control, self.car = np.gradient(v, 0.01), [], []
    for i in range(n * 5):
      j, now = i // 5, i / 100
      t.step(speed=float(v[i]), model=self.model.model[j], model_sp=self.model.sp[j], left=bool(x['left'][j]), right=bool(x['right'][j]),
             plan_stop=bool(x['plan_stop'][j]), accel=float(accel[i]), driver=float(self.driver(now)), hands=self.hands(now))
      self.control.append(t.controlsd.logged())
      self.car.append(dict(t.ci.CS.handover_log))

  def field(self, name):
    """A log field per frame, wherever it is published."""
    if name in self.car[0]:
      return np.array([c[name] for c in self.car], float)
    if hasattr(self.control[0], name):
      return np.array([getattr(c, name) if not hasattr(getattr(c, name), 'raw') else getattr(c, name).raw for c in self.control], float)
    return np.repeat([getattr(m, name) if not hasattr(getattr(m, name), 'raw') else getattr(m, name).raw for m in self.model.sp], 5).astype(float)
