"""modeld_v2's real main() on scripted messages and a scripted clock: no camera, no GPU, no message queue. Only the network is
replaced, by outputs made from the script. What the network gets as desire and what goes out is recorded.

Like truck.py it imports only what clean AdventurePilot has, so record_stock.py can run it there.
"""
import contextlib
import math
import os
from types import SimpleNamespace
from unittest import mock

import numpy as np

os.environ.setdefault('DEV', 'CPU')

try:
  from openpilot.sunnypilot.fm_tests import truck
  from openpilot.sunnypilot.fm_tests.controls_bench import BOOT_NS, START_NS, FakeSM, clock
except ImportError:  # record_stock.py in another tree: this folder's own files
  import truck
  from controls_bench import BOOT_NS, START_NS, FakeSM, clock

DRIVE_NS, FRAME_NS = 1_000_000_000, 50_000_000
INPUTS = ('v', 'a_ego', 'wheel', 'driver', 'left', 'right', 'left_blindspot', 'right_blindspot', 'pressed', 'brake', 'invalid', 'reverse', 'standstill', 'lat',
          'plan_stop', 'model_stop')


def fill_car_state(cs, x, i):
  cs.vEgo = cs.vEgoRaw = float(x['v'][i])
  cs.aEgo, cs.standstill = float(x['a_ego'][i]), bool(x['standstill'][i])
  cs.steeringAngleDeg, cs.steeringTorque, cs.steeringPressed = float(x['wheel'][i]), float(x['driver'][i]), bool(x['pressed'][i])
  cs.leftBlinker, cs.rightBlinker = bool(x['left'][i]), bool(x['right'][i])
  cs.leftBlindspot, cs.rightBlindspot = bool(x['left_blindspot'][i]), bool(x['right_blindspot'][i])
  cs.brakePressed, cs.canValid, cs.steerFaultTemporary = bool(x['brake'][i]), not x['invalid'][i], bool(x['invalid'][i])
  cs.gearShifter = 'reverse' if x['reverse'][i] else 'drive'


def save_car(params, harness=truck.DUAL, change=None):
  """CarParams and CarParamsSP in the store, as card leaves them for modeld and controlsd."""
  from openpilot.cereal import custom
  CP, CP_SP, CI = truck.build_car(harness)
  truck._KEEP.append(CI.CC._params)
  if change is not None:
    change(CP)
  params.put('CarParams', CP.to_bytes(), block=True)
  params.put('CarParamsSP', custom.CarParamsSP.new_message(flags=int(CP_SP.flags), safetyParam=int(CP_SP.safetyParam)).to_bytes(), block=True)
  return CP


class _End(Exception):
  pass


def run(x, settings=None, *, harness=truck.DUAL, change_cp=None, action=True, on_frame=None):
  """One pass over the 20 Hz script x: INPUTS plus `action` (the network's lateral acceleration), plan_x / plan_y (33 points),
  desire_pred (4 x 8) and plan_k (the plan's yaw rate as a curvature, 1/m, positive right). Missing inputs are 0 / False, lat True.
  lane_center: how far the lane's middle is to the right of the truck; turn_state: the network's own P(turn left), P(turn right).
  Optional: line_probs (n x 2), how sure it is of the left and right line, and curb (n), m to the right road edge, nan = not sure of one.
  action False: a model without the `action` output. on_frame(i, params): before frame i.
  Returns per frame: desire (what the network was given), and the modelV2 / modelDataV2SP messages."""
  import openpilot.cereal.messaging as messaging
  from openpilot.cereal import log
  from openpilot.sunnypilot.modeld_v2 import modeld
  n = len(x['v'])
  x = {**{k: np.zeros(n) for k in INPUTS}, 'lat': np.ones(n, bool), 'standstill': np.asarray(x['v']) < 0.01, 'action': np.zeros(n),
       'lane_center': np.zeros(n), 'plan_k': np.zeros(n), 'turn_state': np.zeros((n, 2)),
       'desire_pred': np.tile(np.eye(8)[0], (n, 4, 1)), **x}
  if 'plan_x' not in x:
    x['plan_x'] = np.maximum(np.asarray(x['v'], dtype=float), 0.8)[:, None] * np.linspace(0, 10, 33)
    x['plan_y'] = np.zeros((n, 33))
  params = truck.write_settings(settings or {})
  truck._KEEP.append(params)
  save_car(params, harness, change_cp)
  at, given, sent = [-1], [], {'modelV2': [], 'modelDataV2SP': [], 'drivingModelData': []}
  now = lambda: START_NS + max(at[0], 0) * FRAME_NS  # noqa: E731

  class SM(FakeSM):
    def __init__(self, services):
      super().__init__(messaging, services)
      self.frame = -1

    def update(self, timeout=0):
      at[0] += 1
      if at[0] >= n:
        raise _End
      i, self.frame = at[0], at[0]
      if on_frame is not None:
        on_frame(i, params)
      for service in self:
        self.logMonoTime[service], self.recv_time[service] = now(), now() * 1e-9
      fill_car_state(self['carState'], x, i)
      self['carControl'].latActive = bool(x['lat'][i])
      self['deviceState'].started, self['deviceState'].startedMonoTime = True, DRIVE_NS
      self['controlsState'].curvature = -math.radians(float(x['wheel'][i])) / 15.2 / 3.08
      self['lateralDelay'].lateralDelay = 0.3
      if 'longitudinalPlan' in self:
        v, stop, plan = float(x['v'][i]), bool(x['plan_stop'][i]), self['longitudinalPlan']
        plan.shouldStop, plan.speeds, plan.modelMonoTime = stop, [v, max(0.0, v - 1.0) if stop else v + 1.0], now()
      self['extrinsicsCalibration'].height, self['extrinsicsCalibration'].rpyCalib = [1.22], [0.0, 0.0, 0.0]
      self['deviceState'].deviceType, self['narrowRoadCameraState'].sensor = 'mici', 'os04c10'
      self.updated['extrinsicsCalibration'] = i == 0

  class Camera:
    width, height, buffer_len, stride = 1344, 760, 4, 1344

    def __init__(self, *_):
      self.frame_id = 0

    @staticmethod
    def available_streams(*_, **__):
      return [modeld.VisionStreamType.VISION_STREAM_NARROW_ROAD]

    def connect(self, _):
      return True

    def recv(self):
      self.frame_id += 1
      self.timestamp_sof = self.frame_id * FRAME_NS
      self.timestamp_eof = START_NS + (self.frame_id - 1) * FRAME_NS + BOOT_NS
      return object()

  class Network(modeld.ModelState):
    vision_input_names, desire_key = ['img', 'big_img'], 'desire'

    def __init__(self, cam_w, cam_h, chestnut=False):
      modeld.ModelStateBase.__init__(self)
      self.generation, self.LAT_SMOOTH_SECONDS, self.LONG_SMOOTH_SECONDS = 12, 0.0, 0.3
      self.MIN_LAT_CONTROL_SPEED, self.PLANPLUS_CONTROL = 0.3, 1.0
      self.chestnut, self.constants, self.numpy_inputs = False, modeld.ModelConstants(), {'desire': np.zeros(8, np.float32)}
      self.adapter = SimpleNamespace(input_queues={'desire_q': np.zeros((100, 1, 8))}, _vision_input_names=[])

    def run(self, bufs, transforms, inputs, after=None):
      i, desire = at[0], inputs['desire']
      given.append(int(np.argmax(desire)) if desire.any() else 0)
      f = lambda *shape, fill=0.0: np.full((1, *shape), fill, np.float32)  # noqa: E731
      plan, lines = f(33, 15), f(4, 33, 2)
      plan[0, :, 0], plan[0, :, 1], plan[0, :, 3] = x['plan_x'][i], x['plan_y'][i], max(float(x['v'][i]), 0.8)
      plan[0, :, 14] = float(x['plan_k'][i]) * plan[0, :, 3]
      lines[0, :, :, 0] = np.array([-5.4, -1.8, 1.8, 5.4])[:, None] + x['lane_center'][i]
      state = f(8)
      state[0, 1:3] = x['turn_state'][i]
      state[0, 0] = 1.0 - state[0, 1:3].sum()
      out = {'plan': plan, 'plan_stds': f(33, 15, fill=1.0), 'lane_lines': lines, 'lane_lines_stds': f(4, 33, 2, fill=0.1), 'lane_lines_prob': f(8, fill=0.9),
             'road_edges': f(2, 33, 2), 'road_edges_stds': f(2, 33, 2, fill=1.0), 'lead': f(3, 6, 4), 'lead_stds': f(3, 6, 4, fill=1.0), 'lead_prob': f(3),
             'desire_state': state, 'desire_pred': np.asarray(x['desire_pred'][i], np.float64).reshape(1, 4, 8), 'meta': f(55, fill=0.01), 'pose': f(6),
             'pose_stds': f(6, fill=1.0), 'wide_from_device_euler': f(3), 'wide_from_device_euler_stds': f(3, fill=1.0), 'road_transform': f(6),
             'road_transform_stds': f(6, fill=1.0)}
      if 'line_probs' in x:
        out['lane_lines_prob'][0, [3, 5]] = x['line_probs'][i]
      if 'curb' in x and np.isfinite(x['curb'][i]):
        out['road_edges'][0, 1, :, 0], out['road_edges_stds'][0, 1] = x['curb'][i], 0.3
      if action:
        out['action'] = np.array([[x['action'][i], -1.0 if x['model_stop'][i] else 0.5]], np.float32)
      return out

    def get_action_from_model(self, model_output, *args, **kw):
      result = super().get_action_from_model(model_output, *args, **kw)
      return log.ModelDataV2.Action(desiredCurvature=result.desiredCurvature, desiredAcceleration=result.desiredAcceleration,
                                     shouldStop=bool(x['model_stop'][at[0]]))

  publisher = SimpleNamespace(send=lambda service, msg: sent.get(service, []).append(msg.to_bytes()))
  with clock(now), mock.patch.multiple(modeld, VisionIpcClient=Camera, SubMaster=SM, PubMaster=lambda _: publisher, ModelState=Network,
                                       config_realtime_process=lambda *_: None, setproctitle=lambda *_: None), contextlib.suppress(_End):
    modeld.main()
  read = lambda service: [getattr(messaging.log_from_bytes(b), service) for b in sent[service]]  # noqa: E731
  return SimpleNamespace(desire=np.array(given), model=read('modelV2'), sp=read('modelDataV2SP'), driving=read('drivingModelData'),
                         curvature=np.array([m.action.desiredCurvature for m in read('modelV2')]))
