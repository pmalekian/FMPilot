"""torqued's real main() on scripted drives: what it publishes, what it saves and what the next drive restores. Like truck.py it
imports only what clean AdventurePilot has, so record_stock.py can run it there."""
import contextlib
import time
from types import SimpleNamespace
from unittest import mock

import numpy as np

try:
  from openpilot.sunnypilot.fm_tests import truck
  from openpilot.sunnypilot.fm_tests.controls_bench import FakeSM
  from openpilot.sunnypilot.fm_tests.modeld_bench import save_car
except ImportError:  # record_stock.py in another tree: this folder's own files
  import truck
  from controls_bench import FakeSM
  from modeld_bench import save_car

START = 100.0  # s


class _End(Exception):
  pass


def drive(settings=None, *, harness=truck.DUAL, seconds=60, factor=2.6, friction=0.08, seed=0, speed=22.0):
  """One drive at 20 Hz on a truck that gives `factor` m/s^2 for a torque of 1, with friction, curving left and right. Returns the
  published messages. What it saves stays in the store, for the next drive."""
  import openpilot.cereal.messaging as messaging
  from openpilot.common.params import Params
  from openpilot.selfdrive.locationd import torqued
  params = truck.write_settings(settings or {})
  truck._KEEP.append(params)
  save_car(params, harness)
  sent, frames, rng, kept_put = [], int(seconds * 20), np.random.default_rng(seed), Params.put
  new_rng = np.random.default_rng

  class SM(FakeSM):
    def __init__(self, services, poll=None):
      super().__init__(messaging, services)
      self.frame, self.updated = -1, dict.fromkeys(services, True)
      self['extrinsicsCalibration'].rpyCalib, self['extrinsicsCalibration'].calStatus = [0.0, 0.0, 0.0], 'calibrated'
      self['lateralDelay'].lateralDelay = 0.0

    def update(self, timeout=0):
      self.frame += 1
      if self.frame >= frames:
        raise _End
      t = START + self.frame / 20
      for service in self:
        self.logMonoTime[service] = int(t * 1e9)
      torque = 0.45 * np.sin(t / 3.1) * (0.6 + 0.4 * np.sin(t / 17))
      lateral = torque * factor + friction * factor * np.sign(np.cos(t / 3.1)) + rng.normal(0, 0.03)
      self['carControl'].latActive = True
      self['carOutput'].actuatorsOutput.torque = float(-torque)
      self['carState'].vEgo, self['carState'].steeringPressed = speed, False
      motion = self['deviceMotion']
      motion.timestamp, motion.inputsOK, motion.sensorsOK, motion.posenetOK = int(t * 1e9), True, True, True
      for part in (motion.angularVelocityDevice, motion.orientationNED, motion.velocityDevice, motion.accelerationDevice):
        part.valid = True
      motion.angularVelocityDevice.z = float(lateral / speed)

  fixed = mock.patch.object(time, 'monotonic', lambda: START), mock.patch.object(time, 'monotonic_ns', lambda: int(START * 1e9))
  publisher = SimpleNamespace(send=lambda service, msg: sent.append(msg.lateralTorqueParameters.as_reader()))
  with (fixed[0], fixed[1], mock.patch.object(messaging, 'SubMaster', SM), mock.patch.object(messaging, 'PubMaster', lambda _: publisher),
        mock.patch.object(np.random, 'default_rng', lambda *_: new_rng(seed)),  # torqued fits a random sample of its points
        mock.patch.object(torqued, 'config_realtime_process', lambda *_: None),
        # saved at once: the real one hands it to a thread
        mock.patch.object(Params, 'put', lambda self, key, value, block=False: kept_put(self, key, value, block=True)), contextlib.suppress(_End)):
    torqued.main()
  kept_put(params, 'CarParamsPrevRoute', params.get('CarParams'), block=True)  # manager does this when the drive ends
  return sent


def learned(message):
  return (message.latAccelFactorFiltered, message.latAccelOffsetFiltered, message.frictionCoefficientFiltered, message.totalBucketPoints, message.decay)
