"""FM Pilot: Go Offroad in Park on the Rivian R1 Gen 1 (tesla_park.py), whose ignition stays on in Park."""
from types import SimpleNamespace as NS

import pytest

from opendbc.can import CANPacker
from opendbc.car.rivian.tests.test_fm_angle_harness import car_params
from openpilot.common.params import Params
from openpilot.starpilot.drive_state.resolver import Mode
from openpilot.starpilot.drive_state.tests.test_tesla_park import TICK, Harness

PACKER = CANPacker('rivian_primary_actuator')


def gear(value, counter, bus=0, bad=False):
  address, data, _ = PACKER.make_can_msg('VDM_PropStatus', bus, {'VDM_PropStatus_Counter': counter % 15, 'VDM_Prndl_Status': value})
  data = bytes([data[0] ^ bad]) + data[1:]
  return NS(address=address, src=bus, dat=data)


class Rivian(Harness):
  def __init__(self, monkeypatch, mode=1, gen2=False, **kwargs):
    super().__init__(monkeypatch, **kwargs)
    self.params.get.return_value = car_params(mode, gen2=gen2).to_bytes()
    self.counter = 0

  def drive(self, value, ticks=1, pandas=('noOutput', 'noOutput'), **kwargs):
    for _ in range(ticks):
      self.now += TICK
      frames = []
      for _ in range(5):  # 50 Hz message, 10 Hz loop
        self.counter += 1
        frames.append(gear(value, self.counter, **kwargs))
      self.frames.append(NS(valid=True, logMonoTime=self.now, can=frames))
      mode = self.owner.effective_mode(Mode.AUTO, started=False, ignition=True, panda_current=True,
                                       pandas=[NS(safetyModel=model, controlsAllowed=False) for model in pandas])
    return mode

  def park_rivian(self):
    for _ in range(100):
      assert self.step() == Mode.AUTO
    assert self.step() == Mode.OFFROAD


@pytest.mark.parametrize('mode', [0, 1, 2])
@pytest.mark.parametrize('value', [2, 3, 4])
def test_ten_seconds_in_park_then_shifting_out_returns_to_auto(monkeypatch, mode, value):
  h = Rivian(monkeypatch, mode=mode)
  h.park_rivian()
  assert h.drive(1, ticks=600) == Mode.OFFROAD  # a minute sitting in Park
  assert h.drive(value) == Mode.AUTO


def test_short_park_stays_onroad(monkeypatch):
  h = Rivian(monkeypatch)
  for _ in range(5):
    for _ in range(90):
      assert h.step() == Mode.AUTO
    h.car_state.gearShifter = 'drive'
    assert h.step() == Mode.AUTO
    h.car_state.gearShifter = 'park'


@pytest.mark.parametrize('block', ['disabled', 'gen2', 'engaged', 'steering', 'moving', 'reverse', 'invalid_can'])
def test_only_a_parked_disengaged_gen1_enters(monkeypatch, block):
  h = Rivian(monkeypatch, gen2=block == 'gen2', enabled=block != 'disabled')
  h.selfdrive.enabled = block == 'engaged'
  h.control.latActive = block == 'steering'
  h.car_state.standstill = block != 'moving'
  h.car_state.canValid = block != 'invalid_can'
  if block == 'reverse':
    h.car_state.gearShifter = 'reverse'
  for _ in range(150):
    assert h.step() == Mode.AUTO


def test_bad_or_foreign_gear_frames_do_not_wake(monkeypatch):
  h = Rivian(monkeypatch)
  h.park_rivian()
  assert h.drive(4, bad=True) == Mode.OFFROAD
  assert h.drive(4, bus=1) == Mode.OFFROAD
  assert h.drive(4, pandas=('rivian', 'noOutput')) == Mode.OFFROAD  # the pandas haven't left the drive yet
  assert h.drive(4, pandas=('noOutput', 'silent')) == Mode.AUTO


def test_lost_gear_message_returns_to_normal(monkeypatch):
  h = Rivian(monkeypatch)
  h.park_rivian()
  assert h.drive(1) == Mode.OFFROAD
  for _ in range(49):
    assert h.step(started=False) == Mode.OFFROAD
  assert h.step(started=False) == Mode.AUTO


def test_a_forced_choice_wins(monkeypatch):
  h = Rivian(monkeypatch)
  h.park_rivian()
  assert h.step(mode=Mode.ONROAD, started=False) == Mode.ONROAD
  assert h.step(mode=Mode.OFFROAD, started=False) == Mode.OFFROAD


@pytest.mark.parametrize('gen2', [False, True])
def test_settings_row(tmp_path, gen2):
  from openpilot.starpilot.ui.tesla_screen_feature import PARK_KEY, TeslaScreenFeature
  cp = car_params(1, gen2=gen2)
  params = Params(str(tmp_path))
  owner = NS(params=params, authority=lambda _group: True, vehicle_params=lambda: cp, vehicle_fingerprint=lambda: cp.carFingerprint)
  rows = TeslaScreenFeature(owner).rows(parked=True)
  assert [row.key for row in rows] == ([] if gen2 else [PARK_KEY])
  if rows:
    assert rows[0].value == 'Off' and rows[0].available and '10 seconds' in rows[0].reason
