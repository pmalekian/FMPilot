"""The owner's truck: the dual-intercept angle harness and the longitudinal upgrade kit together. The kit's messages come in on the
comma's main port (bus 1), away from the red panda's buses 4-6. What he relies on: openpilot longitudinal, the scroll wheel that
changes the driving personality, the +/- buttons and the blind spot signals. Checked on his own logs too (TESTING-NOTES.md).
"""
import numpy as np
import pytest

from opendbc.can import CANPacker
from opendbc.sunnypilot.car.rivian.values import RivianFlagsSP
from openpilot.sunnypilot.fm_tests import truck
from openpilot.sunnypilot.fm_tests.test_closed_loop import TUNES, check, own_params, settings  # noqa: F401

LONG_KIT = {0x131a: 7, 0x1350: 4}  # WheelButtons_Fwd, BSM_BlindSpotIndicator_Fwd


@pytest.fixture(params=[truck.DUAL, truck.XNOR])
def harness(request, monkeypatch):
  plain = truck.fingerprint

  def with_kit(name):
    fp = plain(name)
    fp[1].update(LONG_KIT)
    return fp
  monkeypatch.setattr(truck, 'fingerprint', with_kit)
  return request.param


class KitTruck(truck.Truck):
  kit = {}

  def _can(self, **kw):
    if not hasattr(self, 'kit_packer'):
      self.kit_packer = CANPacker('rivian_park_assist_can')
    k = {'scroll': 0, 'plus': False, 'minus': False, 'blind_left': 0, 'blind_right': 0, **self.kit}
    return [*super()._can(**kw),
            self.kit_packer.make_can_msg('WheelButtons_Fwd', 1, {'RightButton_Scroll': k['scroll'], 'RightButton_RightClick': 2 if k['plus'] else 1,
                                                                 'RightButton_LeftClick': 2 if k['minus'] else 1}),
            self.kit_packer.make_can_msg('BSM_BlindSpotIndicator_Fwd', 1, {'BSM_BlindSpotIndicator_Left': k['blind_left'],
                                                                           'BSM_BlindSpotIndicator_Right': k['blind_right']})]


def drive(harness, tune='stock', **kw):
  t = KitTruck(harness, settings(tune, FM_AngleTorqueOverlap=True, FM_AssistYield=True), alpha_long=True,
               alternative_experience=1024, speed=20.0, **kw)  # MADS on
  t.run(60, speed=20.0)
  return t


def test_detected(harness):
  t = drive(harness)
  assert t.CP_SP.flags & RivianFlagsSP.LONGITUDINAL_HARNESS_UPGRADE
  assert t.CP.openpilotLongitudinalControl and t.CP.alphaLongitudinalAvailable and not t.CP.radarUnavailable
  assert [int(c.safetyParam) for c in t.CP.safetyConfigs] == ([5, 2] if harness == truck.DUAL else [5])  # long 1, angle 4; the red panda 2


def test_buttons_and_blind_spot(harness):
  t, scrolled = drive(harness), 0

  def run(frames, **kit):
    nonlocal scrolled
    t.kit = {**t.kit, **kit}
    for _ in range(frames):
      t.step(speed=20.0)
      scrolled += sum(str(e.type).endswith('gapAdjustCruise') and not e.pressed for e in t.cs.buttonEvents)
  run(5)
  assert scrolled == 0
  for i in range(1, 6):  # one event a notch: selfdrived takes the next personality on each
    run(20, scroll=i)
    assert scrolled == i
  run(20, scroll=255)  # no value
  assert scrolled == 5
  speed = t.cs.cruiseState.speed
  run(10, plus=True)
  run(10, plus=False)
  assert t.cs.cruiseState.speed == pytest.approx(speed + 1 / 3.6, abs=1e-3)  # the bench's cluster shows km/h
  run(10, minus=True)
  run(10, minus=False)
  assert t.cs.cruiseState.speed == pytest.approx(speed, abs=1e-3)
  for left, right in ((1, 0), (0, 2), (2, 1), (0, 0)):
    run(5, blind_left=left, blind_right=right)
    assert (t.cs.leftBlindspot, t.cs.rightBlindspot) == (left != 0, right != 0)


@pytest.mark.parametrize('tune', TUNES)
def test_longitudinal_goes_through_the_panda_with_every_tune(harness, tune):
  """The torque tunes' panda flags are in sunnypilot's safety word, long control in openpilot's: neither hides the other."""
  t = drive(harness, tune)
  asked, sent = np.concatenate([np.linspace(0, 1.8, 200), np.linspace(1.8, -3.4, 300), np.linspace(-3.4, 0, 100)]), []
  for i, accel in enumerate(asked):
    t.step(speed=20.0, accel=float(accel), curvature=0.002, driver=-3.0 if 200 <= i < 260 else 0.0, hands=200 <= i < 260)
    sent += [bytes(d) for a, d, b in t.sends if (a, b) == (0x160, 0)]
  assert len(sent) == len(asked) and len({d[2:] for d in sent}) > 100
  check(t, tune, f'{harness} {tune}', resumes=True)  # nothing refused, 0x160 included
  assert t.panda.c.get_longitudinal_allowed()
  t.run(5, speed=20.0, accel=1.0, brake=True)  # and the car port agrees with the panda when he brakes
  assert not [r for r in t.refused if r[1] == '0x160']
