"""What each hand-over mode would have made of the owner's own hand-overs of Dec 29, 2026, open loop: 11 real grabs, 7 releases
without a hand (the steering wheel's own reaction to the servo) and 28 pushes that ended without a release. The fixture has
only plain numbers in 10 ms steps: hand torque, touch sensor, wheel angle and rate, the angle sent, speed.

The log comes from another build whose release changed what followed, so a mode only counts as releasing up to 30 ms after the
logged one, when the rack still held the angle.
"""
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from opendbc.car.rivian.values import RivianHandoverMode as Mode
from openpilot.sunnypilot.fm_tests.test_handover_parity import controller

SCALE = {'hand': 100, 'c8': 1, 'r8': 1, 'calib': 1, 'wheel': 10, 'rate': 1, 'vraw': 100, 'pressed': 1, 'ang': 1, 'angcmd': 10, 'level': 1}
GRAB, NO_HAND, PUSH = 0, 1, 2


def events():
  with open(Path(__file__).parent / 'fixtures/grabs_dec29.vec', 'rb') as f:
    data = dict(np.load(f))
  columns = {k: np.cumsum(data[k].astype(int)) / scale for k, scale in SCALE.items()}
  start = 0
  for kind, (n, first, last) in zip(data['kind'], data['spans'], strict=True):
    yield int(kind), int(first), int(last), {k: v[start:start + n] for k, v in columns.items()}
    start += int(n)


def releases(mode, x):
  """The frames on which this mode wants the wheel to go to the driver."""
  c, steered, out = controller(mode), 0, []
  for i in range(len(x['hand'])):
    CS = NS(out=NS(steeringTorque=x['hand'][i], steeringPressed=x['pressed'][i] > 0, steeringAngleDeg=x['wheel'][i], steeringRateDeg=x['rate'][i],
                   vEgoRaw=x['vraw'][i], vEgo=x['vraw'][i]), hands_on_level=int(x['level'][i]),
            sccm_wheel_touch={'SCCM_WheelTouch_Calibration': x['calib'][i], 'SCCM_WheelTouch_CapacitiveValue': x['c8'][i],
                              'SCCM_WheelTouch_ResistiveValue': x['r8'][i]})
    c.angle_active, c.apply_angle_last = bool(i and x['ang'][i - 1]), float(x['angcmd'][i - 1]) if i else 0.0
    if mode == Mode.DD_ANGLE:
      c.active_frames, c.armed_online = steered, True
    c._update_hands_on(CS)
    if (c.driver.takes_wheel(CS) if mode == Mode.DD_ANGLE else c.hands_on and CS.out.steeringPressed):
      out.append(i)
    steered = steered + 1 if x['ang'][i] else 0
  return np.array(out, int)


@pytest.mark.parametrize('mode,real', [(Mode.STOCK, 0), (Mode.DD_ANGLE, 6), (Mode.EVPILOT, 8)])
def test_on_the_owners_grabs(mode, real):
  seen, released = np.zeros(3, int), np.zeros(3, int)
  for kind, first, last, x in events():
    at = releases(mode, x)
    window = (first - 60, first + 4) if kind != PUSH else (first - 10, last + 1)
    seen[kind] += 1
    released[kind] += ((window[0] <= at) & (at < window[1])).any()
  assert seen.tolist() == [11, 7, 28] and released.tolist() == [real, 0, 0]
