"""What each hand-over mode would have made of the owner's own hand-overs of Dec 29, 2026, open loop: 11 real grabs, 7 releases
without a hand (the steering wheel's own reaction to the servo) and 28 pushes that ended without a release; and his 16 hand-backs. The fixture has
only plain numbers in 10 ms steps: hand torque, touch sensor, wheel angle and rate, the angle sent, speed.

The log comes from another build whose release changed what followed, so a mode only counts as releasing up to 30 ms after the
logged one, when the rack still held the angle.
"""
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from opendbc.car.rivian.values import RivianHandoverMode as Mode, RivianReleaseReason as Reason
from openpilot.sunnypilot.fm_tests.test_handover_parity import controller

SCALE = {'hand': 100, 'c8': 1, 'r8': 1, 'calib': 1, 'wheel': 10, 'rate': 1, 'vraw': 100, 'pressed': 1, 'ang': 1, 'angcmd': 10, 'level': 1,
         'blink': 1, 'eac': 1, 'lat': 1}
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


# --- Angle-Torque Overlap -------------------------------------------------------------------------------------------------
def overlap_releases(mode, x, until):
  """The same with the overlap on: the whole decision, with the rack as logged. until: angle counts as asked for up to this
  frame, though the log's build had let go (the rack holds it 30 ms longer). Frames, why, and the impulse on each frame."""
  c, steered, at, why, impulse = controller(mode, overlap=True), 0, [], [], []
  first_off = until - 5
  for i in range(len(x['hand'])):
    left, right = x['blink'][i] > 0, x['blink'][i] < 0
    CS = NS(out=NS(steeringTorque=x['hand'][i], steeringPressed=x['pressed'][i] > 0, steeringAngleDeg=x['wheel'][i], steeringRateDeg=x['rate'][i],
                   vEgoRaw=x['vraw'][i], vEgo=x['vraw'][i], aEgo=0.0, leftBlinker=left, rightBlinker=right, cruiseState=NS(enabled=True)),
            hands_on_level=int(x['level'][i]), eac_status=int(x['eac'][i]), eac_error_code=0,
            sccm_wheel_touch={'SCCM_WheelTouch_Calibration': x['calib'][i], 'SCCM_WheelTouch_CapacitiveValue': x['c8'][i],
                              'SCCM_WheelTouch_ResistiveValue': x['r8'][i]})
    was = bool(i and (x['ang'][i - 1] or first_off < i < until))
    c.angle_active, c.torque_active, c.lat_active_last, c.apply_angle_last = was, not was, True, float(x['angcmd'][i - 1]) if i else 0.0
    if mode == Mode.DD_ANGLE:
      c.active_frames, c.armed_online, c.handoff_torque = steered, True, False
    if not was:
      c.eac_dead_frames = 0  # it may have wanted angle sooner than the log's build
    c.release_reason = Reason.NONE
    c._update_hands_on(CS)
    c._update_torque_active(CS, x['lat'][i] > 0, float(x['angcmd'][i]), NS(torque=0.0, curvature=0.0))
    impulse.append(abs(c.push_impulse))
    if was and c.torque_active:
      at.append(i)
      why.append(int(c.release_reason))
    steered = steered + 1 if x['ang'][i] else 0
  return np.array(at, int), why, np.array(impulse)


@pytest.mark.parametrize('mode,real', [(Mode.STOCK, 7), (Mode.DD_ANGLE, 8), (Mode.EVPILOT, 9)])
def test_on_the_owners_grabs_with_the_overlap(mode, real):
  """More of the real grabs, still none of the others. Two real ones are pushes towards the lit signal above 20 mph, which the
  overlap leaves to the mode."""
  seen, released, towards, most = np.zeros(3, int), np.zeros(3, int), 0, 0.0
  for kind, first, last, x in events():
    window = (first - 60, first + 4) if kind != PUSH else (first - 10, last + 1)
    at, _, impulse = overlap_releases(mode, x, window[1] if kind != PUSH else -1)
    seen[kind] += 1
    released[kind] += ((window[0] <= at) & (at < window[1])).any()
    if kind == GRAB:
      towards += x['vraw'][first] > 20 * 0.44704 and x['blink'][first] * x['hand'][first] > 0
    else:
      most = max(most, impulse[window[0]:window[1]].max())
  assert seen.tolist() == [11, 7, 28] and released.tolist() == [real, 0, 0]
  assert towards == 2 and 0.02 < most < 0.06  # lets go at 0.08


def handbacks():
  with open(Path(__file__).parent / 'fixtures/handbacks_dec29.vec', 'rb') as f:
    data = dict(np.load(f))
  scale = {'wheel': 10, 'rate': 1, 'angdes': 100, 'angcmd': 10, 'vraw': 100, 'eac': 1, 'ang': 1}
  columns = {k: np.cumsum(data[k].astype(int), axis=1) / s for k, s in scale.items()}
  for i in range(len(columns['wheel'])):
    yield {k: v[i] for k, v in columns.items()}


@pytest.mark.parametrize('mode', list(Mode))
def test_on_the_owners_hand_backs(mode):
  """How far the command is from the wheel when the rack takes over. Logged: about 2 deg in the middle, over 5 at most. With the overlap:
  nothing. And no more than the limiters allow from there to openpilot's angle."""
  logged, ahead = [], {False: [], True: []}
  for x in handbacks():
    start = int(np.flatnonzero(x['ang'] > 0)[0])
    awake = start + int(np.flatnonzero(x['eac'][start:] == 2)[0])
    logged.append(abs(x['angcmd'][awake - 1] - x['wheel'][awake]))
    for on in ahead:
      c = controller(mode, overlap=on)
      for i in range(awake + 1):
        steers = i >= start
        if mode == Mode.DD_ANGLE:
          c.feature_status, c.feat_held, c.handoff_torque = (2, 100, False) if steers else (1, 100, True)
          c.arm_pending_frames = 0
        c.torque_active = not steers
        CS = NS(out=NS(steeringTorque=0.0, steeringAngleDeg=x['wheel'][i], steeringRateDeg=0.0, vEgoRaw=x['vraw'][i], vEgo=x['vraw'][i], aEgo=0.0,
                       cruiseState=NS(enabled=True)), eac_status=int(x['eac'][i]) if steers else 1, eac_error_code=0)
        c._update_angle(CS, True, float(x['angdes'][i]), 0.0)
        assert c.angle_active == steers
      ahead[on].append(abs(c.apply_angle_last - x['wheel'][awake]))
  assert len(logged) == 16 and 1.6 < np.median(logged) < 2.4 and max(logged) < 5.6
  assert max(ahead[True]) < 0.11, ahead[True]  # the wheel is read in 0.1 deg
  assert max(ahead[False]) > (0.5 if mode == Mode.DD_ANGLE else 2.0)
