"""FM Pilot Keep Right / Parked Car Room (fm_keep_right): his rule, the Blendful swap, room for a parked car, and when it
stays out. Closed loop on a kinematic truck on a straight unmarked street."""
from types import SimpleNamespace

import numpy as np

from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib import fm_keep_right as KR

X = np.linspace(0, 80, 33)


class P:
  def __init__(self, kr=True, parked=True):
    self.v = {KR.PARAM_KEEP_RIGHT: kr, KR.PARAM_PARKED: parked}

  def get_bool(self, k):
    return self.v.get(k, False)


def model(y_truck, width=6.6, probs=(0.1, 0.1, 0.1, 0.1), heading=0.0):
  """a straight street; the truck y_truck m right of the road centre; the plan goes straight ahead (heading rad)"""
  right, left = width / 2 - y_truck, -width / 2 - y_truck

  def line(y):
    return SimpleNamespace(x=list(X), y=[y] * len(X))
  return SimpleNamespace(position=SimpleNamespace(x=list(X), y=list(X * heading)),
                         roadEdges=[line(left), line(right)], laneLineProbs=list(probs),
                         laneLines=[line(left - 3), line(left + 0.2), line(right - 0.2), line(right + 3)])


def drive(kr, y0=0.0, width=6.6, objects_at=None, v=8.0, seconds=12.0, bf=0.0):
  """lateral position over time with the truck following the output (no model correction: plan straight ahead)"""
  y, psi, ys, outs = y0, 0.0, [], []
  for i in range(int(seconds / DT_CTRL)):
    objs = objects_at(i * DT_CTRL, y) if objects_at else None
    k = kr.update(bf, model(y, width, heading=psi), True, bf, objs, v, False, False, False, True)
    psi += k * v * DT_CTRL
    y += np.sin(psi) * v * DT_CTRL
    ys.append(y)
    outs.append(k)
  return np.array(ys), np.array(outs)


def test_his_rule():
  assert abs(KR.D0 + KR.DW * 6.6 - 2.10) < 0.01                 # 6.6 m street: centre 2.1 m from the curb
  t = KR.edge_target(np.array([3.3]), np.array([6.6]))
  assert abs(t[0] - (3.3 - 2.10)) < 0.01
  assert KR.edge_target(np.array([2.5]), np.array([5.0]))[0] <= 2.5 - KR.D_MIN + 1e-9   # never closer than D_MIN


def test_middle_of_the_road_moves_right_to_the_target():
  ys, _ = drive(KR.FmKeepRight(P(True, False)), y0=0.0, bf=0.0)
  target = 3.3 - 2.10                                         # 1.2 m right of the centre
  assert abs(ys[-1] - target) < 0.25 and ys.max() < target + 0.4  # gets there without crossing far past


def test_blendful_push_is_taken_out():
  kr = KR.FmKeepRight(P(True, False))
  for _ in range(int(3.0 / DT_CTRL)):
    out = kr.update(-0.002, model(1.2), True, -0.002, None, 8.0, False, False, False, True)
  assert abs(kr.blendful_removed + 0.002) < 1e-9 and abs(out - kr.added) < 1e-9


def test_stays_out():
  kr = KR.FmKeepRight(P(True, False))
  cases = [{'map_ok': False}, {'probs': (0.1, 0.9, 0.9, 0.1), 'width_lane': True}, {'blinker': True}, {'turning': True},
           {'driver': True}, {'v': 20.0}]
  for c in cases:
    kr = KR.FmKeepRight(P(True, False))
    for _ in range(int(3.0 / DT_CTRL)):
      m = model(0.0, probs=c.get('probs', (0.1, 0.1, 0.1, 0.1)))
      if c.get('width_lane'):
        m.laneLines[1].y = [-1.8] * len(X)   # a real 3.6 m lane
        m.laneLines[2].y = [1.8] * len(X)
      out = kr.update(0.001, m, c.get('map_ok', True), 0.0, None, c.get('v', 8.0), c.get('blinker', False),
                      c.get('turning', False), c.get('driver', False), True)
    assert out == 0.001 and not kr.active, c
  kr = KR.FmKeepRight(P(False, False))
  assert kr.update(0.001, model(0.0), True, 0.0, None, 8.0, False, False, False, True) == 0.001


def test_parked_car_gets_room_and_never_past_the_centre():
  # a parked car 2.6 m right of the road centre, 40 m ahead at the start; the truck at his target (1.2 m right)
  def objs(t, y):
    d = 40.0 - 8.0 * t
    return [(d, 2.6 - y, 0.0)] if d > -5 else []
  ys, _ = drive(KR.FmKeepRight(P(True, True)), y0=1.2, objects_at=objs, seconds=6.0)
  i_pass = int(5.0 / DT_CTRL)                                  # alongside it at t = 5 s
  right_side = ys[i_pass] + KR.HALF_WIDTH
  assert right_side <= 2.6 - KR.OBJ_HALF - KR.CLEARANCE + 0.25  # room left (within the controller's settling)
  assert ys.min() >= -0.25                                     # never aimed left of the centre line (momentum: <= 0.2 m briefly)


def test_no_move_left_with_oncoming_traffic():
  def objs(t, y):
    return [(40.0 - 8.0 * t, 2.6 - y, 0.0), (55.0, -2.0, -9.0)]
  ys, _ = drive(KR.FmKeepRight(P(True, True)), y0=1.2, objects_at=objs, seconds=4.0)
  assert ys.min() > 1.0                                       # stayed at his target: the driver decides


def test_never_right_toward_a_stopped_car_on_the_right():
  """Keep Right alone (Parked Car Room off): the truck left of his target with a parked car ahead on the right must not
  be moved right while the car is within 35 m (Dec 18 pickup)."""
  def objs(t, y):
    return [(30.0 - 8.0 * t, 2.4 - y, 0.0)] if 30.0 - 8.0 * t > 0 else []
  ys, outs = drive(KR.FmKeepRight(P(True, False)), y0=0.0, objects_at=objs, seconds=3.5)
  assert outs.max() <= 1e-9 and ys.max() <= 1e-6
