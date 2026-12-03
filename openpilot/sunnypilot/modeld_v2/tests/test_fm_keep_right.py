"""FM Pilot: Keep Right (FM_KeepRight)."""
import numpy as np
import pytest

from openpilot.sunnypilot.modeld_v2 import fm_keep_right as KR
from openpilot.sunnypilot.modeld_v2.fm_keep_right import KeepRight

X = np.array([192.0 * (i / 32) ** 2 for i in range(33)])
V = 9.0  # m/s, 20 mph


def run(kr, frames=40, v=V, turning=False, lane_change=False, lat=True, pressed=False, busy=False, road_ok=True,
        probs=(0.0, 0.1, 0.1, 0.0), rivian=False, left=-3.9, right=2.1, stds=(0.4, 0.4), plan=0.0, park=None, enabled=True):
  e = np.stack([np.full(33, left), np.full(33, right)])
  out = 0.0
  for _ in range(frames):
    out = kr.update(enabled, v, turning, lane_change, lat, pressed, busy, road_ok, np.array(probs), rivian, X, e,
                    np.array(stds), X, np.full(33, plan), park)
  return out


def test_off():
  assert run(KeepRight(), enabled=False) == 0.0


def test_unmarked_two_way_pulls_right_gently_after_a_second():
  kr = KeepRight()
  assert run(kr, frames=int(KR.ARM_TIME / KR.DT) - 2) == 0.0
  k = run(kr, frames=60)
  assert kr.active and 0.0 < k <= KR.MAX_CURVATURE
  # a 6 m street, truck at 0.65: the target is the middle of the right half, limited to 1.6 m from the edge (+0.5 m)
  assert kr.offset == pytest.approx(min(-3.9 + 0.75 * 6.0, 2.1 - KR.HALF_WIDTH - KR.CLEARANCE), abs=1e-6)
  assert kr.position == pytest.approx(0.65)


def test_never_pulls_left_of_the_models_path():
  kr = KeepRight()
  assert run(kr, frames=80, plan=1.0) == 0.0  # the model is already right of where it would aim


@pytest.mark.parametrize("kw", [
  {"probs": (0.0, 0.5, 0.1, 0.0)}, {"rivian": True}, {"road_ok": False}, {"turning": True}, {"lane_change": True},
  {"lat": False}, {"busy": True}, {"v": 2.0}, {"v": 17.0}, {"stds": (1.0, 0.4)}, {"left": -2.0, "right": 2.0},
  {"left": -8.0, "right": 4.0},
])
def test_conditions(kw):
  assert run(KeepRight(), frames=80, **kw) == 0.0


def test_hands_drop_it_at_once():
  kr = KeepRight()
  assert run(kr, frames=80) > 0.0
  assert run(kr, frames=1, pressed=True) == 0.0


def test_parked_car_alongside_no_further_right_than_the_model():
  assert run(KeepRight(), frames=80, park=0.7) == 0.0
  assert run(KeepRight(), frames=80, park=1.5) > 0.0


def test_yields_when_the_model_goes_around_something():
  kr = KeepRight()
  assert run(kr, frames=80) > 0.0
  run(kr, frames=40, plan=-1.0)  # the model's path 1.6 m left of the target
  assert kr.yielding and kr.curvature == 0.0
  run(kr, frames=40, plan=0.3)
  assert not kr.yielding


def test_road_ok():
  kr = KeepRight()
  assert kr.road_ok(True, True, "residential", 0, False)
  assert kr.road_ok(True, True, "tertiary", 2, False)
  assert not kr.road_ok(True, False, "residential", 0, False)  # one-way
  assert not kr.road_ok(True, True, "secondary", 0, False)
  assert not kr.road_ok(True, True, "tertiary", 4, False)
  assert not kr.road_ok(True, True, "service", 0, True)
  assert not kr.road_ok(False, True, "residential", 0, False)


def test_right_blind_spot_stops_keep_right_through_the_modeld_glue():
  from types import SimpleNamespace
  import openpilot.cereal.messaging as messaging
  from openpilot.cereal import log
  from openpilot.sunnypilot.modeld_v2.fm_keep_right import keep_right_from_model
  fm = messaging.new_message('fmMap').fmMap
  fm.status, fm.twoWay, fm.roadClass, fm.lanesTotal = 'ok', True, 'residential', 0

  class SM(dict):
    seen = {'fmMap': True}
    alive = {'fmMap': True}

  out = {'lane_lines': np.zeros((1, 4, 33, 2)), 'lane_lines_prob': np.zeros((1, 8)), 'road_edges': np.zeros((1, 2, 33, 2)),
         'road_edges_stds': np.full((1, 2, 33, 2), 0.4), 'plan': np.zeros((1, 33, 15))}
  out['road_edges'][0, 0, :, 0], out['road_edges'][0, 1, :, 0] = -3.9, 2.1
  for bsm, pulls in ((False, True), (True, False)):
    sm = SM({'fmMap': fm, 'carControl': SimpleNamespace(latActive=True),
             'carState': SimpleNamespace(steeringPressed=False, rightBlindspot=bsm)})
    kr = KeepRight()
    k = 0.0
    for _ in range(80):
      k = keep_right_from_model(kr, True, log.Desire.none, log.LaneChangeState.off, V, sm, out, False)
    assert (k > 0.0) == pulls
