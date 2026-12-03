"""FM Pilot: Turn Landing (FM_TurnLanding)."""
import math

import numpy as np
import pytest

from openpilot.sunnypilot.modeld_v2 import fm_turn_landing as TL
from openpilot.sunnypilot.modeld_v2.fm_turn_landing import TurnLanding, Rivian

X = np.array([192.0 * (i / 32) ** 2 for i in range(33)])  # openpilot's X_IDXS
V = 6.0  # m/s


def edges(right=2.0, left=-6.0, bend=0.0):
  """Road edges y at X: straight lines (bend = y change per m, the edge not yet along the truck)."""
  return np.stack([np.full(33, left) + bend * X, np.full(33, right) + bend * X])


def step(tl, sign=0, v=V, curvature=0.0, pressed=False, lat=True, lane_change=False, fresh=True,
         junction=(True, 30.0, 2, True, False), turn_here=TL.UNKNOWN, e=None, stds=(0.5, 0.5), riv=None, model=0.0,
         enabled=True, bsm=(False, False)):
  return tl.update(enabled, sign, lane_change, v, curvature, lat, pressed, fresh, junction, turn_here, X,
                   e if e is not None else edges(bend=0.5), np.array(stds), riv or Rivian(), model, bsm)


def turn(tl, sign=1, degrees=40.0, v=4.0, **kw):
  """Turn `degrees` toward sign with its desire on (the road edge not yet along the truck)."""
  k = sign * 1 / 8.0
  for _ in range(int(math.radians(degrees) / (abs(k) * v * TL.DT)) + 1):
    step(tl, sign, v=v, curvature=k, **kw)


def run(tl, frames, **kw):
  out = None
  for _ in range(frames):
    out = step(tl, **kw)
  return out


def test_off_does_nothing():
  tl = TurnLanding()
  turn(tl, enabled=False)
  assert run(tl, 40, e=edges(4.0), enabled=False) == (0.0, 0.0)
  assert tl.state == TL.IDLE


def test_right_turn_into_left_lane_aims_right_then_hands_back():
  tl = TurnLanding()
  turn(tl, 1)
  assert tl.state == TL.WATCHING and tl.lanes == 2 and tl.target == 0
  aim, w = run(tl, 20, e=edges(4.2))  # the left of two lanes (Dec 1 18:23 / Dec 2 10:25: ~4.2 m)
  assert tl.state == TL.AIMING and w > 0.0
  assert aim > 0.0  # to the right
  run(tl, 10, e=edges(4.2))
  assert tl.weight == 1.0
  run(tl, 10, e=edges(1.9))  # got there
  assert tl.state == TL.DONE and tl.reason == TL.R_REACHED
  w_before = tl.weight
  run(tl, 30, e=edges(1.9))
  assert tl.weight < w_before and tl.weight == 0.0


def test_right_turn_already_in_right_lane_does_nothing():
  tl = TurnLanding()
  turn(tl, 1)
  aim, w = run(tl, 30, e=edges(2.0))
  assert tl.state in (TL.DONE, TL.IDLE) and tl.reason == TL.R_INLANE and w == 0.0


def test_left_turn_into_right_lane_aims_left_and_stops_at_the_yellow():
  tl = TurnLanding()
  turn(tl, -1)
  assert tl.target == 1
  aim, w = run(tl, 20, e=edges(2.5))  # Dec 2 12:45: right lane
  assert tl.state == TL.AIMING and aim < 0.0
  run(tl, 4, e=edges(3.5), riv=Rivian(True, True, TL.DOUBLE, TL.YELLOW, True, TL.DASHED, TL.WHITE))
  assert tl.state == TL.DONE and tl.reason == TL.R_REACHED


def test_left_turn_in_left_lane_does_nothing():
  tl = TurnLanding()
  turn(tl, -1)
  run(tl, 30, e=edges(4.5))
  assert tl.reason == TL.R_INLANE and tl.weight == 0.0


def test_rivian_dashed_white_left_after_a_left_turn_is_the_wrong_lane_without_an_edge():
  tl = TurnLanding()
  turn(tl, -1)
  run(tl, 10, stds=(5.0, 5.0), riv=Rivian(True, True, TL.DASHED, TL.WHITE))
  assert tl.state == TL.AIMING


@pytest.mark.parametrize("junction,turn_here,reason", [
  ((True, 30.0, 1, True, False), TL.UNKNOWN, TL.R_LANES),   # one lane our way
  ((True, 30.0, 0, True, False), TL.UNKNOWN, TL.R_LANES),   # not mapped
  ((False, 0.0, 0, True, False), TL.UNKNOWN, TL.R_NOMAP),   # no road on that side
  ((True, 120.0, 2, True, False), TL.UNKNOWN, TL.R_NOMAP),  # too far
  ((True, 30.0, 2, True, True), TL.UNKNOWN, TL.R_NOMAP),    # a service road
  ((True, 30.0, 2, True, False), 2, TL.R_DUAL),             # two turn lanes
])
def test_nothing_to_choose(junction, turn_here, reason):
  tl = TurnLanding()
  turn(tl, 1, junction=junction, turn_here=turn_here)
  run(tl, 30, e=edges(4.2))
  assert tl.state in (TL.DONE, TL.IDLE) and tl.reason == reason and tl.weight == 0.0


def test_no_map_message():
  tl = TurnLanding()
  turn(tl, 1, fresh=False)
  run(tl, 30, e=edges(4.2))
  assert tl.reason == TL.R_NOMAP and tl.weight == 0.0


def test_desire_ending_before_a_real_turn_resets():
  tl = TurnLanding()
  turn(tl, 1, degrees=10.0)
  run(tl, 2, sign=0)
  assert tl.state == TL.IDLE


def test_press_while_watching_keeps_watching_press_while_aiming_lets_go_at_once():
  tl = TurnLanding()
  turn(tl, 1)
  run(tl, 10, e=edges(4.2), pressed=True)
  assert tl.state == TL.WATCHING  # wrong lane seen, but it never starts aiming while you press
  run(tl, 20, e=edges(4.2))
  assert tl.state == TL.AIMING and tl.weight > 0.0
  aim, w = step(tl, e=edges(4.2), pressed=True)
  assert w == 0.0 and tl.reason == TL.R_HANDS


def test_speed_and_lane_change_and_not_steering_end_it():
  for kw, reason in (({"v": 21.0}, TL.R_SPEED), ({"lane_change": True}, TL.R_OTHER), ({"lat": False}, TL.R_OTHER)):
    tl = TurnLanding()
    turn(tl, 1)
    run(tl, 20, e=edges(4.2))
    assert tl.state == TL.AIMING
    run(tl, 1, e=edges(4.2), **kw)
    assert tl.reason == reason


def test_aim_stays_within_the_lateral_accel_cap_of_the_model():
  tl = TurnLanding()
  turn(tl, 1)
  run(tl, 40, e=edges(9.0, left=-12.0), v=12.0, model=0.001)
  cap = TL.MAX_LAT_ACCEL / 12.0 ** 2
  assert abs(tl.aim - 0.001) <= cap + 1e-9


def test_left_aim_stops_on_a_double_yellow_on_the_right_or_a_close_median():
  tl = TurnLanding()
  turn(tl, -1)
  run(tl, 20, e=edges(2.5))
  step(tl, e=edges(2.5), riv=Rivian(True, False, 0, 0, True, TL.DOUBLE, TL.YELLOW))
  assert tl.reason == TL.R_YELLOW
  tl = TurnLanding()
  turn(tl, -1)
  run(tl, 20, e=edges(2.5))
  step(tl, e=edges(2.5, left=-1.2), stds=(0.4, 0.5))
  assert tl.reason == TL.R_EDGE
  # a solid yellow read on the right (Rivian's curb-line misread) does not stop it
  tl = TurnLanding()
  turn(tl, -1)
  run(tl, 20, e=edges(2.5))
  step(tl, e=edges(2.5), riv=Rivian(True, False, 0, 0, True, TL.SOLID, TL.YELLOW))
  assert tl.state == TL.AIMING


def test_watching_times_out():
  tl = TurnLanding()
  turn(tl, 1)
  run(tl, int(TL.WATCH_TIME / TL.DT) + 2, stds=(5.0, 5.0))
  assert tl.reason == TL.R_TIMEOUT and tl.weight == 0.0


def test_lost_edge_while_aiming():
  tl = TurnLanding()
  turn(tl, 1)
  run(tl, 20, e=edges(4.2))
  run(tl, int(TL.EDGE_LOST / TL.DT) + 2, stds=(5.0, 5.0))
  assert tl.reason == TL.R_EDGE


def test_same_desire_after_done_does_not_rearm_new_desire_does():
  tl = TurnLanding()
  turn(tl, 1)
  run(tl, 30, sign=1, e=edges(2.0))
  assert tl.reason == TL.R_INLANE
  run(tl, 10, sign=1, e=edges(2.0))
  assert tl.state == TL.DONE
  run(tl, 2, sign=0)
  assert tl.state == TL.IDLE
  step(tl, sign=-1)
  assert tl.state == TL.ARMED and tl.sign == -1


class _SM(dict):
  def __init__(self, msgs, alive=True):
    super().__init__(msgs)
    self.seen = dict.fromkeys(msgs, True)
    self.alive = dict.fromkeys(msgs, alive)


def _model_output(right_edge):
  out = {'lane_lines': np.zeros((1, 4, 33, 2)), 'lane_lines_prob': np.zeros((1, 8)),
         'road_edges': np.zeros((1, 2, 33, 2)), 'road_edges_stds': np.full((1, 2, 33, 2), 0.4),
         'plan': np.zeros((1, 33, 15))}
  out['road_edges'][0, 0, :, 0], out['road_edges'][0, 1, :, 0] = -6.0, right_edge
  return out


def test_modeld_glue_reads_fm_map_and_fm_car_state():
  from types import SimpleNamespace
  import openpilot.cereal.messaging as messaging
  from openpilot.cereal import log
  from openpilot.sunnypilot.modeld_v2.fm_keep_right import KeepRight, keep_right_from_model
  fm = messaging.new_message('fmMap').fmMap
  fm.status = 'ok'
  fm.twoWay, fm.roadClass, fm.lanesTotal, fm.turnLanesRight = True, 'residential', 0, TL.UNKNOWN
  fm.right.valid, fm.right.distance, fm.right.lanesOurWay, fm.right.twoWay, fm.right.roadClass = True, 30.0, 2, True, 'secondary'
  fc = messaging.new_message('fmCarState').fmCarState
  fc.rivianLanesFresh, fc.rivianLeftSeen, fc.rivianLeftType, fc.rivianLeftColor = True, True, TL.DOUBLE, TL.YELLOW
  sm = _SM({'fmMap': fm, 'fmCarState': fc, 'controlsState': SimpleNamespace(curvature=1 / 8.0),
            'carControl': SimpleNamespace(latActive=True), 'carState': SimpleNamespace(steeringPressed=False)})
  tl = TurnLanding()
  for _ in range(40):
    TL.landing_from_model(tl, True, log.Desire.turnRight, log.LaneChangeState.off, 4.0, sm, _model_output(3.0), 0.0)
  assert tl.state == TL.WATCHING and tl.lanes == 2
  # Rivian: double yellow on the left after a right turn onto a two-way road = the left lane: wrong
  sm['controlsState'] = SimpleNamespace(curvature=0.0)
  for _ in range(8):
    TL.landing_from_model(tl, True, log.Desire.none, log.LaneChangeState.off, 6.0, sm, _model_output(4.2), 0.0)
  assert tl.state == TL.AIMING
  # map not ok: nothing armed
  fm.status = 'noFix'
  tl2 = TurnLanding()
  for _ in range(40):
    TL.landing_from_model(tl2, True, log.Desire.turnRight, log.LaneChangeState.off, 4.0, sm, _model_output(3.0), 0.0)
  assert tl2.pick is None
  # Keep Right reads the same messages (Rivian sees a line here, so it stays out)
  kr = KeepRight()
  fm.status = 'ok'
  for _ in range(40):
    assert keep_right_from_model(kr, True, log.Desire.none, log.LaneChangeState.off, 9.0, sm, _model_output(2.1), False) == 0.0


def test_modeld_v2_wiring():
  """modeld_v2 subscribes to fmMap (not polled), runs Turn Landing and Keep Right in the lane-keeping hook (Turn Landing
  in place of the rest while it aims), reads both settings and logs both in fmModel."""
  from pathlib import Path
  from openpilot.cereal import custom
  src = (Path(TL.__file__).parent / "modeld.py").read_text()
  assert 'ignore_alive=["radarState", "fmControls", "fmCarState", "fmMap"]' in src
  assert "landing_from_model(landing, turn_landing, desire, DH.lane_change_state, v_ego, sm, model_output," in src
  assert "keep_right_from_model(keep_right, keep_right_on, desire, DH.lane_change_state, v_ego, sm, model_output," in src
  assert "return (1.0 - weight) * lk + weight * (aim - curvature)" in src
  assert src.count("params.get_bool(PARAM_TURN_LANDING)") == 2 and src.count("params.get_bool(PARAM_KEEP_RIGHT)") == 2
  fields = ("landingState", "landingLanes", "landingTarget", "landingLane", "landingEdge", "landingError", "landingCurvature",
            "landingWeight", "landingReason", "keepRightActive", "keepRightOffset", "keepRightCurvature", "keepRightPosition")
  for f in fields:
    assert f"fm_send.fmModel.{f} = " in src
  assert set(custom.FmModel.schema.fieldnames) >= set(fields)


def test_fm_mapd_runs_only_with_a_setting_on():
  from types import SimpleNamespace
  from openpilot.sunnypilot import fm_map
  from openpilot.system.manager.process_config import managed_processes
  assert fm_map.OWNER in managed_processes
  on = {"FM_TurnLanding": False, "FM_KeepRight": False}
  params = SimpleNamespace(get_bool=lambda k: on[k])
  assert not fm_map.should_run(True, params, None)
  on["FM_KeepRight"] = True
  assert fm_map.should_run(True, params, None) and not fm_map.should_run(False, params, None)


def test_blind_spot_on_the_side_it_moves_to_waits_then_lets_go_fast():
  tl = TurnLanding()
  turn(tl, 1)
  run(tl, 20, e=edges(4.2), bsm=(False, True))  # right turn, left lane, a car alongside on the right
  assert tl.state == TL.WATCHING and tl.reason == TL.R_BLINDSPOT and tl.weight == 0.0
  run(tl, 10, e=edges(4.2))  # it passed
  assert tl.state == TL.AIMING and tl.weight > 0.0
  run(tl, 10, e=edges(4.2))
  assert tl.weight == 1.0
  run(tl, int(TL.RAMP_OUT_FAST / TL.DT) + 1, e=edges(4.2), bsm=(False, True))
  assert tl.reason == TL.R_BLINDSPOT and tl.weight == 0.0
  # the other side's blind spot doesn't matter
  tl = TurnLanding()
  turn(tl, 1)
  run(tl, 20, e=edges(4.2), bsm=(True, False))
  assert tl.state == TL.AIMING
  tl = TurnLanding()
  turn(tl, -1)
  run(tl, 20, e=edges(2.5), bsm=(True, False))  # left turn, right lane, a car on the left
  assert tl.state == TL.WATCHING and tl.reason == TL.R_BLINDSPOT
