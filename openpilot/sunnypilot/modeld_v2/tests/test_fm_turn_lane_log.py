"""FM Pilot: Turn Lane Log (FM_TurnLaneLog): logging only."""
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.sunnypilot.modeld_v2 import fm_turn_lane_log as TL
from openpilot.sunnypilot.modeld_v2.fm_turn_lane_log import TurnLaneLog, Rivian

X = np.array([192.0 * (i / 32) ** 2 for i in range(33)])  # openpilot's X_IDXS
V = 6.0  # m/s


def edges(right=2.0, left=-6.0, bend=0.0):
  """Road edges y at X: straight lines (bend = y change per m, the edge not yet along the truck)."""
  return np.stack([np.full(33, left) + bend * X, np.full(33, right) + bend * X])


def step(tl, sign=0, v=V, curvature=0.0, lat=True, lane_change=False, fresh=True, junction=(True, 30.0, 2, True, False),
         turn_here=TL.UNKNOWN, e=None, stds=(0.5, 0.5), riv=None, enabled=True):
  tl.update(enabled, sign, lane_change, v, curvature, lat, fresh, junction, turn_here, X,
            e if e is not None else edges(bend=0.5), np.array(stds), riv or Rivian())


def turn(tl, sign=1, degrees=40.0, v=4.0, **kw):
  k = sign * 1 / 8.0
  for _ in range(int(math.radians(degrees) / (abs(k) * v * TL.DT)) + 1):
    step(tl, sign, v=v, curvature=k, **kw)


def run(tl, frames, **kw):
  for _ in range(frames):
    step(tl, **kw)


def test_off_does_nothing():
  tl = TurnLaneLog()
  turn(tl, enabled=False)
  run(tl, 40, e=edges(4.2), enabled=False)
  assert tl.state == TL.IDLE and tl.result == TL.R_NONE


def test_has_no_steering_output():
  assert not hasattr(TurnLaneLog(), "weight")
  src = (Path(TL.__file__).parent / "modeld.py").read_text()
  assert "lane_log_from_model(lane_log, turn_lane_log, desire, DH.lane_change_state, v_ego, sm, model_output," in src
  hook = src[src.index("def lane_keep("):src.index("action = model.get_action_from_model(")]
  assert "lane_log" not in hook  # never inside the request


@pytest.mark.parametrize("sign,edge,result,wanted", [
  (1, 4.2, TL.R_WRONG_LANE, 0),   # right turn into the left lane (Dec 1 18:23 / Dec 2 10:25)
  (1, 2.0, TL.R_RIGHT_LANE, 0),
  (-1, 2.5, TL.R_WRONG_LANE, 1),  # left turn into the right lane (Dec 2 12:45)
  (-1, 4.5, TL.R_RIGHT_LANE, 1),
])
def test_verdict_from_the_edge(sign, edge, result, wanted):
  tl = TurnLaneLog()
  turn(tl, sign)
  assert tl.state == TL.WATCHING and tl.lanes == 2 and tl.wanted == wanted
  run(tl, 10, sign=sign, e=edges(edge))
  assert tl.result == result and tl.state == TL.DONE and tl.openpilot


def test_verdict_from_rivian_lines():
  tl = TurnLaneLog()
  turn(tl, -1)
  run(tl, 10, stds=(5.0, 5.0), riv=Rivian(True, True, TL.DASHED, TL.WHITE))  # a lane our way to the left
  assert tl.result == TL.R_WRONG_LANE
  tl = TurnLaneLog()
  turn(tl, -1)
  run(tl, 10, stds=(5.0, 5.0), riv=Rivian(True, True, TL.DOUBLE, TL.YELLOW))  # the center line on the left
  assert tl.result == TL.R_RIGHT_LANE
  tl = TurnLaneLog()
  turn(tl, 1)
  run(tl, 10, stds=(5.0, 5.0), riv=Rivian(True, True, TL.DOUBLE, TL.YELLOW))  # right turn, next to the center line
  assert tl.result == TL.R_WRONG_LANE


def test_logs_turns_openpilot_is_not_steering():
  tl = TurnLaneLog()
  turn(tl, 1, lat=False)
  run(tl, 10, e=edges(2.0), lat=False)
  assert tl.result == TL.R_RIGHT_LANE and not tl.openpilot


@pytest.mark.parametrize("junction,turn_here,result", [
  ((True, 30.0, 1, True, False), TL.UNKNOWN, TL.R_LANES),
  ((True, 30.0, 0, True, False), TL.UNKNOWN, TL.R_LANES),
  ((False, 0.0, 0, True, False), TL.UNKNOWN, TL.R_NOMAP),
  ((True, 120.0, 2, True, False), TL.UNKNOWN, TL.R_NOMAP),
  ((True, 30.0, 2, True, True), TL.UNKNOWN, TL.R_NOMAP),
  ((True, 30.0, 2, True, False), 2, TL.R_DUAL),
])
def test_nothing_to_read(junction, turn_here, result):
  tl = TurnLaneLog()
  turn(tl, 1, junction=junction, turn_here=turn_here)
  run(tl, 30, e=edges(4.2))
  assert tl.result == result


def test_no_map_message():
  tl = TurnLaneLog()
  turn(tl, 1, fresh=False)
  assert tl.result == TL.R_NOMAP


def test_signal_ending_before_a_real_turn_resets():
  tl = TurnLaneLog()
  turn(tl, 1, degrees=10.0)
  run(tl, 2, sign=0)
  assert tl.state == TL.IDLE and tl.result == TL.R_NONE


def test_timeout_speed_lane_change():
  for kw, result, frames in (({"stds": (5.0, 5.0)}, TL.R_TIMEOUT, int(TL.WATCH_TIME / TL.DT) + 2),
                             ({"v": 21.0, "stds": (5.0, 5.0)}, TL.R_SPEED, 1),
                             ({"lane_change": True, "stds": (5.0, 5.0)}, TL.R_OTHER, 1)):
    tl = TurnLaneLog()
    turn(tl, 1)
    run(tl, frames, **kw)
    assert tl.result == result


def test_result_stays_until_the_next_turn():
  tl = TurnLaneLog()
  turn(tl, 1)
  run(tl, 10, sign=1, e=edges(4.2))
  run(tl, 20, sign=1, e=edges(2.0))  # same turn still signalled: no new look
  assert tl.result == TL.R_WRONG_LANE
  run(tl, 5, sign=0, e=edges(2.0))
  assert tl.state == TL.IDLE and tl.result == TL.R_WRONG_LANE and tl.lane == 1
  step(tl, sign=-1)
  assert tl.state == TL.ARMED and tl.result == TL.R_NONE


def test_turn_sign_from():
  from openpilot.cereal import log
  assert TL.turn_sign_from(log.Desire.turnRight) == 1 and TL.turn_sign_from(log.Desire.turnLeft) == -1
  assert TL.turn_sign_from(log.Desire.none, -1) == -1
  assert TL.turn_sign_from(log.Desire.none, 0, left_blinker=True) == -1
  assert TL.turn_sign_from(log.Desire.none, 0, right_blinker=True) == 1
  assert TL.turn_sign_from(log.Desire.none, 0, True, True) == 0  # hazards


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


def test_modeld_glue_reads_fm_map_fm_car_state_and_the_blinker():
  import openpilot.cereal.messaging as messaging
  from openpilot.cereal import log
  fm = messaging.new_message('fmMap').fmMap
  fm.status = 'ok'
  fm.twoWay, fm.roadClass, fm.lanesTotal, fm.turnLanesRight = True, 'residential', 0, TL.UNKNOWN
  fm.right.valid, fm.right.distance, fm.right.lanesOurWay, fm.right.twoWay, fm.right.roadClass = True, 30.0, 2, True, 'secondary'
  fc = messaging.new_message('fmCarState').fmCarState
  fc.rivianLanesFresh, fc.rivianLeftSeen, fc.rivianLeftType, fc.rivianLeftColor = True, True, TL.DOUBLE, TL.YELLOW
  cs = SimpleNamespace(leftBlinker=False, rightBlinker=True)
  sm = _SM({'fmMap': fm, 'fmCarState': fc, 'controlsState': SimpleNamespace(curvature=1 / 8.0),
            'carControl': SimpleNamespace(latActive=False), 'carState': cs})
  tl = TurnLaneLog()
  for _ in range(40):  # openpilot not steering: the blinker gives the turn
    TL.lane_log_from_model(tl, True, log.Desire.none, log.LaneChangeState.off, 4.0, sm, _model_output(3.0))
  assert tl.state == TL.WATCHING and tl.lanes == 2
  sm['controlsState'] = SimpleNamespace(curvature=0.0)
  for _ in range(8):
    TL.lane_log_from_model(tl, True, log.Desire.none, log.LaneChangeState.off, 6.0, sm, _model_output(4.2))
  assert tl.result == TL.R_WRONG_LANE and not tl.openpilot


def test_modeld_v2_wiring_and_log_fields():
  from openpilot.cereal import custom
  src = (Path(TL.__file__).parent / "modeld.py").read_text()
  assert 'ignore_alive=["radarState", "fmControls", "fmCarState", "fmMap"]' in src
  assert "keep_right_from_model(keep_right, keep_right_on, desire, DH.lane_change_state, v_ego, sm, model_output," in src
  assert src.count("params.get_bool(PARAM_TURN_LANE_LOG)") == 2 and src.count("params.get_bool(PARAM_KEEP_RIGHT)") == 2
  fields = ("turnLaneState", "turnLaneLanes", "turnLaneWanted", "turnLaneSeen", "turnLaneEdge", "turnLaneResult",
            "turnLaneOpenpilot", "keepRightActive", "keepRightOffset", "keepRightCurvature", "keepRightPosition")
  for f in fields:
    assert f"fm_send.fmModel.{f} = " in src
  assert set(custom.FmModel.schema.fieldnames) >= set(fields)
  assert not any(f.startswith("landing") for f in custom.FmModel.schema.fieldnames)


def test_fm_mapd_runs_only_with_a_setting_on():
  from openpilot.sunnypilot import fm_map
  from openpilot.system.manager.process_config import managed_processes
  assert fm_map.OWNER in managed_processes
  on = {"FM_TurnLaneLog": False, "FM_KeepRight": False}
  params = SimpleNamespace(get_bool=lambda k: on[k])
  assert not fm_map.should_run(True, params, None)
  on["FM_TurnLaneLog"] = True
  assert fm_map.should_run(True, params, None) and not fm_map.should_run(False, params, None)
