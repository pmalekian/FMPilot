"""FM Pilot Low-Speed Blind Spot (fm_park_blindspot.py) and its desire-helper wiring. FM Pilot c6f282951's tests (row 23)."""
import math
import re
from pathlib import Path
from types import SimpleNamespace

from openpilot.cereal import messaging, custom
from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.controls.lib.fm_park_blindspot import (FmParkBlindspot, PARAM, ONSET_MAX_STEER_DEG,
                                                                             road_edges_at_truck)

REPO = Path(__file__).resolve().parents[6]
NONE = 5.1
FAR_EDGE = 8.0      # the model's road edge well out: a multi-lane road
SLOW = 8 * CV.MPH_TO_MS
TurnDirection = custom.ModelDataV2SP.TurnDirection


class FakeParams:
  def __init__(self, on=True):
    self.on = on

  def get_bool(self, key):
    return self.on if key == PARAM else False


def fm(fl=NONE, rl=NONE, fr=NONE, rr=NONE, fresh=True):
  return SimpleNamespace(parkFresh=fresh, parkFrontLeftSide=fl, parkRearLeftSide=rl, parkFrontRightSide=fr, parkRearRightSide=rr)


def step(bs, n, v=SLOW, steer=0.0, drive=True, edge=FAR_EDGE, **kw):
  out = None
  for _ in range(n):
    out = bs.update(fm(**kw), True, v, steer, drive, -edge, edge)
  return out


def test_off_by_default():
  keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
  assert re.search(rf'"{PARAM}", {{PERSISTENT \| BACKUP, BOOL, "0"}}', keys)
  bs = FmParkBlindspot(FakeParams(False))
  step(bs, 30, rr=2.0)
  assert step(bs, 30, rr=2.0, fr=2.0) == (False, False)


def test_car_coming_up_alongside_rear_then_front():
  bs = FmParkBlindspot(FakeParams())
  step(bs, 30)                                   # clear
  assert step(bs, 10, rr=2.0) == (False, False)  # rear only: not yet
  assert step(bs, 1, rr=2.0, fr=2.2) == (False, True)
  assert step(bs, 10, fr=2.2) == (False, True)   # either sensor keeps it on
  step(bs, 6)                                    # the echo hold runs out
  assert step(bs, 19) == (False, True)           # then 1 s after clear
  assert step(bs, 2) == (False, False)


def test_curb_beside_the_truck_never_counts():
  # the model's road edge right there (2.5 m from the camera) and the curb at 1.4 m: not inside the road
  bs = FmParkBlindspot(FakeParams())
  step(bs, 30, edge=2.5)
  assert step(bs, 100, edge=2.5, rr=1.4, fr=1.4) == (False, False)


def test_edge_gate_remembers_the_closest_edge_for_3_s():
  # at an intersection's corner the model's edge jumps out while the curb is still beside the truck
  bs = FmParkBlindspot(FakeParams())
  step(bs, 30, edge=2.5)
  assert step(bs, 40, edge=FAR_EDGE, rr=1.6, fr=1.6) == (False, False)


def test_too_close_is_the_curb_or_lane_edge():
  bs = FmParkBlindspot(FakeParams())
  step(bs, 30)
  step(bs, 10, rl=1.1)
  assert step(bs, 40, rl=1.1, fl=1.1) == (False, False)


def test_front_first_needs_both_for_a_second():
  # passing a parked car: front first, then both
  bs = FmParkBlindspot(FakeParams())
  step(bs, 30)
  step(bs, 10, fl=2.0)
  assert step(bs, 19, fl=2.0, rl=2.0) == (False, False)
  assert step(bs, 1, fl=2.0, rl=2.0) == (True, False)


def test_no_new_onset_while_steering_hard():
  bs = FmParkBlindspot(FakeParams())
  step(bs, 30)
  step(bs, 10, rr=2.0, steer=-(ONSET_MAX_STEER_DEG + 20))
  assert step(bs, 30, rr=2.0, fr=2.0, steer=-(ONSET_MAX_STEER_DEG + 20)) == (False, False)


def test_only_under_20_mph_in_drive_with_fresh_data():
  bs = FmParkBlindspot(FakeParams())
  step(bs, 30)
  step(bs, 10, rl=2.0)
  assert step(bs, 1, rl=2.0, fl=2.0) == (True, False)
  assert step(bs, 1, rl=2.0, fl=2.0, v=21 * CV.MPH_TO_MS) == (False, False)
  assert step(bs, 1, rl=2.0, fl=2.0, drive=False) == (False, False)
  assert bs.update(fm(fl=2.0, rl=2.0, fresh=False), True, SLOW, 0.0, True, -FAR_EDGE, FAR_EDGE) == (False, False)


def test_road_edges_at_truck():
  msg = messaging.new_message('modelV2')
  edges = msg.modelV2.init('roadEdges', 2)
  edges[0].y, edges[1].y = [-3.2, -3.0], [4.1, 4.0]
  assert road_edges_at_truck(msg.modelV2) == (-3.200000047683716, 4.099999904632568)
  empty = messaging.new_message('modelV2')
  assert all(math.isnan(e) for e in road_edges_at_truck(empty.modelV2))


def _dh_state(right_blinker=True, steer=0.0):
  cs = messaging.new_message('carState').carState
  cs.vEgo, cs.rightBlinker, cs.steeringAngleDeg, cs.gearShifter = SLOW, right_blinker, steer, 'drive'
  return cs


def test_desire_helper_holds_only_the_start_of_a_turn(monkeypatch):
  from openpilot.selfdrive.controls.lib import desire_helper as dh_mod
  DH = dh_mod.DesireHelper()
  DH.lane_turn_controller.enabled = True
  DH.lane_turn_controller.read_params = lambda: None
  DH.lane_turn_controller.lane_turn_value = 20 * CV.MPH_TO_MS
  DH.fm_park_bs = FmParkBlindspot(FakeParams())
  car_beside = fm(rr=2.0, fr=2.0)

  def run(n, f, cs):
    for _ in range(n):
      DH.update(cs, True, 0.0, fm_car_state=f, fm_fresh=True, road_edges=(-FAR_EDGE, FAR_EDGE))

  run(25, car_beside, _dh_state(right_blinker=False))     # a car beside on the right, no blinker
  run(1, car_beside, _dh_state())                          # blinker on: the turn waits
  assert DH.fm_park_bs_right and DH.lane_turn_direction == TurnDirection.none
  run(30, fm(), _dh_state())                               # it clears (hold + 1 s): the turn starts
  assert DH.lane_turn_direction == TurnDirection.turnRight
  run(40, car_beside, _dh_state(steer=-10.0))              # a car comes alongside mid-turn: not cancelled
  assert DH.fm_park_bs_right and DH.lane_turn_direction == TurnDirection.turnRight


def test_a_queue_guard_hold_is_not_cancelled_by_a_car_alongside():
  # stopped behind a car in a turn lane, blinker on, Queue Guard holding; a car stops alongside on the turn side (dual
  # turn lanes): the held turn must come back when the car ahead pulls away (independent review, Dec 9)
  from openpilot.selfdrive.controls.lib import desire_helper as dh_mod
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_queue_guard import FmQueueGuard, PARAM as QG_PARAM
  DH = dh_mod.DesireHelper()
  DH.lane_turn_controller.enabled = True
  DH.lane_turn_controller.read_params = lambda: None
  DH.lane_turn_controller.lane_turn_value = 20 * CV.MPH_TO_MS
  DH.fm_park_bs = FmParkBlindspot(FakeParams())
  DH.fm_queue_guard = FmQueueGuard(SimpleNamespace(get_bool=lambda k: k == QG_PARAM))
  lead = SimpleNamespace(present=True, dRel=5.0, vLead=0.0, radar=True, modelProb=0.9)
  cs = _dh_state()
  cs.vEgo = 0.0
  beside = fm()
  holds, turns = [], []
  for i in range(400):
    t = i * 0.05
    if t >= 5:
      beside = fm(rr=2.0, fr=2.0)
    if t >= 10:
      lead.dRel, lead.vLead, cs.vEgo = 30.0, 3.0, 2.0
    DH.update(cs, True, 0.0, lead=lead, curvature=0.0, fm_car_state=beside, fm_fresh=True, road_edges=(-FAR_EDGE, FAR_EDGE))
    holds.append(DH.fm_queue_hold)
    turns.append(DH.lane_turn_direction)
  assert any(holds[:200]) and DH.fm_park_bs_right
  assert turns[-1] == TurnDirection.turnRight


def test_both_modelds_pass_it_and_log_it():
  for p in ("openpilot/selfdrive/modeld/modeld.py", "openpilot/sunnypilot/modeld_v2/modeld.py"):
    src = (REPO / p).read_text()
    assert "fm_car_state=sm['fmCarState']" in src and "road_edges=road_edges_at_truck(" in src, p
    assert "fmParkBlindspotLeft = DH.fm_park_bs_left" in src and "fmParkBlindspotRight = DH.fm_park_bs_right" in src, p


def test_off_the_desire_helper_is_unchanged():
  # AdventurePilot port: with the toggle off, a car beside (fresh side sensors) changes nothing: the same turn desire and
  # lane change outputs as a DesireHelper given no fmCarState at all, frame by frame
  from openpilot.selfdrive.controls.lib import desire_helper as dh_mod
  dhs = []
  for _ in range(2):
    DH = dh_mod.DesireHelper()
    DH.lane_turn_controller.enabled = True
    DH.lane_turn_controller.read_params = lambda: None
    DH.lane_turn_controller.lane_turn_value = 20 * CV.MPH_TO_MS
    DH.fm_park_bs = FmParkBlindspot(FakeParams(False))
    dhs.append(DH)
  car_beside = fm(rr=2.0, fr=2.0)
  for i in range(300):
    cs = _dh_state(right_blinker=60 <= i < 200)
    dhs[0].update(cs, True, 0.0, fm_car_state=car_beside, fm_fresh=True, road_edges=(-FAR_EDGE, FAR_EDGE))
    dhs[1].update(cs, True, 0.0)
    a, b = dhs
    assert (a.desire, a.lane_turn_direction, a.lane_change_state, a.lane_change_direction) == \
           (b.desire, b.lane_turn_direction, b.lane_change_state, b.lane_change_direction)
    assert not a.fm_park_bs_left and not a.fm_park_bs_right
