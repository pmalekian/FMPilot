"""FM Pilot: Queue Guard's Catch a Crawling Queue (Rivian's camera): the matcher (fm_queue_rivian.py), the crawl hold in
fm_queue_guard.py, and its wiring (DesireHelper, modeld, the params key and Sunnylink entry). Situations from the Dec 7-10
drives: 00000149 --1 +50 s (a left, rolling up behind a car slowing 2.2 -> 0.1 m/s 12 -> 6 m ahead) and 0000015a --2
+23.5 s (a right, the car ahead in the turn at 0.6 m/s, then speeding up)."""
import math
import random
import re
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib import fm_queue_guard as qg
from openpilot.sunnypilot.selfdrive.controls.lib.fm_queue_guard import (FmQueueGuard, PARAM, PARAM_APPROACH, PARAM_CREEP,
                                                                         PARAM_PULL_AWAY, PARAM_RIVIAN)
from openpilot.sunnypilot.selfdrive.controls.lib.fm_queue_rivian import (AMBIGUOUS, CONFIRMED, NO_LIST, NO_MATCH, OFF,
                                                                          OUT_OF_PATH, match_lead, path_offset)

REPO = Path(__file__).resolve().parents[6]


def obj(distance, lateral=0.0, speed=1.5, slot=0, lateral_speed=0.0):
  """A camera record as fmCarState.rivianObjects has it (lateral positive right)."""
  return NS(slot=slot, distance=distance, lateral=lateral, speed=speed, lateralSpeed=lateral_speed)


class TestMatchLead:
  def test_one_car_at_the_lead_is_confirmed(self):
    st, o = match_lead([obj(12.4, 0.3, 1.6)], 12.0, -0.4, 1.5)  # radar yRel -0.4 = 0.4 m right
    assert st == CONFIRMED and o.distance == 12.4

  def test_no_list(self):
    assert match_lead(None, 12.0, 0.0, 1.5) == (NO_LIST, None)

  @pytest.mark.parametrize("o", [
    obj(16.0),               # 4 m off in distance
    obj(12.0, speed=3.0),    # 1.5 m/s off in speed
    obj(12.0, lateral=1.5),  # the other side of the radar's lead
  ])
  def test_no_match(self, o):
    assert match_lead([o], 12.0, 0.0, 1.5) == (NO_MATCH, None)

  def test_empty_list_is_no_match(self):
    assert match_lead([], 12.0, 0.0, 1.5) == (NO_MATCH, None)

  def test_two_cars_at_the_lead_are_ambiguous(self):
    assert match_lead([obj(12.0, -0.4), obj(12.5, 0.5)], 12.0, 0.0, 1.5) == (AMBIGUOUS, None)

  def test_one_car_in_two_slots_is_one_car(self):
    # a slot handover caught mid-cycle: the same car in slots 0 and 3, a few cm apart
    st, o = match_lead([obj(12.0, 0.1, slot=0), obj(12.3, 0.2, slot=3), obj(30.0, -3.0, slot=1)], 12.0, 0.0, 1.5)
    assert st == CONFIRMED and o.slot == 0

  def test_out_of_path(self):
    st, o = match_lead([obj(10.0, 2.0)], 10.0, -2.0, 1.5)  # the radar and the camera both put it 2 m right
    assert st == OUT_OF_PATH and o is not None

  def test_path_bends_with_the_truck(self):
    # 1.8 m right at 10 m: out of a straight path, in a right-bending one (0.02 1/m bends it 1 m right there)
    assert path_offset(0.02, 10.0) == pytest.approx(1.0)
    assert match_lead([obj(10.0, 1.8)], 10.0, -1.8, 1.5)[0] == OUT_OF_PATH
    assert match_lead([obj(10.0, 1.8)], 10.0, -1.8, 1.5, curvature=0.02)[0] == CONFIRMED
    assert match_lead([obj(10.0, 1.8)], 10.0, -1.8, 1.5, curvature=-0.02)[0] == OUT_OF_PATH

  def test_record_at_the_lateral_rail_is_not_trusted(self):
    # the 9-bit lateral wraps past +-12.8 m: a record at its end may be a car turning off on the other side
    assert match_lead([obj(10.0, 12.75)], 10.0, -12.0, 1.5) == (NO_MATCH, None)

  def test_no_radar_speed_is_no_match(self):
    assert match_lead([obj(12.0)], 12.0, 0.0, math.nan) == (NO_MATCH, None)


class FakeParams:
  def __init__(self, **values):
    self.values = {PARAM: True, PARAM_PULL_AWAY: True, PARAM_CREEP: False, PARAM_APPROACH: True, PARAM_RIVIAN: True}
    self.values.update(values)

  def get_bool(self, key):
    return bool(self.values.get(key))

  def get(self, key, return_default=False):
    return self.values.get(key)


def guard(**values):
  return FmQueueGuard(FakeParams(**values))


def drive(g, n=1, v=4.0, d=12.0, lead_v=1.5, y=0.0, objs='match', sign=-1, wheel=0.0, confirmed=True, k=0.0):
  """n model frames with a radar+model lead (d=None: no lead); objs='match' puts one camera car on the lead."""
  out = None
  for _ in range(n):
    present = d is not None
    cams = [obj(d, -y, lead_v)] if objs == 'match' and present else objs if objs != 'match' else []
    out = g.update(sign, v, k, DT_MDL, present, d if present else math.inf, lead_v if present else math.nan, wheel,
                   confirmed and present, y, cams)
    if present:
      d += (lead_v - v) * DT_MDL
  return out


class TestCrawlHold:
  def test_param_declared_off(self):
    keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
    assert re.search(r'\{"FM_TurnQueueGuardRivian", \{PERSISTENT \| BACKUP, BOOL, "0"\}\}', keys)

  def test_sunnylink_entry_under_rolling_up(self):
    src = (REPO / "openpilot/sunnypilot/sunnylink/settings_ui_src/pages/steering.yaml").read_text()
    block = src[src.index("key: FM_TurnQueueGuardRivian"):][:1500]
    assert "FM_TurnQueueGuardApproach" in block  # shown only with Catch Rolling Up to a Queue on

  def test_holds_a_confirmed_crawling_car_after_0_5_s(self):
    g = guard()
    assert not drive(g, n=9)  # 0.45 s
    assert drive(g)
    assert g.rule == 4 and g.crawl_hold and g.rivian_match == CONFIRMED

  def test_off_never_holds_a_crawling_car(self):
    assert not drive(guard(**{PARAM_RIVIAN: False}), n=40)
    assert not drive(guard(**{PARAM_APPROACH: False}), n=40)  # it is a sub-option of Catch Rolling Up to a Queue

  def test_today_rules_still_hold_a_stopped_car_with_it_on(self):
    g = guard()
    assert drive(g, n=10, lead_v=0.0, objs=[])  # the camera has dropped the stopped car
    assert g.rule == 3

  def test_slot_changes_do_not_break_it(self):
    g = guard()
    d = 12.0
    for i in range(10):
      cams = [obj(30.0, -3.0, 8.0, slot=i % 2), obj(d, 0.0, 1.5, slot=(i + 1) % 3 + 2)]
      held = g.update(-1, 4.0, 0.0, DT_MDL, True, d, 1.5, 0.0, True, 0.0, cams)
      d += (1.5 - 4.0) * DT_MDL
    assert held and g.rule == 4

  @pytest.mark.parametrize("objs", [None, [], [obj(12.0, -0.4), obj(12.3, 0.6)], [obj(12.0, 3.0)]],
                           ids=["stale", "no match", "ambiguous", "out of path"])
  def test_weak_corroboration_starts_nothing(self, objs):
    g = guard()
    assert not drive(g, n=40, objs=objs, y=-3.0 if objs and objs[0].lateral == 3.0 else 0.0)
    assert g.rule == 0

  def test_a_stale_frame_restarts_the_wait(self):
    g = guard()
    assert not drive(g, n=8)
    assert not drive(g, objs=None)
    assert not drive(g, n=9)
    assert drive(g)

  @pytest.mark.parametrize("v, d, lead_v, wheel, confirmed", [
    (7.0, 12.0, 1.5, 0.0, True),   # over 15 mph
    (0.5, 12.0, 1.5, 0.0, True),   # stopped further back
    (4.0, 40.0, 1.5, 0.0, True),   # too far (35 m after 2 s)
    (4.0, 12.0, 3.2, 0.0, True),   # not crawling
    (4.0, 12.0, 1.5, 35.0, True),  # already turning left
    (4.0, 12.0, 1.5, 0.0, False),  # the radar or the model alone
  ])
  def test_does_not_start(self, v, d, lead_v, wheel, confirmed):
    assert not drive(guard(), n=40, v=v, d=d, lead_v=lead_v, wheel=wheel, confirmed=confirmed)

  def test_lead_moving_aside_lets_go(self):
    g = guard()
    assert drive(g, n=10, d=10.0, v=3.0)
    assert drive(g, n=5, d=10.0, v=3.0, y=-2.2, objs=[obj(10.0, 2.2, 1.5)])  # 0.25 s out of the path
    assert not drive(g, n=1, d=10.0, v=3.0, y=-2.2, objs=[obj(10.0, 2.2, 1.5)])  # 0.3 s

  def test_short_slip_out_of_the_path_keeps_holding(self):
    g = guard()
    assert drive(g, n=10, d=10.0, v=3.0)
    assert drive(g, n=4, d=10.0, v=3.0, y=-2.2, objs=[obj(10.0, 2.2, 1.5)])
    assert drive(g, n=20, d=10.0, v=3.0)

  def test_car_revealed_behind_is_held_if_confirmed(self):
    g = guard()
    assert drive(g, n=10, d=8.0, v=2.0, lead_v=1.0)
    # the held car turns off; the radar jumps to the next car in the queue, 16 m ahead, crawling, confirmed
    assert drive(g, n=40, d=16.0, v=2.0, lead_v=1.0)
    assert g.rule == 4

  def test_car_revealed_behind_unconfirmed_lets_go(self):
    g = guard()
    assert drive(g, n=10, d=8.0, v=2.0, lead_v=1.0)
    assert drive(g, n=19, d=16.0, v=2.0, lead_v=1.0, objs=[])  # 0.95 s to be confirmed
    assert not drive(g, n=1, d=16.0, v=2.0, lead_v=1.0, objs=[])

  def test_revealed_stopped_car_falls_back_to_the_approach_hold(self):
    g = guard()
    assert drive(g, n=10, d=8.0, v=2.0, lead_v=1.0)
    assert drive(g, n=20, d=16.0, v=2.0, lead_v=0.0, objs=[])  # stopped: the camera leaves it out
    assert g.rule == 3 and g.approach_hold

  def test_camera_dropping_the_car_as_it_stops_falls_back(self):
    g = guard()
    assert drive(g, n=10, d=12.0, v=3.0, lead_v=1.0)
    assert drive(g, n=25, d=11.0, v=3.0, lead_v=0.0, objs=[])
    assert g.rule == 3  # today's approach hold, which hands over to the creep rules in the queue
    assert drive(g, n=2, d=7.0, v=1.0, lead_v=0.0, objs=[])
    assert g.rule == 2

  def test_camera_dropping_a_moving_car_lets_go(self):
    g = guard()
    assert drive(g, n=10, d=12.0, v=3.0, lead_v=1.5)
    assert drive(g, n=19, d=12.0, v=3.0, lead_v=1.5, objs=None)
    assert not drive(g, n=1, d=12.0, v=3.0, lead_v=1.5, objs=None)  # 1 s unconfirmed, and not stopped

  def test_queue_pulling_away_lets_go(self):
    g = guard()
    assert drive(g, n=10, d=10.0, v=2.0, lead_v=2.5)
    assert drive(g, n=9, d=10.0, v=2.0, lead_v=4.0)  # 0.45 s at 4 m/s
    assert not drive(g, n=1, d=10.0, v=2.0, lead_v=4.0)

  def test_car_speeding_up_lets_go_and_is_not_taken_again(self):
    # 0000015a --2 +23.5 s: the car ahead at 0.6 m/s in its own right turn, then speeding up
    g = guard()
    assert drive(g, n=10, d=10.0, v=4.0, lead_v=0.6, sign=1)
    assert drive(g, n=9, d=8.0, v=3.0, lead_v=1.9, sign=1)  # 1.3 m/s faster, but not yet really moving
    assert drive(g, n=9, d=8.0, v=3.0, lead_v=2.1, sign=1)
    assert not drive(g, n=1, d=8.0, v=3.0, lead_v=2.1, sign=1)  # 0.5 s really moving and 1.5 m/s above its slowest
    assert not drive(g, n=40, d=8.0, v=3.0, lead_v=2.1, sign=1)

  def test_car_slowing_from_a_crawl_keeps_holding(self):
    # 00000149 --1: 2.2 -> 0.1 m/s; a hold started at 2.5 m/s doesn't let go at 3 m/s noise
    g = guard()
    assert drive(g, n=10, d=12.0, v=4.0, lead_v=2.5)
    assert drive(g, n=4, d=11.0, v=4.0, lead_v=3.2)
    for lead_v in (2.0, 1.5, 1.0, 0.5):
      assert drive(g, n=5, d=10.0, v=3.0, lead_v=lead_v)
    assert g.rule == 4

  def test_turn_ends_or_truck_turns_lets_go(self):
    g = guard()
    assert drive(g, n=10)
    assert not drive(g, sign=0)
    g = guard()
    assert drive(g, n=10, v=3.0)
    bend = path_offset(-0.05, 12.0)  # the car follows the truck's path round the bend, so the camera keeps it in the path
    assert drive(g, n=23, v=3.0, k=-0.05, y=-bend, objs=[obj(12.0, bend, 1.5)])  # 3 m/s at 0.05 1/m: 9.9 deg
    assert not drive(g, n=1, v=3.0, k=-0.05, y=-bend, objs=[obj(12.0, bend, 1.5)])  # 10.3 deg turned

  def test_logging_fields(self):
    g = guard()
    drive(g, n=10, d=12.0, y=-0.4, objs=[obj(12.2, 0.35, 1.5)])
    assert g.rivian_match == CONFIRMED and g.rivian_obj.distance == 12.2 and g.rivian_obj.lateral == 0.35
    drive(g, sign=0)
    assert g.rivian_match == OFF and g.rivian_obj is None and g.rule == 0


class TestKeyOffUnchanged:
  """With FM_TurnQueueGuardRivian off, the guard does what it did before the option, frame for frame, whatever the camera
  says (the Dec 10 replay over 278k frames of the Dec 7-10 drives found 0 differences against the previous commit)."""

  @staticmethod
  def frames(seed, n=3000):
    rng = random.Random(seed)
    sign, v, d, lead_v, wheel = -1, 3.0, 12.0, 0.0, 0.0
    for _ in range(n):
      if rng.random() < 0.01:
        sign = rng.choice((-1, 0, 1))
      v = min(max(v + rng.uniform(-0.3, 0.3), 0.0), 9.0)
      lead_v = min(max(lead_v + rng.uniform(-0.3, 0.3), -0.5), 5.0)
      d = d + (lead_v - v) * DT_MDL if rng.random() > 0.01 else rng.uniform(2.0, 40.0)
      d = min(max(d, 1.0), 45.0)
      wheel = min(max(wheel + rng.uniform(-3, 3), -90), 90)
      present = rng.random() > 0.05
      objs = rng.choice((None, [], [obj(d, rng.uniform(-1, 1), lead_v)], [obj(d, 0.0, lead_v), obj(d + 0.5, 1.0, lead_v)]))
      yield (sign, v, rng.uniform(-0.02, 0.02), DT_MDL, present, d if present else math.inf, lead_v if present else math.nan,
             wheel, present and rng.random() > 0.1, rng.uniform(-1.5, 1.5), objs)

  @pytest.mark.parametrize("seed", range(4))
  @pytest.mark.parametrize("creep", [False, True])
  def test_same_holds_as_without_the_camera(self, seed, creep):
    off = guard(**{PARAM_RIVIAN: False, PARAM_CREEP: creep})
    ref = guard(**{PARAM_RIVIAN: False, PARAM_CREEP: creep})
    for f in self.frames(seed):
      assert off.update(*f) == ref.update(*f[:9])
      assert off.straight_sign == ref.straight_sign
      assert off.rivian_match == OFF and not off.crawl_hold

  def test_on_only_adds_crawl_holds(self):
    # with it on, every frame that differs from off is a crawl hold (or its fallback approach hold right after one)
    on, off = guard(), guard(**{PARAM_RIVIAN: False})
    crawled = False
    for f in self.frames(7, n=20000):
      h_on, h_off = on.update(*f), off.update(*f)
      crawled = (crawled and h_on) or on.crawl_hold
      if h_on != h_off:
        assert crawled or not h_on


def desire_helper(monkeypatch):
  import openpilot.selfdrive.controls.lib.desire_helper as dhm
  from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LANE_CHANGE_SPEED_MIN
  monkeypatch.setattr(dhm, "FmQueueGuard", lambda: FmQueueGuard(FakeParams()))
  dh = dhm.DesireHelper()
  dh.lane_turn_controller.enabled = True
  dh.lane_turn_controller.lane_turn_value = LANE_CHANGE_SPEED_MIN + 5.0
  dh.lane_turn_controller.read_params = lambda: None
  return dh


def test_desire_helper_passes_the_camera_objects(monkeypatch):
  dh = desire_helper(monkeypatch)
  carstate = NS(vEgo=4.0, leftBlinker=True, rightBlinker=False, steeringPressed=False, steeringTorque=0.0, steeringAngleDeg=0.0,
                leftBlindspot=False, rightBlindspot=False, brakePressed=False, gearShifter='drive')
  lead = NS(present=True, dRel=12.0, vLead=1.5, yRel=0.0, radar=True, modelProb=0.9)
  fm = NS(rivianObjectsFresh=True, rivianObjects=[obj(12.0, 0.0, 1.5)], parkFresh=False)
  for _ in range(10):
    dh.update(carstate, True, 0.0, lead=lead, fm_car_state=fm, fm_fresh=True)
  assert dh.fm_queue_hold and dh.fm_queue_guard.rule == 4
  # fmCarState not alive: no list, so no crawl hold starts
  dh2 = desire_helper(monkeypatch)
  for _ in range(20):
    dh2.update(carstate, True, 0.0, lead=lead, fm_car_state=fm, fm_fresh=False)
  assert not dh2.fm_queue_hold and dh2.fm_queue_guard.rivian_match == NO_LIST


def test_modeld_logs_the_rule_and_match():
  for path in ("openpilot/sunnypilot/modeld_v2/modeld.py", "openpilot/selfdrive/modeld/modeld.py"):
    src = (REPO / path).read_text()
    assert "modelDataV2SP.fmQueueRule = fm_qg.rule" in src
    assert "modelDataV2SP.fmQueueRivianMatch = fm_qg.rivian_match" in src


def test_constants_tie_to_the_approach_rule():
  assert qg.CRAWL_LEAD_SPEED > qg.APPROACH_LEAD_STOPPED
  assert qg.CRAWL_RELEASE_SPEED > qg.CRAWL_LEAD_SPEED
  assert qg.PULL_AWAY_LEAD + 0.0 < qg.CRAWL_LEAD_SPEED  # so the speed-up part needs CRAWL_SPEEDUP, not 2 m/s alone
