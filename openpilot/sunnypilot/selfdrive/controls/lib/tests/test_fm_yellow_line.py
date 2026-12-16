"""FM Pilot: Yellow Line Lane Change Block (fm_yellow_line.py), its card and model wiring. FM Pilot c6f282951's tests,
plus: off, the lane change path is AdventurePilot's."""
import re
from pathlib import Path
from types import SimpleNamespace

from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.controls.lib.fm_yellow_line import FmYellowLineBlock, PARAM, ON_TIME, OFF_TIME

REPO = Path(__file__).resolve().parents[6]
FAST = 30 * CV.MPH_TO_MS


class FakeParams:
  def __init__(self, on=True):
    self.on = on

  def get_bool(self, key):
    return self.on if key == PARAM else False


def fm(seen=True, typ=4, color=2, fresh=True):
  return SimpleNamespace(rivianLanesFresh=fresh, rivianLeftSeen=seen, rivianLeftType=typ, rivianLeftColor=color)


def run(b, line, n, v=FAST, a=0.0, fresh=True):
  out = None
  for _ in range(n):
    out = b.update(line, fresh, v, 0.05, a_ego=a)
  return out


def test_off_by_default():
  keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
  assert re.search(rf'"{PARAM}", {{PERSISTENT \| BACKUP, BOOL, "0"}}', keys)
  assert not run(FmYellowLineBlock(FakeParams(False)), fm(), 100)


def test_blocks_double_and_solid_yellow_after_on_time():
  for typ in (4, 1):
    b = FmYellowLineBlock(FakeParams())
    assert not run(b, fm(typ=typ), int(ON_TIME / 0.05) - 1)
    assert run(b, fm(typ=typ), 2)


def test_dashed_yellow_and_white_lines_pass():
  for line in (fm(typ=0, color=2), fm(typ=4, color=1), fm(typ=1, color=1), fm(seen=False)):
    assert not run(FmYellowLineBlock(FakeParams()), line, 100)


def test_clears_after_off_time():
  b = FmYellowLineBlock(FakeParams())
  assert run(b, fm(), 40)
  assert run(b, fm(typ=0, color=1), int(OFF_TIME / 0.05) - 1)
  assert not run(b, fm(typ=0, color=1), 2)


def test_not_below_20_mph_nor_without_camera():
  assert not run(FmYellowLineBlock(FakeParams()), fm(), 100, v=19 * CV.MPH_TO_MS)  # Lane Turn Desire turns untouched
  assert not run(FmYellowLineBlock(FakeParams()), fm(fresh=False), 100)
  assert not run(FmYellowLineBlock(FakeParams()), fm(), 100, fresh=False)


def test_turn_lane_while_braking_passes():
  """00000117 --13 +19 (Dec 2): into a left-turn lane off the double yellow, braking 0.7 m/s^2"""
  b = FmYellowLineBlock(FakeParams())
  assert run(b, fm(), 40)
  assert not run(b, fm(), 40, a=-0.7)
  assert run(b, fm(), 60, a=0.0)


def test_both_modelds_use_it_like_a_road_edge():
  for p in ("openpilot/selfdrive/modeld/modeld.py", "openpilot/sunnypilot/modeld_v2/modeld.py"):
    src = (REPO / p).read_text()
    i = src.index("RELC.update_and_fill")
    j = src.index("DH.update(", i)
    block = src[i:j]
    assert "FM_YELLOW.update" in block and "left_edge = True" in block and "leftLaneChangeEdgeBlock = True" in block, p


def test_off_never_touches_the_edge_flags():
  # off (the default) or without camera data: update() is False every frame, so modeld leaves RELC's edges as they are
  b = FmYellowLineBlock(FakeParams(False))
  assert not any(b.update(fm(), True, FAST, 0.05, a_ego=0.0) for _ in range(200))
  b = FmYellowLineBlock(FakeParams(True))
  assert not any(b.update(fm(), False, FAST, 0.05, a_ego=0.0) for _ in range(200))
