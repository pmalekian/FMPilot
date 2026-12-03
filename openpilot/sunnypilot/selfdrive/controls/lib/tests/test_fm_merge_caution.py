"""FM Pilot Merge Watch, planner side (fm_merge_caution.py), and its wiring."""
import re
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.fm_merge_caution import FmMergeCaution, PARAM, CAP_DOWN, CAP_UP

REPO = Path(__file__).resolve().parents[6]


class FakeParams:
  def __init__(self, on=True):
    self.on = on

  def get_bool(self, key):
    return self.on if key == PARAM else False


def fm(active):
  return SimpleNamespace(rivianMergeCaution=active)


def test_on_by_default():
  keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
  assert re.search(rf'"{PARAM}", {{PERSISTENT \| BACKUP, BOOL, "1"}}', keys)


def test_holds_acceleration_smoothly_never_brakes():
  m = FmMergeCaution(FakeParams())
  outs, prev = [], 1.2
  for _ in range(40):
    prev = m.update(fm(True), True, 1.2, prev, 0.05)
    outs.append(prev)
  assert outs[0] == pytest.approx(1.2 - CAP_DOWN * 0.05)  # from where it was, no step
  assert outs[-1] == pytest.approx(0.0)
  assert min(outs) >= 0.0
  assert m.update(fm(True), True, -0.8, 0.0, 0.05) == pytest.approx(-0.8)  # braking left as it is


def test_lets_go_gently_and_off_or_stale_does_nothing():
  m = FmMergeCaution(FakeParams())
  prev = 1.0
  for _ in range(40):
    prev = m.update(fm(True), True, 1.0, prev, 0.05)
  outs = [m.update(fm(False), True, 1.0, 0.0, 0.05) for _ in range(30)]
  assert outs[0] == pytest.approx(CAP_UP * 0.05)
  assert all(b >= a for a, b in zip(outs, outs[1:], strict=False))
  assert FmMergeCaution(FakeParams(False)).update(fm(True), True, 1.0, 1.0, 0.05) == pytest.approx(1.0)
  assert FmMergeCaution(FakeParams()).update(fm(True), False, 1.0, 1.0, 0.05) == pytest.approx(1.0)


def test_wiring():
  planner = (REPO / "openpilot/selfdrive/controls/lib/longitudinal_planner.py").read_text()
  assert "mc.update(sm['fmCarState']" in planner and "fmPlan.mergeCaution" in planner
  plannerd = (REPO / "openpilot/selfdrive/controls/plannerd.py").read_text()
  assert "'fmCarState'" in plannerd and '"fmCarState"]' in plannerd  # subscribed and never affects plan validity
  sd = (REPO / "openpilot/selfdrive/selfdrived/selfdrived.py").read_text()
  assert "fmMergeCaution" in sd and "['fmPlan']" in sd
  from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP
  from openpilot.cereal import custom
  assert custom.OnroadEventSP.EventName.fmMergeCaution in EVENTS_SP


def test_card_fills_merge_watch():
  src = (REPO / "openpilot/selfdrive/car/card.py").read_text()
  assert "fm_send.fmCarState.rivianMergeCaution = True" in src
