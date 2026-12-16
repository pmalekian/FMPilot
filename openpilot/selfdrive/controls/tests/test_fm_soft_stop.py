"""FM Pilot Soft Final Stop (longcontrol.py, FM_SoftFinalStop): the stopping state holds the request until the wheels
stop instead of ramping toward stopAccel, only while the plan is gentle and for at most SOFT_STOP_MAX_TIME.
FM Pilot's tests (c6f282951), plus: it and AdventurePilot's own Rivian stop handling (StandstillHold, drag feedforward)
act at different moments and don't fight when both are on."""
import re
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car.rivian.values import CAR
from opendbc.car.rivian.interface import CarInterface
from openpilot.cereal import custom
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState, SOFT_STOP_MAX_TIME
import itertools

REPO = Path(__file__).resolve().parents[4]


def cs(v=0.25, standstill=False, a=-0.3):
  return SimpleNamespace(vEgo=v, aEgo=a, standstill=standstill, brakePressed=False,
                         cruiseState=SimpleNamespace(standstill=False))


def loc(soft):
  CP = CarInterface.get_params(CAR.RIVIAN_R1, {i: {} for i in range(8)}, [], alpha_long=True, is_release=False, docs=False)
  lc = LongControl(CP, custom.CarParamsSP.new_message())
  lc.soft_stop = soft
  return lc, CP


def approach(lc, frames=600):
  """Rolling in under the PID on a gentle plan; the truck brakes 0.3 m/s^2 harder than asked, so the integrator
  builds up and the request ends above 0 (as logged: -0.0..+0.14 at shouldStop)."""
  out = None
  for _ in range(frames):
    out = lc.update(True, cs(v=1.0, a=-0.45), -0.15, False, (-3.5, 2.0))
  assert out > 0.0
  return out


def stop(lc, frames, a_target=-0.3, standstill_after=None, a_ego=-0.3):
  outs = []
  for i in range(frames):
    still = standstill_after is not None and i >= standstill_after
    a = a_ego(i) if callable(a_ego) else a_ego
    outs.append(lc.update(True, cs(v=0.0 if still else 0.25, standstill=still, a=a), a_target, True, (-3.5, 2.0)))
  return outs


def test_off_by_default():
  keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
  assert re.search(r'"FM_SoftFinalStop", \{PERSISTENT \| BACKUP, BOOL, "0"\}', keys)
  CP = loc(False)[1]
  assert LongControl(CP, custom.CarParamsSP.new_message()).soft_stop is False


def test_stock_ramps_toward_stop_accel():
  lc, CP = loc(False)
  approach(lc)
  outs = stop(lc, 60)
  assert lc.long_control_state == LongCtrlState.stopping
  assert outs[0] == pytest.approx(-DT_CTRL)  # from 0 (never positive), ramping at 1 m/s^3
  assert outs[-1] < outs[0] - 0.15
  assert outs[-1] >= CP.stopAccel - DT_CTRL - 1e-6  # stock stops one step past stopAccel


def test_soft_holds_until_the_wheels_stop_then_ramps():
  lc, CP = loc(True)
  approach(lc)
  outs = stop(lc, 120, standstill_after=50)
  assert outs[0] == 0.0 and max(outs[:50]) == 0.0    # held at 0 while rolling, never positive
  assert outs[-1] == pytest.approx(CP.stopAccel - DT_CTRL)  # the usual hold once stopped (stock: one step past)
  assert outs[60] < outs[49]


def test_soft_hold_times_out():
  lc, _CP = loc(True)
  approach(lc)
  n = int(SOFT_STOP_MAX_TIME / DT_CTRL)
  outs = stop(lc, n + 50)  # wheels never stop
  assert outs[n - 1] == pytest.approx(outs[0])
  assert outs[-1] < outs[n - 1]


def test_soft_not_when_the_plan_brakes():
  lc, _ = loc(True)
  approach(lc)
  outs = stop(lc, 30, a_target=-0.8)
  assert outs[-1] < outs[0] - 0.2 * 0.9


def test_soft_not_on_a_creep_the_plan_stops():
  # the stopping state can start while the truck creeps (not slowing): ramp as stock, no 0 m/s^2 hold (review, Dec 9)
  lc_soft, _ = loc(True)
  lc_stock, _ = loc(False)
  approach(lc_soft)
  approach(lc_stock)
  assert stop(lc_soft, 40, a_ego=0.0) == stop(lc_stock, 40, a_ego=0.0)


def test_soft_hands_back_to_the_ramp_if_the_stop_stalls():
  lc, _ = loc(True)
  approach(lc)
  outs = stop(lc, 60, a_ego=lambda i: -0.3 if i < 20 else 0.0)
  assert max(outs[:20]) == 0.0 and outs[-1] < -0.2  # held while slowing, ramps to stopAccel once it stops slowing
  assert all(b - a >= -DT_CTRL - 1e-9 for a, b in itertools.pairwise(outs))  # no step


def test_real_braking_untouched():
  lc, _CP = loc(True)
  lc.last_output_accel = -1.2
  lc.long_control_state = LongCtrlState.stopping
  outs = stop(lc, 10)
  assert all(o == pytest.approx(-1.2) for o in outs)  # below stopAccel: held as stock does


def test_controlsd_sets_it_for_rivian():
  src = (REPO / "openpilot" / "selfdrive" / "controls" / "controlsd.py").read_text()
  i = src.index("if self.CP.brand == 'rivian':", src.index("def _fm_update_params"))
  assert 'self.LoC.soft_stop = self.params.get_bool("FM_SoftFinalStop")' in src[i:i + 400]


# AdventurePilot's Rivian car controller after longcontrol: StandstillHold, then the drag feedforward while long is allowed
# (carcontroller.py). A stand-in for that chain, using AP's own classes and constants.
def ap_car_chain(hold, accel, state, CS):
  from opendbc.car.rivian.values import CarControllerParams
  long_accel = hold.update(accel, state, CS.standstill, CS.vEgo, True)
  ff = float(np.interp(CS.vEgo, CarControllerParams.ACCEL_FF_DRAG_BP, CarControllerParams.ACCEL_FF_DRAG_V))
  return float(np.clip(long_accel + ff, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX)), ff


def full_stop(soft, frames=300, stop_at=60):
  """Slowing to a stop, then held: what longcontrol asks and what AP's car controller sends."""
  from opendbc.car.rivian.standstill_hold import StandstillHold
  lc, CP = loc(soft)
  approach(lc)
  hold = StandstillHold(CP.stopAccel)
  rows = []
  for i in range(frames):
    still = i >= stop_at
    CS = cs(v=0.0 if still else 0.25 * (1 - i / stop_at) + 0.02, standstill=still, a=0.0 if still else -0.3)
    req = lc.update(True, CS, -0.3, True, (-3.5, 2.0))
    sent, ff = ap_car_chain(hold, req, lc.long_control_state, CS)
    rows.append((req, sent, ff, hold.active, still))
  return rows, CP


def test_ap_stop_handling_and_soft_stop_act_at_different_moments():
  rows, CP = full_stop(True)
  rolling = [r for r in rows if not r[4]]
  stopped = [r for r in rows if r[4]]
  # while rolling (Soft Final Stop's window): StandstillHold is not active and the drag feedforward is 0 under 0.8 m/s, so
  # the truck gets exactly the soft request, held at 0
  assert all(not r[3] and r[2] == 0.0 and r[1] == r[0] == 0.0 for r in rolling)
  # once stopped, Soft Final Stop has let go and AP's StandstillHold holds at stopAccel (at once: the truck is already still;
  # longcontrol's own ramp gets there 0.2 s later, one step past it as stock does)
  assert all(r[3] for r in stopped)
  assert stopped[0][1] == pytest.approx(CP.stopAccel)
  assert stopped[-1][1] == pytest.approx(CP.stopAccel - DT_CTRL)


@pytest.mark.parametrize("soft", [False, True])
def test_ap_stop_chain_never_pushes_and_never_releases_mid_stop(soft):
  """Both on or AP's alone: the sent request never goes above 0 during the stop and only ever eases down toward the hold
  (no fight: neither undoes the other)."""
  rows, CP = full_stop(soft)
  sent = [r[1] for r in rows]
  assert max(sent) <= 0.0
  assert all(b <= a + 1e-9 for a, b in itertools.pairwise(sent))
  assert sent[-1] == pytest.approx(CP.stopAccel - DT_CTRL)


def test_after_the_stop_soft_and_stock_are_the_same():
  soft, _ = full_stop(True)
  stock, _ = full_stop(False)
  assert [r[1] for r in soft[-100:]] == pytest.approx([r[1] for r in stock[-100:]])


@pytest.mark.parametrize("candidate_active", [False, True])
def test_candidate_error_never_breaks_longcontrol(candidate_active):
  """The Soft Final Stop feedback candidate (shadow, or sent with its hidden key) raising: longcontrol runs the stock
  path, the same requests as with no candidate at all."""
  ref, _ = loc(False)
  lc, _ = loc(False)
  lc.fm_soft_fb_active = candidate_active

  def boom(*args, **kwargs):
    raise ValueError("test")
  lc.fm_soft_fb.update = boom
  assert approach(ref) == approach(lc)
  assert stop(ref, 80, standstill_after=60) == stop(lc, 80, standstill_after=60)
  assert lc.fm_soft_fb_failed


def test_controlsd_feeds_and_logs_the_candidate():
  src = (REPO / "openpilot" / "selfdrive" / "controls" / "controlsd.py").read_text()
  assert "'fmCarState'" in src and "self.LoC.fm_brake_fb = BrakeFeedback.from_fm_car_state(fm)" in src
  assert "self.LoC.fm_soft_fb.fill(CC_SP.fmSoftStopFb, self.LoC.fm_soft_fb_active)" in src
  i = src.index("if self.CP.brand == 'rivian':", src.index("def _fm_update_params"))
  assert "self.LoC.fm_soft_fb_active = self.params.get_bool(FM_SOFT_FB_PARAM)" in src[i:i + 400]
