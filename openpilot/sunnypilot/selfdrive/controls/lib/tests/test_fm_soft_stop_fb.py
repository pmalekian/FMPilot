"""FM Pilot Soft Final Stop feedback candidate (fm_soft_stop_fb.py): eases the final ramp only while the truck is already
slowing adequately; stale feedback or radar, a stronger braking request, a closing gap, a stalled stop or the time limit
take the normal (stock) ramp; the VDM's strong friction request is logged only; shadow unless FM_SoftFinalStopFeedback is
on."""
import json
import re
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.rivian.interface import CarInterface
from opendbc.car.rivian.values import CAR
from openpilot.cereal import custom, messaging
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.longcontrol import (SOFT_STOP_MAX_AEGO, SOFT_STOP_MAX_SPEED, SOFT_STOP_MIN_PLAN_ACCEL,
                                                          LongControl, LongCtrlState, soft_stop_hold)
from openpilot.sunnypilot.selfdrive.controls.lib import fm_soft_stop_fb as fb_mod
from openpilot.sunnypilot.selfdrive.controls.lib.fm_soft_stop_fb import (
  EASE_MAX, EASING, GAP, HELD, MAX_SPEED, MAX_TIME, NO_LEAD, NONE, NORMAL, NOT_SLOWING, OFF, RADAR_STALE, RAMPED, SLOW_TIME,
  SPEED, STALE, STALLED, STOPPED, STRONGER, TIMEOUT, BrakeFeedback, FmSoftStopFb, Lead, stock_step)

REPO = Path(__file__).resolve().parents[6]
STOP_ACCEL = -0.2
REGEN = BrakeFeedback(1, True, -300.0, 0.0)  # rolling in: friction asked, regen does it (0000014a --6)
STRONG = BrakeFeedback(1, True, -900.0, -700.0)  # the VDM's pre-hold ramp in a stock stop (0000014a --6 +50.4 s)


def run(c, frames, v=0.3, a=-0.3, plan=-0.25, fb=REGEN, last=0.08, lead=NO_LEAD, standstill=False, decel=None):
  """frames of the stopping state; v falls at `decel` (default -a) unless decel=0."""
  out = []
  d = -a if decel is None else decel
  for _ in range(frames):
    vv = v(len(out)) if callable(v) else v
    hold = soft_stop_hold(SimpleNamespace(vEgo=vv, aEgo=a, standstill=standstill), plan, int(round(c.time / DT_CTRL)))
    out.append(c.update(True, last, STOP_ACCEL, vv, a, standstill, plan, hold, fb, lead))
    if not callable(v):
      v = max(v - d * DT_CTRL, 0.0)
  return out


def logged(c, active=False):
  msg = messaging.new_message('carControlSP')
  c.fill(msg.carControlSP.fmSoftStopFb, active)
  return msg.carControlSP.fmSoftStopFb


def test_eases_to_ease_max_and_holds_while_slowing():
  c = FmSoftStopFb()
  out = run(c, 60)
  assert c.state == EASING and c.reason == NONE
  assert out[0] == pytest.approx(0.0 - DT_CTRL)  # from min(+0.08, 0) at the stock rate
  assert out[10] == pytest.approx(EASE_MAX) and out[-1] == pytest.approx(EASE_MAX)  # then held, never above it
  assert STOP_ACCEL - DT_CTRL - 1e-9 <= c.stock <= STOP_ACCEL + 1e-9  # the stock ramp from the same start, logged
  assert c.soft == 0.0  # today's Soft Final Stop holds at 0, where the VDM had no friction request (0000015a --6)


def test_a_request_already_below_ease_max_is_held_where_it_is():
  c = FmSoftStopFb()
  out = run(c, 30, last=-0.12)
  assert c.state == EASING and out[-1] == pytest.approx(-0.12)


def test_real_braking_is_untouched():
  c = FmSoftStopFb()
  out = run(c, 20, last=-0.8)
  assert c.state == NORMAL and c.reason == STRONGER and out[-1] == -0.8


def test_stale_feedback_takes_the_stock_ramp():
  c = FmSoftStopFb()
  out = run(c, 40, fb=None)
  assert c.state == NORMAL and c.reason == STALE
  s, ref = 0.08, []
  for _ in range(40):
    s = stock_step(s, STOP_ACCEL)
    ref.append(s)
  assert out == pytest.approx(ref)


def test_stale_radar_takes_the_stock_ramp():
  c = FmSoftStopFb()
  run(c, 5, lead=None)
  assert c.state == NORMAL and c.reason == RADAR_STALE


def test_stronger_plan_braking():
  c = FmSoftStopFb()
  run(c, 5, plan=-0.6)
  assert c.reason == STRONGER


@pytest.mark.parametrize("lead, reason", [(Lead(True, 2.6), GAP), (Lead(True, 5.0), NONE),
                                          (Lead(True, 4.0, -1.5), GAP),  # a lead rolling back counts
                                          (Lead(True, 4.0, 1.0), NONE)])  # one moving away isn't credited
def test_closing_gap(lead, reason):
  c = FmSoftStopFb()
  run(c, 5, lead=lead)  # 0.3 m/s at 0.3 m/s^2 stops in 0.15 m, 1 s
  assert c.reason == reason
  v = 0.3 - 4 * 0.3 * DT_CTRL
  t = v / 0.3
  assert c.stop_gap == pytest.approx(lead.dist + min(lead.v, 0.0) * t - v * t / 2)


def test_regen_only_braking_keeps_easing_while_slowing():
  # the VDM's type 0 (no friction request) while regen slows the truck: 0000015b --6 +58.3..59.3 s
  c = FmSoftStopFb()
  out = run(c, 60, fb=BrakeFeedback(0, False, 0.0, 0.0))
  assert c.state == EASING and c.reason == NONE and out[-1] == pytest.approx(EASE_MAX)


def test_the_vdms_strong_friction_request_is_logged_only():
  # the VDM's pre-hold ramp passes -700 Nm in most stock stops: our ramp would add to the squeeze
  c = FmSoftStopFb()
  out = run(c, 60, fb=STRONG)
  assert c.state == EASING and c.reason == NONE and out[-1] == pytest.approx(EASE_MAX)
  assert logged(c).vdmStrong
  run(c, 1, fb=REGEN)
  assert c.vdm_strong  # kept for the stop
  c.reset()
  assert not c.vdm_strong


def test_states_and_reasons_are_distinct_small_codes():
  assert (OFF, EASING, NORMAL, STOPPED, HELD) == tuple(range(5))
  reasons = (NONE, STALE, STRONGER, GAP, STALLED, TIMEOUT, SPEED, RAMPED, RADAR_STALE)
  assert reasons == (0, 1, 2, 3, 4, 6, 7, 8, 9)  # 5 retired (the VDM's strong request, now log only)
  c = FmSoftStopFb()
  for r in reasons:
    c.reason = r
    assert logged(c).reason == r  # every reason fits the log's UInt8


def test_a_stall_shows_at_once_as_in_todays_soft():
  c = FmSoftStopFb()
  run(c, 1, a=-0.09, decel=0.0)  # aEgo above -0.1: today's soft lets go this frame
  assert c.state == NORMAL and c.reason == STALLED
  c = FmSoftStopFb()
  run(c, 1, a=-0.11, decel=0.0)
  assert c.state == EASING


def test_too_slow_to_stop_in_time():
  c = FmSoftStopFb()
  n = int(round(SLOW_TIME / DT_CTRL))
  run(c, n - 1, v=0.45, a=-0.2, decel=0.0)  # 2.25 s to stop at this aEgo
  assert c.state == EASING
  run(c, 2, v=0.45, a=-0.2, decel=0.0)
  assert c.state == NORMAL and c.reason == STALLED


def test_time_limit():
  c = FmSoftStopFb()
  run(c, int(round(MAX_TIME / DT_CTRL)) + 2, a=-0.5, decel=0.0)  # aEgo says slowing, the speed never falls
  assert c.reason == TIMEOUT


def test_above_the_soft_speed_ramps_without_latching():
  c = FmSoftStopFb()
  out = run(c, 10, v=0.7)
  assert c.state == NORMAL and c.reason == SPEED and out[-1] == pytest.approx(-10 * DT_CTRL)
  out2 = run(c, 10, v=0.3, last=out[-1])
  assert c.state == EASING and out2[-1] == pytest.approx(out[-1])  # held where the ramp got to (below EASE_MAX)


def test_the_ramp_reaching_stop_accel_above_the_soft_speed():
  c = FmSoftStopFb()
  run(c, 40, v=0.7, decel=0.0)
  assert c.state == NORMAL and c.reason == RAMPED and c.latched  # not "stronger": nothing asked for more
  out = run(c, 10, v=0.3)
  assert c.reason == RAMPED and out[-1] <= STOP_ACCEL + 1e-9


def test_reason_kept_after_the_ramp_passes_stop_accel():
  c = FmSoftStopFb()
  run(c, 60, fb=None)
  assert c.accel < STOP_ACCEL and c.reason == STALE


def test_time_to_stop_tells_not_slowing_from_stopped():
  c = FmSoftStopFb()
  run(c, 1, a=0.05, decel=0.0)
  assert logged(c).timeToStop == NOT_SLOWING
  run(c, 1, v=0.0, standstill=True)
  assert logged(c).timeToStop == 0.0


def test_stopped_then_hold_confirmed():
  c = FmSoftStopFb()
  run(c, 30)
  out = run(c, 50, v=0.0, standstill=True)
  assert c.state == STOPPED and STOP_ACCEL - DT_CTRL - 1e-9 <= out[-1] <= STOP_ACCEL + 1e-9  # the stock ramp once stopped
  run(c, 5, v=0.0, standstill=True, fb=BrakeFeedback(2, True, -846.0, -500.0))  # hold asked, friction not there yet
  assert c.state == STOPPED
  run(c, 1, v=0.0, standstill=True, fb=BrakeFeedback(2, True, -846.0, -828.0))
  assert c.state == HELD and c.hold_time == pytest.approx(55 * DT_CTRL, abs=DT_CTRL)


def test_friction_time_and_roll_after_standstill():
  # 0000015b --6 +59.3 s: no friction for ~0.5 s after standstill, vEgo briefly -0.03, friction at the hold level before type 2
  c = FmSoftStopFb()
  run(c, 30)
  vs = [0.08, 0.05, 0.03, 0.01, -0.03, -0.01] + [0.0] * 44
  run(c, 50, v=lambda i: vs[i], standstill=True)  # regen's feedback: friction asked, none applied
  assert c.friction_time == 0.0 and c.state == STOPPED
  assert c.roll_speed == pytest.approx(-0.03)  # the filtered vEgo coming down from 0.08 isn't a roll
  run(c, 5, v=0.0, standstill=True, fb=BrakeFeedback(1, True, -900.0, -500.0))
  assert c.friction_time == 0.0
  run(c, 30, v=0.0, standstill=True, fb=BrakeFeedback(1, True, -900.0, -760.0))  # friction there, still type 1
  assert c.friction_time == pytest.approx(55 * DT_CTRL, abs=DT_CTRL) and c.state == STOPPED
  run(c, 1, v=0.0, standstill=True, fb=BrakeFeedback(2, True, -900.0, -760.0))
  assert c.state == HELD and c.hold_time == pytest.approx(85 * DT_CTRL, abs=DT_CTRL)
  log = logged(c)
  assert log.frictionTime == pytest.approx(c.friction_time) and log.rollSpeed == pytest.approx(-0.03)


def test_leaving_the_stopping_state_resets():
  c = FmSoftStopFb()
  run(c, 30)
  assert c.update(False, 0.3, STOP_ACCEL, 1.0, 0.2, False, 0.5, False, REGEN, NO_LEAD) == 0.3
  assert c.state == OFF and c.reason == NONE and not c.latched and c.friction_time == 0.0 and c.roll_speed == 0.0


def test_fill_logs_every_field():
  c = FmSoftStopFb()
  run(c, 30, lead=Lead(True, 6.0))
  log = logged(c)
  assert log.state == EASING and log.accel == pytest.approx(EASE_MAX) and not log.active
  assert log.stockAccel < log.accel < log.softAccel + 1e-6
  assert 0.5 < log.timeToStop < 1.5 and 5.0 < log.stopGap < 6.0 and not log.vdmStrong
  assert logged(c, True).active


# --- longcontrol: shadow by default, sent only with the hidden param

def cs(v=0.25, standstill=False, a=-0.3):
  return SimpleNamespace(vEgo=v, aEgo=a, standstill=standstill, brakePressed=False, cruiseState=SimpleNamespace(standstill=False))


def loc(active=False, soft=False):
  CP = CarInterface.get_params(CAR.RIVIAN_R1, {i: {} for i in range(8)}, [], alpha_long=True, is_release=False, docs=False)
  lc = LongControl(CP, custom.CarParamsSP.new_message())
  lc.soft_stop, lc.fm_soft_fb_active, lc.fm_brake_fb = soft, active, REGEN
  return lc


def stop(lc, frames):
  for _ in range(300):  # rolling in under the PID, the request ends above 0 (as logged)
    lc.update(True, cs(v=1.0, a=-0.45), -0.15, False, (-3.5, 2.0))
  return [lc.update(True, cs(), -0.3, True, (-3.5, 2.0)) for _ in range(frames)]


@pytest.mark.parametrize("soft", [False, True])
def test_shadow_by_default(soft):
  lc_ref, lc = loc(False, soft), loc(False, soft)
  lc_ref.fm_soft_fb = SimpleNamespace(update=lambda *a, **k: 0.0)  # no candidate at all
  assert stop(lc, 60) == pytest.approx(stop(lc_ref, 60))  # the candidate changes nothing sent
  assert lc.long_control_state == LongCtrlState.stopping and lc.fm_soft_fb.state == EASING


def test_sent_with_the_param():
  lc = loc(True)
  out = stop(lc, 60)
  assert out[-1] == pytest.approx(EASE_MAX) and lc.fm_soft_fb.accel == out[-1]


def test_param_hidden_and_off():
  keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
  assert re.search(r'"FM_SoftFinalStopFeedback", \{PERSISTENT \| BACKUP, BOOL, "0"\}', keys)
  ui = (REPO / "openpilot" / "sunnypilot" / "sunnylink" / "settings_ui.json").read_text()
  assert fb_mod.PARAM not in ui and json.loads(ui)
  # the same bounds as today's soft
  assert MAX_SPEED == SOFT_STOP_MAX_SPEED and fb_mod.MIN_PLAN == SOFT_STOP_MIN_PLAN_ACCEL
  assert fb_mod.MIN_DECEL == -SOFT_STOP_MAX_AEGO


def test_logged_soft_is_what_longcontrol_sends_with_soft_final_stop_on():
  lc = loc(False, True)
  for _ in range(300):  # rolling in under the PID, the request ends above 0 (as logged)
    lc.update(True, cs(v=1.0, a=-0.45), -0.15, False, (-3.5, 2.0))
  # held while slowing, let go while aEgo is above -0.1, held again, the 1 s limit while still rolling, then standstill
  frames = ([cs(v=0.3 - 0.003 * i) for i in range(30)] + [cs(v=0.21, a=-0.05)] * 5 +
            [cs(v=0.2 - 0.002 * i) for i in range(80)] + [cs(v=0.0, standstill=True, a=0.0)] * 60)
  outs = []
  for f in frames:
    outs.append(lc.update(True, f, -0.3, True, (-3.5, 2.0)))
    assert lc.long_control_state == LongCtrlState.stopping
    assert lc.fm_soft_fb.soft == pytest.approx(outs[-1], abs=1e-9)
  assert outs[29] == 0.0 and outs[34] < outs[29] and outs[60] == outs[34]  # the holds and the let-go are all exercised
  assert outs[-1] <= STOP_ACCEL + 1e-9


@pytest.mark.parametrize("a_after", [0.0, -0.05, -0.1])
def test_a_stall_leaves_easing_no_later_than_todays_soft(a_after):
  # rolling in at 0.3 m/s^2 before the stop (history full), then 0.3 s into it the truck stops slowing as much; aEgo
  # follows with a 0.15 s lag. Today's soft sends (FM_SoftFinalStop on), the candidate runs in shadow alongside.
  lc = loc(False, True)
  for _ in range(300):
    lc.update(True, cs(v=1.0, a=-0.45), -0.15, False, (-3.5, 2.0))
  v, a_meas = 0.53, -0.3
  for _ in range(60):
    lc.update(True, cs(v=v), -0.25, False, (-3.5, 2.0))
    v -= 0.3 * DT_CTRL
  t_cand = t_soft = None
  prev = None
  for i in range(150):
    t = i * DT_CTRL
    a_true = -0.3 if t < 0.3 else a_after
    a_meas += (a_true - a_meas) * DT_CTRL / 0.15
    out = lc.update(True, cs(v=v, a=a_meas), -0.25, True, (-3.5, 2.0))
    if t_cand is None and lc.fm_soft_fb.state == NORMAL:
      t_cand = t
    if t_soft is None and prev is not None and out < prev - 1e-9:
      t_soft = t
    prev = out
    v = max(v + a_true * DT_CTRL, 0.05)
  assert t_cand is not None and t_soft is not None
  assert lc.fm_soft_fb.reason == STALLED and t_cand <= t_soft
