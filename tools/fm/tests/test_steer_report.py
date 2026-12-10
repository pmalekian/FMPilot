"""steer_report.py: CAN decode and bus roles, the echo matcher, segment lookup, and the cause rules on synthetic
traces (the replays and the driver-torque observer are stubbed so each rule is tested alone)."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import steer_report as sr

# --- CAN ------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("address,values", [
  (sr.ACM_STEER, {"ACM_EacEnabled": 1, "ACM_SteeringAngleRequest": -123.4}),
  (sr.ACM_STATUS, {"ACM_FeatureStatus": 2}),
  (sr.ACM_LKA, {"ACM_lkaActToi": 1, "ACM_lkaStrToqReq": -140}),
  (sr.EPAS_ADAS, {"EPAS_EacStatus": 2, "EPAS_EacErrorCode": 12, "EPAS_InternalSas": -45.6, "EPAS_SteeringAngleSpeed": 12.3}),
])
def test_decode_round_trip(address, values):
  got = sr.decode(address, sr.encode(address, values))
  for k, v in values.items():
    assert got[k] == pytest.approx(v, abs=0.051), k


def test_bus_roles():
  # checked on 00000156--85aa196382--1: primary rack on internal bus 0, front-object rack on red panda bus 0 (src 4),
  # stock ACM on the ACM sides (2, 6), our frames echoed at 128 + bus
  assert (sr.PRIMARY_RACK_SRC, sr.FRONT_RACK_SRC, sr.STOCK_ACM_SRC, sr.STOCK_ACM_FO_SRC) == (0, 4, 2, 6)
  assert sr.TX_ECHO == 128 and sr.SEND_BUSES == (0, 4)
  assert (sr.EPAS_ADAS, sr.ACM_STEER, sr.ACM_STATUS) == (0x390, 0x110, 0x100)


def test_echo_matcher():
  e = sr.EchoMatcher()
  e.send(1.00, 0, 0x110, b"a")
  e.send(1.01, 0, 0x110, b"b")
  e.send(1.02, 0, 0x110, b"c")
  e.send(1.00, 4, 0x110, b"x")
  e.echo(1.005, 128, 0x110, b"a")
  e.echo(1.025, 128, 0x110, b"c")   # "b" was skipped: missing
  e.echo(1.010, 130, 0x110, b"x")   # bus 2 echo: not ours
  assert e.missing == [(1.01, 0, 0x110)]
  e.flush(1.1)
  assert e.missing == [(1.01, 0, 0x110)]  # too soon to call bus 4's frame missing
  e.flush(1.3)
  assert (1.00, 4, 0x110) in e.missing and len(e.missing) == 2
  assert e.extra == []  # the bus-2 echo is somebody else's frame


def test_echo_matcher_keepalive_counter_shift():
  """pandad's keepalive repeats the last frame when card is late and shifts card's later counters: still matched."""
  def f110(ctr, ang):
    return sr.encode(sr.ACM_STEER, {"ACM_EacEnabled": 1, "ACM_SteeringAngleRequest": ang, "ACM_SteeringControl_Counter": ctr})
  e = sr.EchoMatcher()
  e.send(1.000, 0, sr.ACM_STEER, f110(3, -10.0))
  e.echo(1.004, 128, sr.ACM_STEER, f110(3, -10.0))
  e.echo(1.035, 128, sr.ACM_STEER, f110(4, -10.0))   # card late: pandad repeats the last angle with the next counter
  e.send(1.040, 0, sr.ACM_STEER, f110(4, -11.0))
  e.echo(1.044, 128, sr.ACM_STEER, f110(5, -11.0))   # card's frame goes out one counter ahead
  assert f110(4, -11.0) != f110(5, -11.0)
  e.flush(1.5)
  assert e.missing == []
  assert e.extra == [(1.035, 0, sr.ACM_STEER)]


def _msg(which, mono_s, n=None):
  import openpilot.cereal.messaging as messaging
  m = messaging.new_message(which, n) if n is not None else messaging.new_message(which)
  m.logMonoTime = int(mono_s * 1e9)
  return m


def _frames(m, field, frames):
  lst = getattr(m, field)
  for i, (a, src, dat) in enumerate(frames):
    lst[i].address, lst[i].src, lst[i].dat = a, src, dat


def test_load_bus_mapping(tmp_path, monkeypatch):
  """Each frame is read from the bus it belongs to: racks on src 0 / 4 (not the ACM side's copies), the stock ACM's
  0x100 on src 2, our 0x110 / 0x100 per sendcan bus, and a frame with no echo is reported missing."""
  import openpilot.tools.lib.logreader as lr
  enc = sr.encode
  cs = _msg("carState", 1.000)
  cs.carState.vEgo = 10.0
  can = _msg("can", 1.001, 5)
  _frames(can, "can", [
    (sr.EPAS_ADAS, 0, enc(sr.EPAS_ADAS, {"EPAS_EacStatus": 2, "EPAS_InternalSas": -10.0})),
    (sr.EPAS_ADAS, 4, enc(sr.EPAS_ADAS, {"EPAS_EacStatus": 3, "EPAS_InternalSas": -9.0})),
    (sr.EPAS_ADAS, 2, enc(sr.EPAS_ADAS, {"EPAS_EacStatus": 4, "EPAS_EacErrorCode": 9})),    # ACM-side copy: ignored
    (sr.EPAS_ADAS, 130, enc(sr.EPAS_ADAS, {"EPAS_EacStatus": 4, "EPAS_EacErrorCode": 9})),  # forwarded: ignored
    (sr.ACM_STATUS, 2, enc(sr.ACM_STATUS, {"ACM_FeatureStatus": 1})),                         # stock ACM: ACC on
  ])
  f110 = enc(sr.ACM_STEER, {"ACM_EacEnabled": 1, "ACM_SteeringAngleRequest": -12.3})
  f110_4 = enc(sr.ACM_STEER, {"ACM_EacEnabled": 1, "ACM_SteeringAngleRequest": -12.4})
  f100 = enc(sr.ACM_STATUS, {"ACM_FeatureStatus": 2})
  send = _msg("sendcan", 1.005, 4)
  _frames(send, "sendcan", [(sr.ACM_STEER, 0, f110), (sr.ACM_STEER, 4, f110_4), (sr.ACM_STATUS, 0, f100),
                            (sr.ACM_STATUS, 4, f100)])
  back = _msg("can", 1.008, 3)
  _frames(back, "can", [(sr.ACM_STEER, 128, f110), (sr.ACM_STATUS, 128, f100), (sr.ACM_STATUS, 132, f100)])
  out = _msg("carOutput", 1.010)
  out.carOutput.actuatorsOutput.steeringAngleDeg = -12.3
  send2 = _msg("sendcan", 1.300, 0)
  msgs = [cs, can, send, back, out, send2]

  class FakeLR:
    def __init__(self, *a, **k):
      pass

    def __iter__(self):
      return iter(msgs)
  monkeypatch.setattr(lr, "LogReader", FakeLR)
  seg = sr.Segment("00000156--85aa196382--1", str(tmp_path / "rlog.zst"), "00000156--85aa196382", 1)
  L = sr.load([seg], 1, 0.0, 1.0)
  r = {k: v[0] for k, v in L.rows.items()}
  assert r["t"] == pytest.approx(0.005)
  assert (r["eac"], r["wheel"], r["eac_fo"], r["wheel_fo"], r["err"]) == (2, pytest.approx(-10.0), 3, pytest.approx(-9.0), 0)
  assert r["acc"] == 1
  assert (r["s110_en"], r["s110_ang"], r["s110_en4"], r["s110_ang4"]) == (1, pytest.approx(-12.3), 1, pytest.approx(-12.4))
  assert (r["s100"], r["s100_4"], r["mode"]) == (2, 2, 2)
  assert r["out_angle"] == pytest.approx(-12.3)
  assert L.echo.missing == [(pytest.approx(0.005), 4, sr.ACM_STEER)]  # bus 4's 0x110 never came back


def test_find_segments(tmp_path):
  for n in range(4):
    d = tmp_path / f"00000156--85aa196382--{n}"
    d.mkdir()
    (d / "rlog.zst").write_bytes(b"")
  assert [s.n for s in sr.find_segments("00000156--2", str(tmp_path))] == [1, 2, 3]
  assert [s.n for s in sr.find_segments("00000156--85aa196382--0", str(tmp_path))] == [0, 1]
  assert [s.n for s in sr.find_segments("00000156", str(tmp_path))] == [0, 1, 2, 3]
  with pytest.raises(SystemExit):
    sr.find_segments("00000156--9", str(tmp_path))
  with pytest.raises(SystemExit):
    sr.find_segments("not-a-route", str(tmp_path))
  (tmp_path / "00000156--0123456789--0").mkdir()
  (tmp_path / "00000156--0123456789--0" / "rlog.zst").write_bytes(b"")
  with pytest.raises(SystemExit):  # two routes with the same counter
    sr.find_segments("00000156--1", str(tmp_path))


def test_card_stages_envelope():
  # 5 m/s: the EPAS angle envelope is 300 deg * 0.98; asking for 350 right from 294 right is cut there
  r = sr.card_angle_stages(-350.0, -294.0, [-294.0] * 16, 5.0, 0.0, -294.0, -294.4)
  assert "EPAS angle envelope" in r.binding
  assert r.stages[2] == pytest.approx(-294.4, abs=0.2)
  assert r.verified
  r = sr.card_angle_stages(-10.0, -10.0, [-10.0] * 16, 5.0, 0.0, -10.0, -10.0)
  assert r.binding == [] and r.verified


# --- cause rules on synthetic traces --------------------------------------------------------------------------------

N = 800  # 8 s at 100 Hz


def _rows(**over) -> dict:
  t = np.arange(N) * sr.DT
  r = {k: np.zeros(N) for k in sr.ROW_FIELDS + ("cs_wheel", "cs_rate", "cs_dcurv")}
  r["t"] = t
  r["alert"] = np.array([""] * N, dtype=object)
  base = {"v": 8.0, "vraw": 8.0, "lat": 1, "mode": 2, "s110_en": 1, "s110_en4": 1, "s100": 2, "s100_4": 2, "eac": 2, "eac_fo": 3}
  for k, x in base.items():
    r[k][:] = x
  r.update(over)
  return r


def _span(r, key, a, b, value):
  t = r["t"]
  r[key][(t >= a - 1e-9) & (t < b - 1e-9)] = value


def _run(monkeypatch, r, ctl=None, card=None, missing=(), extra=(), tx_blocked=(), t_focus=6.0, before=6.0, after=2.0):
  monkeypatch.setattr(sr, "driver_torque", lambda rows: rows["tq"].astype(float).copy())
  monkeypatch.setattr(sr, "replay_card", lambda rows: card if card is not None else [None] * len(rows["t"]))
  monkeypatch.setattr(sr, "replay_controls", lambda c, p, wb: ctl or [])
  echo = sr.EchoMatcher()
  echo.missing, echo.extra = list(missing), list(extra)
  L = sr.Loaded(rows=r, ctl=[], info={"params": {}, "wheelbase": 3.08, "t_first": 0.0, "t_last": float(r["t"][-1]),
                                      "branch": "test", "commit": "0", "model": "test"},
                echo=echo, tx_blocked=list(tx_blocked))
  res = sr.analyze(L, t_focus, before, after)
  txt = sr.explain(L, res, "00000000--0000000000--0")
  assert txt.startswith("00000000--0000000000--0") and ("Cause:" in txt or "wasn't steering" in txt)
  return res


def _ctl_from_rows(r):
  return [sr.CtlStage(t=float(x), verified=True, model=float(m), result=float(m)) for x, m in zip(r["t"], r["model_req"], strict=True)]


def _set_angle_limit(r, a, b, wanted, sent):
  _span(r, "cc_angle", a, b, wanted)
  for k in ("out_angle", "s110_ang", "cs_wheel"):
    _span(r, k, a, b, sent)
  return [sr.CardStage(True, ["EPAS angle envelope"], ()) if a <= x < b else None for x in r["t"]]


def test_model_away_from_turn_is_model_path(monkeypatch):
  r = _rows()
  _span(r, "turn", 2.0, 6.0, -1)            # a left turn
  for k in ("model_req", "cc_curv", "cs_curv"):
    _span(r, k, 3.0, 4.5, 0.02)             # the model asks right (positive) for 1.5 s
  _span(r, "tq", 4.5, 6.0, 3.0)             # you steer left
  res = _run(monkeypatch, r, ctl=_ctl_from_rows(r))
  assert res["cause"].startswith("model path"), res
  assert any(f.kind == "model" and "away from the left turn" in f.text for f in res["findings"])


@pytest.mark.parametrize("turn,cause", [(1, "model path"), (0, "uncertain")])
def test_model_asked_too_little_in_the_turn(monkeypatch, turn, cause):
  r = _rows()
  _span(r, "turn", 2.0, 6.0, turn)          # a right turn (or none)
  for k in ("model_req", "cc_curv", "cs_curv", "truck_curv"):
    _span(r, k, 2.0, 4.0, 0.01)             # the model asks a little right
  for k in ("cs_curv", "truck_curv"):
    _span(r, k, 4.0, 6.0, 0.10)             # you take it much further right
  _span(r, "tq", 4.0, 6.0, -3.0)
  res = _run(monkeypatch, r, ctl=_ctl_from_rows(r))
  f = [x for x in res["findings"] if x.kind == "model" and "you took the truck to +0.1000" in x.text]
  assert f and f[0].strong == bool(turn)
  assert res["cause"].startswith(cause), res["cause"]


def test_model_jump_without_you_is_not_a_cause(monkeypatch):
  r = _rows()
  for k in ("model_req", "cc_curv", "cs_curv", "truck_curv"):
    _span(r, k, 3.0, 8.0, 0.05)             # a turn-in, nobody touched the wheel
  res = _run(monkeypatch, r, ctl=_ctl_from_rows(r))
  jumps = [x for x in res["findings"] if "jumped" in x.text]
  assert jumps and not jumps[0].strong
  assert res["cause"] == "uncertain"


def test_card_limit_you_corrected_is_card(monkeypatch):
  r = _rows()
  card = _set_angle_limit(r, 3.0, 4.2, -400.0, -300.0)   # sent less right than wanted: pushes the wheel left
  _span(r, "tq", 4.2, 6.0, -3.0)                          # you steer right, more into the turn
  res = _run(monkeypatch, r, card=card)
  assert res["cause"].startswith("controller limit (car code)"), res
  assert any(f.kind == "card" and "EPAS angle envelope" in f.text for f in res["findings"])


def test_card_limit_you_steered_the_same_way_is_uncertain(monkeypatch):
  r = _rows()
  card = _set_angle_limit(r, 3.0, 4.2, -400.0, -300.0)
  _span(r, "tq", 4.2, 6.0, 3.0)                           # you steer left too: the limit doesn't explain it
  res = _run(monkeypatch, r, card=card)
  assert res["cause"] == "uncertain"
  assert any("you steered left too" in w for w in res["why_uncertain"])


def test_finding_long_before_you_is_not_the_cause(monkeypatch):
  r = _rows()
  card = _set_angle_limit(r, 1.0, 2.0, -400.0, -300.0)
  _span(r, "tq", 4.5, 6.0, -3.0)                          # 2.5 s after the limit let go
  res = _run(monkeypatch, r, card=card)
  assert res["cause"] == "uncertain"
  assert any("had ended" in w for w in res["why_uncertain"])


def test_rack_not_active_on_angle_is_actuation(monkeypatch):
  r = _rows()
  _span(r, "eac", 3.0, 4.0, 1)              # angle asked, rack only 'available'
  res = _run(monkeypatch, r)
  assert res["cause"].startswith("rack / actuation"), res
  assert any(f.kind == "rack" and "'available'" in f.text for f in res["findings"])


def test_rack_error_on_angle_before_you_is_actuation(monkeypatch):
  r = _rows()
  _span(r, "err", 3.0, 3.3, 3)
  res = _run(monkeypatch, r)
  assert res["cause"].startswith("rack / actuation")


def test_front_object_standby_is_normal(monkeypatch):
  r = _rows()                               # primary active, front-object standby the whole time
  res = _run(monkeypatch, r)
  assert res["cause"] == "uncertain"
  assert not [f for f in res["findings"] if f.kind == "rack"]
  assert any(n == "rack" and ok and "(normal)" in txt for n, ok, txt in res["stages"])


def test_rack_error_in_torque_after_you_is_a_consequence(monkeypatch):
  r = _rows()
  _span(r, "tq", 4.0, 6.0, 3.0)             # you grab the wheel
  for k, x in (("mode", 1), ("s110_en", 0), ("s110_en4", 0), ("s100", 1), ("s100_4", 1)):
    _span(r, k, 4.02, 8.0, x)               # openpilot hands over to torque
  _span(r, "err", 4.2, 4.5, 3)              # High_Actual_Angle_Rate while you turn the wheel
  res = _run(monkeypatch, r)
  errs = [f for f in res["findings"] if f.kind == "rack" and "error 3" in f.text]
  assert errs and not errs[0].strong and "a consequence" in errs[0].text
  ho = [f for f in res["findings"] if f.kind == "handover" and "angle -> torque" in f.text]
  assert ho and not ho[0].strong and "you were steering" in ho[0].text
  assert "rack" not in res["cause"] and "handover" not in res["cause"]


def test_you_were_steering_first(monkeypatch):
  r = _rows()
  _span(r, "tq", 0.0, 8.0, 3.0)             # steering left from the window's start
  card = _set_angle_limit(r, 3.0, 4.0, 400.0, 300.0)      # a later limit that pushed right
  res = _run(monkeypatch, r, card=card)
  assert res["cause"] == "uncertain: you were steering first"


def test_missing_frames_are_actuation(monkeypatch):
  r = _rows()
  res = _run(monkeypatch, r, missing=[(3.0, 0, sr.ACM_STEER), (3.01, 0, sr.ACM_STEER)])
  assert res["cause"].startswith("rack / actuation")
  assert any(f.kind == "can" and "2 x 0x110 on bus 0" in f.text for f in res["findings"])


def test_keepalive_repeats_are_reported_not_blamed(monkeypatch):
  r = _rows()
  res = _run(monkeypatch, r, extra=[(3.0, 0, sr.ACM_STEER), (3.01, 0, sr.ACM_STEER), (3.02, 0, sr.ACM_STEER)])
  rep = [f for f in res["findings"] if "keepalive" in f.text]
  assert len(rep) == 1 and not rep[0].strong and "3 x" in rep[0].text
  assert res["cause"] == "uncertain"


def test_safety_blocks_without_missing_steering_frames_are_not_a_cause(monkeypatch):
  r = _rows()
  res = _run(monkeypatch, r, tx_blocked=[(2.0, 10), (2.5, 14)])
  blocked = [f for f in res["findings"] if "safetyTxBlocked" in f.text]
  assert blocked and not blocked[0].strong
  assert res["cause"] == "uncertain"


def test_not_engaged(monkeypatch):
  r = _rows(lat=np.zeros(N))
  res = _run(monkeypatch, r)
  assert res["cause"] == "not engaged"


def test_handover_rules():
  r = _rows()
  drv = np.zeros(N)
  _span(r, "eac", 2.5, 3.0, 1)
  _span(r, "mode", 3.0, 5.0, 1)             # angle -> torque at 3.0 with no driver: the rack wasn't taking angle
  _span(r, "mode", 5.0, 8.0, 2)             # back to angle at 5.0 ...
  _span(r, "cc_angle", 5.0, 8.0, -40.0)      # ... 40 deg right of the wheel ...
  drv[(r["t"] >= 5.5) & (r["t"] < 5.8)] = 4.0  # ... and you grab it again 0.5 s later
  hs = sr.handovers(r, drv, 0.0, 8.0)
  assert len(hs) == 2
  assert hs[0].strong and "rack wasn't taking angle" in hs[0].text
  assert hs[1].strong and "40 deg right of the wheel" in hs[1].text and "grabbed the wheel again" in hs[1].text
  assert hs[1].push == -1
  r["cc_angle"][:] = 0.0
  hs = sr.handovers(r, drv, 0.0, 8.0)
  assert not hs[1].strong                   # a smooth hand-back you took again: the path, not the hand-back
  drv[:] = 0.0
  hs = sr.handovers(r, drv, 0.0, 8.0)
  assert not hs[1].strong and "grabbed" not in hs[1].text


def test_runs():
  t = np.arange(10) * 0.1
  m = np.array([0, 1, 1, 1, 0, 1, 0, 1, 1, 1], dtype=bool)
  assert sr._runs(m, t, 0.2) == [(pytest.approx(0.1), pytest.approx(0.3)), (pytest.approx(0.7), pytest.approx(0.9))]
  assert math.isnan(sr.Finding("x", 1.0, "").t_end) and sr.Finding("x", 1.0, "").end() == 1.0
