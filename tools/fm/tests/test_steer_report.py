"""steer_report.py: CAN decode and bus roles, the echo matcher, the loader (bus mapping, segment merge, a file's
opening sends), bookmarks, the car code's angle and torque limits on realistic values, the replays and the observer
unstubbed, and the cause rules on synthetic traces (there the replays are stubbed so each rule is tested alone).

Ported from FM Pilot c6f282951 (FM original, Frankie Malekian). FM's tests ran against EVPilot's car code; here the same
cases run as EVP-line logs (build "evp"), and the AP line (this checkout) is covered by closed-loop checks against the
AP car code itself (ext_controller.py run frame by frame, then replayed from its output), the controls chain in
controlsd.py's order, the build detection and the two cereal fields that moved."""
import math
import os
import sys
from types import SimpleNamespace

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


def f110(ctr, ang):
  return sr.encode(sr.ACM_STEER, {"ACM_EacEnabled": 1, "ACM_SteeringAngleRequest": ang, "ACM_SteeringControl_Counter": ctr})


def f100(ctr, status=2):
  return sr.encode(sr.ACM_STATUS, {"ACM_FeatureStatus": status, "ACM_Status_Counter": ctr})


def test_echo_matcher_missing_and_other_buses():
  e = sr.EchoMatcher()
  for i, ang in enumerate((-1.0, -2.0, -3.0)):
    e.send(1.00 + 0.01 * i, 0, sr.ACM_STEER, f110(i, ang))
  e.send(1.00, 4, sr.ACM_STEER, f110(0, -1.0))
  e.echo(1.005, 128, sr.ACM_STEER, f110(0, -1.0))
  e.echo(1.025, 128, sr.ACM_STEER, f110(2, -3.0))    # the -2.0 frame never came back
  e.echo(1.010, 130, sr.ACM_STEER, f110(0, -1.0))    # bus 2: somebody else's frame
  e.flush(1.04)
  assert e.missing == []                             # within MATCH_S: not yet
  e.flush(1.2)
  assert sorted(e.missing) == [(1.0, 4, sr.ACM_STEER), (1.01, 0, sr.ACM_STEER)]
  assert e.extra == []


def test_echo_matcher_constant_payload_with_a_frame_left_over():
  """0x100 repeats one payload: a send with no echo must not shift every later pairing (00000159 --1 +35.7 reported 3
  frames missing at a handover because of that). It ages out as missing at its own time, the rest pair 1:1."""
  e = sr.EchoMatcher()
  t = 1.0
  e.send(t, 0, sr.ACM_STEER, f110(0, -5.0))   # 0x110's angle teaches the bus's counter shift (0 here)
  e.echo(t + 0.005, 128, sr.ACM_STEER, f110(0, -5.0))
  e.send(t, 0, sr.ACM_STATUS, f100(0))        # no echo: the panda dropped it
  for n in range(1, 12):
    ts = t + 0.01 * n
    e.send(ts, 0, sr.ACM_STATUS, f100(n))
    e.echo(ts + 0.012, 128, sr.ACM_STATUS, f100(n))  # 12 ms lag: later than the next send
  e.send(t + 0.12, 0, sr.ACM_STATUS, f100(12, status=1))  # the payload changes (angle -> torque)
  e.echo(t + 0.125, 128, sr.ACM_STATUS, f100(12, status=1))
  e.flush(t + 0.3)
  assert e.missing == [(1.0, 0, sr.ACM_STATUS)]
  assert e.extra == []


def test_echo_matcher_keepalive_counter_shift():
  """pandad's keepalive repeats the last frame when card is late and from then on sends card's frames one counter
  ahead: still paired, the repeat is reported, nothing is missing."""
  e = sr.EchoMatcher()
  e.send(1.000, 0, sr.ACM_STEER, f110(3, -10.0))
  e.echo(1.004, 128, sr.ACM_STEER, f110(3, -10.0))
  e.echo(1.035, 128, sr.ACM_STEER, f110(4, -10.0))   # card late: pandad repeats the last angle with the next counter
  e.send(1.040, 0, sr.ACM_STEER, f110(4, -11.0))
  e.echo(1.044, 128, sr.ACM_STEER, f110(5, -11.0))   # card's frame goes out one counter ahead
  assert f110(4, -11.0) != f110(5, -11.0)
  assert e.shift[0] == 1
  for n in range(5, 9):                              # the constant-payload 0x100 pairs by the learned shift
    e.send(1.04 + 0.01 * n, 0, sr.ACM_STATUS, f100(n))
    e.echo(1.045 + 0.01 * n, 128, sr.ACM_STATUS, f100(n + 1))
  e.flush(1.5)
  assert e.missing == []
  assert e.extra == [(1.035, 0, sr.ACM_STEER)]


# --- loading --------------------------------------------------------------------------------------------------------

def _msg(which, mono_s, n=None):
  import openpilot.cereal.messaging as messaging
  m = messaging.new_message(which, n) if n is not None else messaging.new_message(which)
  m.logMonoTime = int(round(mono_s * 1e9))
  return m


def _frames(m, field, frames):
  lst = getattr(m, field)
  for i, (a, src, dat) in enumerate(frames):
    lst[i].address, lst[i].src, lst[i].dat = a, src, dat


def _cs(t, v=10.0):
  m = _msg("carState", t)
  m.carState.vEgo = v
  return m


def _fake_logs(monkeypatch, by_path):
  import openpilot.tools.lib.logreader as lr

  class FakeLR:
    def __init__(self, path, *a, **k):
      self.msgs = by_path[path]

    def __iter__(self):
      return iter(sorted(self.msgs, key=lambda m: m.logMonoTime))
  monkeypatch.setattr(lr, "LogReader", FakeLR)


def _seg(tmp_path, n):
  return sr.Segment(f"00000156--85aa196382--{n}", str(tmp_path / f"{n}.zst"), "00000156--85aa196382", n)


def test_load_bus_mapping(tmp_path, monkeypatch):
  """Each frame is read from the bus it belongs to: racks on src 0 / 4 (not the ACM side's copies), our 0x110 / 0x100
  per sendcan bus, and a frame with no echo is reported missing."""
  enc = sr.encode
  start = _msg("can", 0.900, 1)  # the file's first CAN traffic
  _frames(start, "can", [(sr.EPAS_ADAS, 0, enc(sr.EPAS_ADAS, {"EPAS_EacStatus": 1}))])
  can = _msg("can", 1.001, 4)
  _frames(can, "can", [
    (sr.EPAS_ADAS, 0, enc(sr.EPAS_ADAS, {"EPAS_EacStatus": 2, "EPAS_InternalSas": -10.0})),
    (sr.EPAS_ADAS, 4, enc(sr.EPAS_ADAS, {"EPAS_EacStatus": 3, "EPAS_InternalSas": -9.0})),
    (sr.EPAS_ADAS, 2, enc(sr.EPAS_ADAS, {"EPAS_EacStatus": 4, "EPAS_EacErrorCode": 9})),    # ACM-side copy: ignored
    (sr.EPAS_ADAS, 130, enc(sr.EPAS_ADAS, {"EPAS_EacStatus": 4, "EPAS_EacErrorCode": 9})),  # forwarded: ignored
  ])
  s0, s4 = f110(1, -12.3), f110(1, -12.4)
  send = _msg("sendcan", 1.005, 4)
  _frames(send, "sendcan", [(sr.ACM_STEER, 0, s0), (sr.ACM_STEER, 4, s4), (sr.ACM_STATUS, 0, f100(1)),
                            (sr.ACM_STATUS, 4, f100(1))])
  back = _msg("can", 1.008, 3)
  _frames(back, "can", [(sr.ACM_STEER, 128, s0), (sr.ACM_STATUS, 128, f100(1)), (sr.ACM_STATUS, 132, f100(1))])
  out = _msg("carOutput", 1.010)
  out.carOutput.actuatorsOutput.steeringAngleDeg = -12.3
  seg = _seg(tmp_path, 1)
  _fake_logs(monkeypatch, {seg.path: [start, _cs(1.000), can, send, back, out, _msg("sendcan", 1.300, 0)]})
  L = sr.load([seg], 1, 0.0, 1.0)
  r = {k: v[0] for k, v in L.rows.items()}
  assert r["t"] == pytest.approx(0.005)
  assert (r["eac"], r["wheel"], r["eac_fo"], r["err"]) == (2, pytest.approx(-10.0), 3, 0)
  assert (r["s110_en"], r["s110_ang"], r["s110_en4"], r["s110_ang4"]) == (1, pytest.approx(-12.3), 1, pytest.approx(-12.4))
  assert (r["s100"], r["s100_4"], r["mode"]) == (2, 2, 2)
  assert r["out_angle"] == pytest.approx(-12.3)
  assert L.echo.missing == [(pytest.approx(0.005), 4, sr.ACM_STEER)]  # bus 4's 0x110 never came back


def _steady(t0, n, dt=0.01, echo_in=None):
  """n card steps of sendcan + echo from t0; echo_in(i) says which file list an echo goes to (default: same)."""
  sends, echoes = [], []
  for i in range(n):
    t = t0 + i * dt
    m = _msg("sendcan", t, 2)   # 0x110's angle changes every frame, 0x100's payload is constant
    _frames(m, "sendcan", [(sr.ACM_STEER, 0, f110(i % 15, -1.0 - 0.1 * i)), (sr.ACM_STATUS, 0, f100(i % 15))])
    e = _msg("can", t + 0.005, 2)
    _frames(e, "can", [(sr.ACM_STEER, 128, f110(i % 15, -1.0 - 0.1 * i)), (sr.ACM_STATUS, 128, f100(i % 15))])
    sends.append(m)
    echoes.append((i, e))
  return sends, echoes


def test_load_merges_segments_by_time(tmp_path, monkeypatch):
  """The last sends before a segment boundary are written to the next segment's file while their echoes stay in the
  one before: loaded together, merged by time, nothing is missing."""
  sends, echoes = _steady(59.80, 40)           # 59.80 .. 60.19, the boundary at 60.0
  seg0, seg1 = _seg(tmp_path, 0), _seg(tmp_path, 1)
  f0 = [_cs(1.0), _msg("can", 30.0, 0)] + [s for s in sends if s.logMonoTime < 59.96e9] + [e for i, e in echoes if e.logMonoTime < 60.0e9]
  f1 = [_cs(60.0)] + [s for s in sends if s.logMonoTime >= 59.96e9] + [e for i, e in echoes if e.logMonoTime >= 60.0e9]
  _fake_logs(monkeypatch, {seg0.path: f0, seg1.path: f1})
  L = sr.load([seg0, seg1], 1, 0.0, 0.5)       # t_from - warm < 0: the segment before is loaded too
  assert L.info["segments"] == [seg0.name, seg1.name]
  assert L.echo.missing == [] and L.echo.extra == []


def test_load_ignores_a_files_opening_sends_without_the_segment_before(tmp_path, monkeypatch):
  sends, echoes = _steady(59.80, 40)
  seg1 = _seg(tmp_path, 1)
  f1 = [_cs(60.0)] + [s for s in sends if s.logMonoTime >= 59.96e9] + [e for i, e in echoes if e.logMonoTime >= 60.0e9]
  _fake_logs(monkeypatch, {seg1.path: f1})
  L = sr.load([seg1], 1, 0.0, 1.0)             # the segment before isn't loaded: its echoes aren't there
  assert L.echo.missing == []
  assert L.echo.extra and all(x[0] < sr.EDGE_S for x in L.echo.extra)  # echoes of the skipped sends: at the edge


def test_bookmarks(tmp_path, monkeypatch):
  for n in (3, 4):
    d = tmp_path / f"00000156--85aa196382--{n}"
    d.mkdir()
    (d / "rlog.zst").write_bytes(b"")
  p3, p4 = (str(tmp_path / f"00000156--85aa196382--{n}" / "rlog.zst") for n in (3, 4))
  _fake_logs(monkeypatch, {
    p3: [_msg("userBookmark", 99.0), _cs(100.0), _msg("bookmarkButton", 112.4), _msg("userBookmark", 112.6),
         _msg("userBookmark", 140.0)],          # the press before carState counts from carState anyway
    p4: [_cs(160.0)],
  })
  marks = sr.bookmarks("00000156", str(tmp_path))
  # one per press (the button and its userBookmark 0.2 s apart are one), seconds from the first carState
  assert marks == [("00000156--85aa196382--3", -1.0), ("00000156--85aa196382--3", 12.4), ("00000156--85aa196382--3", 40.0)]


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


def test_parse_spec_all_digit_hash():
  assert sr.parse_spec("00000156--0123456789") == ("00000156", "0123456789", None)
  assert sr.parse_spec("00000156--0123456789--4") == ("00000156", "0123456789", 4)
  assert sr.parse_spec("00000156--4") == ("00000156", None, 4)


# --- the car code's limits, the replays and the observer, unstubbed --------------------------------------------------

EVP = sr.BUILD_EVP


def test_card_stages_envelope_only():
  """0000014d --3 +12.1-12.9 at 10.8 mph (EVP line): the VM max angle (~467) is above the 398 wanted, the VM rate
  stepped 2.5 deg from the last sent angle and the EPAS envelope (309.3) put it back: only the envelope held it."""
  r = sr.card_angle_stages(-398.0, -309.5, [-309.5] * 16, 4.83, 0.0, -309.5, -309.3, EVP)
  assert r.binding == ["EPAS angle envelope"] and r.target == ""
  assert r.stages[1] == r.stages[2] == -398.0      # no Curb Guard, and the VM max angle didn't cut
  assert r.stages[4] == pytest.approx(-309.3, abs=0.1)
  assert r.verified


def test_card_stages_rate_and_step():
  r = sr.card_angle_stages(-398.0, -250.0, [-250.0] * 16, 4.83, 0.0, -250.0, -252.5, EVP)
  assert r.binding == ["VM rate (lateral jerk)"] and r.verified
  # unwinding from 400 toward a 294 envelope: the panda step sets the angle, the envelope is where it's going
  r = sr.card_angle_stages(-600.0, -400.0, [-400.0] * 16, 5.0, 0.0, -400.0, -396.07, EVP)
  assert r.binding == ["panda step limit"] and r.target == "EPAS angle envelope"


def test_safety_vehicle_model_per_build():
  """EVPilot's platform was the R1T's 3.45 m, the AP line's is the panda's 3.08 m: the step and the lateral-accel angle
  differ by ~11 %, enough to call the wrong limit (the EVP line's numbers: 3.93 deg step at 5 m/s, 467 deg at 4.83)."""
  from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
  from opendbc.car.rivian.ext_controller import PANDA_STEP_MARGIN, ExternalController, get_safety_CP
  from opendbc.car.rivian.values import CarControllerParams as CCP
  evp, ap = sr._vm_safety(EVP), sr._vm_safety(sr.BUILD_AP)
  assert (evp.l, ap.l) == (pytest.approx(3.45), pytest.approx(3.08))
  assert get_max_angle_delta_vm(5.0, evp, CCP) * PANDA_STEP_MARGIN == pytest.approx(3.929, abs=0.001)
  assert get_max_angle_vm(4.83, evp, CCP) == pytest.approx(467.4, abs=0.1)
  erc = ExternalController(get_safety_CP())              # the AP car code's own safety model
  assert get_max_angle_vm(4.83, ap, CCP) == pytest.approx(get_max_angle_vm(4.83, erc.VM_safety, CCP))
  # the same frame on the AP line: the panda step is smaller there
  r = sr.card_angle_stages(-600.0, -400.0, [-400.0] * 16, 5.0, 0.0, -400.0, -396.49, sr.BUILD_AP)
  assert r.binding == ["panda step limit"] and r.verified


@pytest.mark.parametrize("build", [EVP, sr.BUILD_AP])
@pytest.mark.parametrize("desired,prev,v", [(-398.0, -309.5, 4.83), (-398.0, -250.0, 4.83), (30.0, 0.0, 20.0), (-5.0, 3.0, 30.0)])
def test_card_vm_split_matches_the_car_code(desired, prev, v, build):
  # ext_controller's Rivian-local apply_steer_angle_limits_vm (the lateral-accel clip before the rate limit)
  from opendbc.car.rivian.ext_controller import apply_steer_angle_limits_vm
  from opendbc.car.rivian.values import CarControllerParams as CCP
  r = sr.card_angle_stages(desired, prev, [prev] * 16, v, 0.0, prev, 0.0, build)
  assert r.stages[3] == pytest.approx(apply_steer_angle_limits_vm(desired, prev, max(v, 1.0), prev, True, CCP,
                                                                  sr._vm_safety(build)))


def test_torque_stages():
  from opendbc.car.lateral import apply_driver_steer_torque_limits
  from opendbc.car.rivian.values import CarControllerParams as CCP
  evp = sr.torque_limit_for(EVP, {})                     # EVPilot's curve: 350 at 5 m/s
  r = sr.torque_stages(-1.0, -100, 0.0, 5.0, -103, evp)  # ramping up toward full right: the rate limit sets it
  assert r.request == -350 and r.binding == ["torque rate limit"] and r.verified
  r = sr.torque_stages(-1.0, -250, 1.5, 5.0, -250, evp)  # you steer left 1.5 Nm: the allowance holds it at -250
  assert r.binding == ["driver-torque allowance"] and r.verified
  r = sr.torque_stages(-0.2, -150, 3.0, 5.0, -145, evp)  # 3 Nm: the allowance wants 0, the rate limit unwinds it
  assert r.binding == ["torque rate limit"] and r.verified
  for args in ((-1.0, -100, 0.0), (-0.2, -150, 3.0), (0.5, 20, -1.0)):
    want = apply_driver_steer_torque_limits(int(round(args[0] * 350)), args[1], args[2], CCP, 350)
    assert sr.torque_stages(*args, 5.0, want, evp).verified
  ap = sr.torque_limit_for(sr.BUILD_AP, {"cpsp_flags": 0})  # AP's curve: 385 at 5 m/s
  assert sr.torque_stages(-1.0, -100, 0.0, 5.0, -103, ap).request == -385


def test_driver_torque_observer():
  t = np.arange(200) * sr.DT
  rows = {"t": t, "cs_wheel": np.full(200, 10.0), "tq": np.full(200, 2.0)}
  drv = sr.driver_torque(rows)
  assert drv[-1] == pytest.approx(2.0, abs=0.05)         # a still wheel: all of the torsion is you
  rows["tq"] = -rows["tq"]
  assert sr.driver_torque(rows)[-1] == pytest.approx(-2.0, abs=0.05)


@pytest.mark.parametrize("build", [EVP, sr.BUILD_AP])
def test_replay_controls_with_fm_steps_off(build):
  """The FM steps unstubbed, all off (no params): controlsd's result is the model's request, rate-limited."""
  import openpilot.cereal.messaging as messaging
  ctl = []
  for i in range(50):
    m = messaging.new_message("modelV2")
    k = 0.0001 * i
    m.modelV2.action.desiredCurvature = k
    ctl.append({"t": i * 0.01, "lat": True, "lc": False, "v": 10.0, "wheel": 0.0, "turn": 0, "lg_curv": 0.0,
                "curv": k, "dcurv": k, "roll": 0.0, "qstraight": 0, "modelV2": m.modelV2, "lead": None})
  st = sr.replay_controls(ctl, {}, 3.08, build)
  assert len(st) == 50 and all(s.verified for s in st)
  assert st[-1].model == pytest.approx(0.0049) and st[-1].follow_plan == 0.0 and st[-1].result == pytest.approx(0.0049)
  assert sr.replay_controls(ctl, {}, 3.08, sr.BUILD_UNKNOWN) == []  # an unrecognised build isn't replayed


# --- cause rules on synthetic traces --------------------------------------------------------------------------------

N = 800  # 8 s at 100 Hz


def _rows(**over) -> dict:
  t = np.arange(N) * sr.DT
  r = {k: np.zeros(N) for k in sr.ROW_FIELDS + ("cs_wheel", "cs_rate", "cs_dcurv")}
  r["t"] = t
  r["alert"] = np.array([""] * N, dtype=object)
  base = {"v": 8.0, "vraw": 8.0, "lat": 1, "mode": 2, "s110_en": 1, "s110_en4": 1, "s100": 2, "s100_4": 2, "eac": 2,
          "eac_fo": 3, "yaw": 0.0}
  for k, x in base.items():
    r[k][:] = x
  r.update(over)
  return r


def _span(r, key, a, b, value):
  t = r["t"]
  r[key][(t >= a - 1e-9) & (t < b - 1e-9)] = value


def _run(monkeypatch, r, ctl=None, card=None, missing=(), extra=(), tx_blocked=(), t_focus=6.0, before=6.0, after=2.0,
         real_card=False, build=EVP, params=None):
  monkeypatch.setattr(sr, "driver_torque", lambda rows: rows["tq"].astype(float).copy())
  if not real_card:
    monkeypatch.setattr(sr, "replay_card", lambda rows, *a: card if card is not None else [None] * len(rows["t"]))
  monkeypatch.setattr(sr, "replay_controls", lambda c, p, wb, *a: ctl or [])
  echo = sr.EchoMatcher()
  echo.missing, echo.extra = list(missing), list(extra)
  L = sr.Loaded(rows=r, ctl=[], info={"params": dict(params or {}), "wheelbase": 3.08, "t_first": 0.0,
                                      "t_last": float(r["t"][-1]), "branch": "test", "commit": "0", "model": "test",
                                      "has_yaw": True, "build": build, "build_why": "test"},
                echo=echo, tx_blocked=list(tx_blocked))
  res = sr.analyze(L, t_focus, before, after)
  txt = sr.explain(L, res, "00000000--0000000000--0")
  assert txt.startswith("00000000--0000000000--0") and any(x in txt for x in ("Cause:", "wasn't steering", "no data"))
  res["text"] = txt
  return res


def _ctl_from_rows(r, verified=True):
  return [sr.CtlStage(t=float(x), verified=verified, model=float(m), result=float(m))
          for x, m in zip(r["t"], r["model_req"], strict=True)]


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
  assert res["cause"] == "model path", res["cause"]
  assert any(f.kind == "model" and "away from the left turn" in f.text for f in res["findings"])
  assert any(f.kind == "model" and "it asked the opposite way" in f.text for f in res["findings"])


def test_model_swing_right_after_a_queue_guard_release(monkeypatch):
  r = _rows()
  _span(r, "qhold", 0.0, 2.9, 1)
  _span(r, "turn", 2.9, 6.0, -1)            # Queue Guard releases the left desire at 2.9 ...
  for k in ("model_req", "cc_curv", "cs_curv"):
    _span(r, k, 3.0, 4.5, 0.02)             # ... and 0.1 s later the model swings right
  _span(r, "tq", 4.5, 6.0, 3.0)
  res = _run(monkeypatch, r, ctl=_ctl_from_rows(r))
  assert res["cause"] == "model path (right after a modeld input change)"
  md = [f for f in res["findings"] if f.kind == "modeld"]
  assert len(md) == 1 and "the turn desire went none -> left" in md[0].text and "Queue Guard released it" in md[0].text
  assert "0.1 s before the model's swing at +3.00 s" in md[0].text
  assert "modeld's FM logic" in res["text"]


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


@pytest.mark.parametrize("jump_toward_turn", [True, False])
def test_model_jump_into_the_turn_is_only_listed(monkeypatch, jump_toward_turn):
  """00000156 --1 +59.8: -0.035 -> -0.077 with the left desire on is a turn-in, not a fault."""
  r = _rows()
  _span(r, "turn", 1.0, 6.0, 1 if jump_toward_turn else -1)
  for k in ("model_req", "cc_curv", "cs_curv", "truck_curv"):
    _span(r, k, 2.0, 3.8, 0.03)
    _span(r, k, 3.8, 8.0, 0.07)             # tightens right at 3.8
  _span(r, "tq", 4.5, 6.0, 3.0)             # you unwind it (left)
  res = _run(monkeypatch, r, ctl=_ctl_from_rows(r))
  jump = next(x for x in res["findings"] if "jumped" in x.text)
  if jump_toward_turn:
    assert "toward the right turn" in jump.text and not jump.strong
    assert res["cause"] == "uncertain"
    assert any("over-tightening is possible" in w for w in res["why_uncertain"])
  else:
    assert "away from the left turn" in jump.text and jump.strong
    assert res["cause"].startswith("model path")


def test_card_limit_you_corrected_is_card(monkeypatch):
  r = _rows()
  card = _set_angle_limit(r, 3.0, 4.2, -400.0, -300.0)   # sent less right than wanted: pushes the wheel left
  _span(r, "tq", 4.2, 6.0, -3.0)                          # you steer right, more into the turn
  res = _run(monkeypatch, r, card=card)
  assert res["cause"] == "controller limit (car code)", res["cause"]
  assert any(f.kind == "card" and "limit: EPAS angle envelope" in f.text for f in res["findings"])


def test_card_limit_before_you_is_the_cause_whichever_way_you_steered(monkeypatch):
  """0000014d --3: the envelope held the wheel from +12.0, his 11 Nm left came at +13.4. The limit came first, so his
  input is read as a response, and the report says he steered the way the limit moved the wheel."""
  r = _rows()
  card = _set_angle_limit(r, 3.0, 4.2, -400.0, -300.0)
  _span(r, "tq", 4.6, 6.0, 3.0)                           # you steer left, the way the limit moved the wheel
  res = _run(monkeypatch, r, card=card)
  assert res["cause"] == "controller limit (car code)"
  assert "read as a response to it" in res["text"] and "you may have wanted even less" in res["text"]


def test_card_limit_attribution_on_realistic_values(monkeypatch):
  """The card replay unstubbed, on 14d-like values: 10.8 mph, wanted 398 right, the sent angle stepping 2.5 deg a
  frame into the envelope and held there."""
  r = _rows(v=np.full(N, 4.83), vraw=np.full(N, 4.83))
  sent, prev, hist = [], -250.0, [-250.0] * 16
  for i in range(N):
    want = -398.0 if 3.0 <= r["t"][i] < 4.5 else prev
    st = sr.card_angle_stages(want, prev, hist[-16:], 4.83, 0.0, prev, 0.0, EVP)
    prev = st.stages[-1]
    hist.append(round(prev * 10) / 10)
    r["cc_angle"][i] = want
    sent.append(prev)
  for k in ("out_angle", "s110_ang", "cs_wheel"):
    r[k][:] = sent
  res = _run(monkeypatch, r, real_card=True, build=sr.BUILD_EVP)
  card = next(f for f in res["findings"] if f.kind == "card")
  assert "EPAS angle envelope" in card.text and "VM max angle" not in card.text


def test_finding_long_before_you_is_not_the_cause(monkeypatch):
  r = _rows()
  card = _set_angle_limit(r, 1.0, 2.0, -400.0, -300.0)
  _span(r, "tq", 4.5, 6.0, -3.0)                          # 2.5 s after the limit let go
  res = _run(monkeypatch, r, card=card)
  assert res["cause"] == "uncertain"
  assert any("had ended" in w for w in res["why_uncertain"])


def test_controls_change_not_reproduced_is_uncertain(monkeypatch):
  """00000154 --11: controlsd's result differs from the model, but this checkout's replay with initData settings
  doesn't reproduce it: say so instead of blaming the FM steps."""
  r = _rows()
  _span(r, "model_req", 2.0, 4.0, -0.002)
  _span(r, "cc_curv", 2.0, 4.0, -0.03)
  _span(r, "tq", 4.0, 6.0, -3.0)                          # you steer right, against controlsd's extra left
  res = _run(monkeypatch, r, ctl=_ctl_from_rows(r, verified=False))
  assert res["cause"] == "uncertain: controlsd changed the request; settings may have changed mid-drive"
  assert "Settings: as at the drive's start (initData) only" in res["text"]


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


def test_torque_fight_sign_and_limit(monkeypatch):
  """In torque mode 0x120 negative is commanded right torque (read as positive left). You steer left 1.6 Nm: the car
  code ramps toward the full-right request at its rate limit and then holds at the driver-torque allowance (-230);
  the torque replay (unstubbed) names that."""
  from opendbc.car.lateral import apply_driver_steer_torque_limits
  from opendbc.car.rivian.values import CarControllerParams as CCP
  r = _rows()
  _span(r, "tq", 4.0, 8.0, 1.6)             # you steer left
  for k, x in (("mode", 1), ("s110_en", 0), ("s110_en4", 0), ("s100", 1), ("s100_4", 1), ("toi", 1), ("cc_torque", -1.0)):
    _span(r, k, 4.02, 8.0, x)
  last = 0
  for i in range(N):
    if r["mode"][i] == 1:
      last = apply_driver_steer_torque_limits(-350, last, 1.6, CCP, 350)
    r["s120_tq"][i] = last if r["mode"][i] == 1 else 0
  assert r["s120_tq"].min() == -230
  res = _run(monkeypatch, r)
  assert all(x is None or x.verified for x in res["torque"])
  fight = [f for f in res["findings"] if "commanded right torque" in f.text]
  assert len(fight) == 1 and "while you steered left" in fight[0].text and "up to -230, read as positive left" in fight[0].text
  assert "held by the driver-torque allowance" in fight[0].text


def test_you_were_steering_first(monkeypatch):
  r = _rows()
  _span(r, "tq", 0.0, 8.0, 3.0)             # steering left from the window's start
  card = _set_angle_limit(r, 3.0, 4.0, 400.0, 300.0)      # a later limit that pushed right
  res = _run(monkeypatch, r, card=card)
  assert res["cause"] == "uncertain: you were steering first"


def test_short_press_blips_are_not_you(monkeypatch):
  """steeringPressed is raw torsion over 1 Nm: blips of <= 0.2 s with no observer torque aren't driver input."""
  r = _rows()
  for a in (2.0, 3.0, 4.0):
    _span(r, "pressed", a, a + 0.2, 1)
  res = _run(monkeypatch, r)
  assert res["t_drv"] is None
  r = _rows()
  _span(r, "pressed", 3.0, 3.5, 1)          # held 0.5 s: you
  res = _run(monkeypatch, r)
  assert res["t_drv"] == pytest.approx(3.0)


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


def test_no_data_and_missing_yaw(monkeypatch):
  r = _rows()
  res = _run(monkeypatch, r, t_focus=20.0, before=1.0, after=1.0)   # past the end of the rows
  assert "no data in this window" in res["text"]
  empty = {k: v[:0] for k, v in _rows().items()}
  L = sr.Loaded(rows=empty, ctl=[], info={})
  res = sr.analyze(L, 5.0, 1.0, 1.0)
  assert "no data" in sr.explain(L, res, "x") and "speed ?" in sr.explain(L, res, "x")
  r = _rows(yaw=np.full(N, np.nan), truck_curv=np.full(N, np.nan))
  res = _run(monkeypatch, r)
  assert any(n == "truck" and "missing" in txt for n, ok, txt in res["stages"])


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


# --- builds, the moved cereal fields, params -------------------------------------------------------------------------

@pytest.mark.parametrize("branch,params,layout,want", [
  ("fm-ap-dev-src", {}, sr.LAYOUT_AP, sr.BUILD_AP),
  ("anything", {}, sr.LAYOUT_AP, sr.BUILD_AP),                       # laneGuard @8 is proof whatever the branch
  ("fm-sync/evp-turn-tracker", {"FM_OfftrackSplit": b"0"}, sr.LAYOUT_EVP, sr.BUILD_EVP),
  ("fm-evp-dev", {}, sr.LAYOUT_EVP, sr.BUILD_EVP),
  ("fm-ap-dev-src", {}, sr.LAYOUT_EVP, sr.BUILD_UNKNOWN),            # no @8: not the AP line, whatever the name says
  ("fm-dev-sync-a", {}, sr.LAYOUT_EVP, sr.BUILD_UNKNOWN),            # FM's older line: not replayable here
  ("fm-ap/w-tools", {}, None, sr.BUILD_AP),                          # no carControlSP loaded: branch and params decide
  ("dev", {"FM_TorqueLimitMode": b"0"}, None, sr.BUILD_AP),
  ("dev", {"FM_OfftrackSplit": b"0"}, None, sr.BUILD_EVP),
  ("master", {}, None, sr.BUILD_UNKNOWN),
])
def test_detect_build(branch, params, layout, want):
  assert sr.detect_build(branch, params, layout)[0] == want


def test_lane_guard_from_an_ap_line_carcontrolsp():
  import openpilot.cereal.messaging as messaging
  m = messaging.new_message("carControlSP")
  m.carControlSP.laneGuard.curvature = 0.0123
  m.carControlSP.laneCentering.correction = -0.002
  layout, lg, lc = sr.lane_guard_from_cc_sp(m.carControlSP.as_reader())
  assert layout == sr.LAYOUT_AP and lg == pytest.approx(0.0123) and lc == pytest.approx(-0.002)


FM_LAYOUT = """@0xd7a3c0b1e2f40517;
# CarControlSP and LaneGuardState as FM Pilot's EVPilot line (c6f282951) lays them out: laneGuard at @5
struct LaneGuardFm {
  enabled @0 :Bool;
  active @1 :Bool;
  pausedReason @2 :UInt16;
  curvature @3 :Float32;
  source @4 :UInt16;
  leftLineGuarded @5 :Bool;
  rightLineGuarded @6 :Bool;
  leftEdgeGuarded @7 :Bool;
  rightEdgeGuarded @8 :Bool;
  leftGap @9 :Float32;
  rightGap @10 :Float32;
  leftObjectGap @11 :Float32;
  rightObjectGap @12 :Float32;
}
struct CarControlSPFm {
  mads @0 :AnyPointer;
  params @1 :AnyPointer;
  leadOne @2 :AnyPointer;
  leadTwo @3 :AnyPointer;
  intelligentCruiseButtonManagement @4 :AnyPointer;
  laneGuard @5 :LaneGuardFm;
  fmTurnStartCut @6 :Float32;
  fmSoftStopFb @7 :AnyPointer;
}
"""


def test_lane_guard_from_an_evp_line_carcontrolsp(tmp_path):
  """An EVP-line carControlSP read with this schema: laneGuard @8 is absent (zeros) and @5 (laneCentering here) holds
  its Lane Guard, which lane_guard_from_cc_sp rereads from @5's bytes."""
  import capnp
  from openpilot.cereal import custom
  path = tmp_path / "fm_layout.capnp"
  path.write_text(FM_LAYOUT)
  fm = capnp.load(str(path))
  b = fm.CarControlSPFm.new_message()
  b.fmTurnStartCut = 0.25
  b.laneGuard.enabled = True
  b.laneGuard.curvature = -0.0042
  b.laneGuard.leftGap = 0.7
  with custom.CarControlSP.from_bytes(b.to_bytes()) as x:
    assert not x._has("laneGuard") and x.laneGuard.curvature == 0.0  # what a plain read would say
    assert x.fmTurnStartCut == pytest.approx(0.25)                    # @6 is the same field on both lines
    layout, lg, lc = sr.lane_guard_from_cc_sp(x)
  assert layout == sr.LAYOUT_EVP and lg == pytest.approx(-0.0042) and math.isnan(lc)


def test_init_params_fall_back_to_this_checkouts_defaults():
  p = sr.InitParams({"LaneCenteringGain": b"0.8", "FM_TurnFollowPlan": b"3"})
  assert p.get("LaneCenteringGain", return_default=True) == pytest.approx(0.8)
  assert p.get("LaneCenteringDeadband", return_default=True) == pytest.approx(0.02)  # params_keys.h default
  assert p.get("LaneCenteringDeadband") is None
  assert p.get("FM_TurnFollowPlan", return_default=True) == 3
  assert p.get_bool("FM_AngleLowSpeedSmoothing")        # default on (AP's behaviour)
  assert not p.get_bool("LaneCenteringEnabled")


# --- the AP line, closed loop against its own car code ---------------------------------------------------------------

def _ap_cp(flags=None):
  from opendbc.car.rivian.ext_controller import get_safety_CP
  from opendbc.car.rivian.values import RivianFlags
  cp = get_safety_CP()
  cp.flags = int(RivianFlags.ANGLE_HARNESS | RivianFlags.DUAL_INTERCEPT) if flags is None else flags
  return cp


def _ap_rows(n):
  r = {k: np.zeros(n) for k in sr.ROW_FIELDS + ("cs_wheel", "cs_rate", "cs_dcurv")}
  r["t"] = np.arange(n) * sr.DT
  r["alert"] = np.array([""] * n, dtype=object)
  return r


def test_ap_wanted_angle_is_the_car_codes():
  """The AP car code works the angle out from actuators.curvature through the live vehicle model: the same numbers."""
  from opendbc.car.rivian.ext_controller import ExternalController
  cp = _ap_cp()
  erc = ExternalController(cp)
  n = 5
  r = _ap_rows(n)
  r["cc_curv"][:] = [0.001, -0.01, 0.05, 0.0, -0.08]
  r["v"][:] = [30.0, 15.0, 5.0, 10.0, 2.0]
  r["lp_roll"][:], r["lp_off"][:], r["lp_sf"][:], r["lp_sr"][:] = 0.02, -1.5, 0.9, 15.8
  got = sr.ap_wanted_angles(r, cp)
  erc.VM.update_params(0.9, 15.8)
  for i in range(n):
    want = math.degrees(erc.VM.get_steer_from_curvature(-r["cc_curv"][i], r["v"][i], 0.02)) - 1.5
    assert got[i] == pytest.approx(want)


def test_card_replay_reproduces_the_ap_car_code_with_curb_guard():
  """ext_controller._update_angle run frame by frame (Curb Guard on, a right turn at crawl with the curb closing in, then
  a faster stretch where the lateral limits bind); replay_card from its output reproduces every sent angle, and names
  Curb Guard while it held the wheel."""
  from opendbc.car.rivian.ext_controller import ExternalController
  cp = _ap_cp()
  params = {"FM_AngleCurbGuard": b"1", "FM_CurbGuardSlowDist": b"1.6", "FM_CurbGuardHoldDist": b"0.9"}
  erc = ExternalController(cp)
  erc.curb_guard = sr.curb_guard_for(params, sr.BUILD_AP, int(cp.flags))
  n = 600
  r = _ap_rows(n)
  park = []
  wheel = 0.0
  for i in range(n):
    slow = i < 300
    v = 2.0 if slow else 12.0
    want = -min(3.0 * i, 400.0) if slow else 60.0 * math.sin(i / 25.0)
    near = max(0.3, 2.5 - 0.01 * i) if slow else 5.1
    sensors = {"PAM_FrontRightSide": near, "PAM_FrontRightCorner": 5.1, "PAM_FrontLeftSide": 5.1, "PAM_FrontLeftCorner": 5.1}
    cs = SimpleNamespace(out=SimpleNamespace(vEgoRaw=v, aEgo=0.0, steeringAngleDeg=wheel, leftBlinker=False,
                                             rightBlinker=slow), park_sensors=sensors)
    erc._update_angle(cs, True, want, 0.0)
    wheel = erc.apply_angle_last
    r["cc_angle"][i], r["out_angle"][i], r["cs_wheel"][i] = want, erc.apply_angle_last, wheel
    r["vraw"][i], r["v"][i], r["rblink"][i] = v, v, slow
    park.append(sensors)
  r["mode"][:], r["lat"][:] = 2, 1
  card = sr.replay_card(r, sr.BUILD_AP, park, sr.curb_guard_for(params, sr.BUILD_AP, int(cp.flags)))
  assert all(c.verified for c in card[1:])
  names = {n for c in card[1:300] for n in c.binding}
  assert "Curb Guard" in names
  assert {n for c in card[300:] for n in c.binding} & {"VM rate (lateral jerk)", "panda step limit", "EPAS rate budget"}
  # without Curb Guard the replay can't explain the held frames: it says so instead of naming a wrong limit
  plain = sr.replay_card(r, sr.BUILD_AP, park, None)
  assert not all(c.verified for c in plain[1:300])
  # Curb Guard only with the dual-intercept harness on the AP line
  from opendbc.car.rivian.values import RivianFlags
  assert sr.curb_guard_for(params, sr.BUILD_AP, int(RivianFlags.ANGLE_HARNESS)) is None
  assert sr.curb_guard_for(params, EVP, int(RivianFlags.ANGLE_HARNESS)) is not None
  assert sr.curb_guard_for({}, sr.BUILD_AP, int(cp.flags)) is None


@pytest.mark.parametrize("limit", ["ap", "evp", "max"])
def test_torque_replay_reproduces_the_ap_car_code(limit):
  """ext_controller._update_torque run frame by frame with each Torque Limit choice: a ramp, the driver pushing back,
  a stretch past 90 deg (95 % cap, high-angle blips) and a hand flip; replay_torque from what went out reproduces
  every commanded frame."""
  from opendbc.car.rivian.ext_controller import ExternalController
  from opendbc.sunnypilot.car.rivian.values import RivianFlagsSP, RivianSafetyFlagsSP
  info = {"cpsp_flags": 0, "cpsp_safety": 0}
  erc = ExternalController(_ap_cp())
  if limit == "evp":
    erc.set_torque_limit(evp=True)
    info["cpsp_flags"] = int(RivianFlagsSP.EVP_TORQUE_LIMIT)
  elif limit == "max":
    erc.set_torque_limit(high_cap=490)
    info["cpsp_flags"] = int(RivianFlagsSP.HIGH_TORQUE_PANDA)
    info["cpsp_safety"] = int(RivianSafetyFlagsSP.HIGH_TORQUE) | (7 << RivianSafetyFlagsSP.TORQUE_LEVEL_SHIFT)
  tl = sr.torque_limit_for(sr.BUILD_AP, info)
  assert tl.name == {"ap": "AdventurePilot", "evp": "EVPilot", "max": "FM Max Torque 490"}[limit]
  erc.torque_active = True
  n = 700
  r = _ap_rows(n)
  for i in range(n):
    req = -1.0 if i < 400 else 0.6 * math.sin(i / 20.0)
    angle = -120.0 if 150 <= i < 350 else -40.0
    drv = 1.5 if 80 <= i < 120 else 0.0
    cs = SimpleNamespace(out=SimpleNamespace(vEgoRaw=6.0, steeringAngleDeg=angle, steeringTorque=drv,
                                             steeringPressed=drv > 1.0), toi_active=True, toi_fault=False, eac_status=1)
    erc._update_torque(cs, SimpleNamespace(torque=req), 0.0)
    r["cc_torque"][i], r["cs_wheel"][i], r["tq"][i], r["vraw"][i] = req, angle, drv, 6.0
    r["toi"][i], r["s120_tq"][i], r["mode"][i] = int(erc.toi_act_cmd), erc.torque_cmd, 1
  assert (r["toi"] == 0).any()                     # the high-angle blips happened
  reps = sr.replay_torque(r, sr.BUILD_AP, tl)
  done = [x for x in reps if x is not None]
  assert len(done) > 600 and all(x.verified for x in done)
  names = {n for x in done for n in x.binding}
  assert "torque rate limit" in names
  assert ("95% cap past 90 deg" in names) == (limit != "max")


def test_replay_controls_ap_chain_order():
  """AP Lane Centering sits between the turn follower and Lane Guard (controlsd.py), sees the model's lane lines and is
  checked against its logged correction; Lane Guard is the logged push; off-tracking's gain is clipped to 1."""
  import openpilot.cereal.messaging as messaging
  from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
  from openpilot.selfdrive.modeld.constants import ModelConstants
  from openpilot.sunnypilot.selfdrive.controls.lib.lane_centering import LaneCenteringController
  from openpilot.sunnypilot.selfdrive.controls.lib.rivian_offtrack import offtrack_curvature
  params = {"LaneCenteringEnabled": b"1", "RivianOfftrackCompensationEnabled": b"1",
            "RivianOfftrackCompensationGain": b"1.5"}
  lc = LaneCenteringController(sr.InitParams(params))
  lc.get_params()
  xs = np.linspace(0.0, 80.0, 33)
  ctl, prev = [], None
  for i in range(200):
    m = messaging.new_message("modelV2")
    mv = m.modelV2
    mv.action.desiredCurvature = 0.002
    lines = mv.init("laneLines", 4)
    for j, y in enumerate((-5.4, -1.4, 2.4, 6.0)):  # the lane's middle 0.5 m right of the path
      lines[j].x, lines[j].y = xs.tolist(), [y] * len(xs)
    mv.laneLineProbs, mv.laneLineStds = [0.9] * 4, [0.1] * 4
    mv.position.x, mv.position.y = xs.tolist(), [0.0] * len(xs)
    mv.position.yStd = [1.0] * len(xs)
    mv.orientationRate.t = list(ModelConstants.T_IDXS)
    mv.orientationRate.z = [0.0] * len(ModelConstants.T_IDXS)
    mv.velocity.x = [15.0] * len(ModelConstants.T_IDXS)
    mv = m.as_reader().modelV2
    lg = 0.0005 if i >= 100 else 0.0
    want = lc.update(0.002, mv, 15.0, False, True, True, False) + lg
    want = offtrack_curvature(want, 3.08, 1.0)
    d = want if prev is None else clip_curvature(15.0, prev, want, 0.0)[0]
    ctl.append({"t": i * 0.01, "lat": True, "lc": False, "v": 15.0, "wheel": 0.0, "turn": 0, "lg_curv": lg,
                "lc_corr": lc.correction, "curv": d, "dcurv": d, "roll": 0.0, "qstraight": 0, "modelV2": mv,
                "lead": None, "mdsp": None, "model_ok": True, "blinker": False, "pressed": False})
    prev = d
  st = sr.replay_controls(ctl, params, 3.08, sr.BUILD_AP)
  assert len(st) == 200 and all(s.verified for s in st)
  assert all(s.lc_logged_ok for s in st)
  assert st[-1].lane_centering > 1e-4 and st[-1].lane_guard == pytest.approx(0.0005)
  assert st[-1].offtrack < 0.0                      # it widens the (right) turn
  # the EVP chain has no Lane Centering: the same log doesn't replay there, and the report says so through `verified`
  evp = sr.replay_controls(ctl, params, 3.08, EVP)
  assert evp[-1].lane_centering == 0.0 and not evp[-1].verified


def test_unrecognised_build_says_what_it_cannot_replay(monkeypatch):
  r = _rows()
  _span(r, "model_req", 2.0, 4.0, -0.002)
  _span(r, "cc_curv", 2.0, 4.0, -0.03)
  _span(r, "tq", 4.0, 6.0, -3.0)
  monkeypatch.setattr(sr, "driver_torque", lambda rows: rows["tq"].astype(float).copy())
  L = sr.Loaded(rows=r, ctl=[], info={"params": {}, "build": sr.BUILD_UNKNOWN, "build_why": "branch fm-dev-sync-a",
                                      "t_first": 0.0, "t_last": 8.0}, echo=sr.EchoMatcher())
  res = sr.analyze(L, 6.0, 6.0, 2.0)
  txt = sr.explain(L, res, "00000000--0000000000--0")
  assert "controls, card and torque NOT replayed" in txt
  assert all(c is None for c in res["card"]) and res["ctl"] == [] and all(x is None for x in res["torque"])


def test_handovers_name_the_ap_rules():
  r = _rows(v=np.full(N, 3.0))
  drv = np.zeros(N)
  _span(r, "mode", 3.0, 5.0, 1)              # angle -> torque at 3.0 with no driver, under the 10 mph setting
  info = {"build": sr.BUILD_AP, "params": {"RivianAngleSteerMinSpeed": b"10", "FM_AngleHandBack": b"1"}}
  hs = sr.handovers(r, drv, 0.0, 8.0, info)
  assert "torque below 10 mph" in hs[0].text and not hs[0].strong
  assert "EVPilot's hand-back" in hs[1].text
  hs = sr.handovers(r, drv, 0.0, 8.0, {"build": sr.BUILD_AP, "params": {}})
  assert "AdventurePilot's hand-back" in hs[1].text and "reason not visible" in hs[0].text


def test_load_ap_layout_and_yaw(tmp_path, monkeypatch):
  """An AP-line log: Lane Guard and Lane Centering from carControlSP @8 / @5 land on the controls frame they came
  with, the build is detected from the layout, the wanted angle comes from the curvature, Curb Guard's ultrasonics
  from fmCarState, and the yaw rate from deviceMotion through the calibration."""
  from opendbc.car.rivian.ext_controller import get_safety_CP
  cp = get_safety_CP()
  pm = _msg("carParams", 0.5)
  for k in ("wheelbase", "centerToFront", "steerRatio", "rotationalInertiaPerMass", "tireStiffnessFrontPerMass",
            "tireStiffnessRearPerMass"):
    setattr(pm.carParams, k, getattr(cp, k))
  init = _msg("initData", 0.1)
  init.initData.gitBranch = "fm-ap-dev-src"
  cal = _msg("extrinsicsCalibration", 0.6)
  cal.extrinsicsCalibration.calStatus = "calibrated"
  cal.extrinsicsCalibration.rpyCalib = [0.0, 0.0, 0.0]
  dm = _msg("deviceMotion", 0.95)
  dm.deviceMotion.angularVelocityDevice.z, dm.deviceMotion.angularVelocityDevice.valid = 0.1, True
  cc = _msg("carControl", 0.97)
  cc.carControl.latActive, cc.carControl.actuators.curvature = True, 0.01
  ctrl = _msg("controlsState", 0.975)
  sp = _msg("carControlSP", 0.98)
  sp.carControlSP.laneGuard.curvature, sp.carControlSP.laneCentering.correction = 0.0007, -0.0003
  fmc = _msg("fmCarState", 0.99)
  fmc.fmCarState.parkFresh = True
  fmc.fmCarState.parkSensorsRaw = [0.6] + [5.1] * 11
  send = _msg("sendcan", 1.005, 1)
  _frames(send, "sendcan", [(sr.ACM_STEER, 0, f110(1, -12.3))])
  seg = _seg(tmp_path, 1)
  _fake_logs(monkeypatch, {seg.path: [init, pm, cal, dm, _cs(0.96, v=10.0), cc, ctrl, sp, fmc, send,
                                      _msg("sendcan", 1.300, 0)]})
  L = sr.load([seg], 1, 0.0, 1.0)
  assert L.info["layout"] == sr.LAYOUT_AP and L.info["build"] == sr.BUILD_AP
  assert L.ctl[-1]["lg_curv"] == pytest.approx(0.0007) and L.ctl[-1]["lc_corr"] == pytest.approx(-0.0003)
  r = {k: v[0] for k, v in L.rows.items()}
  assert r["lg_curv"] == pytest.approx(0.0007) and r["cc_angle_log"] == 0.0
  assert r["cc_angle"] == pytest.approx(sr.ap_wanted_angles({k: v[:1] for k, v in L.rows.items()}, pm.carParams)[0])
  assert r["cc_angle"] < -5.0                       # 0.01 1/m right at 10 m/s: the wheel well to the right
  assert L.park[0]["PAM_FrontLeftSide"] == pytest.approx(0.6)
  assert r["yaw"] == pytest.approx(0.1) and r["truck_curv"] == pytest.approx(0.01)


def test_low_speed_aids_read_from_the_log():
  from types import SimpleNamespace as NS
  assert sr.low_speed_logged([{"mdsp": NS(fmLatSmoothScale=0.0, fmCrawlHold=0)}]) is None  # older logs: not reported
  assert sr.low_speed_logged([{"mdsp": None}]) is None
  rows = [{"mdsp": NS(fmLatSmoothScale=1.0, fmCrawlHold=2)}, {"mdsp": NS(fmLatSmoothScale=1.0, fmCrawlHold=3)}]
  assert sr.low_speed_logged(rows) == "crawl smoothing on; crawl hold on / on, holding"
  rows = [{"mdsp": NS(fmLatSmoothScale=0.6, fmCrawlHold=4)}, {"mdsp": NS(fmLatSmoothScale=0.4, fmCrawlHold=1)}]
  assert sr.low_speed_logged(rows) == "crawl smoothing easing (0.40..0.60 of full); crawl hold off / fading out of a hold"
