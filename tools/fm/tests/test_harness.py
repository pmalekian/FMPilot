"""Tests for the dual-intercept harness report (harness.py) on synthetic logs.

run: cd tools/fm && python -m pytest tests
"""
import contextlib
import io
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import harness
from fmlog import Drive, log


def acm_status(cnt, feature):
  return bytes([0, cnt & 0xF, (feature & 7) << 5, 0, 0, 0, 0, 0])


def steering(cnt, eac, angle):
  raw = int(round(angle * 10)) + 16384
  return bytes([0, (cnt & 0xF) | ((eac & 3) << 4), (raw >> 7) & 0xFF, (raw << 1) & 0xFF, 0, 0, 0, 0])


def can_event(t, frames):
  e = log.Event.new_message()
  e.logMonoTime = int((1000.0 + t) * 1e9)
  c = e.init("can", len(frames))
  for f, (addr, bus, dat) in zip(c, frames, strict=True):
    f.address, f.src, f.dat = addr, bus, dat
  return e.as_reader()


def panda_states(t, n):
  e = log.Event.new_message()
  e.logMonoTime = int((1000.0 + t) * 1e9)
  pss = e.init("pandaStates", n)
  pss[0].pandaType = "cuatro"
  if n > 1:
    pss[1].pandaType = "redPanda"
    pss[1].safetyModel = "noOutput"
    pss[1].canState0.canfdEnabled = True
    pss[1].canState0.canSpeed = 5000
    pss[1].canState0.canDataSpeed = 20000
    pss[1].canState0.totalRxCnt = int(t * 100)
  return e.as_reader()


def log_message(t, text):
  e = log.Event.new_message()
  e.logMonoTime = int((1000.0 + t) * 1e9)
  e.logMessage = json.dumps({"msg": text})
  return e.as_reader()


def drive(front=(4, 6), park=5, front_offset=0.002, highway=(1.0, 2.0), copy_payload=True):
  """2.5 s at 100 Hz: primary on buses 0/2 (+ HS 1), the red panda's front-object and park-assist on the given buses.
  The ACM's front-object copies of 0x100/0x110 trail bus 2 by front_offset seconds."""
  evs = []
  for i in range(250):
    t = i * 0.01
    feature = 2 if highway[0] <= t < highway[1] else 1
    status = acm_status(i % 15, feature)
    steer = steering(i % 15, 1 if feature == 2 else 0, 3.5)
    primary = [(0x208, 0, b"\x00" * 8), (0x390, 0, b"\x00" * 7), (0x208, 2, b"\x00" * 8), (0x100, 2, status), (0x110, 2, steer),
               (0x100, 1, status), (0x31a, park, b"\x00" * 8), (0x350, park, b"\x00" * 8)]
    evs.append(can_event(t, primary))
    fo = [(0x7a0, b, b"\x00" * 64) for b in front]
    if copy_payload:
      fo += [(0x100, b, status) for b in front] + [(0x110, b, steer) for b in front]
    else:
      fo += [(0x100, b, bytes([1]) + status[1:]) for b in front]
    evs.append(can_event(t + front_offset, fo))
    if i % 10 == 0:
      evs.append(panda_states(t, 2))
  evs.append(log_message(2.4, harness.FORMATS_PREFIX + " 4:110:250:0 6:110:250:0 4:100:0:250 5:31a:0:250 6:100:bad"))
  evs.sort(key=lambda e: e.logMonoTime)
  return Drive("000001a3--c20ba54385", [(0, "rlog", evs)])


def test_decoders():
  assert harness.feature_status(acm_status(3, 2)) == 2
  assert harness.counter(acm_status(9, 1)) == 9
  d = steering(4, 1, -12.3)
  assert harness.eac_enabled(d) == 1
  assert abs(harness.angle_request(d) + 12.3) < 1e-6


def test_wired_as_doc():
  c = harness.collect(drive())
  nets, verdict = harness.identify(c)
  assert nets[5] == "park-assist" and nets[4] == nets[6] == "front-object?"
  assert verdict.startswith("as the DD-Angle doc")


def test_wired_as_image_is_swapped():
  c = harness.collect(drive(front=(5,), park=4))
  _, verdict = harness.identify(c)
  assert "unclear" in verdict  # park-assist on 4 only (6 silent) is neither layout

  c = harness.collect(drive(front=(5,), park=6))
  c.ids[4] = c.ids[6].copy()  # with the relay off both halves carry the same network
  c.frames[4] = c.frames[6]
  _, verdict = harness.identify(c)
  assert "SWAPPED" in verdict


def test_no_red_panda():
  c = harness.collect(drive(front=(), park=1))
  _, verdict = harness.identify(c)
  assert verdict.startswith("no traffic on buses 4-6")


def test_copies_match_by_counter():
  c = harness.collect(drive(front_offset=0.003))
  m, same, offs = harness.match_copies(c.watch[(0x110, 2)], c.watch[(0x110, 4)])
  assert m == 250 and same == 250
  assert abs(offs.mean() - 3.0) < 0.1

  c = harness.collect(drive(copy_payload=False))
  m, same, _ = harness.match_copies(c.watch[(0x100, 2)], c.watch[(0x100, 6)])
  assert m == 250 and same == 0


def test_highway_runs():
  c = harness.collect(drive(highway=(0.5, 1.5)))
  runs = harness.highway_runs(c.watch[(0x100, 2)])
  assert len(runs) == 1
  assert abs(runs[0][0] - 0.5) < 0.011 and abs(runs[0][1] - 1.5) < 0.011


def test_report_runs():
  out = io.StringIO()
  with contextlib.redirect_stdout(out):
    harness.report(drive())
  text = out.getvalue()
  assert "M2 wired as the DD-Angle doc" in text
  assert "redPanda" in text
  assert "CAN0 (bus 4): 500/2000 kbps, FD yes" in text
  assert "100% match a bus 2 frame by counter, 100% of those identical" in text
  assert "CAN FD (250 FD / 0 classic)" in text and "classic (0 FD / 250 classic)" in text


def test_refused_frames_counted():
  d = drive()
  evs = list(d.evs) + [can_event(1.5, [(0x110, 192, b"\x00" * 8), (0x110, 196, b"\x00" * 8), (0x120, 128, b"\x00" * 8)])]
  evs.sort(key=lambda e: e.logMonoTime)
  c = harness.collect(Drive("000001a3--c20ba54385", [(0, "rlog", evs)]))
  assert c.refused == {(0, 0x110): 1, (4, 0x110): 1}  # returned (+128) isn't refused


def test_frame_formats_parsed():
  c = harness.collect(drive())
  assert c.formats[(4, 0x110)] == [250, 0]
  assert c.formats[(4, 0x100)] == [0, 250]
  assert (6, 0x100) not in c.formats  # the malformed entry is skipped
