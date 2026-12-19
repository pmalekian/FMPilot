"""turn_score.py: the ultrasonic byte decode, the heading-indexed sampler, turn finding on a synthetic yaw trace, press
episodes, the lane offset, the jitter band and the reference ratios."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import turn_score as ts


def test_decode_park_front_right():
  # 0x638 = PAM_FrontRight: bytes 2, 4, 6 (zero-based) = FPM, FPC, FPS (rivian_park_assist_can.dbc, start bits 23/39/55 big endian)
  data = bytes([0x11, 0x22, 50, 0x33, 0xff, 0x44, 0, 0x55])
  got = ts.decode_park(0x638, data)
  assert set(got) == {"FPM", "FPC", "FPS"}
  assert got["FPM"] == pytest.approx(1.00)
  assert got["FPC"] == math.inf   # 0xff: nothing in range
  assert math.isnan(got["FPS"])   # 0: blocked / faulted


def test_decode_park_front_left_and_others():
  got = ts.decode_park(0x639, bytes([0, 0, 10, 0, 254, 0, 1, 0]))
  assert got == {"FDS": pytest.approx(0.20), "FDC": pytest.approx(5.08), "FDM": pytest.approx(0.02)}
  assert ts.decode_park(0x636, bytes(8)) == {}
  assert ts.decode_park(0x638, bytes(5)) == {}


def test_decode_park_matches_dbc():
  # the byte decode agrees with rivian_park_assist_can.dbc (PAM_FrontRight / PAM_FrontLeft) for every raw value
  from opendbc.can.dbc import DBC
  dbc = DBC(os.path.join(os.path.dirname(__import__("opendbc").__file__), "dbc", "rivian_park_assist_can.dbc"))
  rng = np.random.default_rng(3)
  names = {"FPM": "PAM_FrontRightMiddle", "FPC": "PAM_FrontRightCorner", "FPS": "PAM_FrontRightSide",
           "FDS": "PAM_FrontLeftSide", "FDC": "PAM_FrontLeftCorner", "FDM": "PAM_FrontLeftMiddle"}
  for addr in (0x638, 0x639):
    msg = dbc.addr_to_msg[addr]
    for _ in range(50):
      data = bytes(int(x) for x in rng.integers(1, 255, 8))  # 1..254: in range, so the DBC scale applies
      mine = ts.decode_park(addr, data)
      for k, val in mine.items():
        sig = msg.sigs[names[k]]
        assert val == pytest.approx(sig.get_raw_value(data) * sig.factor + sig.offset)


def test_heading_index_linear():
  psi = np.linspace(0, 90, 91)        # 1 deg per sample
  vals = np.arange(91) * 10.0
  assert ts.heading_index(psi, vals) == [100.0, 200.0, 300.0, 450.0, 600.0, 750.0]


def test_heading_index_wobble_and_not_reached():
  psi = np.array([0, 5, 12, 8, 15, 21, 19, 25, 31, 40])
  vals = np.arange(len(psi), dtype=float)
  got = ts.heading_index(psi, vals)
  # 10 -> index 2 (12), 20 -> index 5 (21; the dip to 8 and 19 doesn't count), 30 -> index 8; 45+ never
  assert got[:3] == [2.0, 5.0, 8.0]
  assert all(math.isnan(x) for x in got[3:])


def test_find_turns_right_90():
  dt = ts.DT
  n = int(20 / dt)
  yaw = np.zeros(n)
  yaw[int(5 / dt):int(9.5 / dt)] = math.radians(20.0)   # 20 deg/s for 4.5 s = 90 deg right
  yaw[int(14 / dt):int(15 / dt)] = math.radians(-20.0)  # a 20 deg left: too small
  psi, turns = ts.find_turns(yaw, np.full(n, 5.0), np.ones(n, dtype=bool))
  assert len(turns) == 1
  a, b, sg = turns[0]
  assert sg == 1
  assert psi[b] - psi[a] == pytest.approx(90.0, abs=3.0)


def test_episodes_merge_and_min_duration():
  t = np.arange(0, 10, 0.01)
  m = np.zeros(len(t), dtype=bool)
  m[100:150] = True     # 1.00-1.49
  m[200:260] = True     # 2.00-2.59: < 1 s after the first, merged
  m[600:620] = True     # 0.2 s alone: dropped
  eps = ts.episodes(m, t)
  assert eps == [(100, 259)]


def test_lane_offset():
  off, w = ts.lane_offset(-1.5, 2.1)
  assert off == pytest.approx(-0.3)   # lane centre 0.3 m right of the truck: the truck sits 0.3 m left
  assert w == pytest.approx(3.6)


def test_band_std():
  t = np.arange(0, 10, ts.DT)
  assert ts.band_std(np.sin(2 * math.pi * 3.0 * t)) == pytest.approx(1 / math.sqrt(2), rel=0.02)
  assert ts.band_std(np.sin(2 * math.pi * 0.3 * t)) < 0.02
  assert math.isnan(ts.band_std(np.zeros(50)))


def test_ratios_and_match():
  base = {"dir": "R", "gps_mid": (42.0, -88.0), "v_apex": 5.0, "alat": 3.0, "R": 10.0,
          "k_ach": [0.1] * 6, "k_act": [0.05] * 6, "k_cmd": [0.08] * 6}
  ref = dict(base, v_apex=6.0, alat=3.0, R=12.0, k_ach=[0.1, 0.1, 0.1, 0.1, 0.1, math.nan])
  far = dict(ref, gps_mid=(42.001, -88.0))     # ~111 m away
  left = dict(ref, dir="L")
  d, r = ts.match_ref(base, [far, left, ref])
  assert r is ref and d == pytest.approx(0.0)
  rr = ts.ratios(base, ref)
  assert rr["v_apex"] == pytest.approx(5 / 6)
  assert rr["act"][:5] == pytest.approx([0.5] * 5)
  assert math.isnan(rr["act"][5])
  assert ts.match_ref(base, [far, left]) is None


def test_lagged_reads_later_samples_and_pads():
  x = np.arange(100, dtype=float)
  out = ts.lagged(x, slice(10, 20), 0.3)   # 30 samples at 10 ms
  assert np.allclose(out, np.arange(40, 50))
  tail = ts.lagged(x, slice(90, 100), 0.05)
  assert np.allclose(tail[:5], [95, 96, 97, 98, 99]) and np.isnan(tail[5:]).all()


def test_features_label_defaults_and_changes():
  f = dict(ts.FEATURE_DEFAULTS)
  assert ts.features_label(f) == "defaults"
  f.update(radius_scale=1.3, turn_end=0.8, delay_extra=0.1, slow_by_shape=1.0)
  assert ts.features_label(f) == "radius 130%, end 80%, delay +100ms, slow-by-shape"


def test_turn_features_window():
  n = 100
  S = {'f_' + k: np.full(n, v) for k, v in ts.FEATURE_DEFAULTS.items()}
  S['f_radius_scale'][50:] = 1.3
  S['f_predictive'][60] = 1.0
  f = ts.turn_features(S, 40, 99)
  assert f['radius_scale'] == 1.3 and f['predictive'] == 1.0 and f['turn_end'] == 0.9
