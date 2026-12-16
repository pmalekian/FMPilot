"""FM Pilot: rivian_front_object.dbc against the research decoder (tools/fm/rivian_research/lanes.py, linetype.py) on
real frames, and the frames' AUTOSAR E2E check. Frames: 0x2a3 from routes 0000014a --3 and 00000148 --2 (Dec 7, 2026),
0x2a4 from 0000014e --2 (Dec 8). Ported from FM Pilot c6f282951."""
import math

import pytest

from opendbc.can import CANParser
from opendbc.can.dbc import DBC, SignalType
from opendbc.car.rivian.carstate import FRONT_CAMERA_BUS, FRONT_CAMERA_DBC, FRONT_CAMERA_MSGS
from opendbc.car.rivian.riviancan import crc32_autosar, rivian_e2e_crc

LANES_0X2A3 = [
  "004039de000002a3b153dce900396765e16b80ac027bbb0324000017000000003761903978834a00000001997100000003000f10000000000000000000000000",
  "00403af0000002a3a15affda003aa46901687f8c0280eb031e00002c000000003a1192a16d7ed4000000017d0100000003000d28000000000000000000000000",
  "00403be4000002a300b728b3003b6466c16b7f9002848f0324000037000000003a1190216b7fce00000001829800000003000f20000000000000000000000000",
  "004011ba000002a3b65d851b000db76841728063017fe1031b000021000000000e3792a1737f7500000001806900000003119028000000000000000000000000",
  "0040134a000002a30ac771bd000db46921698033018018032300003e0000000000019ac16c7ff600000000809c00000003000054000000000000000000000000",
  "0040158c000002a31fd37b8f0010216ae1747ef8017f3103120000180000000010719401737ef8000000017f3000000003001053000000000000000000000000",
]
OUTER_0X2A4 = "00404a8a000002a4806281ae0000007d616d7ff1007fc400000000000000000000007d616d7ff1000000007fc400000000000000000000000000000000000000"

# research numbering: bit n = byte n // 8, bit 7 - n % 8 (MSB first), fields run to higher n
RESEARCH_0X2A3 = {  # signal: (first bit, length, signed, scale)
  "FO_LaneLeftType": (117, 3, False, 1), "FO_LaneLeftOffset": (121, 10, True, 0.01),
  "FO_LaneLeftHeading": (137, 7, True, 1e-3), "FO_LaneLeftCurvature": (145, 15, True, 2.2e-6),
  "FO_LaneLeftColor": (166, 2, False, 1), "FO_LaneLeftDetected": (190, 2, False, 1), "FO_LaneLeftRange": (217, 7, False, 1),
  "FO_LaneRightType": (269, 3, False, 1), "FO_LaneRightOffset": (273, 10, True, 0.01),
  "FO_LaneRightHeading": (289, 7, True, 1e-3), "FO_LaneRightCurvature": (297, 15, True, 2.2e-6),
  "FO_LaneRightColor": (342, 2, False, 1), "FO_LaneRightDetected": (390, 2, False, 1), "FO_LaneRightRange": (409, 7, False, 1),
}
RESEARCH_0X2A4 = {
  "FO_OuterLeftType": (117, 3, False, 1, 0.), "FO_OuterLeftOffset": (121, 10, False, 0.01, -10.24),
  "FO_OuterLeftColor": (166, 2, False, 1, 0.), "FO_OuterLeftDetected": (190, 2, False, 1, 0.),
  "FO_OuterLeftRange": (217, 7, False, 1, 0.), "FO_OuterRightType": (269, 3, False, 1, 0.),
  "FO_OuterRightOffset": (273, 10, False, 0.01, 0.), "FO_OuterRightColor": (342, 2, False, 1, 0.),
  "FO_OuterRightDetected": (390, 2, False, 1, 0.), "FO_OuterRightRange": (409, 7, False, 1, 0.),
}


def research_bits(dat: bytes, start: int, n: int, signed: bool) -> int:
  v = 0
  for b in range(start, start + n):
    v = (v << 1) | ((dat[b // 8] >> (7 - b % 8)) & 1)
  if signed and v >> (n - 1):
    v -= 1 << n
  return v


def make_parser():
  return CANParser(FRONT_CAMERA_DBC, [(m, math.nan) for m in FRONT_CAMERA_MSGS], FRONT_CAMERA_BUS)


def feed(cp, frames, t0=0):
  updated = set()
  for i, (addr, dat) in enumerate(frames):
    updated |= cp.update([(t0 + i * 30_000_000, [(addr, dat, FRONT_CAMERA_BUS)])])
  return updated


def test_crc32_autosar_check_value():
  assert crc32_autosar(b"123456789") == 0x1697D06A


@pytest.mark.parametrize("hexdat", LANES_0X2A3)
def test_real_frames_pass_e2e(hexdat):
  dat = bytes.fromhex(hexdat)
  assert int.from_bytes(dat[8:12], "big") == rivian_e2e_crc(0x2a3, None, bytearray(dat))


@pytest.mark.parametrize("hexdat", LANES_0X2A3)
def test_lane_lines_match_research_decoder(hexdat):
  dat = bytes.fromhex(hexdat)
  cp = make_parser()
  assert 0x2a3 in feed(cp, [(0x2a3, dat)])
  for sig, (start, n, signed, scale) in RESEARCH_0X2A3.items():
    assert cp.vl["FO_LaneLines"][sig] == pytest.approx(research_bits(dat, start, n, signed) * scale, abs=1e-9), sig
  # these frames all have both lines seen, as picked
  assert cp.vl["FO_LaneLines"]["FO_LaneLeftDetected"] >= 1 and cp.vl["FO_LaneLines"]["FO_LaneRightDetected"] >= 1


def test_outer_lines_match_research_decoder():
  dat = bytes.fromhex(OUTER_0X2A4)
  cp = make_parser()
  assert 0x2a4 in feed(cp, [(0x2a4, dat)])
  for sig, (start, n, signed, scale, offset) in RESEARCH_0X2A4.items():
    assert cp.vl["FO_LaneOuter"][sig] == pytest.approx(research_bits(dat, start, n, signed) * scale + offset, abs=1e-9), sig


def test_corrupted_frame_is_dropped():
  good = bytes.fromhex(LANES_0X2A3[0])
  cp = make_parser()
  feed(cp, [(0x2a3, good)])
  left = cp.vl["FO_LaneLines"]["FO_LaneLeftOffset"]
  bad = bytearray(good)
  bad[16] ^= 0x40  # the left offset's bits
  assert 0x2a3 not in feed(cp, [(0x2a3, bytes(bad))], t0=10**9)
  assert cp.vl["FO_LaneLines"]["FO_LaneLeftOffset"] == left


def test_frame_with_another_data_id_is_dropped():
  # 0x2a3's payload sent under 0x2a4: its CRC is fine for its own ID, so only the data-ID check catches it
  dat = bytes.fromhex(LANES_0X2A3[0])
  assert rivian_e2e_crc(0x2a4, None, bytearray(dat)) != int.from_bytes(dat[8:12], "big")
  cp = make_parser()
  assert 0x2a4 not in feed(cp, [(0x2a4, dat)])


def test_counter_and_crc_signal_types():
  dbc = DBC(FRONT_CAMERA_DBC)
  for name in ("FO_LaneLines", "FO_LaneOuter", *(f"FO_Objects{i}" for i in range(7))):
    sigs = dbc.name_to_msg[name].sigs
    assert sigs[f"{name}_E2eCounter"].type == SignalType.COUNTER
    assert sigs[f"{name}_E2eCrc"].type == SignalType.RIVIAN_E2E_CHECKSUM
