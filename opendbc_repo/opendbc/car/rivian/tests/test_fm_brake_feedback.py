"""FM Pilot Soft Final Stop feedback: 0x152 VDM_OutputSignals and 0x208 ESP_Status from the primary bus in their own
parser (carstate.BRAKE_FEEDBACK_PARSER): decoded on real frames, fresh only while both arrive, never a CAN error. Ported from FM Pilot
c6f282951 (AP: Bus.loopback instead of Bus.main, which AP uses for the refused-torque echo)."""
from opendbc.car import Bus
from opendbc.car.rivian.carstate import BRAKE_FEEDBACK_PARSER, BRAKE_FEEDBACK_STALE_NS
from opendbc.car.rivian.interface import CarInterface
from opendbc.car.rivian.values import CAR

# real frames, route 0000014a --6 (Dec 7, 2026, openpilot long, stopping): rolling in on regen at 13.7 kph (friction asked,
# none applied), the last 0.45 kph with friction taking over, and the VDM's standstill hold 0.6 s after the wheels stopped
FRAMES = {
  "regen": (bytes.fromhex("17d8fedf80000015"), bytes.fromhex("97910048ffff055c")),
  "roll": (bytes.fromhex("ccd3fcf580000015"), bytes.fromhex("fdb60048fedd002d")),
  "hold": (bytes.fromhex("05e8fcb180000015"), bytes.fromhex("97b10048fe610000")),
}


def interface():
  fp = {i: {} for i in range(8)}
  CP = CarInterface.get_params(CAR.RIVIAN_R1, fp, [], alpha_long=True, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR.RIVIAN_R1, fp, [], alpha_long=True, is_release_sp=False, docs=False)
  return CarInterface(CP, CP_SP)


def test_parser_is_on_the_primary_bus_and_optional():
  CI = interface()
  cp = CI.can_parsers[BRAKE_FEEDBACK_PARSER]
  assert cp.bus == 0 and BRAKE_FEEDBACK_PARSER != Bus.pt
  cp.update([(1_000_000_000, [])])
  assert cp.can_valid and not cp.bus_timeout  # never seen: not a CAN error


def test_decodes_the_three_phases():
  out = {}
  for name, (vdm, esp) in FRAMES.items():
    CI = interface()
    CI.update([(1_000_000, [(0x152, vdm, 0), (0x208, esp, 0)])])
    out[name] = CI.CS.brake_feedback
  regen, roll, hold = out["regen"], out["roll"], out["hold"]
  assert regen["VDM_LfcRequestType"] == 1 and regen["VDM_LfcActiveRequest"] == 1  # brake torque request
  assert regen["VDM_Lfc_BrakeTorqueRequest"] == -288 and regen["ESP_BrkTrq"] == 0  # asked, but regen still does it
  assert roll["VDM_Lfc_BrakeTorqueRequest"] == -778 and roll["ESP_BrkTrq"] == -580 and roll["ESP_Lfc_Active"] == 1
  assert 0.4 < roll["ESP_Vehicle_Speed"] < 0.5  # kph
  assert hold["VDM_LfcRequestType"] == 2 and hold["VDM_Lfc_BrakeTorqueRequest"] == -846  # standstill hold
  assert hold["ESP_BrkTrq"] == -828 and hold["ESP_Vehicle_Speed"] == 0


def test_bad_checksum_is_dropped():
  CI = interface()
  vdm = bytearray(FRAMES["hold"][0])
  vdm[0] ^= 0xFF
  CI.update([(1_000_000, [(0x152, bytes(vdm), 0), (0x208, FRAMES["hold"][1], 0)])])
  assert CI.CS.brake_feedback is None


def test_freshness_needs_both_messages():
  CI = interface()
  vdm, esp = FRAMES["hold"]
  CI.update([(1_000_000, [(0x152, vdm, 0)])])
  assert CI.CS.brake_feedback is None  # 0x208 never seen
  CI.update([(2_000_000, [(0x208, esp, 0)])])
  assert CI.CS.brake_feedback is not None
  CI.update([(2_000_000 + BRAKE_FEEDBACK_STALE_NS, [(0x208, esp, 0)])])  # 0x152 gone 100 ms
  assert CI.CS.brake_feedback is None


def test_wrong_bus_is_ignored():
  CI = interface()
  vdm, esp = FRAMES["hold"]
  CI.update([(1_000_000, [(0x152, vdm, 2), (0x208, esp, 1)])])
  assert CI.CS.brake_feedback is None
