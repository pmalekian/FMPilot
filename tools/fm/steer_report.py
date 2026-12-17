#!/usr/bin/env python3
"""FM Pilot steering report: what happened to the wheel around a bookmark or a route time, stage by stage.

  steer_report.py 00000156--85aa196382--1 +43.0      one moment (seconds into the segment, from its first carState)
  steer_report.py 00000156--1 43                     the route's hash may be left out when one route matches
  steer_report.py --bookmarks 00000159               every bookmark in the route's local segments
  options: --before 4 --after 2 (window, s), --no-trace, --csv out.csv, --logs ~/fm-logs

It prints a short explanation first, then a 0.1 s trace of each stage:
  model      what the model asked (modelV2.action.desiredCurvature, Blendful's share, the turn desire, Queue Guard).
             On the AP line modeld's crawl smoothing and crawl hold (FM_AngleLowSpeedSmoothing / FM_AngleCrawlHold) are
             already in this request; both can change mid-drive and modeld logs what it applied
             (modelDataV2SP.fmLatSmoothScale / fmCrawlHold), which the report prints
  controls   what controlsd made of it (carControl.actuators.curvature). The FM steps between the model and carControl
             are replayed with the drive's own settings (initData) and checked against the logged result
  card       the angle the car code sent after its limits (carOutput.actuatorsOutput.steeringAngleDeg), with the
             binding limit found by recomputing the car code's angle limits for that frame from the logged inputs
             (Curb Guard, lateral-accel/jerk VM limit, EPAS angle envelope, EPAS rate budget, panda step)
  CAN        what went out (sendcan) and whether the panda put it on the wire (its echo in `can`), and pandad's
             keepalive repeats when card was late (selfdrive/pandad/rivian_keepalive.h)
  rack       what each EPAS rack said back (0x390 EPAS_AdasStatus)
  wheel      the wheel (EPAS_InternalSas) and the truck (yaw rate from deviceMotion, calibrated as controlsd does)
  driver     torsion-bar torque less the angle-control load (EVPilot's torsion observer, ext_controller.py), the press
             flag, wheel touch, hands-on level, gas/brake, and angle <-> torque handovers

Which build drove decides what can be replayed (detect_build: the carControlSP layout first, then initData's branch and
params). The report says which in its first lines.
  AP line    fm-ap-dev-src and its fm-ap/* branches (AdventurePilot car code; this checkout). controls: this checkout's
             chain, as controlsd.py runs it: model request -> Follow the Plan / Tracker (FM_TurnFollowPlan) -> AP Lane
             Centering (LaneCentering*, seeing the line borrowed from Rivian's camera with FM_BlendfulBorrowLine) ->
             Lane Guard (LaneGuardEnabled; its centering-aware push is read from the log, CarControlSP.laneGuard @8)
             -> EVPilot's follower (FM_TurnFollowPlan 2) -> AP off-tracking (gain clipped to 0..1) -> Keep Steering
             Straight -> No Swing-Out -> clip_curvature (a lateralManeuverPlan, the maneuver test mode, isn't
             modelled). The replayed Lane Centering correction is also checked against the logged one
             (CarControlSP.laneCentering). card: AP's ext_controller.py: the wanted angle comes from
             actuators.curvature through the live vehicle model (carParams + vehicleParameters: steer ratio, stiffness,
             roll, angle offset), then Curb Guard (FM_AngleCurbGuard / Rear and its two distances, replayed from
             fmCarState's ultrasonics; dual-intercept harness only), then the limits on the 3.08 m safety model.
             torque: the Torque Limit picker as the drive set it (carParamsSP flags: AP / EVPilot curve / FM Max Torque
             with the faster ramp), Let Me Tighten Slow Turns (FM_TorqueAssistYield), the 95 % cap past 90 deg and the
             panda real-time limiter. Handovers name the hand-back rule (FM_AngleHandBack: AdventurePilot or EVPilot)
             and AP's "torque below X mph" setting.
  EVP line   FM's EVPilot builds (fm-sync/evp-*, fm-evp-*, e.g. c6f282951). controls: EVPilot's chain, built from this
             checkout's modules that are unchanged from that build (Follow the Plan / Tracker, EVPilot's follower, Keep
             Straight, No Swing-Out, clip_curvature) with no AP Lane Centering, Lane Guard read from the log, and
             off-tracking with FM's left/right split (FM_OfftrackSplit). card: EVPilot's ext_controller: the wanted
             angle is carControl.actuators.steeringAngleDeg, Curb Guard (the same module), the same limit chain on
             EVPilot's 3.45 m safety model. torque: EVPilot's curve [9, 17] -> [350, 250], Let Me Tighten, no cap or
             real-time limiter.
  other      model, CAN, rack, wheel, truck and driver only: the report says plainly that controls, card and torque
             can't be replayed for that build instead of printing numbers from the wrong code.
Two log fields moved between the lines. CarControlSP.laneGuard is @8 here and @5 on the EVP line (@5 is AP's
laneCentering here): a carControlSP without @8 is read as the EVP layout and its Lane Guard comes from @5's bytes
(lane_guard_from_cc_sp); its laneCentering means nothing. LongitudinalPlanSP.fmCameraCurve is @10 here and @9 on the EVP
line (@9 is AP's modelSpeedOff, a Bool): @10 takes the same pointer slot as the EVP line's @9, so an EVP-line log's
fmCameraCurve still reads right with this schema (00000163--298308d328--3: 1200 of 1200 frames equal), while its
modelSpeedOff is meaningless. This tool reads neither of the latter two.

Bus roles, as checked on 00000156--85aa196382--1 (rlog `can` src / `sendcan` bus):
  src 0  primary network, car side: the primary rack's 0x390, VDM 0x152, ESP 0x208, SCCM 0x321, EPAS 0x380
  src 1  HS: copies of 0x100 / 0x120 / 0x208
  src 2  primary network, ACM side: the stock ACM's own 0x100 (ACM_FeatureStatus 1 = ACC on), 0x110, 0x120
         (the panda doesn't forward the stock 0x110/0x120 to the car while openpilot intercepts)
  src 4  red panda bus 0 = front-object network, car side: the front-object rack's 0x390
  src 5  red panda bus 1 = park assist
  src 6  red panda bus 2 = front-object network, ACM side: the stock ACM's front-object 0x100 / 0x110
  src 128 + b: frames the panda put on bus b. Ours (sendcan bus 0: 0x110, 0x100, 0x120; sendcan bus 4 = red panda
         bus 0: 0x110, 0x100) come back as src 128 / 132; frames forwarded from the other side show up there too
         (0x390 at src 130 / 134 = the racks' status passed to the ACM side).
Our 0x110 ACM_SteeringControl: ACM_EacEnabled 1 = steer on angle, ACM_SteeringAngleRequest the angle (positive left).
Our 0x100 ACM_Status: ACM_FeatureStatus 2 = angle, 1 = torque (cooperative torque mode), 0 = off.
Our 0x120 ACM_lkaHbaCmd: ACM_lkaActToi 1 + ACM_lkaStrToqReq = torque mode's torque (a 2-frame ActToi blip at high angle).
0x390 EPAS_EacStatus: 0 inhibited, 1 available, 2 active, 3 standby, 4 fault; EPAS_EacErrorCode 12 = the driver
overrode the angle (Hands_On_Detn). While openpilot steers on angle the primary rack reads 2 and the front-object rack 3
(standby): that is normal (the stock Highway Assist captures show the same pattern), not a fault.

Signs: curvature positive right; steering angle, driver torque and torque commands positive left.
Causes are only named when the signals show them; otherwise the report says "uncertain" and why.
FM Pilot's own (Frankie Malekian, Dec 2026), ported from FM Pilot c6f282951 to fm-ap-dev-src: recomputes the limits of
AdventurePilot's ext_controller.py (AdventurePilot, MIT) on AP-line logs and of EVPilot's (evpilotgo, MIT) on EVP-line
logs.
"""
from __future__ import annotations

import argparse
import csv
import glob
import heapq
import json
import math
import os
import re
import sys
from collections import deque
from dataclasses import dataclass, field

import numpy as np

DEFAULT_LOGS = os.path.expanduser("~/fm-logs")
BOOKMARK_BEFORE = 10.0  # s: a bookmark is pressed some seconds after what it marks (00000154 --11: 7 s)
MPH = 2.23694
DT = 0.01

# --- CAN ------------------------------------------------------------------------------------------------------------

PT_DBC = "rivian_primary_actuator"
EPAS_ADAS = 0x390
ACM_STEER = 0x110
ACM_STATUS = 0x100
ACM_LKA = 0x120
SCCM_TOUCH = 0x321
EPAS_SYSTEM = 0x380
PRIMARY_RACK_SRC = 0      # internal panda bus 0, car side
FRONT_RACK_SRC = 4        # red panda bus 0, front-object car side
STOCK_ACM_SRC = 2         # internal panda bus 2, ACM side
STOCK_ACM_FO_SRC = 6      # red panda bus 2, front-object ACM side
TX_ECHO = 128             # src = 128 + bus for frames the panda sent on that bus
SEND_BUSES = (0, 4)       # sendcan buses: 0 = primary (internal panda), 4 = front-object (red panda bus 0)
NAMES = {EPAS_ADAS: "EPAS_AdasStatus", ACM_STEER: "ACM_SteeringControl", ACM_STATUS: "ACM_Status",
         ACM_LKA: "ACM_lkaHbaCmd", SCCM_TOUCH: "SCCM_WheelTouch", EPAS_SYSTEM: "EPAS_SystemStatus"}
EAC_TEXT = {0: "inhibited", 1: "available", 2: "active", 3: "standby", 4: "fault", 5: "SNA"}
EAC_ERRORS = {1: "High_Angle_Cmd", 2: "High_Actual_Angle", 3: "High_Actual_Angle_Rate", 4: "Feature_Fault",
              5: "Feature_Status_Invalid", 6: "Feature_Angle_Thd", 7: "Angle_Control_Cntr", 8: "Angle_Control_Mia",
              9: "Angle_Control_Crc", 10: "Vehspd_Corrln_Failr", 11: "Vehspd_Max_Thd", 12: "Hands_On_Detn (driver override)",
              13: "Ext_Angle_Plausibility", 14: "High_Delta_Angle", 15: "Max_Steady_State"}
MODE_TEXT = {0: "off", 1: "torque", 2: "angle"}

_dbc = None


def decode(address: int, dat: bytes) -> dict[str, float]:
  """Physical values of one primary-actuator DBC frame (scale, offset and sign as in the DBC)."""
  global _dbc
  if _dbc is None:
    from opendbc.can.dbc import DBC
    _dbc = DBC(PT_DBC)
  msg = _dbc.addr_to_msg[address]
  out = {}
  for name, sig in msg.sigs.items():
    raw = sig.get_raw_value(dat)
    if sig.is_signed:
      raw -= ((raw >> (sig.size - 1)) & 1) * (1 << sig.size)
    out[name] = raw * sig.factor + sig.offset
  return out


def encode(address: int, values: dict[str, float], bus: int = 0) -> bytes:
  """A frame for tests (opendbc's packer, checksum and counter included)."""
  from opendbc.can import CANPacker
  return CANPacker(PT_DBC).make_can_msg(NAMES[address], bus, values)[1]


class EchoMatcher:
  """Pairs what openpilot asked to send (sendcan) with the panda's echo of it on the wire (src 128 + bus). A frame
  with no echo within MATCH_S was not sent: the panda's safety blocked it or the bus dropped it.
  - pandad's Rivian keepalive (selfdrive/pandad/rivian_keepalive.h) repeats the last frames when sendcan is quiet for
    25 ms (card late) and from then on sends card's frames with their counter (0-14, byte 1's low nibble) shifted by
    the repeats so far, the same shift for every message on a bus. Frames are matched on their payload without the
    checksum and the counter, and then on the counter with the bus's shift. The shift is learned from 0x110, whose
    angle makes its payload unique; 0x100 and 0x120 repeat the same payload for seconds, where the counter is the
    only way to pair an echo with its own send (an oldest-first payload match keeps a backlog once a send is left
    over and calls the wrong frames missing at the next payload change).
  - An echo pairs only with a send at most MATCH_S older. An echo that matches no send is a keepalive repeat."""
  MATCH_S = 0.05
  CTR_MOD = 15

  def __init__(self):
    self.pending: dict[tuple[int, int], deque] = {}   # sends waiting for their echo: (t, payload key, counter)
    self.shift: dict[int, int] = {}                   # per bus: echo counter minus send counter
    self.missing: list[tuple[float, int, int]] = []   # (t, bus, address)
    self.extra: list[tuple[float, int, int]] = []     # echoes of no sendcan frame: pandad's keepalive repeats
    self.sent = 0

  @staticmethod
  def key(dat: bytes) -> bytes:
    dat = bytes(dat)
    return bytes([dat[1] & 0xF0]) + dat[2:] if len(dat) > 2 else dat

  @staticmethod
  def counter(dat: bytes) -> int | None:
    return dat[1] & 0x0F if len(dat) > 2 else None

  def send(self, t: float, bus: int, address: int, dat: bytes) -> None:
    self.sent += 1
    self._expire(t)
    self.pending.setdefault((bus, address), deque()).append((t, self.key(dat), self.counter(dat)))

  def echo(self, t: float, src: int, address: int, dat: bytes) -> None:
    bus = src - TX_ECHO
    k, c = self.key(dat), self.counter(dat)
    self._expire(t)
    q = self.pending.get((bus, address))
    same = [i for i, (ts, d, _) in enumerate(q or ()) if d == k and ts <= t]
    if same:
      shift = self.shift.get(bus, 0)
      fit = [i for i in same if c is None or q[i][2] is None or c == (q[i][2] + shift) % self.CTR_MOD]
      i = fit[0] if fit else same[0]
      if len(same) == 1 and address == ACM_STEER and c is not None and q[i][2] is not None:
        self.shift[bus] = (c - q[i][2]) % self.CTR_MOD  # a unique angle: this is its echo, whatever the counter says
      del q[i]
      return
    if bus in SEND_BUSES:
      self.extra.append((t, bus, address))

  def _expire(self, t: float) -> None:
    for (bus, address), q in self.pending.items():
      while q and t - q[0][0] > self.MATCH_S:  # too old for any echo to come: it never came back
        self.missing.append((q.popleft()[0], bus, address))

  def flush(self, t: float) -> None:
    self._expire(t)


# --- builds and log layout ------------------------------------------------------------------------------------------

BUILD_AP = "ap"            # fm-ap-dev-src line: AdventurePilot car code, this checkout's controlsd chain
BUILD_EVP = "evp"          # FM Pilot's EVPilot line (fm-sync/evp-*, fm-evp-*, c6f282951)
BUILD_UNKNOWN = "unknown"  # anything else: no replay of controls, card or torque
BUILD_TEXT = {BUILD_AP: "AP line", BUILD_EVP: "FM's EVPilot line", BUILD_UNKNOWN: "unrecognised build"}
AP_BRANCH_PREFIXES = ("fm-ap",)
EVP_BRANCH_PREFIXES = ("fm-sync/evp", "fm-evp")
# params only the AP line has (manager writes every param with a default, so initData lists them on that line)
AP_ONLY_PARAMS = ("FM_AngleHandBack", "FM_TorqueLimitMode", "LaneCenteringEnabled", "FM_BlendfulMinSpeed")
EVP_ONLY_PARAMS = ("FM_OfftrackSplit",)  # the EVP line's off-tracking split (row 7: not on the AP line)
LAYOUT_AP, LAYOUT_EVP = "ap", "evp"      # carControlSP: laneGuard @8 present (AP) or not (EVP, laneGuard at @5)
REPLAYED = {
  BUILD_AP: "controls, card and torque replayed with this checkout's code (the AP line's own)",
  BUILD_EVP: ("controls replayed as EVPilot's chain (this checkout's unchanged FM/EVPilot modules, Lane Guard from the " +
              "log, no AP Lane Centering); card and torque as EVPilot's ext_controller (3.45 m safety model)"),
  BUILD_UNKNOWN: ("controls, card and torque NOT replayed: this build isn't the AP line or FM's EVPilot line, so this " +
                  "checkout's code would give wrong numbers; model, CAN, rack, wheel and driver are read from the log"),
}


def detect_build(branch: str, params: dict[str, bytes], layout: str | None) -> tuple[str, str]:
  """(build, why). The carControlSP layout is proof (laneGuard @8 is only written on the AP line); without a
  carControlSP in the loaded logs, initData's branch and the params that only one line has decide."""
  branch = branch or ""
  if layout == LAYOUT_AP:
    return BUILD_AP, "carControlSP has laneGuard @8"
  ap_branch, evp_branch = branch.startswith(AP_BRANCH_PREFIXES), branch.startswith(EVP_BRANCH_PREFIXES)
  ap_params = [k for k in AP_ONLY_PARAMS if k in params]
  evp_params = [k for k in EVP_ONLY_PARAMS if k in params]
  if layout == LAYOUT_EVP:
    # no laneGuard @8: not the AP line, whatever the branch name says
    if evp_branch or (evp_params and not ap_params):
      return BUILD_EVP, f"carControlSP without laneGuard @8, branch {branch or '?'}" + \
                        (f", params {', '.join(evp_params)}" if evp_params else "")
    return BUILD_UNKNOWN, f"carControlSP without laneGuard @8 on branch {branch or '?'}"
  if ap_branch or (ap_params and not evp_params):
    return BUILD_AP, f"branch {branch or '?'}" + (f", params {', '.join(ap_params)}" if ap_params else "") + \
                     " (no carControlSP to confirm)"
  if evp_branch or (evp_params and not ap_params):
    return BUILD_EVP, f"branch {branch or '?'}" + (f", params {', '.join(evp_params)}" if evp_params else "") + \
                      " (no carControlSP to confirm)"
  return BUILD_UNKNOWN, f"branch {branch or '?'}"


def lane_guard_from_cc_sp(x) -> tuple[str, float, float]:
  """(layout, Lane Guard curvature, AP Lane Centering correction or nan) from one carControlSP read with this schema.
  An EVP-line log has no laneGuard @8 (it reads as all zero) and its Lane Guard sits at @5, which this schema calls
  laneCentering: those bytes are reread as a LaneGuardState (the same struct, fields 0-12, on both lines)."""
  if x._has("laneGuard"):
    return LAYOUT_AP, float(x.laneGuard.curvature), float(x.laneCentering.correction)
  if not x._has("laneCentering"):
    return LAYOUT_EVP, 0.0, math.nan
  from openpilot.cereal import custom
  with custom.CarControlSP.LaneGuardState.from_bytes(x.laneCentering.as_builder().to_bytes()) as lg:
    return LAYOUT_EVP, float(lg.curvature), math.nan


_DEFAULTS: dict[str, tuple[str, str | None]] | None = None


def param_defaults() -> dict[str, tuple[str, str | None]]:
  """{key: (type, default)} from this checkout's params_keys.h (read as text: no compiled params library needed)."""
  global _DEFAULTS
  if _DEFAULTS is None:
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    path = os.path.join(root, "openpilot", "common", "params_keys.h")
    _DEFAULTS = {}
    try:
      with open(path) as f:
        for k, t, d in re.findall(r'\{"(\w+)",\s*\{[^,}]*,\s*(\w+)(?:,\s*"([^"]*)")?\s*\}', f.read()):
          _DEFAULTS[k] = (t, d if d != "" else None)
    except OSError:
      pass
  return _DEFAULTS


# --- loading --------------------------------------------------------------------------------------------------------

ROW_FIELDS = (
  "t", "v", "vraw", "a", "lblink", "rblink", "gas", "brake",
  "turn", "qhold", "lc", "model_req", "model_raw", "blendful",
  "lat", "cc_curv", "cc_angle", "cs_curv", "lg_curv", "ts_cut",
  "out_angle", "out_tq",
  "mode", "s110_en", "s110_ang", "s110_en4", "s110_ang4", "s100", "s100_4", "toi", "s120_tq",
  "eac", "err", "eac_fo", "err_fo", "wheel", "wheel_rate",
  "yaw", "truck_curv",
  "tq", "pressed", "touch", "hands_level", "cc_torque", "bf_trust", "bf_around",
  "alert",
  # AP line: the logged Lane Centering correction, the controls' own angle field (0 there: the car code works the
  # angle out from the curvature) and the live vehicle model's inputs at this card step
  "lc_corr", "cc_angle_log", "lp_roll", "lp_off", "lp_sf", "lp_sr",
)


@dataclass
class Segment:
  name: str
  path: str
  route: str
  n: int


@dataclass
class Loaded:
  rows: dict[str, np.ndarray]
  ctl: list[dict]                 # controlsd frames (carControl), with what the replay needs
  info: dict = field(default_factory=dict)
  echo: EchoMatcher | None = None
  tx_blocked: list[tuple[float, int]] = field(default_factory=list)  # (t, safetyTxBlocked total across pandas)
  park: list = field(default_factory=list)  # per row: the ultrasonics Curb Guard saw (dict PAM_* -> m), None if stale


def parse_spec(spec: str) -> tuple[str, str | None, int | None]:
  """'00000156--85aa196382--1', '00000156--1', '00000156--85aa196382' or '00000156' -> (route id, hash, segment)."""
  m = re.fullmatch(r"([0-9a-f]{8})(?:--([0-9a-f]{10}))?(?:--(\d+))?", spec.strip().rstrip("/").split("/")[-1])
  if not m:
    raise SystemExit(f"can't read {spec!r}: give <route>--<seg>, e.g. 00000156--85aa196382--1")
  route_id, hash_, n = m.groups()
  return route_id, hash_, int(n) if n is not None else None


def find_segments(spec: str, logs: str) -> list[Segment]:
  """'00000156--85aa196382--1', '00000156--1' or '00000156' (all segments) -> local segments, in order."""
  route_id, hash_, n = parse_spec(spec)
  pat = f"{route_id}--{hash_ or '*'}--*"
  segs = []
  for d in glob.glob(os.path.join(logs, pat)):
    p = os.path.join(d, "rlog.zst")
    name = os.path.basename(d)
    if os.path.exists(p):
      r, _, k = name.rpartition("--")
      segs.append(Segment(name, p, r, int(k)))
  routes = {s.route for s in segs}
  if len(routes) > 1:
    raise SystemExit(f"{spec} matches several routes: {sorted(routes)}")
  segs.sort(key=lambda s: s.n)
  if n is not None:
    segs = [s for s in segs if s.n == int(n)] + [s for s in segs if s.n in (int(n) - 1, int(n) + 1)]
    segs.sort(key=lambda s: s.n)
    if not any(s.n == int(n) for s in segs):
      raise SystemExit(f"no local rlog for {spec} under {logs}")
  return segs


def _blank_state() -> dict:
  st = dict.fromkeys(ROW_FIELDS, math.nan)
  st.update(turn=0, qhold=False, lc=False, lat=False, mode=0, s110_en=0, s110_en4=0, s100=0, s100_4=0, toi=0,
            eac=-1, err=0, eac_fo=-1, err_fo=0, pressed=False, touch=False, hands_level=0, alert="", bf_around=False,
            lblink=False, rblink=False, gas=False, brake=False, lg_curv=0.0, ts_cut=0.0, out_tq=0.0, s120_tq=0.0,
            lp_roll=0.0, lp_off=0.0, lp_sf=1.0)
  return st


def park_from_fm_car_state(x) -> dict | None:
  """CarState.park_sensors as card had it (the raw readings, fresh only) from fmCarState, for the Curb Guard replay."""
  if not x.parkFresh:
    return None
  from openpilot.selfdrive.car.fm_car_state import PARK_ALL
  raw = list(x.parkSensorsRaw) if len(x.parkSensorsRaw) == len(PARK_ALL) else list(x.parkSensors)
  return dict(zip(PARK_ALL, (float(v) for v in raw), strict=False)) or None


def load(segs: list[Segment], target_n: int, t_from: float, t_to: float, warm: float = 8.0) -> Loaded:
  """Rows at every card step (sendcan, 100 Hz) from t_from - warm to t_to, times in seconds from the target segment's
  first carState (the FM tools' convention)."""
  from openpilot.tools.lib.logreader import LogReader

  target = next(s for s in segs if s.n == target_n)
  use = [target]
  prev = next((s for s in segs if s.n == target_n - 1), None)
  nxt = next((s for s in segs if s.n == target_n + 1), None)
  if prev is not None and t_from - warm < 0:
    use.insert(0, prev)
  if nxt is not None and t_to > 55.0:
    use.append(nxt)

  st = _blank_state()
  raw_rows: list[tuple[int, dict]] = []
  park_rows: list[dict | None] = []
  park: dict | None = None
  ctl: list[tuple[int, dict]] = []
  echo = EchoMatcher()
  tx_blocked: list[tuple[int, int]] = []
  info: dict = {"segments": [s.name for s in use]}
  msgs = {}  # the latest capnp messages the replays need
  calib = None  # PoseCalibrator for deviceMotion's yaw rate, fed by extrinsicsCalibration (as controlsd does)
  t0_target = None
  # merged by time across the files: the last messages before a segment boundary can be in the next file
  def stream(k, seg):
    return ((m.logMonoTime, k, m) for m in LogReader(seg.path, sort_by_time=True))
  file_start: dict[int, int] = {}  # each file's first CAN traffic (initData is logged ~a minute before the rest)
  for mono, k, m in heapq.merge(*(stream(k, seg) for k, seg in enumerate(use)), key=lambda x: (x[0], x[1])):
    w = m.which()
    if w in ("can", "sendcan"):
      file_start.setdefault(k, mono)
    if w == "carState" and use[k] is target and t0_target is None:
      t0_target = mono
    if w == "initData":
      if "params" not in info:
        init = m.initData
        params = {e.key: bytes(e.value) for e in init.params.entries}
        info["params"] = params
        info["branch"], info["commit"] = init.gitBranch, init.gitCommit[:8]
        try:
          info["model"] = json.loads(params.get("ModelManager_ActiveBundle", b"") or b"{}").get("displayName", "")
        except (ValueError, AttributeError):
          info["model"] = ""
      continue
    if w == "carParams" and "wheelbase" not in info:
      info["wheelbase"] = m.carParams.wheelbase
      info["CP"] = m.carParams  # the car's own vehicle model: the AP car code turns the curvature into an angle with it
      info["cp_flags"] = int(m.carParams.flags)
    elif w == "carParamsSP" and "cpsp_flags" not in info:
      info["cpsp_flags"], info["cpsp_safety"] = int(m.carParamsSP.flags), int(m.carParamsSP.safetyParam)
    if w == "can":
      for c in m.can:
        a, src = c.address, c.src
        if a == EPAS_ADAS and src in (PRIMARY_RACK_SRC, FRONT_RACK_SRC):
          x = decode(a, c.dat)
          if src == PRIMARY_RACK_SRC:
            st["eac"], st["err"] = int(x["EPAS_EacStatus"]), int(x["EPAS_EacErrorCode"])
            st["wheel"], st["wheel_rate"] = x["EPAS_InternalSas"], x["EPAS_SteeringAngleSpeed"]
          else:
            st["eac_fo"], st["err_fo"] = int(x["EPAS_EacStatus"]), int(x["EPAS_EacErrorCode"])
        elif src >= TX_ECHO and a in (ACM_STEER, ACM_STATUS, ACM_LKA):
          echo.echo(mono / 1e9, src, a, c.dat)
        elif a == SCCM_TOUCH and src == 0:
          x = decode(a, c.dat)
          st["touch"] = x["SCCM_WheelTouch_CapacitiveValue"] > x["SCCM_WheelTouch_Calibration"] * 0.9
        elif a == EPAS_SYSTEM and src == 0:
          st["hands_level"] = int(decode(a, c.dat)["EPAS_HandsOnLevel"])
    elif w == "sendcan":
      for c in m.sendcan:
        a, bus = c.address, c.src
        if a not in (ACM_STEER, ACM_STATUS, ACM_LKA):
          continue
        # the first file's opening sends can have their echoes in the segment before it, which isn't loaded
        if k > 0 or mono - file_start[0] > EchoMatcher.MATCH_S * 1e9:
          echo.send(mono / 1e9, bus, a, c.dat)
        x = decode(a, c.dat)
        if a == ACM_STEER:
          if bus == 0:
            st["s110_en"], st["s110_ang"] = int(x["ACM_EacEnabled"]), x["ACM_SteeringAngleRequest"]
          elif bus == 4:
            st["s110_en4"], st["s110_ang4"] = int(x["ACM_EacEnabled"]), x["ACM_SteeringAngleRequest"]
        elif a == ACM_STATUS:
          st["s100" if bus == 0 else "s100_4"] = int(x["ACM_FeatureStatus"])
        elif a == ACM_LKA and bus == 0:
          st["toi"], st["s120_tq"] = int(x["ACM_lkaActToi"]), x["ACM_lkaStrToqReq"]
      echo.flush(mono / 1e9)
      # one row per card step: card publishes carOutput (the last step's result), carState, fmCarState, then this
      # step's sendcan (from this carState and the latest carControl); the next carOutput fills in this step's exact
      # output angle
      st["mode"] = 2 if st["s110_en"] else int(st["s100"]) if st["s100"] in (0, 1) else 0
      row = dict(st)
      row["out_angle"], row["out_tq"] = math.nan, math.nan
      raw_rows.append((mono, row))
      park_rows.append(park)
    elif w == "carState":
      cs = m.carState
      msgs["carState"] = cs
      st.update(v=cs.vEgo, vraw=cs.vEgoRaw, a=cs.aEgo, tq=cs.steeringTorque, pressed=cs.steeringPressed,
                lblink=cs.leftBlinker, rblink=cs.rightBlinker, gas=cs.gasPressed, brake=cs.brakePressed,
                cs_wheel=cs.steeringAngleDeg, cs_rate=cs.steeringRateDeg)
    elif w == "fmCarState":
      park = park_from_fm_car_state(m.fmCarState)
    elif w == "carControl":
      cc = m.carControl
      st.update(lat=cc.latActive, cc_curv=cc.actuators.curvature, cc_angle=cc.actuators.steeringAngleDeg,
                cc_angle_log=cc.actuators.steeringAngleDeg, cc_torque=cc.actuators.torque)
    elif w == "carControlSP":
      x = m.carControlSP
      layout, lg, lc = lane_guard_from_cc_sp(x)
      info.setdefault("layout", layout)
      st.update(lg_curv=lg, lc_corr=lc, ts_cut=x.fmTurnStartCut)
      # controlsd sends carControlSP after this step's controlsState: its Lane Guard and Lane Centering belong there
      if ctl and not ctl[-1][1].get("sp_seen"):
        ctl[-1][1].update(lg_curv=lg, lc_corr=lc, ts_cut=x.fmTurnStartCut, sp_seen=True)
    elif w == "controlsState":
      x = m.controlsState
      st.update(cs_curv=x.curvature, cs_dcurv=x.desiredCurvature)
      cs = msgs.get("carState")
      ctl.append((mono, {"lat": st["lat"], "model_req": st["model_req"], "cc_curv": st["cc_curv"],
                         "dcurv": x.desiredCurvature, "curv": x.curvature, "lg_curv": st["lg_curv"],
                         "lc_corr": st["lc_corr"], "ts_cut": st["ts_cut"], "turn": st["turn"], "lc": st["lc"],
                         "v": cs.vEgo if cs is not None else math.nan,
                         "wheel": cs.steeringAngleDeg if cs is not None else math.nan,
                         "blinker": bool(cs.leftBlinker or cs.rightBlinker) if cs is not None else False,
                         "pressed": bool(cs.steeringPressed) if cs is not None else False,
                         "roll": msgs["vehicleParameters"].roll if "vehicleParameters" in msgs else 0.0,
                         "qstraight": msgs["modelDataV2SP"].fmQueueStraight if "modelDataV2SP" in msgs else 0,
                         "mdsp": msgs.get("modelDataV2SP"), "model_ok": msgs.get("modelV2_ok", True),
                         "modelV2": msgs.get("modelV2"), "lead": msgs["radarState"].leadOne if "radarState" in msgs else None}))
    elif w == "carOutput":
      x = m.carOutput.actuatorsOutput
      if raw_rows and math.isnan(raw_rows[-1][1]["out_angle"]):
        raw_rows[-1][1].update(out_angle=x.steeringAngleDeg, out_tq=x.torqueOutputCan)
    elif w == "modelV2":
      msgs["modelV2"], msgs["modelV2_ok"] = m.modelV2, bool(m.valid)
      st["model_req"] = m.modelV2.action.desiredCurvature
      st["lc"] = str(m.modelV2.meta.laneChangeState) != "off"
    elif w == "modelDataV2SP":
      x = m.modelDataV2SP
      msgs["modelDataV2SP"] = x
      ltd = str(x.laneTurnDirection)
      st.update(turn=1 if ltd == "turnRight" else -1 if ltd == "turnLeft" else 0, qhold=x.fmQueueHold,
                model_raw=x.modelCurvature, blendful=x.blendfulCurvature, bf_trust=x.blendfulTrust,
                bf_around=x.blendfulGoingAround)
    elif w == "radarState":
      msgs["radarState"] = m.radarState
    elif w == "vehicleParameters":
      lp = m.vehicleParameters
      msgs["vehicleParameters"] = lp
      st.update(lp_roll=lp.roll, lp_off=lp.angleOffsetDeg, lp_sf=lp.stiffnessFactor, lp_sr=lp.steerRatio)
    elif w == "extrinsicsCalibration":
      if calib is None:
        from openpilot.selfdrive.locationd.helpers import PoseCalibrator
        calib = PoseCalibrator()
      calib.feed_extrinsics_calibration(m.extrinsicsCalibration)
    elif w == "deviceMotion":
      av = m.deviceMotion.angularVelocityDevice
      if calib is not None and calib.calib_valid and av.valid:
        from openpilot.selfdrive.locationd.helpers import Pose
        st["yaw"] = float(calib.build_calibrated_pose(Pose.from_device_motion(m.deviceMotion)).angular_velocity.z)
        # rad/s, positive right (calibrated frame, z down)
    elif w == "selfdriveState":
      st["alert"] = m.selfdriveState.alertText1
    elif w == "pandaStates":
      tx_blocked.append((mono, sum(p.safetyTxBlocked for p in m.pandaStates)))
  if t0_target is None:
    raise SystemExit(f"{target.name}: no carState")

  def tt(mono):
    return (mono - t0_target) / 1e9

  info["build"], info["build_why"] = detect_build(info.get("branch", ""), info.get("params", {}), info.get("layout"))
  idx = [j for j, (mono, _) in enumerate(raw_rows) if t_from - warm <= tt(mono) <= t_to + 0.5]
  keep = [(tt(raw_rows[j][0]), raw_rows[j][1]) for j in idx]
  rows = {}
  for k in ROW_FIELDS + ("cs_wheel", "cs_rate", "cs_dcurv"):
    vals = [r.get(k, math.nan) if k != "t" else t for t, r in keep]
    rows[k] = np.array(vals, dtype=object if k == "alert" else float)
  if info["build"] == BUILD_AP:
    # the AP car code doesn't use carControl's angle (0 there): it turns actuators.curvature into the wanted angle
    rows["cc_angle"] = ap_wanted_angles(rows, info.get("CP"))
  info["has_yaw"] = bool(np.any(np.isfinite(rows["yaw"])))
  v = np.maximum(rows["v"], 0.0)
  rows["truck_curv"] = np.where(v > 2.0, rows["yaw"] / np.maximum(v, 1e-3), np.nan)
  ctl_rows = []
  for mono, c in ctl:
    t = tt(mono)
    if t_from - warm <= t <= t_to + 0.5:
      c["t"] = t
      ctl_rows.append(c)
  # the echo matcher works in absolute seconds; move its misses to the report's clock
  for lst in (echo.missing, echo.extra):
    for i, (ts, bus, a) in enumerate(lst):
      lst[i] = (ts - t0_target / 1e9, bus, a)
  info["t_end"] = float(rows["t"][-1]) if len(rows["t"]) else math.nan
  info["t_first"], info["t_last"] = (tt(raw_rows[0][0]), tt(raw_rows[-1][0])) if raw_rows else (math.nan, math.nan)
  return Loaded(rows=rows, ctl=ctl_rows, info=info, echo=echo, tx_blocked=[(tt(m_), b) for m_, b in tx_blocked],
                park=[park_rows[j] for j in idx])


def ap_wanted_angles(rows: dict[str, np.ndarray], CP) -> np.ndarray:
  """The angle AP's ext_controller.update works out from carControl.actuators.curvature each card step:
  degrees(VM.get_steer_from_curvature(-curvature, vEgo, roll)) + angle offset, its VM the car's own CarParams updated
  with vehicleParameters' stiffness and steer ratio (card's update_live_params). Without carParams in the loaded logs,
  the platform's 3.08 m CarParams stands in."""
  from opendbc.car.vehicle_model import VehicleModel
  if CP is None:
    from opendbc.car.rivian.ext_controller import get_safety_CP
    CP = get_safety_CP()
  vm = VehicleModel(CP)
  out = np.full(len(rows["t"]), np.nan)
  for i in range(len(out)):
    k, v = rows["cc_curv"][i], rows["v"][i]
    if not (math.isfinite(k) and math.isfinite(v)):
      continue
    sf, sr = rows["lp_sf"][i], rows["lp_sr"][i]
    if math.isfinite(sf) and math.isfinite(sr):
      vm.update_params(max(float(sf), 0.1), max(float(sr), 0.1))
    roll = float(rows["lp_roll"][i]) if math.isfinite(rows["lp_roll"][i]) else 0.0
    off = float(rows["lp_off"][i]) if math.isfinite(rows["lp_off"][i]) else 0.0
    out[i] = math.degrees(vm.get_steer_from_curvature(-float(k), float(v), roll)) + off
  return out


# --- replays --------------------------------------------------------------------------------------------------------

class InitParams:
  """Params from initData (the drive's start; a mid-drive change shows up as a replay mismatch), with the same calls
  the replayed modules make on Params. A key missing from initData falls back to this checkout's default."""
  def __init__(self, params: dict[str, bytes]):
    self.p = params

  def _raw(self, k: str, return_default: bool) -> bytes | None:
    v = self.p.get(k)
    if v is None and return_default:
      d = param_defaults().get(k, (None, None))[1]
      return d.encode() if d is not None else None
    return v

  def get_bool(self, k: str) -> bool:
    v = self._raw(k, True)
    return v is not None and v.strip() in (b"1", b"true", b"True")

  def get(self, k: str, return_default: bool = False):
    v = self._raw(k, return_default)
    if v is None:
      return None
    t = param_defaults().get(k, ("", None))[0]
    try:
      if t == "BOOL":
        return v.strip() in (b"1", b"true", b"True")
      if t == "INT":
        return int(float(v))
      return float(v)
    except ValueError:
      return v.decode(errors="replace")


CARD_LIMITS = (("Curb Guard", "max"), ("VM max angle (lateral accel)", "max"), ("VM rate (lateral jerk)", "rate"),
               ("EPAS angle envelope", "max"), ("EPAS rate budget", "rate"), ("panda step limit", "rate"))


@dataclass
class CardStage:
  verified: bool
  binding: list[str]          # the limit that set the sent angle this frame (the last one that moved it), or none
  stages: tuple[float, ...]   # desired, after each of CARD_LIMITS in order
  target: str = ""            # with a rate/step limit binding: the angle limit it was moving toward, if one cut


def card_angle_stages(desired: float, prev: float, history: list[float], v_raw: float, a_ego: float, measured: float,
                      sent: float, build: str = BUILD_AP, curb: float | None = None) -> CardStage:
  """ext_controller.ExternalController._update_angle for one angle-mode frame, from the logged inputs; which of its
  limits moved the angle. curb: Curb Guard's output for this frame (replay_card runs it; None = off). The limit chain
  is the same on both lines (the lateral-accel clip before the rate limit); the safety vehicle model isn't."""
  from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
  from opendbc.car.rivian import ext_controller as ec
  from opendbc.car.rivian.values import CarControllerParams as CCP
  vm = _vm_safety(build)
  a0 = desired if curb is None else float(curb)
  # apply_steer_angle_limits_vm split in its two parts: the lateral-accel max angle, then the lateral-jerk rate
  v_look = max(v_raw + max(a_ego, 0.0), 1.0)
  max_angle = get_max_angle_vm(v_look, vm, CCP)
  a1 = float(np.clip(a0, -max_angle, max_angle))
  d = min(get_max_angle_delta_vm(v_look, vm, CCP), CCP.ANGLE_LIMITS.MAX_ANGLE_RATE)
  a1r = float(np.clip(np.clip(a1, prev - d, prev + d), -CCP.ANGLE_LIMITS.STEER_ANGLE_MAX, CCP.ANGLE_LIMITS.STEER_ANGLE_MAX))
  fw = float(np.interp(v_raw, ec.EPAS_FW_MAX_ANGLE_BP, ec.EPAS_FW_MAX_ANGLE_V)) * ec.EPAS_FW_ANGLE_MARGIN
  a2 = float(np.clip(a1r, -fw, fw))
  thr = float(np.interp(v_raw, ec.EPAS_FW_RATE_BP, ec.EPAS_FW_RATE_V)) * 100.0
  oldest = history[0] if history else prev
  budget = thr * ec._RateBudget.WINDOW_TIME_S * ec.EPAS_FW_RATE_MARGIN
  a3 = float(np.clip(a2, oldest - budget, oldest + budget))
  step = get_max_angle_delta_vm(max(v_raw, 1.0), vm, CCP) * ec.PANDA_STEP_MARGIN
  a4 = float(np.clip(a3, prev - step, prev + step))
  chain = (desired, a0, a1, a1r, a2, a3, a4)
  # the limit that set the sent angle is the last one that moved it: an earlier rate step that a later angle limit
  # overrode (or the reverse) didn't hold anything
  moved = [j for j in range(len(CARD_LIMITS)) if abs(chain[j + 1] - chain[j]) > 0.05]
  binding = [CARD_LIMITS[moved[-1]][0]] if moved else []
  target = ""
  if moved and CARD_LIMITS[moved[-1]][1] == "rate":
    cuts = [j for j in moved if CARD_LIMITS[j][1] == "max"]
    target = CARD_LIMITS[cuts[-1]][0] if cuts else ""
  return CardStage(verified=abs(a4 - sent) < 0.12, binding=binding, stages=chain, target=target)


_VM: dict[str, object] = {}


def _vm_safety(build: str = BUILD_AP):
  """The vehicle model every angle limit runs on. AP line: get_safety_CP() as it is here (the platform's 3.08 m, the
  panda's). EVP line: EVPilot's platform was the R1T's 3.45 m (its values.py CarSpecs), so the same CarParams rescaled
  to 3.45 m the way the AP line's interface does it for an R1T (reproduces the EVP line's limits: 3.93 deg panda step
  at 5 m/s, 467 deg VM max angle at 4.83 m/s)."""
  if build not in _VM:
    from opendbc.car.rivian.ext_controller import get_safety_CP
    from opendbc.car.vehicle_model import VehicleModel
    cp = get_safety_CP()
    if build == BUILD_EVP:
      from opendbc.car.interfaces import scale_rot_inertia_per_mass, scale_tire_stiffness_per_mass
      from opendbc.car.rivian.values import CAR, R1T_WHEELBASE
      cp.wheelbase = R1T_WHEELBASE
      cp.centerToFront = cp.wheelbase * CAR.RIVIAN_R1.config.specs.centerToFrontRatio
      cp.rotationalInertiaPerMass = scale_rot_inertia_per_mass(cp.wheelbase)
      cp.tireStiffnessFrontPerMass, cp.tireStiffnessRearPerMass = scale_tire_stiffness_per_mass(
        cp.wheelbase, cp.centerToFront, cp.tireStiffnessFactor)
    _VM[build] = VehicleModel(cp)
  return _VM[build]


def curb_guard_for(params: dict[str, bytes], build: str, cp_flags: int | None):
  """A CurbGuard set up as the drive's car code had it (carcontroller, polled once a second; initData here), or None
  when it was off. Dual-intercept harness only on the AP line (RivianFlags.DUAL_INTERCEPT), any angle harness on the
  EVP line (its ANGLE_HARNESS flag)."""
  from opendbc.car.rivian.fm_curb_guard import CurbGuard
  from opendbc.car.rivian.values import RivianFlags
  p = InitParams(params)
  if not p.get_bool("FM_AngleCurbGuard"):
    return None
  need = RivianFlags.DUAL_INTERCEPT if build == BUILD_AP else RivianFlags.ANGLE_HARNESS
  if cp_flags is not None and not (cp_flags & need):
    return None
  cg = CurbGuard()
  cg.enabled = True
  cg.rear = p.get_bool("FM_AngleCurbGuardRear")
  cg.set_distances(p.get("FM_CurbGuardSlowDist", return_default=True), p.get("FM_CurbGuardHoldDist", return_default=True))
  return cg


class _CurbOut:
  def __init__(self, v_raw: float, left: bool, right: bool):
    self.vEgoRaw, self.leftBlinker, self.rightBlinker = v_raw, left, right


class _CurbCS:
  def __init__(self, v_raw: float, left: bool, right: bool, park: dict | None):
    self.out, self.park_sensors = _CurbOut(v_raw, left, right), park


def replay_card(rows: dict[str, np.ndarray], build: str = BUILD_AP, park: list | None = None,
                curb_guard=None) -> list[CardStage | None]:
  """card_angle_stages on every angle-mode row (the previous rows' sent angles as the rate-budget history). The card
  step may have read the carControl of the frame before: tried too, the one that reproduces the sent angle wins.
  curb_guard (curb_guard_for): Curb Guard replayed every row from fmCarState's ultrasonics, before the limits."""
  import copy
  out: list[CardStage | None] = []
  if build not in (BUILD_AP, BUILD_EVP):
    return [None] * len(rows["t"])
  sent = rows["out_angle"]
  hist: deque = deque(maxlen=16)
  cg = curb_guard
  for i in range(len(sent)):
    angle_on = i > 0 and rows["mode"][i] == 2 and bool(rows["lat"][i]) and math.isfinite(rows["cc_angle"][i])
    prev = float(sent[i - 1]) if i > 0 and math.isfinite(sent[i - 1]) else float(np.nan_to_num(rows["cs_wheel"][i]))
    cs = _CurbCS(float(np.nan_to_num(rows["vraw"][i])), bool(rows["lblink"][i]), bool(rows["rblink"][i]),
                 park[i] if park is not None and i < len(park) else None) if cg is not None else None
    if angle_on:
      h = list(hist)
      args = (prev, h, float(rows["vraw"][i]), float(rows["a"][i]), float(rows["cs_wheel"][i]), float(sent[i]), build)
      tries = [float(rows["cc_angle"][i])]
      if i > 1 and math.isfinite(rows["cc_angle"][i - 1]):
        tries.append(float(rows["cc_angle"][i - 1]))
      r, cg_next = None, cg
      for want in tries:
        g = copy.deepcopy(cg) if cg is not None else None
        curb = g.update(cs, True, want, prev) if g is not None else None
        r2 = card_angle_stages(want, *args, curb=curb)
        if r is None or (r2.verified and not r.verified):
          r, cg_next = r2, g
        if r.verified:
          break
      cg = cg_next
      out.append(r)
    else:
      if cg is not None:
        want = float(rows["cc_angle"][i]) if math.isfinite(rows["cc_angle"][i]) else prev
        cg.update(cs, False, want, prev)
      out.append(None)
    if math.isfinite(sent[i]):
      hist.append(round(float(sent[i]) * 10) / 10)
  return out


@dataclass
class TorqueLimit:
  """The car code's torque curve this drive (ExternalController.set_torque_limit)."""
  lookup: tuple = ((9, 17), (350, 250))   # a request of 1.0 means this much (EVPilot's curve by default)
  high_lookup: tuple | None = None        # FM Max Torque above 385: the higher low-speed cap (AP line)
  ap: bool = False                        # AP line: 95 % cap past 90 deg (unless Max Torque), real-time limiter
  name: str = "EVPilot"


def torque_limit_for(build: str, info: dict) -> TorqueLimit:
  """AP line: from carParamsSP's flags as the drive set them (FM_TorqueLimitMode, fixed at onroad start); without a
  carParamsSP in the loaded logs, AP's curve or EVPilot's from the param (Max Torque then can't be confirmed). EVP
  line: EVPilot's curve."""
  from opendbc.car.rivian.values import CarControllerParams as CCP
  if build != BUILD_AP:
    return TorqueLimit(lookup=tuple(CCP.STEER_MAX_LOOKUP_EVP), name="EVPilot")
  from opendbc.sunnypilot.car.rivian.values import RivianFlagsSP, high_torque_cap
  flags = info.get("cpsp_flags")
  if flags is None:
    mode = InitParams(info.get("params", {})).get("FM_TorqueLimitMode", return_default=True)
    if mode == 1:
      return TorqueLimit(lookup=tuple(CCP.STEER_MAX_LOOKUP_EVP), ap=True, name="EVPilot (from the param)")
    return TorqueLimit(lookup=tuple(CCP.STEER_MAX_LOOKUP), ap=True, name="AdventurePilot (from the param" +
                       (", Max Torque unconfirmed)" if mode == 2 else ")"))
  if flags & RivianFlagsSP.EVP_TORQUE_LIMIT:
    return TorqueLimit(lookup=tuple(CCP.STEER_MAX_LOOKUP_EVP), ap=True, name="EVPilot")
  cap = high_torque_cap(info.get("cpsp_safety", 0)) if flags & RivianFlagsSP.HIGH_TORQUE_PANDA else 0
  if cap > CCP.STEER_MAX:
    return TorqueLimit(lookup=tuple(CCP.STEER_MAX_LOOKUP), high_lookup=tuple(CCP.steer_max_lookup_high(cap)), ap=True,
                       name=f"FM Max Torque {cap}")
  return TorqueLimit(lookup=tuple(CCP.STEER_MAX_LOOKUP), ap=True, name="AdventurePilot")


@dataclass
class TorqueStage:
  verified: bool
  request: int                # actuators.torque * steer max, in 0x120 units (positive left, as commanded)
  binding: list[str]          # the torque limit that set the commanded torque this frame (the last one that moved it)
  sent: float


def torque_stages(req: float, last: float, driver_tq: float, v_raw: float, sent: float, tl: TorqueLimit | None = None,
                  angle: float = 0.0, assisting: bool = False, rt_hist: list[int] | None = None) -> TorqueStage:
  """ext_controller._update_torque for one torque frame: apply_driver_steer_torque_limits split in its driver
  allowance (it won't command against your torque beyond the allowance) and its rate limit (+3 / -5 per frame;
  +5 below 25 mph with FM Max Torque); before them Let Me Tighten Slow Turns (assisting: the request goes to 0), after
  them on the AP line the 95 % cap past 90 deg and the panda real-time limiter (rt_hist: the window of torques it
  checks against, None = no limit)."""
  from opendbc.car.rivian.values import CarControllerParams as CCP
  from opendbc.car.rivian.torque_rt import TORQUE_RT_MAX_DELTA
  tl = tl or TorqueLimit()
  steer_max = round(float(np.interp(v_raw, tl.lookup[0], tl.lookup[1])))
  cap = max(steer_max, round(float(np.interp(v_raw, *tl.high_lookup)))) if tl.high_lookup else steer_max
  up = CCP.STEER_DELTA_UP_FAST if tl.high_lookup and v_raw < CCP.FAST_RAMP_MAX_SPEED else CCP.STEER_DELTA_UP
  new = int(round(float(req) * steer_max))
  t0 = 0 if assisting and new * angle < 0 else new
  hi = cap + (CCP.STEER_DRIVER_ALLOWANCE + driver_tq * CCP.STEER_DRIVER_FACTOR) * CCP.STEER_DRIVER_MULTIPLIER
  lo = -cap + (-CCP.STEER_DRIVER_ALLOWANCE + driver_tq * CCP.STEER_DRIVER_FACTOR) * CCP.STEER_DRIVER_MULTIPLIER
  t1 = float(np.clip(t0, min(max(-cap, lo), 0), max(min(cap, hi), 0)))
  if last > 0:
    t2 = float(np.clip(t1, max(last - CCP.STEER_DELTA_DOWN, -up), last + up))
  else:
    t2 = float(np.clip(t1, last - up, min(last + CCP.STEER_DELTA_DOWN, up)))
  t2 = round(t2)
  t3 = t2
  if tl.ap and abs(angle) > 90 and not tl.high_lookup:
    c = int(round(cap * 0.95))
    t3 = max(-c, min(c, t2))
  t4 = t3
  if tl.ap and rt_hist:
    t4 = max(min(max(rt_hist), 0) - TORQUE_RT_MAX_DELTA, min(max(min(rt_hist), 0) + TORQUE_RT_MAX_DELTA, t3))
  # as for the angle: the limit that set the commanded torque is the last one that moved it
  steps = (("Let Me Tighten Slow Turns (yield to your push)", new, t0), ("driver-torque allowance", t0, t1),
           ("torque rate limit", t1, t2), ("95% cap past 90 deg", t2, t3), ("panda real-time limit", t3, t4))
  moved = [n for n, a, b in steps if abs(b - a) > 0.5]
  return TorqueStage(verified=abs(round(t4) - sent) < 1.5, request=new, binding=moved[-1:], sent=sent)


def replay_torque(rows: dict[str, np.ndarray], build: str = BUILD_AP, tl: TorqueLimit | None = None,
                  assist_yield: bool = False) -> list[TorqueStage | None]:
  """torque_stages on every frame with the torque request on (ACM_lkaActToi). EVP line: torque mode only, the last
  sent torque as the rate limit's start (0 after a blip, as EVPilot's code does). AP line: every frame with the request
  on (also the make-before-break overlap on angle), the rate limit's start frozen through a blip, and the real-time
  limiter's window rebuilt from the torques sent."""
  from opendbc.car.rivian.torque_rt import HIST_FRAMES, REF_AGE_FRAMES
  out: list[TorqueStage | None] = []
  if build not in (BUILD_AP, BUILD_EVP):
    return [None] * len(rows["t"])
  tl = tl or torque_limit_for(build, {})
  toi = rows["toi"] > 0
  sent = np.nan_to_num(rows["s120_tq"]) * toi
  ap = build == BUILD_AP
  last, hist, since_blip = 0.0, [], 10 ** 6
  for i in range(len(sent)):
    torque_on = rows["mode"][i] == 1 or toi[i]
    if ap:
      on = i > 0 and toi[i] and math.isfinite(rows["cc_torque"][i])
    else:
      on = i > 0 and rows["mode"][i] == 1 and toi[i] and math.isfinite(rows["cc_torque"][i])
      last = float(sent[i - 1]) if i > 0 else 0.0
    if on:
      angle, tq = float(np.nan_to_num(rows["cs_wheel"][i])), float(np.nan_to_num(rows["tq"][i]))
      assisting = False
      if assist_yield:
        d = 1.0 if angle >= 0 else -1.0
        want = float(rows["cc_angle"][i]) if math.isfinite(rows["cc_angle"][i]) else 0.0
        assisting = bool(rows["pressed"][i]) and float(rows["vraw"][i]) < 9.0 and abs(angle) > 30.0 and tq * d > 0 \
          and angle * d > want * d
      n = HIST_FRAMES if since_blip >= REF_AGE_FRAMES else since_blip + REF_AGE_FRAMES
      out.append(torque_stages(float(rows["cc_torque"][i]), last, tq, float(rows["vraw"][i]), float(sent[i]), tl, angle,
                               assisting, hist[-n:] if ap else None))
    else:
      out.append(None)
    if ap:  # the AP car code's own memory, from what it sent
      if toi[i]:
        last = float(sent[i])
        hist.append(int(round(sent[i])))
        del hist[:-(HIST_FRAMES + 2 * REF_AGE_FRAMES)]
        since_blip += 1
      elif torque_on:
        since_blip = 0                     # a blip: torque memory frozen
      else:
        last, hist, since_blip = 0.0, [], 10 ** 6  # torque channel off: the panda's memory is zero too
  return out


@dataclass
class CtlStage:
  t: float
  verified: bool
  model: float
  follow_plan: float = 0.0
  lane_centering: float = 0.0
  lane_guard: float = 0.0
  offtrack: float = 0.0
  queue_straight: float = 0.0
  turn_start: float = 0.0
  clip: float = 0.0
  result: float = 0.0
  lc_logged_ok: bool | None = None  # AP line: the replayed Lane Centering correction matched the logged one


def replay_controls(ctl: list[dict], params: dict[str, bytes], wheelbase: float, build: str = BUILD_AP) -> list[CtlStage]:
  """controlsd's steps from the model's request to carControl.actuators.curvature, frame by frame, with the drive's
  settings: what each step added (1/m, positive right). Checked against the logged desiredCurvature. The chain is the
  drive's build's (the module docstring); nothing for an unrecognised build."""
  if build not in (BUILD_AP, BUILD_EVP):
    return []
  from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_follow_plan import (FmFollowPlan, TURN_FOLLOW_EVP, TURN_FOLLOW_FM,
                                                                          TURN_FOLLOW_TRACKER, read_turn_follow_mode)
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_queue_straight import FmQueueStraight
  from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_gain import LaneTurnGain, TurnDirection, plan_curvature
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn_start import FmTurnStart
  from openpilot.sunnypilot.selfdrive.controls.lib.rivian_offtrack import offtrack_curvature
  p = InitParams(params)
  fp, qs, ts = FmFollowPlan(p), FmQueueStraight(p), FmTurnStart(p)
  follow_mode, ltg = read_turn_follow_mode(p), LaneTurnGain()  # Turn Follow: FM Pilot's / Tracker or EVPilot's follower
  on = p.get_bool("RivianOfftrackCompensationEnabled")
  gain = float(p.get("RivianOfftrackCompensationGain", return_default=True) or 0.0) if on else 0.0
  lc = None
  if build == BUILD_AP:
    from openpilot.sunnypilot.modeld_v2.fm_lane_borrow import borrowed_model_v2
    from openpilot.sunnypilot.selfdrive.controls.lib.lane_centering import LaneCenteringController
    lc = LaneCenteringController(p)
    lc.get_params()
    gain = float(np.clip(gain, 0.0, 1.0))  # RivianOfftrack.get_params
    left_gain = gain                       # no left/right split on the AP line
  else:
    left_gain = float(p.get("FM_OfftrackLeftGain") or 0.0) if on and p.get_bool("FM_OfftrackSplit") else gain
  prev_d = None
  out = []
  for c in ctl:
    mv = c["modelV2"]
    if mv is None or not math.isfinite(c["v"]):
      prev_d = c["dcurv"]
      continue
    lat, lc_on, v = bool(c["lat"]), bool(c["lc"]), float(c["v"])
    req = float(mv.action.desiredCurvature)
    m = fp.update(req, int(c["turn"]), v, lat, lc_on, mv, c["lead"], float(c["wheel"]),
                  allowed=follow_mode in (TURN_FOLLOW_FM, TURN_FOLLOW_TRACKER) and ltg.blend <= 0.0)
    n = m if lat else float(c["curv"])
    lc_change, lc_ok = 0.0, None
    if lc is not None:
      mdsp = c.get("mdsp")
      lc_model = borrowed_model_v2(mv, mdsp, mdsp is not None) if lc.enabled else mv
      n_lc = lc.update(n, lc_model, v, bool(c.get("blinker", False)), lat, bool(c.get("model_ok", True)),
                       bool(c.get("pressed", False)))
      lc_change, n = n_lc - n, n_lc
      logged = c.get("lc_corr", math.nan)
      if math.isfinite(logged):
        lc_ok = abs(lc.correction - logged) < 2e-5 + 0.05 * abs(logged)
    if lat:
      n += float(c["lg_curv"])
    n_evp = n
    if lat:
      turn = int(c["turn"])
      ltd = TurnDirection.turnRight if turn > 0 else (TurnDirection.turnLeft if turn < 0 else TurnDirection.none)
      plan_k = plan_curvature(list(mv.orientationRate.t), list(mv.orientationRate.z), list(mv.velocity.x))
      n = ltg.update(n, v, ltd, follow_mode == TURN_FOLLOW_EVP and fp.amount <= 0.0, plan_k)
    else:
      ltg.reset()
    evp_change = n - n_evp
    n0 = n
    if lat:
      n = offtrack_curvature(n, wheelbase, left_gain if n < 0. else gain)
    n1 = n
    n = qs.update(n, int(c["qstraight"]), lat, float(c["curv"]))
    n2 = n
    n = ts.update(n, int(c["turn"]), v, lat, lc_on, float(c["wheel"]))
    n3 = n
    d = n if prev_d is None else float(clip_curvature(v, prev_d, n, float(c["roll"]))[0])
    ok = abs(d - c["dcurv"]) < 2e-4 + 0.02 * abs(c["dcurv"])
    if ok and prev_d is not None:
      ok = not _clip_hides_a_miss(v, prev_d, n, float(c["dcurv"]), float(c["roll"]))
    out.append(CtlStage(t=c["t"], verified=ok, model=req,
                        follow_plan=(m - req + evp_change) if lat else 0.0, lane_centering=lc_change if lat else 0.0,
                        lane_guard=float(c["lg_curv"]) if lat else 0.0, offtrack=n1 - n0, queue_straight=n2 - n1,
                        turn_start=n3 - n2, clip=d - n3, result=d, lc_logged_ok=lc_ok))
    prev_d = c["dcurv"]
  return out


def _clip_hides_a_miss(v: float, prev: float, replayed: float, logged: float, roll: float) -> bool:
  """clip_curvature starts from the logged previous curvature, so a replay that is off by less than one frame's jerk
  allowance can come out of it matching the log. It doesn't count when the replay needed the rate limit and the log
  didn't (its step was well inside the allowance, away from the lateral-accel and curvature clamps)."""
  from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
  from openpilot.common.realtime import DT_CTRL
  from openpilot.selfdrive.controls.lib.drive_helpers import (MAX_CURVATURE, MAX_LATERAL_ACCEL_NO_ROLL, MAX_LATERAL_JERK,
                                                              MIN_SPEED)
  v = max(v, MIN_SPEED)
  rate = MAX_LATERAL_JERK / v ** 2 * DT_CTRL
  if abs(replayed - prev) <= rate or abs(logged - prev) >= 0.9 * rate:
    return False
  bounds = ((MAX_LATERAL_ACCEL_NO_ROLL + roll * ACCELERATION_DUE_TO_GRAVITY) / v ** 2,
            (-MAX_LATERAL_ACCEL_NO_ROLL + roll * ACCELERATION_DUE_TO_GRAVITY) / v ** 2, MAX_CURVATURE, -MAX_CURVATURE)
  return not any(abs(logged - b) <= 0.01 * abs(b) for b in bounds)


def driver_torque(rows: dict[str, np.ndarray]) -> np.ndarray:
  """EVPilot's torsion observer (ext_controller's HANDBACK_EVP hand detection, the EVP line's only one): the torsion-bar
  torque less what the EPAS's own angle control puts on it. Used on both lines as the best estimate of your hands."""
  from opendbc.car.rivian.ext_controller import ExternalController, get_safety_CP
  erc = ExternalController(get_safety_CP())

  class _Out:
    steeringAngleDeg = 0.0
    steeringTorque = 0.0

  class _CS:
    out = _Out()
  cs = _CS()
  out = np.zeros(len(rows["t"]))
  for i in range(len(out)):
    a, tq = rows["cs_wheel"][i], rows["tq"][i]
    if not (math.isfinite(a) and math.isfinite(tq)):
      out[i] = math.nan
      continue
    cs.out.steeringAngleDeg, cs.out.steeringTorque = float(a), float(tq)
    out[i] = erc._update_driver_torque_evp(cs)
  return out


# --- analysis -------------------------------------------------------------------------------------------------------

DRIVER_TQ = 1.5          # Nm, driver torque that counts (the controller's presence threshold)
DRIVER_SUSTAIN = 0.1     # s
CMD_GAP_DEG = 3.0        # sent angle short of the wanted angle by this (and 15 %) = a limit acted
FOLLOW_GAP_DEG = 5.0     # the wheel away from the sent angle (0.15 s earlier) by this (and 15 %) = not following
FOLLOW_LAG_S = 0.15
AWAY_K = 0.005           # 1/m away from the turn
JUMP_LAT = 1.0           # m/s^2 change in the model's lateral accel request within 0.5 s
EAC_SETTLE_S = 0.3       # the rack takes this long to go active after angle is asked
REGRAB_S = 1.5           # a hand-back to angle followed by your hands within this was premature ...
HANDBACK_JUMP_DEG = 15.0  # ... if the angle it took over at was this far from the wheel
RELEVANT_S = 1.0         # a finding that ended longer than this before your input doesn't explain it
JUMP_K = 0.02            # 1/m change in the model's request within 0.5 s that counts on its own (tight turns)
EDGE_S = 0.25            # echo matching is unreliable this close to the ends of the loaded logs
TAKEOVER_S = 2.0         # s after your input in which the truck's curvature shows what you wanted
ASK_GAP_K = 0.01         # 1/m between that and the model's request that counts
PRESSED_HOLD_S = 0.3     # steeringPressed (raw torque over 1 Nm) counts as you only when held this long
MODELD_LEAD_S = 0.5      # a turn-desire / Queue Guard / Blendful change this soon before a model swing is reported


@dataclass
class Finding:
  kind: str        # model, controls, card, can, rack, follow, handover, driver, truck
  t: float
  text: str
  strong: bool = True
  push: int = 0    # which way it moved the wheel, positive left (0 = no direction): a driver correcting it steers -push
  t_end: float = math.nan  # when it ended (nan: a moment)
  replayed: bool = True    # controls: this checkout's replay reproduced the logged result
  after: str = ""          # model: the modeld input change just before it, if any

  def end(self) -> float:
    return self.t if math.isnan(self.t_end) else self.t_end


def _runs(mask: np.ndarray, t: np.ndarray, min_s: float) -> list[tuple[float, float]]:
  """(start, end) of stretches where mask holds at least min_s."""
  runs, start = [], None
  for i in range(len(mask)):
    if mask[i] and start is None:
      start = i
    if (not mask[i] or i == len(mask) - 1) and start is not None:
      end = i if mask[i] else i - 1
      if t[end] - t[start] >= min_s - 1e-6:
        runs.append((float(t[start]), float(t[end])))
      start = None
  return runs


def _runs_of_times(ts: list[float], gap: float) -> list[tuple[float, float]]:
  """Group sorted event times into (first, last) runs whose events are at most gap apart."""
  out: list[tuple[float, float]] = []
  for x in sorted(ts):
    if out and x - out[-1][1] <= gap:
      out[-1] = (out[-1][0], x)
    else:
      out.append((x, x))
  return out


def _at(arr: np.ndarray, t: np.ndarray, ti: float) -> float:
  if not len(t):
    return math.nan
  i = int(np.clip(np.searchsorted(t, ti), 0, len(t) - 1))
  return float(arr[i])


def _hold(mask: np.ndarray, t: np.ndarray, min_s: float) -> np.ndarray:
  """mask with only its stretches of at least min_s kept."""
  out = np.zeros(len(mask), dtype=bool)
  for a, b in _runs(mask, t, min_s):
    out |= (t >= a) & (t <= b)
  return out


def _modeld_changes(rows: dict[str, np.ndarray], a: float, b: float) -> list[tuple[float, str]]:
  """modeld's FM inputs that changed between a and b: the turn desire, Queue Guard's hold, Blendful's trust (across
  0.5) and its going-around flag."""
  t = rows["t"]
  idx = np.where((t >= a) & (t <= b))[0]
  out = []
  turn_txt = {0: "none", 1: "right", -1: "left"}
  for i in idx:
    if i == 0:
      continue
    if rows["turn"][i] != rows["turn"][i - 1]:
      out.append((float(t[i]), f"the turn desire went {turn_txt.get(int(rows['turn'][i - 1]), '?')} -> " +
                               f"{turn_txt.get(int(rows['turn'][i]), '?')}"))
    if bool(rows["qhold"][i]) != bool(rows["qhold"][i - 1]):
      out.append((float(t[i]), "Queue Guard " + ("held the desire" if rows["qhold"][i] else "released it")))
    tr0, tr1 = rows["bf_trust"][i - 1], rows["bf_trust"][i]
    if math.isfinite(tr0) and math.isfinite(tr1) and (tr0 >= 0.5) != (tr1 >= 0.5):
      out.append((float(t[i]), f"Blendful's trust went {'up' if tr1 >= 0.5 else 'down'} through 0.5"))
    if bool(rows["bf_around"][i]) != bool(rows["bf_around"][i - 1]):
      out.append((float(t[i]), "Blendful " + ("started" if rows["bf_around"][i] else "stopped") + " going around"))
  return out


def _side(k: float) -> str:
  return "right" if k > 0 else "left"


def _wheel_side(a: float) -> str:
  return "left" if a > 0 else "right"


HANDBACK_TEXT = {0: "AdventurePilot's hand-back: 1.0 s clear of hands (raw torsion), wheel under 25 deg",
                 1: "EVPilot's hand-back: 0.75 s clear of hands (torsion observer), inside the lateral-accel limit"}


def handovers(rows: dict[str, np.ndarray], drv: np.ndarray, lo: float, hi: float, info: dict | None = None) -> list[Finding]:
  """Every angle <-> torque switch in the window and why, as far as the signals show. info (Loaded.info) adds the
  drive's hand-back rule and, on the AP line, its "torque below X mph" setting."""
  t, mode = rows["t"], rows["mode"]
  out = []
  info = info or {}
  build = info.get("build")
  p = InitParams(info.get("params", {}))
  min_speed = 0.0
  rule = ""
  if build == BUILD_AP:
    min_speed = float(p.get("RivianAngleSteerMinSpeed", return_default=True) or 0) / MPH  # mph -> m/s
    hb = p.get("FM_AngleHandBack", return_default=True)
    rule = HANDBACK_TEXT[1 if hb == 1 else 0]
  elif build == BUILD_EVP:
    rule = HANDBACK_TEXT[1]
  for i in range(1, len(t)):
    if not (lo <= t[i] <= hi) or mode[i] == mode[i - 1]:
      continue
    a, b = MODE_TEXT.get(int(mode[i - 1]), "?"), MODE_TEXT.get(int(mode[i]), "?")
    w0 = rows["cs_wheel"][i]
    j = min(np.searchsorted(t, t[i] + 0.5), len(t) - 1)
    jump = float(np.nanmax(np.abs(rows["cs_wheel"][i:j + 1] - w0))) if j > i else 0.0
    d = drv[max(0, i - 10):i + 1]
    driver = bool(np.nanmax(np.abs(d)) > DRIVER_TQ) if len(d) and np.any(np.isfinite(d)) else False
    eac_dead = rows["eac"][i - 1] != 2
    push = 0
    if b == "torque" and a == "angle":
      slow = min_speed > 0 and rows["v"][i] < min_speed
      why = "you were steering (driver torque / press)" if driver or rows["pressed"][i] else \
            "the rack wasn't taking angle (EAC not active)" if eac_dead else \
            f"under the 'torque below {min_speed * MPH:.0f} mph' setting (RivianAngleSteerMinSpeed)" if slow else \
            "reason not visible in the signals"
      strong = not (driver or rows["pressed"][i] or slow)
    elif b == "angle" and a == "torque":
      k = min(np.searchsorted(t, t[i] + REGRAB_S), len(t) - 1)
      d2 = np.abs(np.nan_to_num(drv[i + int(0.2 / DT):k + 1]))
      regrab = bool(len(d2) and d2.max() > DRIVER_TQ * 2)
      step = float(rows["cc_angle"][i] - w0) if math.isfinite(rows["cc_angle"][i]) else 0.0
      yank = abs(step) > HANDBACK_JUMP_DEG  # angle took over away from where the wheel was: it pulls the wheel there
      why = (f"angle took over {abs(step):.0f} deg {_wheel_side(step)} of the wheel" if yank else
             "hands off and the wheel settled near the wanted angle") + \
            (f"; you grabbed the wheel again within {REGRAB_S:.1f} s" if regrab else "") + (f"; {rule}" if rule else "")
      strong = regrab and yank  # a smooth hand-back you took again later says more about the path than the hand-back
      push = int(np.sign(step)) if yank else 0
    elif b == "off" or a == "off":
      why = "lateral control " + ("engaged" if b != "off" else "disengaged")
      strong = False
    else:
      why, strong = "", False
    txt = f"{a} -> {b} at {t[i]:+.2f} s ({why}); wheel moved {jump:.0f} deg in the next 0.5 s"
    out.append(Finding("handover", float(t[i]), txt, strong, push=push))
  return out


def analyze(L: Loaded, t_focus: float, before: float, after: float) -> dict:
  rows, t = L.rows, L.rows["t"]
  lo, hi = t_focus - before, t_focus + after
  win = (t >= lo) & (t <= hi)
  res: dict = {"t": t_focus, "lo": lo, "hi": hi, "findings": [], "cause": "uncertain", "notes": []}
  if not np.any(win):
    res["summary"] = "no data in this window"
    return res
  drv = driver_torque(rows)
  rows["drv"] = drv
  info = L.info
  build = info.get("build", BUILD_UNKNOWN)
  params = info.get("params", {})
  cg = curb_guard_for(params, build, info.get("cp_flags")) if build in (BUILD_AP, BUILD_EVP) else None
  res["curb_guard"] = cg is not None
  card = replay_card(rows, build, L.park, cg)
  ctl = replay_controls(L.ctl, params, float(info.get("wheelbase", 3.08)), build)
  res["card"], res["ctl"] = card, ctl
  lc_checks = [c.lc_logged_ok for c in ctl if c.lc_logged_ok is not None and lo <= c.t <= hi]
  res["lc_verified"] = float(np.mean(lc_checks)) if lc_checks else None
  lat = rows["lat"].astype(bool)
  findings: list[Finding] = []

  # driver: the observer's torque, or the press flag held (it's raw torsion over 1 Nm and blips with angle control)
  drv_on = (np.abs(np.nan_to_num(drv)) > DRIVER_TQ) | _hold(rows["pressed"].astype(bool), t, PRESSED_HOLD_S)
  # the main intervention: of your inputs in the window, the one with the most torque in its first 0.5 s; an
  # openpilot cause has to be in the stretch between your previous input (or the window's start) and it
  drv_runs = _runs(drv_on & win, t, DRIVER_SUSTAIN)
  t_drv, prev_end = None, lo
  if drv_runs:
    def _peak(r):
      i0, i1 = int(np.searchsorted(t, r[0])), int(np.searchsorted(t, r[0] + 0.5))
      return float(np.nanmax(np.abs(drv[i0:i1 + 1]))) if i1 >= i0 else 0.0
    k = max(range(len(drv_runs)), key=lambda j: _peak(drv_runs[j]))
    t_drv = drv_runs[k][0]
    prev_end = drv_runs[k - 1][1] if k > 0 else lo
    for a, b in drv_runs[:k]:
      findings.append(Finding("driver", a, f"you steered briefly {a:+.1f}..{b:+.1f} s", strong=False))
  res["t_drv"], res["from"] = t_drv, prev_end
  if t_drv is not None:
    i = int(np.searchsorted(t, t_drv))
    k = i + int(0.3 / DT)
    tq_peak = float(np.nanmax(np.abs(drv[i:k]))) if k > i else 0.0
    sgn = float(np.sign(np.nansum(drv[i:k])))
    side = "left" if sgn > 0 else "right"
    already = t_drv <= lo + 0.05
    res["drv_sign"] = int(sgn)
    findings.append(Finding("driver", t_drv, f"you {'were already steering' if already else 'steered'} {side} " +
                            f"at {t_drv:+.1f} s ({tq_peak:.1f} Nm)", strong=False))
  for key, what in (("gas", "gas"), ("brake", "brake")):
    for a, b in _runs(rows[key].astype(bool) & win, t, 0.05):
      findings.append(Finding("driver", a, f"{what} pressed {a:+.1f}..{b:+.1f} s", strong=False))

  if not lat[win].any():
    res["findings"] = findings
    res["cause"] = "not engaged"
    res["summary"] = "openpilot wasn't steering in this window (lateral off): the wheel was yours."
    return res

  # the stretch before the driver stepped in is where an openpilot cause has to be
  pre_end = t_drv if t_drv is not None and t_drv > lo + 0.3 else hi
  pre = win & (t >= prev_end) & (t <= pre_end + 0.05) & lat
  angle = rows["mode"] == 2

  # rack: angle asked, rack not active (after it had time to go active), or an error code
  since_angle = np.zeros(len(t))
  for i in range(1, len(t)):
    since_angle[i] = since_angle[i - 1] + DT if angle[i] else 0.0
  # a rack that lets go because you took the wheel is the consequence, not the cause: not within 0.3 s of your input
  drv_near = np.convolve(drv_on.astype(float), np.ones(2 * int(0.3 / DT) + 1), mode="same") > 0
  not_active = angle & (rows["eac"] != 2) & (since_angle > EAC_SETTLE_S) & win & ~drv_near
  for a, b in _runs(not_active, t, 0.1):
    st = EAC_TEXT.get(int(_at(rows["eac"], t, a)), "?")
    findings.append(Finding("rack", a, f"angle was asked but the primary rack said '{st}' from {a:+.2f} to {b:+.2f} s", t_end=b))
  err_mask = (rows["err"] != 0) & win & lat
  for a, b in _runs(err_mask, t, 0.02):
    code = int(_at(rows["err"], t, a))
    on_angle = _at(rows["mode"], t, a) == 2
    after_you = t_drv is not None and a >= t_drv - 0.05
    why = "" if on_angle and not after_you else \
          " (while on torque" + (", after your input" if after_you else "") + ": a consequence, not steering)"
    findings.append(Finding("rack", a, f"primary rack error {code} {EAC_ERRORS.get(code, '')} {a:+.2f}..{b:+.2f} s{why}",
                            strong=code != 12 and on_angle and not after_you, t_end=b))
  fo_bad = win & angle & (rows["eac"] == 2) & ~np.isin(rows["eac_fo"], (2, 3)) & (rows["eac_fo"] >= 0)
  for a, b in _runs(fo_bad, t, 0.2):
    st = EAC_TEXT.get(int(_at(rows["eac_fo"], t, a)), "?")
    findings.append(Finding("rack", a, f"front-object rack said '{st}' (not standby/active) {a:+.2f}..{b:+.2f} s", strong=False))

  # on the wire: frames asked for but not echoed
  t_lo, t_hi = L.info.get("t_first", -math.inf) + EDGE_S, L.info.get("t_last", math.inf) - EDGE_S
  miss = [m for m in L.echo.missing if lo <= m[0] <= hi and t_lo <= m[0] <= t_hi and _at(rows["lat"], t, m[0]) > 0] \
    if L.echo else []
  res["missing"] = miss
  if miss:
    by = {}
    for _, bus, a in miss:
      by[(bus, a)] = by.get((bus, a), 0) + 1
    txt = ", ".join(f"{n} x 0x{a:x} on bus {bus}" for (bus, a), n in sorted(by.items()))
    findings.append(Finding("can", miss[0][0], f"frames openpilot sent that never reached the bus: {txt}"))
  fills = [m for m in (L.echo.extra if L.echo else []) if lo <= m[0] <= hi and t_lo <= m[0] <= t_hi and m[1] == 0 and
           m[2] == ACM_STEER]
  res["fills"] = fills
  for a, b in _runs_of_times([m[0] for m in fills], 0.05):
    n = sum(1 for m in fills if a <= m[0] <= b)
    findings.append(Finding("can", a, f"card was late at {a:+.2f} s: pandad's keepalive repeated the last angle {n} x " +
                            "(sendcan quiet over 25 ms; the repeats carry the last real command)", strong=False))
  blocked = [(tb, b) for tb, b in L.tx_blocked if lo - 0.5 <= tb <= hi + 0.5]
  if len(blocked) > 1 and blocked[-1][1] > blocked[0][1]:
    first = next(tb for tb, b in blocked if b > blocked[0][1])
    which = "" if miss else "; every steering frame (0x110/0x100/0x120) still reached the bus, so these were others"
    findings.append(Finding("can", first, f"the panda's safety blocked {blocked[-1][1] - blocked[0][1]} frames by " +
                            f"{first:+.1f} s (safetyTxBlocked, 2 Hz){which}", strong=bool(miss)))

  # wheel following the sent angle (angle mode, rack active, no driver)
  sent_lag = np.interp(t - FOLLOW_LAG_S, t, rows["out_angle"])
  gap = rows["cs_wheel"] - sent_lag
  tol = np.maximum(FOLLOW_GAP_DEG, 0.15 * np.abs(sent_lag))
  not_following = pre & angle & (rows["eac"] == 2) & (since_angle > EAC_SETTLE_S) & (np.abs(gap) > tol) & ~drv_on
  for a, b in _runs(not_following, t, 0.3):
    i = int(np.searchsorted(t, b))
    findings.append(Finding("follow", a, f"the wheel didn't follow the sent angle {a:+.2f}..{b:+.2f} s " +
                            f"(sent {rows['out_angle'][i]:+.0f}, wheel {rows['cs_wheel'][i]:+.0f} deg)",
                            push=int(np.sign(gap[i])), t_end=b))

  # card limits: wanted angle vs sent angle in angle mode
  short = pre & angle & (np.abs(rows["cc_angle"] - rows["out_angle"]) > np.maximum(CMD_GAP_DEG, 0.15 * np.abs(rows["cc_angle"])))
  for a, b in _runs(short, t, 0.2):
    idx = [i for i in range(len(t)) if a <= t[i] <= b]
    names: dict[str, int] = {}
    targets: dict[str, int] = {}
    unverified = 0
    for i in idx:
      c = card[i]
      if c is None:
        continue
      if not c.verified:
        unverified += 1
      for n in c.binding:
        names[n] = names.get(n, 0) + 1
      if c.target:
        targets[c.target] = targets.get(c.target, 0) + 1
    i = idx[int(np.argmax(np.abs(rows["cc_angle"][idx] - rows["out_angle"][idx])))]
    total = max(sum(names.values()), 1)
    ranked = [(n, c) for n, c in sorted(names.items(), key=lambda x: -x[1]) if c / total >= 0.1]
    lim = ", ".join(n + (f" {100 * c / total:.0f}% of frames" if len(ranked) > 1 else "") for n, c in ranked)
    lim = lim or "not reproduced"
    if ranked and dict(CARD_LIMITS)[ranked[0][0]] == "rate" and targets:
      lim += f" (moving toward the {max(targets, key=targets.get)})"
    if unverified > len(idx) / 2:
      lim += " (recompute didn't match the sent angle" + ("; Curb Guard was on and replayed from the ultrasonics"
                                                           if res["curb_guard"] else "") + ")"
    findings.append(Finding("card", a, f"the car code sent less angle than controlsd wanted {a:+.2f}..{b:+.2f} s: " +
                            f"wanted {rows['cc_angle'][i]:+.0f}, sent {rows['out_angle'][i]:+.0f} deg; limit: {lim}",
                            push=int(np.sign(rows['out_angle'][i] - rows['cc_angle'][i])), t_end=b))

  # controlsd: model request -> desired curvature
  ct = [c for c in ctl if prev_end <= c.t <= pre_end + 0.05]
  if ct:
    tc = np.array([c.t for c in ct])
    model = np.array([c.model for c in ct])
    result = np.array([c.result for c in ct])
    logged = np.array([_at(rows["cc_curv"], t, x) for x in tc])
    vv = np.array([_at(rows["v"], t, x) for x in tc])
    diff = np.abs(logged - model)
    big = (diff > np.maximum(0.003, 0.25 * np.abs(model))) & np.array([_at(rows["lat"], t, x) > 0 for x in tc])
    ver = np.mean([c.verified for c in ct])
    res["ctl_verified"] = float(ver)
    for a, b in _runs(big, tc, 0.3):
      sel = [c for c in ct if a <= c.t <= b]
      ver_run = np.mean([c.verified for c in sel])
      parts = {k: float(np.mean([getattr(c, k) for c in sel])) for k in
               ("follow_plan", "lane_centering", "lane_guard", "offtrack", "queue_straight", "turn_start", "clip")}
      top = sorted(parts.items(), key=lambda x: -abs(x[1]))
      top = [f"{k.replace('_', ' ')} {v:+.4f}" for k, v in top if abs(v) > 5e-4]
      j = int(np.argmax(diff[(tc >= a) & (tc <= b)]))
      sel_t = tc[(tc >= a) & (tc <= b)]
      i = int(np.searchsorted(tc, sel_t[j]))
      if ver_run >= 0.8:
        who = "; ".join(top) if top else "not attributed"
      else:
        resid = float(np.mean([_at(rows["cc_curv"], t, c.t) - (c.result - c.clip) for c in sel]))
        who = (f"this checkout's replay doesn't reproduce it (off by {resid:+.4f} on average; the drive ran " +
               f"{L.info.get('branch', '?')} {L.info.get('commit', '')}, or a setting changed mid-drive). FM steps " +
               f"on at the drive's start: {', '.join(_fm_steps_on(params, build)) or 'none'}")
      findings.append(Finding("controls", a, f"controlsd changed the model's request {a:+.2f}..{b:+.2f} s: model " +
                              f"{model[i]:+.4f}, sent on {logged[i]:+.4f} 1/m; by step (mean): {who}",
                              push=-int(np.sign(logged[i] - model[i])), t_end=b, replayed=bool(ver_run >= 0.8)))
    # model: away from the turn, or a jump
    turn = np.array([_at(rows["turn"], t, x) for x in tc])
    away = (turn != 0) & (turn * model < -AWAY_K)
    for a, b in _runs(away, tc, 0.3):
      sel = (tc >= a) & (tc <= b)
      k = model[sel][np.argmax(np.abs(model[sel]))]
      tturn = "left" if turn[sel][0] < 0 else "right"
      findings.append(Finding("model", a, f"the model asked {abs(k):.3f} 1/m {_side(k)} (away from the {tturn} turn) " +
                              f"{a:+.2f}..{b:+.2f} s", push=-int(np.sign(k)), t_end=b))
    lat_req = model * np.maximum(vv, 0.0) ** 2
    best = None
    for i in range(1, len(tc)):
      j = max(0, int(np.searchsorted(tc, tc[i] - 0.5)))
      dl, dk = abs(lat_req[i] - lat_req[j]), abs(model[i] - model[j])
      if (dl > JUMP_LAT or dk > 0.015) and (best is None or dk > best[2]):
        best = (tc[j], tc[i], dk, model[j], model[i], dl)
    if best is not None:
      jdir = int(np.sign(best[4] - best[3]))
      tsel = turn[(tc >= best[0]) & (tc <= best[1])]
      tdir = int(tsel[np.nonzero(tsel)[0][-1]]) if np.any(tsel != 0) else 0
      toward = tdir != 0 and jdir == tdir
      rel = "" if not tdir else f", {'toward' if toward else 'away from'} the {_side(tdir)} turn"
      # the jump is found over 0.5 s: it starts where the request has made a quarter of the change
      sel = (tc >= best[0]) & (tc <= best[1])
      moved = np.nonzero(np.abs(model[sel] - best[3]) > 0.25 * abs(best[4] - best[3]))[0]
      t_on = float(tc[sel][moved[0]]) if len(moved) else best[0]
      findings.append(Finding("model", t_on, f"the model's request jumped {best[3]:+.4f} -> {best[4]:+.4f} 1/m " +
                              f"({t_on:+.2f}..{best[1]:+.2f} s, {best[5]:.1f} m/s^2 lateral{rel})",
                              # a jump is a turn-in as often as a fault: it counts when you corrected it and it went
                              # away from the turn desire (or there was none); a jump into the turn is only listed
                              strong=t_drv is not None and (best[5] > 1.5 or best[2] > JUMP_K) and not toward,
                              push=-jdir, t_end=best[1]))
    # modeld's FM inputs (turn desire, Queue Guard, Blendful) are part of the model path: say when one changed just
    # before the model swung
    seen = set()
    for f in sorted([x for x in findings if x.kind == "model"], key=lambda x: x.t):
      ch = _modeld_changes(rows, f.t - MODELD_LEAD_S, f.t + 0.05)
      if ch:
        tch = ch[0][0]
        desc = "; ".join(f"{d} at {x:+.2f} s" for x, d in ch)
        f.after = desc
        if desc not in seen:
          seen.add(desc)
          findings.append(Finding("modeld", tch, f"{desc}: {f.t - tch:.1f} s before the model's swing at {f.t:+.2f} s " +
                                  "(the model path includes modeld's FM inputs)", strong=False))
    if not np.any(np.isfinite(result)):
      res["notes"].append("controlsd replay had no frames")
  ask = _driver_vs_model(rows, t_drv, res.get("drv_sign", 0))
  if ask is not None:
    findings.append(ask)

  findings += handovers(rows, drv, lo, hi, info)
  # cooperative torque mode: what openpilot commanded (0x120 ACM_lkaStrToqReq, read as positive left; how the rack
  # applies it isn't proven from these logs) and which torque limit held it, replayed from ext_controller
  tq_cmd = np.nan_to_num(rows["s120_tq"]) * (rows["toi"] > 0)
  tq_rep = replay_torque(rows, build, torque_limit_for(build, info), InitParams(params).get_bool("FM_TorqueAssistYield"))
  res["torque"] = tq_rep

  def _tq_limits(mask):
    reps = [tq_rep[i] for i in np.where(mask)[0] if tq_rep[i] is not None]
    if not reps:
      return ""
    names: dict[str, int] = {}
    for r in reps:
      for n in r.binding:
        names[n] = names.get(n, 0) + 1
    held = [n for n, c in sorted(names.items(), key=lambda x: -x[1]) if c >= 0.2 * len(reps)]
    ver = np.mean([r.verified for r in reps])
    return ("; held by the " + " and the ".join(held) if held else "") + \
           ("" if ver >= 0.8 else f" (torque replay matched {ver * 100:.0f}% of frames)")
  fight = win & (rows["mode"] == 1) & (np.abs(tq_cmd) > 50) & (np.sign(tq_cmd) == -np.sign(np.nan_to_num(drv))) & drv_on
  for a, b in _runs(fight, t, 0.3):
    sel = (t >= a) & (t <= b)
    k = tq_cmd[sel][np.argmax(np.abs(tq_cmd[sel]))]
    findings.append(Finding("handover", a, f"in torque mode openpilot commanded {_wheel_side(k)} torque (0x120 up to " +
                            f"{k:+.0f}, read as positive left) while you steered {_wheel_side(-k)}, {a:+.1f}..{b:+.1f} s " +
                            f"(cooperative torque follows the model's request){_tq_limits(fight & (t >= a) & (t <= b))}",
                            strong=False))
  req = np.array([r.request if r is not None else np.nan for r in tq_rep])
  held = win & np.isfinite(req) & (np.abs(req - tq_cmd) > 30) & ~fight
  runs = _runs(held, t, 0.2)
  if runs:
    a0, b1 = runs[0][0], runs[-1][1]
    sel = np.zeros(len(t), dtype=bool)
    for a, b in runs:
      sel |= (t >= a) & (t <= b)
    j = np.where(sel)[0][int(np.argmax(np.abs(req[sel] - tq_cmd[sel])))]
    findings.append(Finding("handover", a0, "in torque mode the commanded torque was held short of the request for " +
                            f"{sum(b - a for a, b in runs):.1f} s between {a0:+.1f} and {b1:+.1f} s (largest: asked " +
                            f"{req[j]:+.0f}, commanded {tq_cmd[j]:+.0f}){_tq_limits(sel)}", strong=False))
  cw = [c.verified for c, x in zip(card, t, strict=True) if c is not None and lo <= x <= hi]
  res["card_verified"] = float(np.mean(cw)) if cw else None
  res["stages"] = _stages(L, res, findings, pre, angle, gap, tol, since_angle)
  res["findings"] = sorted(findings, key=lambda f: f.t)
  # the moment to show the whole chain for: the largest wanted angle on angle before you stepped in
  sel = np.where(pre & angle & np.isfinite(rows["cc_angle"]))[0]
  res["peak_i"] = int(sel[np.argmax(np.abs(rows["cc_angle"][sel]))]) if len(sel) else None
  res.update(_verdict(res, rows, t_drv, prev_end, pre_end))
  return res


def _driver_vs_model(rows: dict[str, np.ndarray], t_drv: float | None, drv_sign: int) -> Finding | None:
  """What your input says about the model's request: the truck's curvature you steered to in the TAKEOVER_S after you
  stepped in vs what the model asked just before. Counted (strong) only when you steered the way the turn desire
  pointed (it asked too little in a turn); otherwise listed, since you may have steered for your own reasons."""
  if t_drv is None or not drv_sign:
    return None
  t = rows["t"]
  before = (t >= t_drv - 0.3) & (t <= t_drv) & rows["lat"].astype(bool)
  after = (t >= t_drv) & (t <= t_drv + TAKEOVER_S)
  k_m = rows["model_req"][before]
  k_m = k_m[np.isfinite(k_m)]
  k_after = np.where(np.isfinite(rows["truck_curv"]), rows["truck_curv"], rows["cs_curv"])[after]
  k_after = k_after[np.isfinite(k_after)]
  if not len(k_m) or not len(k_after):
    return None
  k_m = float(np.median(k_m))
  dirn = -drv_sign                      # curvature sign of your steering (torque positive left, curvature positive right)
  k_d = float(dirn * np.max(dirn * k_after))
  gap = dirn * (k_d - k_m)
  if gap <= max(ASK_GAP_K, 0.5 * abs(k_m)):
    return None
  sel = (t >= t_drv - 1.0) & (t <= t_drv + 0.5)
  turn = rows["turn"][sel]
  in_turn = bool(np.any(turn == dirn))
  against = bool(np.any(turn == -dirn))
  how = "more " + _side(dirn) if k_m * dirn >= 0 else "less " + _side(k_m) if k_d * k_m > 0 else _side(dirn)
  if in_turn:
    why = f", into the {_side(dirn)} turn: it asked " + ("too little" if k_m * dirn >= 0 else "the opposite way")
  elif against:
    why = f" (the turn desire still said {_side(-dirn)}: you steered against the turn, for a reason the signals don't show)"
  else:
    why = " (no turn desire that way: you may have steered for your own reasons)"
  txt = (f"when you stepped in the model asked {k_m:+.4f} 1/m; you took the truck to {k_d:+.4f} ({how}) within " +
         f"{TAKEOVER_S:.0f} s{why}")
  return Finding("model", t_drv - 0.3, txt, strong=in_turn, push=dirn, t_end=t_drv)


def _fm_steps_on(params: dict[str, bytes], build: str = BUILD_EVP) -> list[str]:
  """The steering settings at the drive's start that bear on the chain, as that build names them."""
  p = InitParams(params)
  out = []
  follow = {1: "Turn Follow: FM Pilot", 2: "Turn Follow: EVPilot", 3: "Turn Follow: Tracker"}.get(int(p.get("FM_TurnFollowPlan") or 0))
  if follow:
    out.append(follow)
  repeat = {1: "Repeat Turn Desire: sunnypilot", 2: "Repeat Turn Desire: EVPilot",
            3: "Repeat Turn Desire: FM Pilot"}.get(int(p.get("FM_TurnDesireRepeat") or 0))
  if repeat:
    out.append(repeat)
  keys = [("Blendful", "Blendful")]
  if build == BUILD_AP:
    keys += [("LaneCenteringEnabled", "AP Lane Centering"), ("LaneCenteringSingleLine", "One-Line Mode"),
             ("FM_BlendfulBorrowLine", "Borrow a Missing Line")]
  keys += [("LaneGuardEnabled", "Lane Guard"), ("FM_LaneGuardUltrasonics", "Watch the Side Sensors"),
           ("RivianOfftrackCompensationEnabled", "off-tracking"), ("FM_TurnQueueStraight", "Keep Straight"),
           ("FM_TurnNoSwingOut", "No Swing-Out"), ("FM_AngleCurbGuard", "Curb Guard"),
           ("FM_TurnDesireClear", "Forget a Cancelled Turn"), ("FM_TurnPlanDesire", "Turn Plan desire"),
           ("FM_TorqueAssistYield", "Let Me Tighten Slow Turns")]
  if build == BUILD_EVP:
    keys += [("FM_OfftrackSplit", "off-tracking left/right split"), ("FM_TurnDesireSmooth", "Smooth Turn Request")]
  for key, name in keys:
    if key in params or build == BUILD_AP:  # missing on the AP line = this checkout's default
      if p.get_bool(key):
        out.append(name)
  if build == BUILD_AP:
    if p.get("FM_AngleHandBack", return_default=True) == 1:
      out.append("Hand-Back: EVPilot")
    tl = {1: "Torque Limit: EVPilot", 2: f"Torque Limit: FM Max Torque {p.get('FM_CustomMaxTorque', return_default=True)}"}
    if p.get("FM_TorqueLimitMode", return_default=True) in tl:
      out.append(tl[p.get("FM_TorqueLimitMode", return_default=True)])
    for key, name in (("FM_AngleLowSpeedSmoothing", "crawl smoothing"), ("FM_AngleCrawlHold", "crawl hold")):
      if not p.get_bool(key):
        out.append(f"{name} OFF")
    if not p.get_bool("RivianEnableAngleSteering"):
      out.append("angle steering OFF")
  return out


def _stages(L: Loaded, res: dict, findings: list[Finding], pre: np.ndarray, angle: np.ndarray, gap: np.ndarray,
            tol: np.ndarray, since_angle: np.ndarray) -> list[tuple[str, bool, str]]:
  """(stage, looks fine, short text) for the stretch before the driver stepped in."""
  rows, t = L.rows, L.rows["t"]
  kinds = {f.kind for f in findings if f.strong and f.t <= (t[pre][-1] if np.any(pre) else -1e9) + 0.05}
  out = []
  out.append(("model", "model" not in kinds, "flagged" if "model" in kinds else "nothing odd"))
  d = np.abs(rows["cc_curv"] - rows["model_req"])[pre]
  dmax = float(np.nanmax(d)) if np.any(np.isfinite(d)) else math.nan
  out.append(("controls", "controls" not in kinds, f"changed it by up to {dmax:.4f} 1/m" if math.isfinite(dmax) else "-"))
  pa = pre & angle
  g = np.abs(rows["cc_angle"] - rows["out_angle"])[pa]
  g = g[np.isfinite(g)]
  out.append(("card", "card" not in kinds, f"sent vs wanted p95 {np.percentile(g, 95):.1f} deg, max {g.max():.1f}"
              if len(g) else "not on angle"))
  miss = res.get("missing", [])
  fills = res.get("fills", [])
  out.append(("CAN", not miss, (f"{len(miss)} frames missing on the wire" if miss else "every 0x110/0x100/0x120 on the wire") +
              (f"; {len(fills)} keepalive repeats" if fills else "")))
  if np.any(pa):
    p = sorted({EAC_TEXT.get(int(x), "?") for x in rows["eac"][pa]})
    f = sorted({EAC_TEXT.get(int(x), "?") for x in rows["eac_fo"][pa]})
    out.append(("rack", "rack" not in kinds, f"primary {'/'.join(p)}, front-object {'/'.join(f)}"
                + (" (normal)" if p == ["active"] and set(f) <= {"standby", "active"} else "")))
    settled = pa & (rows["eac"] == 2) & (since_angle > EAC_SETTLE_S)
    gg = np.abs(gap[settled])
    gg = gg[np.isfinite(gg)]
    out.append(("wheel", "follow" not in kinds, f"vs sent angle 0.15 s earlier p95 {np.percentile(gg, 95):.1f} deg, " +
                f"max {gg.max():.1f}" if len(gg) else "-"))
  v = rows["v"][pre]
  tk, wk = rows["truck_curv"][pre], rows["cs_curv"][pre]
  ok = np.isfinite(tk) & np.isfinite(wk) & (v > 3.0)
  if np.any(ok):
    e = float(np.median(np.abs(tk[ok] - wk[ok])))
    out.append(("truck", True, f"turned as the wheel implies (median diff {e:.4f} 1/m)"))
  elif not L.info.get("has_yaw", True) or not np.any(np.isfinite(rows["yaw"][pre])):
    out.append(("truck", True, "yaw rate missing (no calibrated deviceMotion)"))
  else:
    out.append(("truck", True, "too slow to compare (under 3 m/s)"))
  return out


CAUSES = (("rack", "rack / actuation"), ("can", "rack / actuation"), ("follow", "rack / actuation"),
          ("handover", "handover"), ("card", "controller limit (car code)"),
          ("controls", "controller (controlsd FM steps)"), ("model", "model path"))


def _verdict(res: dict, rows: dict, t_drv: float | None, t_from: float, pre_end: float) -> dict:
  """The cause, only from strong findings before you stepped in that were still going within RELEVANT_S of your input
  and that your input went against (you steered against what they did to the wheel). A car-code limit that started
  before your input is the cause whichever way you steered: your input is read as a response to it. Otherwise
  uncertain, with why."""
  pre = [x for x in res["findings"] if t_from - 0.05 <= x.t <= pre_end + 0.05 and x.strong and x.kind != "driver"]
  why: list[str] = []
  notes: list[str] = []
  sgn = res.get("drv_sign", 0)
  d = "left" if sgn > 0 else "right"
  cands = pre
  if t_drv is not None:
    cands = []
    for x in pre:
      if t_drv - x.end() > RELEVANT_S:
        why.append(f"the {x.kind} finding at {x.t:+.1f} s had ended {t_drv - x.end():.1f} s before you stepped in")
      elif x.kind == "card" and x.t < t_drv - 0.05:
        cands.append(x)
        notes.append(f"the car-code limit from {x.t:+.1f} s came before your input at {t_drv:+.1f} s, so your input is " +
                     "read as a response to it" + (f"; you steered {d}, the way the limit moved the wheel, so you may " +
                                                   "have wanted even less than it allowed" if x.push == sgn else ""))
      elif x.push and sgn and x.push == sgn:
        why.append(f"the {x.kind} finding at {x.t:+.1f} s moved the wheel {d} and you steered {d} too, so it doesn't " +
                   "explain why you stepped in")
      else:
        cands.append(x)
  kinds = {x.kind for x in cands}
  names = list(dict.fromkeys(c for k, c in CAUSES if k in kinds))
  if names and names[0] == "controller (controlsd FM steps)" and not any(x.replayed for x in cands if x.kind == "controls"):
    # controlsd changed the request, but not in a way this checkout reproduces with the drive's starting settings
    names[0] = "uncertain: controlsd changed the request; settings may have changed mid-drive"
    why.append("this checkout's replay with the settings from initData (the drive's start) doesn't reproduce what " +
               "controlsd did: a Sunnylink setting may have changed mid-drive, or the drive's build differs")
  if names:
    cause = names[0] + (f" (also: {', '.join(names[1:])})" if len(names) > 1 else "")
    after = next((x.after for x in cands if x.kind == "model" and x.after), "")
    if names[0] == "model path" and after:
      cause = "model path (right after a modeld input change)"
      notes.append(f"the model's swing came right after {after}: the model path includes modeld's FM logic (turn " +
                   "desire, Queue Guard, Blendful), not only the network")
  else:
    cause = "uncertain"
    if t_drv is not None:
      why.append("before you steered the chain did what the model asked and nothing in the signals marks that path as " +
                 "wrong (video would)")
      jump = next((x for x in res["findings"] if x.kind == "model" and "toward the" in x.text and x.push == -sgn and
                   x.t <= t_drv and t_drv - x.end() <= RELEVANT_S), None)
      if jump is not None:
        why.append(f"the request tightened into the turn at {jump.t:+.1f} s just before you steered against it: " +
                   "over-tightening is possible, but the signals don't show the road")
    else:
      why.append("nothing stood out at any stage in this window")
  first_issue = min((x.t for x in cands), default=None)
  if t_drv is not None and first_issue is not None and t_drv < first_issue - 0.2:
    cause = "uncertain: you were steering first"
    notes = []
    why.append(f"your input ({t_drv:+.1f} s) came before the first openpilot-side finding ({first_issue:+.1f} s), so " +
               "that finding may be a consequence of your input")
  return {"cause": cause, "why_uncertain": why, "notes_verdict": notes}


# --- output ---------------------------------------------------------------------------------------------------------

def explain(L: Loaded, res: dict, name: str) -> str:
  rows, t = L.rows, L.rows["t"]
  info = L.info
  v = _at(rows["v"], t, res["t"])
  if not math.isfinite(v):
    v = next((float(x) for x in rows["v"] if math.isfinite(x)), math.nan)
  speed = f"{max(v, 0.0) * MPH:.0f} mph" if math.isfinite(v) else "speed ?"
  head = (f"{name} {res['t']:+.1f} s (window {res['lo']:+.1f}..{res['hi']:+.1f}) | {info.get('model') or 'model ?'} | " +
          f"{info.get('branch', '?')} {info.get('commit', '')} | {speed}")
  lines = [head, build_line(info)]
  if "summary" in res:
    lines.append(res["summary"])
    lines += ["- " + x.text for x in res["findings"]]
    return "\n".join(lines)
  lines.append(f"Cause: {res['cause'].upper()}")
  for x in res["findings"]:
    lines.append(("- " if x.strong else "  . ") + f"[{x.kind}] " + x.text)
  for w in res.get("why_uncertain", []):
    lines.append(("Uncertain: " if res["cause"].startswith("uncertain") else "Note: ") + w)
  for w in res.get("notes_verdict", []):
    lines.append("Note: " + w)
  if res.get("stages"):
    lines.append("Before you stepped in: " + " | ".join(f"{n} {'ok' if ok else '!'} ({txt})" for n, ok, txt in res["stages"]))
  # what the chain did at the moment the deviation peaked (the largest request in the pre-driver stretch)
  i = res.get("peak_i")
  if i is not None:
    tc = t[i]
    lines.append(f"At {tc:+.1f} s: model {_at(rows['model_req'], t, tc):+.4f} 1/m -> controls {rows['cc_curv'][i]:+.4f} " +
                 f"-> wanted {rows['cc_angle'][i]:+.0f} deg -> sent {rows['s110_ang'][i]:+.0f} (0x110 bus 0 en " +
                 f"{int(rows['s110_en'][i])}, bus 4 en {int(rows['s110_en4'][i])}) -> rack {EAC_TEXT.get(int(rows['eac'][i]), '?')}" +
                 f"/{EAC_TEXT.get(int(rows['eac_fo'][i]), '?')} -> wheel {rows['cs_wheel'][i]:+.0f} deg; truck " +
                 f"{_fmt(rows['truck_curv'][i], 4)} 1/m vs wheel-implied {rows['cs_curv'][i]:+.4f}")
  checks = []
  cv = res.get("ctl_verified")
  if cv is not None:
    checks.append(f"controlsd replay matched the logged curvature on {cv * 100:.0f}% of frames")
  lv = res.get("lc_verified")
  if lv is not None:
    checks.append(f"AP Lane Centering replay matched its logged correction on {lv * 100:.0f}%")
  kv = res.get("card_verified")
  if kv is not None:
    checks.append(f"card replay matched the sent angle on {kv * 100:.0f}% of angle frames" +
                  (" (Curb Guard replayed)" if res.get("curb_guard") else ""))
  if checks:
    lines.append("(" + "; ".join(checks) + ")")
  lines.append("Settings: as at the drive's start (initData) only; a change made mid-drive isn't seen.")
  logged = low_speed_logged(L.ctl)
  if logged:
    lines.append("Logged by modeld in this window: " + logged)
  return "\n".join(lines)


CRAWL_HOLD_TEXT = {1: "off", 2: "on", 3: "on, holding", 4: "fading out of a hold"}


def low_speed_logged(ctl: list) -> str | None:
  """Slow-Speed Steering Smoothing and Crawl Hold as modeld applied them (modelDataV2SP fmLatSmoothScale / fmCrawlHold,
  AP line from the live-settings change on): both can be changed mid-drive, so the log, not initData, says what ran.
  None on logs without the fields (fmCrawlHold 0)."""
  md = [c["mdsp"] for c in ctl if c.get("mdsp") is not None and getattr(c["mdsp"], "fmCrawlHold", 0)]
  if not md:
    return None
  scales = [float(m.fmLatSmoothScale) for m in md]
  lo, hi = min(scales), max(scales)
  smooth = "on" if lo >= 1.0 else "off" if hi <= 0.0 else f"easing ({lo:.2f}..{hi:.2f} of full)"
  holds = sorted({int(m.fmCrawlHold) for m in md})
  return (f"crawl smoothing {smooth}; crawl hold {' / '.join(CRAWL_HOLD_TEXT.get(h, str(h)) for h in holds)}")


def build_line(info: dict) -> str:
  """Which build drove, how that was told, and what that means for the replays."""
  build = info.get("build", BUILD_UNKNOWN)
  txt = f"Build: {BUILD_TEXT.get(build, build)} ({info.get('build_why', 'not detected')}): {REPLAYED.get(build, '')}."
  if info.get("layout") == LAYOUT_EVP:
    txt += " Log layout: EVP line, Lane Guard read from CarControlSP @5 (this schema's laneCentering slot)."
  if build == BUILD_AP:
    txt += f" Torque Limit: {torque_limit_for(build, info).name}."
  return txt


def _fmt(x: float, d: int = 1) -> str:
  return f"{x:+.{d}f}" if math.isfinite(x) else "  -"


def trace(L: Loaded, res: dict, step: float = 0.1) -> str:
  rows, t = L.rows, L.rows["t"]
  if not np.any((t >= res["lo"]) & (t <= res["hi"])):
    return "(no data in this window to trace)"
  drv = rows.get("drv", np.full(len(t), np.nan))
  hdr = ("     t  mph turn  model   blend  ctrl-k  want  sent mode en P/F    rack P/F  err  wheel truck-k  drv  " +
         "press touch hands")
  out = [hdr]
  ts = np.arange(res["lo"], res["hi"] + 1e-6, step)
  for x in ts:
    i = int(np.clip(np.searchsorted(t, x), 0, len(t) - 1))
    turn = {1: "R", -1: "L"}.get(int(rows["turn"][i]), "-") + ("q" if rows["qhold"][i] else " ")
    out.append(f"{t[i]:6.2f} {rows['v'][i] * MPH:4.1f} {turn:3} {_fmt(rows['model_req'][i], 4)} " +
               f"{_fmt(rows['blendful'][i], 4)} {_fmt(rows['cc_curv'][i], 4)} {_fmt(rows['cc_angle'][i], 0):>5} " +
               f"{_fmt(rows['s110_ang'][i], 0):>5} {MODE_TEXT.get(int(rows['mode'][i]), '?'):6} " +
               f"{int(rows['s110_en'][i])}/{int(rows['s110_en4'][i])}  {int(rows['eac'][i]):2}/{int(rows['eac_fo'][i]):<2} " +
               f"{EAC_TEXT.get(int(rows['eac'][i]), '?')[:6]:6} {int(rows['err'][i]):2} {_fmt(rows['cs_wheel'][i], 0):>6} " +
               f"{_fmt(rows['truck_curv'][i], 4):>7} {_fmt(drv[i], 1):>5} {'P' if rows['pressed'][i] else '.':>3} " +
               f"{'T' if rows['touch'][i] else '.':>3} {int(rows['hands_level'][i]):>4}")
  return "\n".join(out)


def write_csv(L: Loaded, res: dict, path: str) -> None:
  rows, t = L.rows, L.rows["t"]
  win = np.where((t >= res["lo"]) & (t <= res["hi"]))[0]
  card = res.get("card") or [None] * len(t)
  keys = [k for k in rows if k != "alert"]
  with open(path, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(keys + ["card_verified", "card_binding"])
    for i in win:
      c = card[i]
      w.writerow([rows[k][i] for k in keys] + [c.verified if c else "", "|".join(c.binding) if c else ""])


def report(seg_spec: str, t_focus: float, logs: str, before: float = 4.0, after: float = 2.0, show_trace: bool = True,
           csv_path: str | None = None) -> str:
  segs = find_segments(seg_spec, logs)
  n = parse_spec(seg_spec)[2]
  n = segs[0].n if n is None else n
  target = next(s for s in segs if s.n == n)
  L = load(segs, n, t_focus - before, t_focus + after)
  res = analyze(L, t_focus, before, after)
  txt = explain(L, res, target.name)
  if show_trace:
    txt += "\n\n" + trace(L, res)
  if csv_path:
    write_csv(L, res, csv_path)
  return txt


def bookmarks(route_spec: str, logs: str) -> list[tuple[str, float]]:
  """(segment name, t) of every bookmark (userBookmark / bookmarkButton; one per press) in the route's local rlogs."""
  from openpilot.tools.lib.logreader import LogReader
  out = []
  for seg in find_segments(route_spec, logs):
    t0, marks = None, []
    for m in LogReader(seg.path, sort_by_time=True):
      w = m.which()
      if w == "carState" and t0 is None:
        t0 = m.logMonoTime
      elif w in ("userBookmark", "bookmarkButton"):
        marks.append(m.logMonoTime)
    if t0 is None:
      continue
    last = None
    for mono in sorted(marks):
      tb = (mono - t0) / 1e9
      if last is None or tb - last > 1.0:
        out.append((seg.name, round(tb, 1)))
      last = tb
  return out


def main(argv=None) -> None:
  ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
  ap.add_argument("segment", nargs="?", help="<route>--<seg>, e.g. 00000156--85aa196382--1")
  ap.add_argument("time", nargs="?", help="seconds into the segment, e.g. +43.0")
  ap.add_argument("--bookmarks", metavar="ROUTE", help="report every bookmark of this route's local segments")
  ap.add_argument("--logs", default=DEFAULT_LOGS)
  ap.add_argument("--before", type=float, default=4.0)
  ap.add_argument("--after", type=float, default=2.0)
  ap.add_argument("--no-trace", action="store_true")
  ap.add_argument("--csv", help="write the window's rows here")
  a = ap.parse_args(argv)
  if a.bookmarks:
    marks = bookmarks(a.bookmarks, a.logs)
    if not marks:
      print(f"no bookmarks in the local segments of {a.bookmarks}")
    for k, (seg, tb) in enumerate(marks):
      # a bookmark is pressed after what it marks: the window reaches further back
      print(report(seg, tb, a.logs, max(a.before, BOOKMARK_BEFORE), min(a.after, 1.0), not a.no_trace,
                   a.csv.replace(".csv", f"_{k}.csv") if a.csv else None))
      print()
    return
  if not a.segment or a.time is None:
    ap.error("give <route>--<seg> and a time, or --bookmarks <route>")
  print(report(a.segment, float(a.time.lstrip("+")), a.logs, a.before, a.after, not a.no_trace, a.csv))


if __name__ == "__main__":
  sys.exit(main())
