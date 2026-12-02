"""FM Pilot MPC picker (FM_LongMpcMode, Cruise > MPC, Default MPC by default).

fm-dev-tq (Frankie, Dec 1 2026): no picker and no gap settings in the UI. With LOCKED on, OP MPC always runs with stock
gaps (6.0 m, unlinked, 0 %), whatever FM_LongMpcMode, SPStopDistance* / SPFollowingTimeOffset or FM_OpMpc* hold. Tests
turn LOCKED off to check fm-dev-sync's picker, which the rest of this note describes.

Default MPC (0): the lead MPC FM always ran: the radar lead extrapolated from its current acceleration, 10 QP iterations.
OP MPC (1): openpilot #39445 (7837414, Nov 28, 2026, Armand du Parc Locmaria, MIT): the model's predicted lead acceleration
over the next 10 s, with the radar's measured acceleration as a residual that fades over ~2 s, a smooth fall-back to the
radar-only trajectory when that one needs hard braking, and 20 QP iterations. The model is used only for a lead the
camera is over 50% sure of, as upstream. FM differences: the fall-back is judged against the stop distance in force
(Minimum Stop Distance / Link to Personality) instead of the fixed 6 m, and a lead Smooth Lead Handoffs is holding
through a radar dropout uses the radar-only trajectory.

The setting can change while driving: plannerd reads it every 0.5 s and the MPC switches on its next frame.
The MPC code itself is in selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py.

Gap settings, one set per MPC (read once per drive, when plannerd starts):
- Default MPC: sunnypilot's Minimum Stop Distance 4.5-6.0 m (SPStopDistance), Link Stop Distance to Personality
  (SPStopDistancePersonality) and Following Distance Offset -20..+20 % (SPFollowingTimeOffset), as before.
- OP MPC: its own OP MPC Minimum Stop Distance 5.5-6.0 m (FM_OpMpcStopDistance), Link (FM_OpMpcStopDistancePersonality)
  and Following Distance Offset 0..+20 % (FM_OpMpcFollowingTimeOffset). The floors are enforced here, whatever is stored:
  with comma's #39445 wrong-prediction maneuvers, OP MPC at 5.0 m kept only 0.58 m in the worst case and at 4.5 m it hit
  the lead, while 5.5 m kept 1.10 m (stock 6.0 m: 1.61 m); a -20 % offset cost about another 0.5 m everywhere.
Switching to OP MPC while driving applies OP MPC's set at once. Switching back to Default MPC keeps OP MPC's set until
the next drive, so Default MPC's closer gaps never come in mid-drive.
"""
from dataclasses import dataclass

from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import MPC_MODE_DEFAULT, MPC_MODE_OP
from openpilot.sunnypilot.selfdrive.controls.lib.fm_radar import HOLD

PARAM_MODE = "FM_LongMpcMode"
# (stop distance, link to personality, following distance offset) keys, and their limits in tenths of a metre / %
DEFAULT_GAP_KEYS = ("SPStopDistance", "SPStopDistancePersonality", "SPFollowingTimeOffset")
OP_GAP_KEYS = ("FM_OpMpcStopDistance", "FM_OpMpcStopDistancePersonality", "FM_OpMpcFollowingTimeOffset")
DEFAULT_STOP_LIMITS, DEFAULT_OFFSET_LIMITS = (30, 60), (-20, 20)  # sunnypilot's own clamp
OP_STOP_LIMITS, OP_OFFSET_LIMITS = (55, 60), (0, 20)
MODES = (MPC_MODE_DEFAULT, MPC_MODE_OP)
READ_PERIOD = 0.5  # s
LOCKED = True  # fm-dev-tq: OP MPC with LOCKED_GAPS, no settings read


@dataclass(frozen=True)
class GapSettings:
  stop_distance: float  # m, the reduced stop distance (applies at cruise <= 50 kph; 6.0 = stock)
  personality_linked: bool
  t_follow_offset_pct: int


LOCKED_GAPS = GapSettings(6.0, False, 0)  # fm-dev-tq: stock


def _clamp(value, limits):
  return max(limits[0], min(limits[1], int(value)))


def read_gap_settings(params: Params, mode: int) -> GapSettings:
  keys, stop_limits, offset_limits = ((OP_GAP_KEYS, OP_STOP_LIMITS, OP_OFFSET_LIMITS) if mode == MPC_MODE_OP else
                                      (DEFAULT_GAP_KEYS, DEFAULT_STOP_LIMITS, DEFAULT_OFFSET_LIMITS))
  stop_key, link_key, offset_key = keys
  try:
    stop = _clamp(params.get(stop_key, return_default=True), stop_limits)
    linked = params.get_bool(link_key)
    offset = _clamp(params.get(offset_key, return_default=True), offset_limits)
  except Exception:
    stop, linked, offset = 60, False, 0  # stock
  return GapSettings(stop / 10.0, linked, offset)


def apply_gap_settings(mpc, gaps: GapSettings) -> None:
  mpc.stop_distance = gaps.stop_distance
  mpc.personality_linked = gaps.personality_linked
  mpc.t_follow_offset_pct = gaps.t_follow_offset_pct


class FmLongMpcMode:
  def __init__(self, params: Params | None = None):
    self.params = params if params is not None else Params()
    self.frame = 0
    self.mode = MPC_MODE_DEFAULT
    self.read()
    # both sets are read once, at the start of the drive (as sunnypilot's planner always read them)
    if LOCKED:
      self.default_gaps = self.op_gaps = LOCKED_GAPS
    else:
      self.default_gaps = read_gap_settings(self.params, MPC_MODE_DEFAULT)
      self.op_gaps = read_gap_settings(self.params, MPC_MODE_OP)
    self.op_used = self.mode == MPC_MODE_OP

  @property
  def gaps(self) -> GapSettings:
    """OP MPC's set once OP MPC has run this drive, Default MPC's otherwise."""
    return self.op_gaps if self.op_used else self.default_gaps

  def read(self):
    if LOCKED:
      self.mode = MPC_MODE_OP
      return
    try:
      mode = self.params.get(PARAM_MODE, return_default=True)
    except Exception:
      mode = MPC_MODE_DEFAULT
    self.mode = mode if mode in MODES else MPC_MODE_DEFAULT

  def update(self) -> int:
    self.frame += 1
    if self.frame % round(READ_PERIOD / DT_MDL) == 0:
      self.read()
    self.op_used = self.op_used or self.mode == MPC_MODE_OP
    return self.mode


def lead_bridge(sm) -> tuple[bool, bool]:
  """Per lead (leadOne, leadTwo): Smooth Lead Handoffs is holding it through a radar dropout (fmRadarLead phase hold).
  radard sends fmRadarLead right after radarState, so this is the same frame's (rarely the one before)."""
  try:
    decisions = sm['fmRadarLead'].decisions
  except (KeyError, AttributeError):
    return False, False
  if len(decisions) != 2:
    return False, False
  return decisions[0].phase == HOLD, decisions[1].phase == HOLD
