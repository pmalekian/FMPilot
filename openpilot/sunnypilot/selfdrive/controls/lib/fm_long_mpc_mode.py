"""FM Pilot MPC picker (FM_LongMpcMode, Cruise > MPC, Default MPC by default).

Default MPC (0): the lead MPC FM always ran: the radar lead extrapolated from its current acceleration, 10 QP iterations.
OP MPC (1): openpilot #39445 (7837414, Nov 28, 2026, Armand du Parc Locmaria, MIT): the model's predicted lead acceleration
over the next 10 s, with the radar's measured acceleration as a residual that fades over ~2 s, a smooth fall-back to the
radar-only trajectory when that one needs hard braking, and 20 QP iterations. The model is used only for a lead the
camera is over 50% sure of, as upstream. FM differences: the fall-back is judged against the stop distance in force
(Minimum Stop Distance / Link to Personality) instead of the fixed 6 m, and a lead Smooth Lead Handoffs is holding
through a radar dropout uses the radar-only trajectory.

The setting can change while driving: plannerd reads it every 0.5 s and the MPC switches on its next frame.
The MPC code itself is in selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py.
"""
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import MPC_MODE_DEFAULT, MPC_MODE_OP
from openpilot.sunnypilot.selfdrive.controls.lib.fm_radar import HOLD

PARAM_MODE = "FM_LongMpcMode"
MODES = (MPC_MODE_DEFAULT, MPC_MODE_OP)
READ_PERIOD = 0.5  # s


class FmLongMpcMode:
  def __init__(self, params: Params | None = None):
    self.params = params if params is not None else Params()
    self.frame = 0
    self.mode = MPC_MODE_DEFAULT
    self.read()

  def read(self):
    try:
      mode = self.params.get(PARAM_MODE, return_default=True)
    except Exception:
      mode = MPC_MODE_DEFAULT
    self.mode = mode if mode in MODES else MPC_MODE_DEFAULT

  def update(self) -> int:
    self.frame += 1
    if self.frame % round(READ_PERIOD / DT_MDL) == 0:
      self.read()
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
