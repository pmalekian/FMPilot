"""FM Pilot (fm-evp-dev): two Sunnylink Cruise pickers, both read while driving. They use FM Pilot's keys and values, so a
choice made here means the same on FM Pilot's branches and the other way round.

MPC (FM_LongMpcMode):
  0 EP MPC   EVPilot's lead MPC unchanged: the radar lead extrapolated from its current acceleration, 10 QP iterations
             (the default).
  1 OP MPC   openpilot #39445 (7837414, Nov 28, 2026, Armand du Parc Locmaria, MIT): the model's predicted lead
             acceleration fused with the radar's, with a smooth fall-back to the radar-only trajectory when that one needs
             hard braking, 20 QP iterations. The code is in longitudinal_mpc_lib/long_mpc.py. EVPilot's stop distance stays
             at the stock 6 m (FM's 5.5 m floor for OP MPC is not needed here).

Accel (FM_AccelBoostMode):
  Off            0, FM's "Off": no boost, the model's acceleration as it comes (openpilot's curve slowdown still applies).
  EP: Set Speed  What EVPilot runs (the default, and every value but 0 and 5): comma's per-personality AccelBoost
                 (openpilot #39248, which upstream put in place of the gas-override boost #39015), then Set Speed
                 Assist. Stored as 3, FM's "EVP Set Speed". EVPilot's own SetSpeedAssist toggle is not read: this picker
                 replaces it.
  OP: Boost      5, FM's "OP Personality": comma's AccelBoost alone, as openpilot runs it.
Both boosts are held off in curves by openpilot's CurveSpeed, whose slowdown the planner now adds for every mode, unless
Boost in Curves (FM_CurveBoost, fm_curve_boost.py) says otherwise.
Each accel mode starts clean when picked: nothing carries over from the other.
"""
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import MPC_MODE_DEFAULT, MPC_MODE_OP
from openpilot.sunnypilot.selfdrive.controls.lib.fm_curve_boost import CURVE_OFF, PARAM_CURVE_BOOST, parse_curve_mode

PARAM_MPC = "FM_LongMpcMode"
PARAM_ACCEL = "FM_AccelBoostMode"
ACCEL_OFF, ACCEL_EP_SET_SPEED, ACCEL_OP_BOOST = 0, 3, 5
READ_PERIOD = 0.5  # s


def _read_int(params: Params, key: str) -> int | None:
  try:
    value = params.get(key, return_default=True)
    return int(value) if value is not None else None
  except (TypeError, ValueError):
    return None


def parse_mpc_mode(value) -> int:
  return MPC_MODE_OP if value == MPC_MODE_OP else MPC_MODE_DEFAULT


def parse_accel_mode(value) -> int:
  return value if value in (ACCEL_OFF, ACCEL_OP_BOOST) else ACCEL_EP_SET_SPEED


class FmEvpLongModes:
  def __init__(self, params: Params | None = None):
    self.params = params if params is not None else Params()
    self.frame = 0
    self.mpc_mode = MPC_MODE_DEFAULT
    self.accel_mode = ACCEL_EP_SET_SPEED
    self.curve_mode = CURVE_OFF
    self.read()

  def read(self) -> None:
    self.mpc_mode = parse_mpc_mode(_read_int(self.params, PARAM_MPC))
    self.accel_mode = parse_accel_mode(_read_int(self.params, PARAM_ACCEL))
    self.curve_mode = parse_curve_mode(_read_int(self.params, PARAM_CURVE_BOOST))

  def update(self) -> None:
    self.frame += 1
    if self.frame % round(READ_PERIOD / DT_MDL) == 0:
      self.read()
