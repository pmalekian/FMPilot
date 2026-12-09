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
  Off            0, FM's "Off": no boost, the model's acceleration as it comes.
  EP: Set Speed  EVPilot's two boosts together (the default, and every value but 0 and 5): its gas-override boost
                 (openpilot #39015) and Set Speed Assist. Stored as 3, FM's "EVP Set Speed". EVPilot's own SetSpeedAssist
                 toggle is gone: this picker replaces it.
  OP: Boost      5, FM's "OP Personality": openpilot #39248's per-personality AccelBoost (op_accel_boost.py, unchanged),
                 fed as openpilot feeds it, instead of both EVPilot boosts (openpilot #39248 replaced #39015 the same way).
                 Held off in curves through openpilot's CurveSpeed, as openpilot; the curve offset itself is not added.
Each accel mode starts clean when picked: nothing carries over from the other.
"""
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import MPC_MODE_DEFAULT, MPC_MODE_OP
from openpilot.sunnypilot.selfdrive.controls.lib.op_accel_boost import AccelBoost as OpAccelBoost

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
    self.read()

  def read(self) -> None:
    self.mpc_mode = parse_mpc_mode(_read_int(self.params, PARAM_MPC))
    self.accel_mode = parse_accel_mode(_read_int(self.params, PARAM_ACCEL))

  def update(self) -> None:
    self.frame += 1
    if self.frame % round(READ_PERIOD / DT_MDL) == 0:
      self.read()


class OpBoost:
  """openpilot #39248's AccelBoost fed as openpilot's planner feeds it: curve_offset from openpilot's CurveSpeed on the
  model's plan and vehicleParameters.roll, reset() whenever the planner resets its state. A plan without matching times
  (real modelV2 always has them) or an unknown personality adds nothing instead of raising."""
  def __init__(self):
    self.op = OpAccelBoost()
    self.curve_speed = CurveSpeed(DT_MDL)
    self.applied = 0.0

  def reset(self) -> None:
    self.op.reset()
    self.curve_speed.reset()
    self.applied = 0.0

  def update(self, sm, output_a_target_e2e: float) -> float:
    model = sm['modelV2']
    pos = model.position
    if len(pos.x) and (len(pos.t) != len(pos.x) or pos.t[-1] <= 0.0):
      self.reset()
      return output_a_target_e2e
    try:
      roll = float(sm['vehicleParameters'].roll)
    except (KeyError, AttributeError):
      roll = 0.0
    curve_offset = self.curve_speed.update(model, roll)
    try:
      out = float(self.op.update(sm, output_a_target_e2e, curve_offset))
    except NotImplementedError:
      out = output_a_target_e2e
    self.applied = out - output_a_target_e2e
    return out
