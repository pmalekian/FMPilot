"""FM Pilot: the Sunnylink Cruise "Accel" picker, read while driving. FM Pilot's key and values, so a choice made here means
the same on FM Pilot's fm-sync/evp branches and the other way round. Ported from FM Pilot c6f282951 (4015412138,
0955758650); FM Pilot's MPC picker (FM_LongMpcMode) is not ported: AdventurePilot's lead planner stays as it is.

Accel (FM_AccelBoostMode):
  Off            0, no boost: the model's acceleration as it comes (openpilot's curve slowdown still applies).
  EP: Set Speed  3, what EVPilot runs: comma's per-personality AccelBoost (openpilot #39248), then EVPilot's Set Speed
                 Assist (set_speed_assist.py).
  OP: Boost      5, the default and what AdventurePilot runs: comma's AccelBoost alone, as openpilot runs it.
Any other stored value reads as the default. Each accel mode starts clean when picked: nothing carries over from the other.
The boosts only act on the model's request, so with "Use Legacy (Chill) Speed Control" on (the model left out) none applies.

Smoother Aggressive Personality (FM_AggressiveSmooth, off by default): the lead MPC's jerk cost on Aggressive is EVPilot's
0.75 instead of AdventurePilot's (upstream's) 0.5 (long_mpc.get_jerk_factor). Other personalities are unchanged.

Curve Speed (FM_CurveBoost): Off / Hold / Light Boost / AP Curve Speed Control, see fm_curve_boost.py.
"""
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.fm_curve_boost import CURVE_OFF, read_curve_mode

PARAM_ACCEL = "FM_AccelBoostMode"
PARAM_AGGRESSIVE_SMOOTH = "FM_AggressiveSmooth"
ACCEL_OFF, ACCEL_EP_SET_SPEED, ACCEL_OP_BOOST = 0, 3, 5
ACCEL_DEFAULT = ACCEL_OP_BOOST
READ_PERIOD = 0.5  # s


def read_int(params: Params, key: str) -> int | None:
  try:
    value = params.get(key, return_default=True)
    return int(value) if value is not None else None
  except (TypeError, ValueError):
    return None


def parse_accel_mode(value) -> int:
  return value if value in (ACCEL_OFF, ACCEL_EP_SET_SPEED, ACCEL_OP_BOOST) else ACCEL_DEFAULT


class FmEvpLongModes:
  def __init__(self, params: Params | None = None):
    self.params = params if params is not None else Params()
    self.frame = 0
    self.accel_mode = ACCEL_DEFAULT
    self.aggressive_smooth = False
    self.curve_mode = CURVE_OFF
    self.read()

  def read(self) -> None:
    self.accel_mode = parse_accel_mode(read_int(self.params, PARAM_ACCEL))
    self.aggressive_smooth = self.params.get_bool(PARAM_AGGRESSIVE_SMOOTH)
    self.curve_mode = read_curve_mode(self.params)

  def update(self) -> None:
    self.frame += 1
    if self.frame % round(READ_PERIOD / DT_MDL) == 0:
      self.read()
