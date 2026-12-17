"""FM Pilot: the Sunnylink Cruise "Accel" picker, read while driving. FM Pilot's key and values, so a choice made here means
the same on FM Pilot's fm-sync/evp branches and the other way round. Ported from FM Pilot c6f282951 (4015412138,
0955758650); FM Pilot's MPC picker (FM_LongMpcMode) is not ported: AdventurePilot's lead planner stays as it is.

Accel (FM_AccelBoostMode):
  Off            0, no boost: the model's acceleration as it comes (openpilot's curve slowdown still applies).
  EP: Set Speed  3, what EVPilot runs: comma's per-personality AccelBoost (openpilot #39248), then EVPilot's Set Speed
                 Assist (set_speed_assist.py).
  OP: Boost      5, the default and what AdventurePilot runs: comma's AccelBoost alone, as openpilot runs it.
  Model: Speed Boost  6, OP: Boost plus AdventurePilot's Model Speed Boost (speed_boost.py; AP 762cb1ae3 + c68b53455, Logan
                 Rossignol): the model cruises ModelSpeedBoost percent (5 / 10 / 15 / 20, default 10) faster than it picks,
                 between ModelSpeedBoostMinSpeed and ModelSpeedBoostMaxSpeed (mph, default 20-80); the set speed stays the
                 cap. On AdventurePilot ModelSpeedBoost is its own setting with 0 = Off; here this choice is the on/off, so
                 with any other choice the planner gives the boost a zero fraction (a stored 0 also means no boost).
Any other stored value reads as the default. Each accel mode starts clean when picked: nothing carries over from the other
(OP: Boost <-> Model: Speed Boost keep the personality boost running, it is the same in both; a speed boost in progress
when its choice is left for Off or OP: Boost scrubs out over several seconds as AdventurePilot's does when set to Off,
never adding acceleration; left for EP: Set Speed it is dropped at once, Set Speed Assist takes over from that speed).
The boosts only act on the model's request, so with "Use Legacy (Chill) Speed Control" on (the model left out) none applies.

Smoother Aggressive Personality (FM_AggressiveSmooth, off by default): the lead MPC's jerk cost on Aggressive is EVPilot's
0.75 instead of AdventurePilot's (upstream's) 0.5 (long_mpc.get_jerk_factor). Other personalities are unchanged.

Curve Speed (FM_CurveBoost): Off / Hold / Light Boost / AP Curve Speed Control, see fm_curve_boost.py.
"""
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.speed_boost import MAX_SPEED, MIN_SPEED, preset_fraction, speed_window
from openpilot.sunnypilot.selfdrive.controls.lib.fm_curve_boost import CURVE_OFF, read_curve_mode

PARAM_ACCEL = "FM_AccelBoostMode"
PARAM_AGGRESSIVE_SMOOTH = "FM_AggressiveSmooth"
ACCEL_OFF, ACCEL_EP_SET_SPEED, ACCEL_OP_BOOST, ACCEL_MODEL_SPEED_BOOST = 0, 3, 5, 6
ACCEL_MODES = (ACCEL_OFF, ACCEL_EP_SET_SPEED, ACCEL_OP_BOOST, ACCEL_MODEL_SPEED_BOOST)
OP_BOOST_MODES = (ACCEL_OP_BOOST, ACCEL_MODEL_SPEED_BOOST)  # the personality boost alone under the model's request
PARAM_SPEED_BOOST, PARAM_SPEED_BOOST_MIN, PARAM_SPEED_BOOST_MAX = "ModelSpeedBoost", "ModelSpeedBoostMinSpeed", "ModelSpeedBoostMaxSpeed"
ACCEL_DEFAULT = ACCEL_OP_BOOST
READ_PERIOD = 0.5  # s


def read_int(params: Params, key: str) -> int | None:
  try:
    value = params.get(key, return_default=True)
    return int(value) if value is not None else None
  except (TypeError, ValueError):
    return None


def parse_accel_mode(value) -> int:
  return value if value in ACCEL_MODES else ACCEL_DEFAULT


class FmEvpLongModes:
  def __init__(self, params: Params | None = None):
    self.params = params if params is not None else Params()
    self.frame = 0
    self.accel_mode = ACCEL_DEFAULT
    self.aggressive_smooth = False
    self.curve_mode = CURVE_OFF
    self.speed_boost_fraction = 0.0  # 0 unless the Accel picker is on Model: Speed Boost
    self.speed_boost_window = (MIN_SPEED, MAX_SPEED)  # m/s
    self.read()

  def read(self) -> None:
    self.accel_mode = parse_accel_mode(read_int(self.params, PARAM_ACCEL))
    self.aggressive_smooth = self.params.get_bool(PARAM_AGGRESSIVE_SMOOTH)
    self.curve_mode = read_curve_mode(self.params)
    if self.accel_mode == ACCEL_MODEL_SPEED_BOOST:
      self.speed_boost_fraction = preset_fraction(read_int(self.params, PARAM_SPEED_BOOST))
      self.speed_boost_window = speed_window(read_int(self.params, PARAM_SPEED_BOOST_MIN), read_int(self.params, PARAM_SPEED_BOOST_MAX))
    else:
      self.speed_boost_fraction = 0.0

  def update(self) -> None:
    self.frame += 1
    if self.frame % round(READ_PERIOD / DT_MDL) == 0:
      self.read()
