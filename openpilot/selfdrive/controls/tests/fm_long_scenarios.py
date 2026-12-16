"""FM Pilot: synthetic closed-loop scenarios for the longitudinal planner and longcontrol, used to show that the FM Pilot
longitudinal options (Accel picker, Set Speed Assist, Aggressive smoothing, Curve Speed, Camera Curve Speed, Soft Final
Stop and its feedback candidate, Speed Limit control) leave AdventurePilot's output unchanged at their defaults.

The golden file (fm_long_defaults_golden.json) was written by the untouched AdventurePilot planner and longcontrol
(fm-ap-dev-src f65d7ca3cd) with every param at its default. Regenerate only from an untouched tree:
  python -m openpilot.selfdrive.controls.tests.fm_long_scenarios --regen
"""
import json
import math
import os
import sys

import numpy as np

from opendbc.car import structs
from opendbc.car.rivian.interface import CarInterface
from opendbc.car.rivian.values import CAR
from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.modeld.constants import ModelConstants

GOLDEN = os.path.join(os.path.dirname(__file__), "fm_long_defaults_golden.json")
T = np.array(ModelConstants.T_IDXS)

AGGRESSIVE, STANDARD, RELAXED = 0, 1, 2


class FakeSM(dict):
  """The SubMaster surface the planner reads: every service alive, valid and fresh."""
  class _AllTrue(dict):
    def __missing__(self, key):
      return True

  def __init__(self, msgs, frame):
    super().__init__(msgs)
    self.frame = frame
    self.valid = self._AllTrue()
    self.alive = self._AllTrue()
    self.seen = self._AllTrue()
    self.updated = self._AllTrue()
    mono = int(1e9 * (1000. + frame * DT_MDL))
    self.logMonoTime = dict.fromkeys(msgs, mono)
    self.recv_time = dict.fromkeys(msgs, mono * 1e-09)

  def all_checks(self, service_list=None):
    return True


def rivian_cp(openpilot_long=True):
  CP = CarInterface.get_non_essential_params(CAR.RIVIAN_R1)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.RIVIAN_R1)
  CP.openpilotLongitudinalControl = openpilot_long
  return CP, CP_SP


# Each scenario: duration, initial speed, set speed (m/s), personality, and functions of (t, v) for the model's accel,
# the predicted lateral accel of the path ahead, the lead, and the Rivian camera lane curvature.
SCENARIOS = {
  "cruise_aggressive_boost": {"duration": 14., "v0": 18., "v_cruise": 30., "personality": AGGRESSIVE,
                                  "model_a": lambda t, v: 0.4 if v < 27. else 0.0},
  "curve_slowdown_standard": {"duration": 14., "v0": 22., "v_cruise": 26., "personality": STANDARD,
                                  "model_a": lambda t, v: 0.1, "lat": lambda t, v: 3.1 if 3. < t < 9. else 0.4},
  "gentle_curve_with_camera": {"duration": 14., "v0": 26., "v_cruise": 30., "personality": STANDARD,
                                   "model_a": lambda t, v: -0.2 if 4. < t < 10. else 0.15, "lat": lambda t, v: 1.3 if 4. < t < 10. else 0.,
                                   "camera_k": lambda t, v: 2.0 / max(v, 1.) ** 2 if 4. < t < 10. else 0.},
  "lead_brakes_to_stop": {"duration": 18., "v0": 20., "v_cruise": 27., "personality": STANDARD,
                              "model_a": lambda t, v: 0.2 if t < 6. else -1.2,
                              "model_stop": lambda t, v: t > 11.,
                              "lead": {"d0": 45., "v": lambda t: max(0., 16. - 2.0 * max(0., t - 2.))}},
  "speed_limit_below_set_speed": {"duration": 12., "v0": 27., "v_cruise": 31., "personality": RELAXED,
                                      "model_a": lambda t, v: 0.2, "speed_limit": 20.},
  "model_brakes_low_speed_stop": {"duration": 12., "v0": 8., "v_cruise": 20., "personality": AGGRESSIVE,
                                      "model_a": lambda t, v: -0.8 if v > 0.2 else -0.2, "model_stop": lambda t, v: v < 1.5},
}


def _model(sc, t, v, laneChangeState=0):
  a = float(sc["model_a"](t, v))
  lat = float(sc.get("lat", lambda t, v: 0.)(t, v))
  model = log.ModelDataV2.new_message()
  vel = np.maximum(v + a * T, 0.)
  model.position.t = T.tolist()
  model.position.x = np.concatenate([[0.], np.cumsum(0.5 * (vel[:-1] + vel[1:]) * np.diff(T))]).tolist()
  model.velocity.x = vel.tolist()
  model.orientationRate.z = (lat / np.maximum(vel, 1.)).tolist()
  model.action.desiredAcceleration = a
  model.action.shouldStop = bool(sc.get("model_stop", lambda t, v: False)(t, v))
  model.meta.laneChangeState = laneChangeState
  leads = model.init('leadsV3', len(ModelConstants.LEAD_T_OFFSETS))
  for lead in leads:
    lead.prob = 0.
    lead.t = ModelConstants.LEAD_T_IDXS
    lead.x = [0.] * len(ModelConstants.LEAD_T_IDXS)
    lead.v = [0.] * len(ModelConstants.LEAD_T_IDXS)
    lead.a = [0.] * len(ModelConstants.LEAD_T_IDXS)
  return model


def messages(sc, t, v, a, x, x_lead, extra=None):
  lead = sc.get("lead")
  radar = log.RadarState.new_message()
  if lead is not None:
    v_lead = lead["v"](t)
    radar.leadOne = log.RadarState.LeadData.new_message(present=True, dRel=float(x_lead - x), vLead=float(v_lead), vRel=float(v_lead - v),
                                                        aLeadK=0., aLeadTau=1.5, modelProb=0.9)
  v_cruise_kph = sc["v_cruise"] * CV.MS_TO_KPH
  cs = structs.CarState(vEgo=v, aEgo=a, vEgoCluster=v, standstill=v < 0.01, vCruise=v_cruise_kph, vCruiseCluster=v_cruise_kph)
  cc = structs.CarControl(enabled=True, longActive=True)
  sd = log.SelfdriveState.new_message(enabled=True, personality=sc["personality"])
  ctrl = log.ControlsState.new_message(longControlState='pid')
  cs_sp = custom.CarStateSP.new_message(speedLimit=float(sc.get("speed_limit", 0.)))
  fm = custom.FmCarState.new_message()
  k = float(sc.get("camera_k", lambda t, v: 0.)(t, v))
  fm.rivianLanesFresh = True
  fm.rivianLeftSeen = fm.rivianRightSeen = True
  fm.rivianLeftCurvature = fm.rivianRightCurvature = k
  fm.rivianLeftOffset, fm.rivianRightOffset = -1.8, 1.8
  msgs = {
    'carState': cs, 'carControl': cc, 'selfdriveState': sd, 'controlsState': ctrl, 'radarState': radar,
    'modelV2': _model(sc, t, v), 'vehicleParameters': log.VehicleParameters.new_message(),
    'liveMapDataSP': custom.LiveMapDataSP.new_message(), 'carStateSP': cs_sp, 'selfdriveStateSP': custom.SelfdriveStateSP.new_message(),
    'gpsLocation': log.GpsLocationData.new_message(), 'gpsLocationExternal': log.GpsLocationData.new_message(),
    'fmCarState': fm,
  }
  if extra:
    msgs.update(extra)
  return msgs


def run_planner(name, planner_factory=None, sc_override=None, record=None):
  """Closed loop: the plant follows the planner's aTarget. Returns per-frame outputs; record(planner) -> dict adds more."""
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  sc = dict(SCENARIOS[name], **(sc_override or {}))
  CP, CP_SP = rivian_cp()
  planner = planner_factory(CP, CP_SP, sc) if planner_factory else LongitudinalPlanner(CP, CP_SP, init_v=sc["v0"])
  v, a, x = sc["v0"], 0., 0.
  x_lead = sc["lead"]["d0"] if sc.get("lead") else 0.
  out = {"aTarget": [], "shouldStop": [], "v": [], "speeds5": [], "source": [], "spSource": [], "spVTarget": []}
  n = int(round(sc["duration"] / DT_MDL))
  for i in range(n):
    t = i * DT_MDL
    sm = FakeSM(messages(sc, t, v, a, x, x_lead), i)
    planner.update(sm)
    a_out = float(planner.output_a_target)
    out["aTarget"].append(a_out)
    out["shouldStop"].append(bool(planner.output_should_stop))
    out["v"].append(v)
    out["speeds5"].append(float(planner.v_desired_trajectory[5]))
    out["source"].append(int(planner.mpc.source))
    out["spSource"].append(int(planner.source))
    out["spVTarget"].append(float(min(planner.output_v_target, 1e3)))
    for k, val in (record(planner) if record else {}).items():
      out.setdefault(k, []).append(val)
    a_plant = min(-0.5, a_out) if planner.output_should_stop else a_out
    v = max(0., v + a_plant * DT_MDL)
    a = a_plant if v > 0. else 0.
    x += v * DT_MDL
    if sc.get("lead"):
      x_lead += sc["lead"]["v"](t) * DT_MDL
  return out


LONGCONTROL_SCENARIOS = {
  # the plan eases to a stop; the truck's brakes follow the request with a little lag
  "soft_approach_stop": {"v0": 3.0, "a_plan": lambda t, v: -0.6 if v > 0.4 else -0.25, "stop_at": 0.35, "duration": 10.},
  "firm_stop": {"v0": 4.0, "a_plan": lambda t, v: -1.4, "stop_at": 0.3, "duration": 6.},
}


def run_longcontrol(name, setup=None):
  CP, CP_SP = rivian_cp()
  LoC = LongControl(CP, CP_SP)
  if setup:
    setup(LoC)
  sc = LONGCONTROL_SCENARIOS[name]
  v, a = sc["v0"], 0.
  out = {"accel": [], "state": []}
  for i in range(int(round(sc["duration"] / DT_CTRL))):
    t = i * DT_CTRL
    a_plan = sc["a_plan"](t, v)
    cs = structs.CarState(vEgo=v, aEgo=a, standstill=v < 0.01)
    should_stop = v < sc["stop_at"]
    accel = float(LoC.update(True, cs, a_plan, should_stop, (-3.5, 2.0)))
    out["accel"].append(accel)
    out["state"].append(int(LoC.long_control_state))
    a += (min(accel, 0.) - 0.3 - a) * 0.1 if v > 0. else -a  # brakes ~0.3 harder than asked, first-order lag
    v = max(0., v + a * DT_CTRL)
  return out


def all_outputs():
  return {"planner": {name: run_planner(name) for name in SCENARIOS},
          "longcontrol": {name: run_longcontrol(name) for name in LONGCONTROL_SCENARIOS}}


def compare(a, b, tol=1e-6):
  """Largest absolute difference between two output dicts (nan-free floats, bools and ints), over b's keys."""
  worst = 0.
  for k in b:
    x, y = np.asarray(a[k], dtype=float), np.asarray(b[k], dtype=float)
    assert x.shape == y.shape, k
    worst = max(worst, float(np.max(np.abs(x - y))) if len(x) else 0.)
  return worst


if __name__ == "__main__" and "--regen" in sys.argv:
  from openpilot.common.prefix import OpenpilotPrefix
  with OpenpilotPrefix(shared_download_cache=True):
    data = all_outputs()
  assert all(math.isfinite(v) for sc in data["planner"].values() for v in sc["aTarget"])
  def rounded(o):
    if isinstance(o, dict):
      return {k: rounded(v) for k, v in o.items()}
    if isinstance(o, list):
      return [rounded(v) for v in o]
    return round(o, 7) if isinstance(o, float) else o
  with open(GOLDEN, "w") as f:
    json.dump(rounded(data), f, separators=(",", ":"))
  print("wrote", GOLDEN)
