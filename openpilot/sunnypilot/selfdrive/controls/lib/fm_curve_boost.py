"""FM Pilot Curve Speed (FM_CurveBoost, Sunnylink Cruise "Curve Speed", read while driving): ONE dropdown for what slows or
boosts the truck in curves, only one active at a time. FM Pilot's "Boost in Curves" (c6f282951, FM original) with its
values 0-2 kept, plus 3 for AdventurePilot's Curve Speed Control. "Predicted lateral acceleration" is openpilot's
CurveSpeed measure (curve_speed.py): the highest |v * yaw rate - g * roll| on the model's plan in the next 6 s.

  0 Off (default)  openpilot as is (#39307, #39248): from 2.8 m/s² predicted the planner slows 0.5 m/s² and the
                   personality boost stops. The boost also stops whenever the model's plan is not running ahead of the
                   current speed, which in curves is most of the time (66-92 % of curve frames on Frankie's drives).
  1 Hold           FM Pilot's old "Hold Boost in Curves": the boost as Off (none from 2.8), but no extra slowdown; the
                   model's own curve speed stands. A backstop still slows 0.5 m/s² from 3.2 m/s² predicted.
  2 Light Boost    Hold, plus part of the boost (LIGHT_GATE of it) in gentle road curves even when the model's plan holds
                   or slightly lowers speed: full between 1.0 and 1.5 m/s² predicted, fading to none at 2.0, only above
                   ~25 mph, with no lead, no blinker and the model not braking. Never less boost than Off.
  3 AP Curve Speed Control
                   AdventurePilot's Curve Speed Control (smart_cruise_control/curve_speed_controller.py, its feedforward
                   speed profile, and lateral_load_governor.py), with openpilot's curve slowdown and boost as in Off: what
                   AdventurePilot does with its Curve Speed Control toggle on. This dropdown replaces that toggle: AP's
                   two controllers ask ap_curve_speed_control_enabled() instead of reading CurveSpeedControl, so the
                   modes can't combine and no process has to keep two params in step. CurveSpeedControl stays declared
                   but no longer turns anything on.

Limits from Frankie's drives (Dec 15, 2026, 1067 segments): the realised peak runs ~0.2-0.4 m/s² above the prediction;
his own p95 / p99 per-curve peaks at 25-45 mph are 2.64 / 3.24, at 45-65 mph 2.22 / 2.93. A half aggressive boost
(+0.15 m/s²) into a 2.0 curve adds ~6 % lateral acceleration.

Set Speed Assist (EP: Set Speed) keeps openpilot's 2.8 curve check in every mode. With Smart Cruise Control vision on,
sunnypilot turns openpilot's slowdown off (curves are SCC's job); Hold and Light Boost then skip the backstop too.
"""
import numpy as np

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY, CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import PLAN_GATE, AccelBoost, get_accel_boost
from openpilot.selfdrive.controls.lib.curve_speed import LOOKAHEAD_TIME, MAX_ACCEL_OFFSET, MAX_LAT_ACCEL, MAX_OFFSET_JERK

PARAM_CURVE_BOOST = "FM_CurveBoost"
CURVE_OFF, CURVE_HOLD, CURVE_LIGHT, CURVE_AP_CSC = 0, 1, 2, 3

BACKSTOP_LAT_ACCEL = 3.2  # m/s² predicted: Hold and Light Boost slow 0.5 m/s² from here
LIGHT_GATE = 0.5          # share of the personality boost Light Boost allows in a gentle curve
LIGHT_LAT_BP = [0.8, 1.0, 1.5, 2.0]  # m/s² predicted: a curve from 1.0, full Light Boost to 1.5, none from 2.0
LIGHT_LAT_V = [0.0, 1.0, 1.0, 0.0]
LIGHT_SPEED_BP = [20 * CV.MPH_TO_MS, 25 * CV.MPH_TO_MS]  # road curves, not intersection turns
LIGHT_MODEL_BRAKING = -0.5  # m/s², the model braking harder than this for the curve gets no boost


def parse_curve_mode(value) -> int:
  return value if value in (CURVE_HOLD, CURVE_LIGHT, CURVE_AP_CSC) else CURVE_OFF


def read_curve_mode(params) -> int:
  try:
    value = params.get(PARAM_CURVE_BOOST, return_default=True)
  except (TypeError, ValueError):
    value = None
  return parse_curve_mode(value)


def ap_curve_speed_control_enabled(params) -> bool:
  """AdventurePilot's Curve Speed Control and its lateral-load governor run only with the dropdown on it."""
  return read_curve_mode(params) == CURVE_AP_CSC


def predicted_lat_accel(model, roll: float) -> float:
  """openpilot CurveSpeed's measure: the highest |lateral acceleration| on the model's plan within its 6 s lookahead."""
  peak = 0.0
  for t, v, yaw_rate in zip(model.position.t, model.velocity.x, model.orientationRate.z, strict=False):
    if t >= LOOKAHEAD_TIME:
      break
    peak = max(peak, abs(v * yaw_rate - ACCELERATION_DUE_TO_GRAVITY * roll))
  return peak


class _Offset:
  """openpilot CurveSpeed's -0.5 m/s² offset with its jerk limit, from a given predicted lateral acceleration."""
  def __init__(self, threshold: float, dt: float):
    self.threshold, self.step, self.x = threshold, MAX_OFFSET_JERK * dt, 0.0

  def update(self, lat_accel: float) -> float:
    target = -MAX_ACCEL_OFFSET if lat_accel >= self.threshold else 0.0
    self.x = float(np.clip(target, self.x - self.step, self.x + self.step))
    return self.x


class CurveAccelBoost(AccelBoost):
  """openpilot's AccelBoost (#39248) with a floor under its plan-ahead gate. gate_floor 0 is openpilot's boost exactly."""
  def update(self, sm, output_a_target_e2e, curve_offset, gate_floor: float = 0.0):
    bias, gain = get_accel_boost(sm['selfdriveState'].personality)
    pos = sm['modelV2'].position
    plan_ahead = pos.x[-1] / pos.t[-1] - max(sm['carState'].vEgo, 1.0) if len(pos.x) else PLAN_GATE[0]
    self.plan_ahead_filter.update(plan_ahead)
    gate = max(float(np.interp(self.plan_ahead_filter.x, PLAN_GATE, [0.0, 1.0])), gate_floor) if curve_offset == 0.0 else 0.0
    self.bias_filter.x = min(self.bias_filter.x, bias * gate)
    self.bias_filter.update(bias * gate)
    gas_boost = gate * gain * max(output_a_target_e2e, 0.0)
    return output_a_target_e2e + gas_boost + self.bias_filter.x


class FmCurveBoost:
  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.lat_accel = 0.0
    self.curve = _Offset(MAX_LAT_ACCEL, dt)  # openpilot's 2.8 m/s² curve, also with SCC vision on
    self.backstop = _Offset(BACKSTOP_LAT_ACCEL, dt)
    self.slow_offset = 0.0          # added to the model's accel
    self.boost_curve_offset = 0.0   # what the boost sees as the curve slowdown (non-zero: no boost)
    self.gate_floor = 0.0           # Light Boost's floor under the boost's plan-ahead gate
    self.assist_curve_offset = 0.0  # what Set Speed Assist sees (non-zero: off)

  def reset(self) -> None:
    self.curve.x = self.backstop.x = 0.0
    self.gate_floor = 0.0

  def light_gate(self, sm) -> float:
    cs, model, lead = sm['carState'], sm['modelV2'], sm['radarState'].leadOne.present
    if lead or cs.leftBlinker or cs.rightBlinker or model.action.shouldStop or model.action.desiredAcceleration < LIGHT_MODEL_BRAKING:
      return 0.0
    return LIGHT_GATE * float(np.interp(self.lat_accel, LIGHT_LAT_BP, LIGHT_LAT_V)) * float(np.interp(cs.vEgo, LIGHT_SPEED_BP, [0.0, 1.0]))

  def update(self, sm, comma_offset: float, mode: int, scc_vision: bool = False) -> None:
    """comma_offset: the planner's CurveSpeed offset this frame (always 0 with SCC vision on). Off and AP Curve Speed
    Control leave openpilot's offset as it is."""
    self.lat_accel = predicted_lat_accel(sm['modelV2'], sm['vehicleParameters'].roll)
    curve = self.curve.update(self.lat_accel)
    backstop = self.backstop.update(self.lat_accel)
    if mode not in (CURVE_HOLD, CURVE_LIGHT):
      self.slow_offset = self.boost_curve_offset = self.assist_curve_offset = comma_offset
      self.gate_floor = 0.0
      return
    self.slow_offset = 0.0 if scc_vision else backstop
    self.boost_curve_offset = self.assist_curve_offset = curve
    self.gate_floor = self.light_gate(sm) if mode == CURVE_LIGHT else 0.0
