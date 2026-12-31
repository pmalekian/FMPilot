"""
StarPilot's torque controller ("StarPilot Tuned"), as it runs on the Rivian.

Copyright (c) 2018, Comma.ai, Inc.
Copyright (c) 2026, firestar5683 and StarPilot contributors
SPDX-License-Identifier: MIT

Ported for FM Pilot from its StarPilot port 947265cb7: starpilot/lateral/hkg_torque_policy.py, generic_torque_policy.py and
torque_shaping.py, and the host in selfdrive/controls/lib/latcontrol_torque.py. The other cars' branches are left out, and so is the
filtered measurement rate: it only fed a derivative gain of 0.

Differences from the stock controller: a flat, lower proportional gain with its own low-speed gain, the setpoint is the delayed
curvature at the current speed plus the filtered jerk, roll compensation fades out at a crawl, and friction ignores small jerk near
center.
"""
import math
from collections import deque

import numpy as np

from opendbc.car.lateral import get_friction
from openpilot.cereal import log
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.pid import PIDController
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot import stock_hooks
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.torque_turn_assist import apply_turn_assist

VERSION = 2

KP = 0.6
KI = 0.35
JERK_GAIN = 0.22
FRICTION_THRESHOLD = 0.30
MAX_LAT_JERK = 2.5  # m/s^3
LP_FILTER_CUTOFF_HZ = 1.2
CURVATURE_BUFFER_SECONDS = 1.0
MIN_CONTROL_SPEED = 0.3  # m/s
DRIVER_RELEASE_INTEGRAL = 0.8
HEADROOM_RAMP_SECONDS = 1.0

# Extra error gain at low speed
LOW_SPEED_BP = [0.0, 10.0, 20.0, 30.0]
LOW_SPEED_V = [12.0, 10.5, 8.0, 5.0]
# Roll and offset compensation fade in
ROLL_FADE_BP = [0.5, 2.5]
ROLL_FADE_V = [0.0, 1.0]
# The integrator holds while the setpoint falls quickly close to center
UNWIND_JERK = -1.0
UNWIND_LAT_ACCEL = 0.3
# Jerk that friction ignores: by speed, gone away from center
JERK_DEADZONE_SPEED_BP = [0.0, 5.0, 12.0, 25.0]
JERK_DEADZONE_SPEED_V = [0.08, 0.12, 0.18, 0.18]
JERK_DEADZONE_LAT_ACCEL_BP = [0.0, 0.18, 0.35]
JERK_DEADZONE_LAT_ACCEL_V = [1.0, 1.0, 0.0]


class LatControlTorqueStarPilot(LatControlTorque):
  """`values`: SurfaceValues or None. `headroom(v_ego_raw)`: the most torque this controller may ask for, 1.0 = the tune's scale.
  `turn_assist`: fm_turn's TorqueTurnAssist or None; `turn_assist_maneuver` says per frame whether it may add torque.

  controlsd calls `self.extension` (NNLC, jerk-aware, torque override) on every LatControlTorque, so it exists, but nothing here
  reads it: only the stock update() runs it."""

  def __init__(self, CP, CP_SP, CI, dt, values=None, headroom=None, turn_assist=None):
    super().__init__(CP, CP_SP, CI, dt)
    self.pid = PIDController(KP, KI, rate=1 / self.dt)
    self.update_limits()
    self.curvature_buffer_len = int(CURVATURE_BUFFER_SECONDS / self.dt)
    self.curvature_buffer = deque([0.0] * self.curvature_buffer_len, maxlen=self.curvature_buffer_len)
    self.jerk_filter = FirstOrderFilter(0.0, 1 / (2 * np.pi * LP_FILTER_CUTOFF_HZ), self.dt)
    self.min_speed = max(CP.minSteerSpeed, MIN_CONTROL_SPEED)
    self.previous_setpoint = 0.0
    self.previous_pressed = False

    self.values = values
    self.fm_values_active = False  # the values' gates were open this frame

    self.headroom = headroom
    self.headroom_weight = 0.0

    self.turn_assist = turn_assist

  def continue_from(self, torque_params, v_ego, curvature):
    super().continue_from(torque_params, v_ego, curvature)
    self.curvature_buffer.extend([curvature] * self.curvature_buffer_len)
    self.previous_setpoint = curvature * v_ego ** 2

  def update_headroom(self, v_ego_raw):
    self.headroom_weight = min(self.headroom_weight + self.dt / HEADROOM_RAMP_SECONDS, 1.0)
    headroom = 1.0 if self.headroom is None else self.headroom(v_ego_raw)
    steer_max = 1.0 + (headroom - 1.0) * self.headroom_weight
    if steer_max != self.steer_max:
      self.steer_max = steer_max
      self.update_limits()

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, calibrated_pose, curvature_limited, lat_delay):
    self.update_headroom(CS.vEgoRaw)
    values = stock_hooks.frame_values(self.values, active, CS, steer_limited_by_safety, curvature_limited)
    self.fm_values_active = values is not None

    pid_log = log.ControlsState.LateralTorqueState.new_message()
    pid_log.version = VERSION
    pid_log.active = bool(active)
    torque = -self.update_law(active, CS, VM, params, steer_limited_by_safety, desired_curvature, curvature_limited, lat_delay, values, pid_log)
    self.previous_pressed = CS.steeringPressed

    # From here positive is left
    if self.turn_assist is not None:
      torque = self.turn_assist.driver_limit(active, CS, VM, params, desired_curvature, torque)
    torque = -stock_hooks.output(values, CS, VM, params, desired_curvature, self.torque_params, self.steer_max, -torque)
    pid_log.output = float(torque)
    return torque, 0.0, pid_log

  def update_law(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, curvature_limited, lat_delay, values, pid_log) -> float:
    """Torque, positive right."""
    v_ego = CS.vEgo
    measurement = -VM.calc_curvature(math.radians(CS.steeringAngleDeg - params.angleOffsetDeg), v_ego, params.roll) * v_ego ** 2
    future_lateral_accel = desired_curvature * v_ego ** 2

    if not active:
      self.pid.reset()
      self.jerk_filter.x = 0.0
      self.curvature_buffer.append(desired_curvature)
      self.previous_setpoint = future_lateral_accel
      return 0.0

    if self.previous_pressed and not CS.steeringPressed:
      self.pid.i *= DRIVER_RELEASE_INTEGRAL

    # The setpoint is what was asked for one delay ago, plus how fast the request has changed since
    delay_frames = int(np.clip(lat_delay / self.dt, 1, self.curvature_buffer_len))
    expected_lateral_accel = self.curvature_buffer[-delay_frames] * v_ego ** 2
    self.curvature_buffer.append(desired_curvature)
    raw_jerk = np.clip((future_lateral_accel - expected_lateral_accel) / max(lat_delay, self.dt), -MAX_LAT_JERK, MAX_LAT_JERK)
    jerk = np.clip(self.jerk_filter.update(raw_jerk), -MAX_LAT_JERK, MAX_LAT_JERK)
    setpoint = expected_lateral_accel + jerk * lat_delay
    unwinding = (setpoint - self.previous_setpoint) / self.dt < UNWIND_JERK and abs(setpoint) < UNWIND_LAT_ACCEL
    self.previous_setpoint = setpoint

    low_speed_factor = (np.interp(v_ego, LOW_SPEED_BP, LOW_SPEED_V) / max(v_ego, 1.0)) ** 2
    error = (setpoint - measurement) * (1 + low_speed_factor / KP)

    fade = np.interp(v_ego, ROLL_FADE_BP, ROLL_FADE_V)
    ff = future_lateral_accel - params.roll * ACCELERATION_DUE_TO_GRAVITY * fade - self.torque_params.latAccelOffset * fade
    ff, threshold = stock_hooks.feedforward(values, v_ego, setpoint, jerk, ff, FRICTION_THRESHOLD)

    deadzone = abs(VM.calc_curvature(math.radians(self.steering_angle_deadzone_deg), v_ego, 0.0)) * v_ego ** 2
    deadzone = stock_hooks.deadzone(values, v_ego, VM, self.torque_params, deadzone)
    jerk_deadzone = (np.interp(v_ego, JERK_DEADZONE_SPEED_BP, JERK_DEADZONE_SPEED_V) *
                     np.interp(abs(setpoint), JERK_DEADZONE_LAT_ACCEL_BP, JERK_DEADZONE_LAT_ACCEL_V))
    friction_jerk = math.copysign(max(abs(jerk) - jerk_deadzone, 0.0), jerk)
    ff += get_friction(error + JERK_GAIN * friction_jerk, deadzone, threshold, self.torque_params)

    if v_ego < self.min_speed:
      self.pid.reset()
    freeze_integrator = steer_limited_by_safety or CS.steeringPressed or v_ego < self.min_speed or unwinding
    pid_log.error = float(error)
    output_lataccel = self.pid.update(pid_log.error, speed=v_ego, feedforward=ff, freeze_integrator=freeze_integrator)  # the log rounds to float32
    output_torque = self.torque_from_lateral_accel(output_lataccel, self.torque_params)
    output_torque = apply_turn_assist(self, CS, VM, params, desired_curvature, output_torque)
    output_torque = float(np.clip(output_torque, -self.steer_max, self.steer_max))

    pid_log.p, pid_log.i, pid_log.d, pid_log.f = map(float, (self.pid.p, self.pid.i, self.pid.d, self.pid.f))
    pid_log.actualLateralAccel, pid_log.desiredLateralAccel, pid_log.desiredLateralJerk = map(float, (measurement, setpoint, jerk))
    pid_log.saturated = bool(self._check_saturation(self.steer_max - abs(output_torque) < 1e-3, CS, steer_limited_by_safety, curvature_limited))
    return output_torque
