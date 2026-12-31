import math
import numpy as np
from collections import deque

from openpilot.cereal import log
from opendbc.car.lateral import FRICTION_THRESHOLD, get_friction
from opendbc.car.rivian.steer_tune import controller_headroom
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.common.pid import PIDController

from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot import stock_hooks
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.torque_turn_assist import apply_turn_assist
from openpilot.sunnypilot.selfdrive.controls.lib.fm_wobble_damping import WobbleDamping
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_ext import LatControlTorqueExt

# At higher speeds (25+mph) we can assume:
# Lateral acceleration achieved by a specific car correlates to
# torque applied to the steering rack. It does not correlate to
# wheel slip, or to speed.

# This controller applies torque to achieve desired lateral
# accelerations. To compensate for the low speed effects the
# proportional gain is increased at low speeds by the PID controller.
# Additionally, there is friction in the steering wheel that needs
# to be overcome to move it at all, this is compensated for too.

KP = 0.8
KI = 0.15

INTERP_SPEEDS = [1, 1.5, 2.0, 3.0, 5, 7.5, 10, 15, 30]
KP_INTERP = [250, 120, 65, 30, 11.5, 5.5, 3.5, 2.0, KP]

LP_FILTER_CUTOFF_HZ = 1.2
JERK_LOOKAHEAD_SECONDS = 0.19
JERK_GAIN = 0.3
LAT_ACCEL_REQUEST_BUFFER_SECONDS = 1.0
VERSION = 1

class LatControlTorque(LatControl):
  def __init__(self, CP, CP_SP, CI, dt):
    super().__init__(CP, CP_SP, CI, dt)
    self.torque_params = CP.lateralTuning.torque.as_builder()
    self.torque_from_lateral_accel = CI.torque_from_lateral_accel()
    self.lateral_accel_from_torque = CI.lateral_accel_from_torque()
    self.pid = PIDController([INTERP_SPEEDS, KP_INTERP], KI, rate=1/self.dt)
    self.update_limits()
    self.steering_angle_deadzone_deg = self.torque_params.steeringAngleDeadzoneDeg
    self.lat_accel_request_buffer_len = int(LAT_ACCEL_REQUEST_BUFFER_SECONDS / self.dt)
    self.lat_accel_request_buffer = deque([0.] * self.lat_accel_request_buffer_len , maxlen=self.lat_accel_request_buffer_len)
    self.lookahead_frames = int(JERK_LOOKAHEAD_SECONDS / self.dt)
    self.jerk_filter = FirstOrderFilter(0.0, 1 / (2 * np.pi * LP_FILTER_CUTOFF_HZ), self.dt)

    self.extension = LatControlTorqueExt(self, CP, CP_SP, CI)
    # FM Pilot: the largest torque request by speed. The FM Max tunes allow more than 1.0 at low speed, every other tune and car is 1.0
    self.steer_headroom = controller_headroom(CP, CP_SP)
    self.steer_headroom_weight = 0.0
    # FM Pilot: the saved steering values (fm_starpilot.values.SurfaceValues), None = not applied. Set by controlsd_ext
    self.values = None
    self.fm_values_active = False  # the values may act this frame
    # FM Pilot: Turn Assist's low-speed torque (fm_turn.controls), None = off. Set by controlsd every frame
    self.turn_assist = None
    self.turn_assist_maneuver = False
    self.turn_assist_torque = 0.0
    self.wobble_damping = WobbleDamping(self.dt)  # FM Pilot, off unless controlsd_ext switches it on

  def update_torque_parameters(self, latAccelFactor, latAccelOffset, friction):
    self.torque_params.latAccelFactor = latAccelFactor
    self.torque_params.latAccelOffset = latAccelOffset
    self.torque_params.friction = friction
    self.update_limits()

  def continue_from(self, torque_params, v_ego, curvature):
    """FM Pilot: takes over from another controller while openpilot isn't steering, as if it had asked for this curvature all along."""
    self.update_torque_parameters(torque_params.latAccelFactor, torque_params.latAccelOffset, torque_params.friction)
    self.lat_accel_request_buffer.extend([curvature * v_ego ** 2] * self.lat_accel_request_buffer_len)

  def update_limits(self):
    self.pid.set_limits(self.lateral_accel_from_torque(self.steer_max, self.torque_params),
                        self.lateral_accel_from_torque(-self.steer_max, self.torque_params))

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, calibrated_pose, curvature_limited, lat_delay):
    # Override torque params from extension
    if self.extension.update_override_torque_params(self.torque_params):
      self.update_limits()

    # FM Pilot: the headroom blends in over the first second and follows the speed the car code takes its cap from
    self.steer_headroom_weight = min(self.steer_headroom_weight + self.dt, 1.0)
    steer_max = 1.0 + (self.steer_headroom(CS.vEgoRaw) - 1.0) * self.steer_headroom_weight
    if steer_max != self.steer_max:
      self.steer_max = steer_max
      self.update_limits()
    # NNLC and the jerk-aware controller run a PID of their own. Every frame, because NNLC only takes limits once modelV2 is there,
    # which can be after the last change of steer_max. Without FM Max this sets the limits it already has
    self.extension.update_limits()

    pid_log = log.ControlsState.LateralTorqueState.new_message()
    pid_log.version = VERSION
    measured_curvature = -VM.calc_curvature(math.radians(CS.steeringAngleDeg - params.angleOffsetDeg), CS.vEgo, params.roll)
    measurement = measured_curvature * CS.vEgo ** 2
    future_desired_lateral_accel = desired_curvature * CS.vEgo ** 2
    self.lat_accel_request_buffer.append(future_desired_lateral_accel)

    roll_compensation = params.roll * ACCELERATION_DUE_TO_GRAVITY
    curvature_deadzone = abs(VM.calc_curvature(math.radians(self.steering_angle_deadzone_deg), CS.vEgo, 0.0))
    lateral_accel_deadzone = curvature_deadzone * CS.vEgo ** 2

    # FM Pilot: the saved steering values act at three points, only while nothing limits the torque and the driver doesn't steer
    values = stock_hooks.frame_values(self.values, active, CS, steer_limited_by_safety, curvature_limited)
    self.fm_values_active = values is not None
    if values is not None:
      lateral_accel_deadzone = stock_hooks.deadzone(values, CS.vEgo, VM, self.torque_params, lateral_accel_deadzone)

    delay_frames = int(np.clip(lat_delay / self.dt + 1, 1, self.lat_accel_request_buffer_len))
    expected_lateral_accel = self.lat_accel_request_buffer[-delay_frames]
    setpoint = expected_lateral_accel
    error = setpoint - measurement

    lookahead_idx = int(np.clip(-delay_frames + self.lookahead_frames, -self.lat_accel_request_buffer_len+1, -2))
    raw_lateral_jerk = (self.lat_accel_request_buffer[lookahead_idx+1] - self.lat_accel_request_buffer[lookahead_idx-1]) / (2 * self.dt)
    desired_lateral_jerk = self.jerk_filter.update(raw_lateral_jerk)
    gravity_adjusted_future_lateral_accel = future_desired_lateral_accel - roll_compensation
    ff = gravity_adjusted_future_lateral_accel
    # latAccelOffset corrects roll compensation bias from device roll misalignment relative to car roll
    ff -= self.torque_params.latAccelOffset
    friction_threshold = FRICTION_THRESHOLD
    if values is not None:
      ff, friction_threshold = stock_hooks.feedforward(values, CS.vEgo, setpoint, desired_lateral_jerk, ff, friction_threshold)
    ff += get_friction(error + JERK_GAIN * desired_lateral_jerk, lateral_accel_deadzone, friction_threshold, self.torque_params)

    if not active:
      self.wobble_damping.reset()
      output_torque = 0.0
      pid_log.active = False
    else:
      error, ff = self.wobble_damping.update(CS, VM, params, desired_curvature, error, ff)
      # do error correction in lateral acceleration space, convert at end to handle non-linear torque responses correctly
      pid_log.error = float(error)

      freeze_integrator = steer_limited_by_safety or CS.steeringPressed or CS.vEgo < 5
      output_lataccel = self.pid.update(pid_log.error, speed=CS.vEgo, feedforward=ff, freeze_integrator=freeze_integrator)
      output_torque = self.torque_from_lateral_accel(output_lataccel, self.torque_params)

      # Lateral acceleration torque controller extension updates
      # Overrides pid_log.error and output_torque
      pid_log, output_torque = self.extension.update(CS, VM, self.pid, params, ff, pid_log, setpoint, measurement, calibrated_pose, roll_compensation,
                                                     future_desired_lateral_accel, measurement, lateral_accel_deadzone, gravity_adjusted_future_lateral_accel,
                                                     desired_curvature, measured_curvature, steer_limited_by_safety, output_torque)
      output_torque = apply_turn_assist(self, CS, VM, params, desired_curvature, output_torque)

      pid_log.active = True
      pid_log.p = float(self.pid.p)
      pid_log.i = float(self.pid.i)
      pid_log.d = float(self.pid.d)
      pid_log.f = float(self.pid.f)
      pid_log.output = float(-output_torque) # TODO: log lat accel?
      pid_log.actualLateralAccel = float(measurement)
      pid_log.desiredLateralAccel = float(setpoint)
      pid_log.desiredLateralJerk = float(desired_lateral_jerk)
      pid_log.saturated = bool(self._check_saturation(self.steer_max - abs(output_torque) < 1e-3, CS, steer_limited_by_safety, curvature_limited))

      if values is not None:
        output_torque = stock_hooks.output(values, CS, VM, params, desired_curvature, self.torque_params, self.steer_max, output_torque)
        pid_log.output = float(-output_torque)

    # TODO left is positive in this convention
    return -output_torque, 0.0, pid_log
