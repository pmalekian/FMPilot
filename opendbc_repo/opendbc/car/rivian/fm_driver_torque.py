"""
The driver's torque on the steering wheel, without what the wheel itself does to the torsion bar.

Copyright (c) 2020, Comma.ai, Inc.
SPDX-License-Identifier: MIT
Copyright (c) 2024, Haibin Wen, SUNNYPILOT LLC (custom MIT license, opendbc_repo/LICENSE.md):
"This software is licensed under a custom license requiring permission for use."

Ported for FM Pilot from EVPilot (evpilotgo/openpilot), dev 69daa3ad12, opendbc/car/rivian/ext_controller.py
_update_driver_torque. While the rack steers on angle it turns the column under a steering wheel that has mass, and the torsion
bar measures that too: over 4 Nm with no hand on the wheel, when the angle command steps back and forth at low speed. This
follows the free wheel on its torsion bar and takes its reaction out.
"""
import math

WHEEL_INERTIA = 0.0205       # kg*m^2
BAR_STIFFNESS = 51.0         # Nm/rad
BAR_DAMPING = 0.156          # Nm/(rad/s)
BAR_FRICTION = 0.141         # Nm, blended with tanh over
FRICTION_BLEND_RATE = 0.0066  # rad/s
SUBSTEPS = 10
DT = 0.01


class DriverTorqueObserver:
  def __init__(self):
    self.wheel_angle: float | None = None  # rad, the free wheel
    self.wheel_rate = 0.0                  # rad/s
    self.column_angle_last = 0.0

  def update(self, steering_angle_deg: float, steering_torque: float) -> float:
    """Nm of the driver's own, positive left, from the column angle and the torsion bar's torque. Once per 10 ms frame."""
    column_angle = math.radians(steering_angle_deg)
    if self.wheel_angle is None:
      self.wheel_angle = self.column_angle_last = column_angle
    h = DT / SUBSTEPS
    for i in range(SUBSTEPS):
      column = self.column_angle_last + (column_angle - self.column_angle_last) * (i + 1) / SUBSTEPS
      bar_torque = BAR_STIFFNESS * (self.wheel_angle - column)
      accel = (-bar_torque - BAR_DAMPING * self.wheel_rate - BAR_FRICTION * math.tanh(self.wheel_rate / FRICTION_BLEND_RATE)) / WHEEL_INERTIA
      self.wheel_rate += accel * h
      self.wheel_angle += self.wheel_rate * h
    self.column_angle_last = column_angle
    return steering_torque - BAR_STIFFNESS * (self.wheel_angle - column_angle)
