"""
EVPilot's hand-over between angle and torque (FM_HandoverMode 2).

Copyright (c) 2020, Comma.ai, Inc.
SPDX-License-Identifier: MIT
Copyright (c) 2024, Haibin Wen, SUNNYPILOT LLC (custom MIT license, opendbc_repo/LICENSE.md):
"This software is licensed under a custom license requiring permission for use."

Ported for FM Pilot from EVPilot (evpilotgo/openpilot), dev 69daa3ad12, opendbc/car/rivian/ext_controller.py. EVPilot's is a
descendant of AdventurePilot's and keeps its shape. What differs, all here:
- Hands on the wheel is judged on the driver's own torque (fm_driver_torque.py): 3 Nm of it, where AdventurePilot takes 4 Nm of
  the torsion bar's. The light-touch latch that holds off the way back is on the same torque.
- Back to angle after 0.75 s without hands, not 1 s.
- Lateral starting or resuming goes straight to angle only with the wheel slow, not pressed, and near the target, inside the
  limits a hand-back needs. Otherwise torque steers first.
- Neither happens with the wheel past the angle the panda allows at this speed.

Not ported: EVPilot's torque caps, its panda's R1T wheelbase, its restart from zero after a release past 90 deg, its xnor box
specifics. Assist yield is a setting of its own for every mode. Always-Torque Below Speed, the wheel icon and Steering Mode:
Torque only, which EVPilot doesn't have, run AdventurePilot's code with this mode's hands-on detection.
"""
import math

import numpy as np

from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.rivian.ext_controller import (
  EAC_RECOVER_FRAMES, EPAS_FW_ANGLE_MARGIN, EPAS_FW_MAX_ANGLE_BP, EPAS_FW_MAX_ANGLE_V, EPAS_FW_RATE_BP, EPAS_FW_RATE_MARGIN,
  EPAS_FW_RATE_V, ExternalController,
)
from opendbc.car.rivian.fm_driver_torque import DriverTorqueObserver
from opendbc.car.rivian.values import CarControllerParams as CCP, RivianHandoverMode

TOUCH_CAP_RATIO = 0.9
TOUCH_FRAMES = 25
HANDS_ON_TORQUE = 3.0          # Nm of the driver's own
HANDS_ON_COUNT = 9             # weighted by force
PRESENCE_TORQUE_THRESHOLD = 1.5
PRESENCE_MIN_FRAMES = 30
PRESENCE_HOLD_FRAMES = 100
HANDS_OFF_EXIT_FRAMES = 75
MIN_TORQUE_FRAMES = 50
HANDOFF_EXIT_DEG = 15.0        # from the target
HANDOFF_MAX_ANGLE_DEG = 25.0
UNWIND_HANDOFF_RATE = 40.0     # deg/s


class EVPilotController(ExternalController):
  handover_mode = RivianHandoverMode.EVPILOT

  def __init__(self, CP, *args, **kwargs):
    super().__init__(CP, *args, **kwargs)
    self.observer = DriverTorqueObserver()

  def _update_torsion(self, torque, torque_threshold, torsion_min_count):
    # unlike AdventurePilot's, a change of direction doesn't start over
    self.torsion_cnt += max(1, math.ceil(abs(torque) / torque_threshold)) if abs(torque) > torque_threshold else -1
    self.torsion_cnt = int(np.clip(self.torsion_cnt, 0, torsion_min_count * 2 + 1))
    return self.torsion_cnt > torsion_min_count

  def _update_torsion_presence(self, torque):
    # sustained light torque in either direction, not filtered, latched
    self.presence_cnt = self.presence_cnt + 1 if abs(torque) > PRESENCE_TORQUE_THRESHOLD else 0
    if self.presence_cnt >= PRESENCE_MIN_FRAMES:
      self.presence_hold = PRESENCE_HOLD_FRAMES
    elif self.presence_hold > 0:
      self.presence_hold -= 1
    return self.presence_hold > 0

  def _update_hands_on(self, CS):
    self.driver_torque = self.observer.update(CS.out.steeringAngleDeg, CS.out.steeringTorque)
    touch = False
    if not self.gen2 and CS.sccm_wheel_touch is not None:
      calibration = CS.sccm_wheel_touch["SCCM_WheelTouch_Calibration"]
      touch = self._update_wheel_touched(CS.sccm_wheel_touch["SCCM_WheelTouch_CapacitiveValue"] > calibration * TOUCH_CAP_RATIO, TOUCH_FRAMES)
    torsion = self._update_torsion(self.driver_torque, HANDS_ON_TORQUE, HANDS_ON_COUNT)
    presence = self._update_torsion_presence(self.driver_torque)
    self.hands_on = touch or torsion or CS.hands_on_level > 1
    self.hands_off_frames = 0 if self.hands_on or presence else self.hands_off_frames + 1

  def _update_torque_active(self, CS, lat_active: bool, desired_angle: float, actuators):
    if self.force_torque or self.low_speed_force:
      super()._update_torque_active(CS, lat_active, desired_angle, actuators)
      return
    self._reset_prearm()  # a forced switch that ended while torque was still building up under the angle
    self.torque_active_frames = self.torque_active_frames + 1 if self.torque_active else 0

    epas_ready = CS.eac_status == 1 and CS.eac_error_code == 0
    if not lat_active:
      self.torque_active = False
    elif self.hands_on and CS.out.steeringPressed:
      self.torque_active = True
    elif self.eac_dead_frames >= EAC_RECOVER_FRAMES:
      self.torque_active = True
    elif not self.lat_active_last and not (epas_ready and not CS.out.steeringPressed and self._angle_handoff_ok(CS, desired_angle)):
      # requesting angle while the driver still turns the wheel latched an EPAS fault (EacStatus 4, error 9) in EVPilot's logs
      self.torque_active = True
    elif (self.torque_active and self.torque_active_frames >= MIN_TORQUE_FRAMES and self.hands_off_frames >= HANDS_OFF_EXIT_FRAMES and
          epas_ready and self._angle_handoff_ok(CS, desired_angle)):
      self.torque_active = False

    self.eac_dead_frames = self.eac_dead_frames + 1 if lat_active and not self.torque_active and CS.eac_status != 2 else 0
    self.lat_active_last = lat_active

  def _angle_handoff_ok(self, CS, desired_angle: float) -> bool:
    """The wheel is settled near the target, inside every limit angle steering would have to respect."""
    v_ego, wheel = CS.out.vEgoRaw, CS.out.steeringAngleDeg
    fw_max = float(np.interp(v_ego, EPAS_FW_MAX_ANGLE_BP, EPAS_FW_MAX_ANGLE_V)) * EPAS_FW_ANGLE_MARGIN
    # the panda would refuse an angle past its lateral acceleration limit
    in_envelope = abs(wheel) < min(fw_max, HANDOFF_MAX_ANGLE_DEG, get_max_angle_vm(max(v_ego, 1.0), self.VM_safety, CCP))
    lo, hi = self.rate_budget.bounds(float(np.interp(v_ego, EPAS_FW_RATE_BP, EPAS_FW_RATE_V)) * 100.0, EPAS_FW_RATE_MARGIN)
    rate_settled = lo <= wheel <= hi and abs(CS.out.steeringRateDeg) < UNWIND_HANDOFF_RATE
    return in_envelope and rate_settled and abs(desired_angle - wheel) < HANDOFF_EXIT_DEG
