"""
DD-Angle's hand-over between angle and torque (FM_HandoverMode 1).

Copyright (c) 2020, Comma.ai, Inc.
SPDX-License-Identifier: MIT
Copyright (c) 2024, Haibin Wen, SUNNYPILOT LLC (custom MIT license, opendbc_repo/LICENSE.md):
"This software is licensed under a custom license requiring permission for use."

Ported for FM Pilot from DeliciousDairy's AdventurePilot-Dev-Tweaking, branch DD-Angle-Fix 7abea60c7c,
opendbc/car/rivian/ext_controller.py. The constants are DD's, under DD's names; the measurements behind them are written up
there. Written for the dual-intercept angle harness, two pandas.

What it does differently from AdventurePilot (ext_controller.py):
- Taking the wheel needs force, not touch: a sustained push of about 1.4 Nm with a hand sensed, or a short pull of 2.3 to
  2.6 Nm with some sign of a hand. A resting hand stays on angle, except at a crawl.
- While it decides, the angle target stops moving against the driver, for half a second at most.
- The way back needs quiet hands, not hands off. Torque keeps steering while ACM_FeatureStatus changes and settles, the wheel
  is checked again on the frame angle takes over, and the angle command then speeds up over 0.8 s.
- Taking the wheel again within 0.3 s of a hand-back resumes the torque that was there instead of building it up from zero.

Not ported:
- DD's torque limits, driver-force curve, turn reserve, request withdrawal and ToiFlt pause: how much torque is sent, and when
  the request is released, stays AdventurePilot's with the selected tune (ExternalController._update_torque).
- DD's shaping of the angle command outside the hand-over: softness filter, low-speed rate limits, 9 deg error clamp.
- DD's torque-only setting and brake handling: Always-Torque Below Speed, the wheel icon and the brake work as in AdventurePilot,
  with AdventurePilot's own overlap and hands-on detection.
- The parts DD ships switched off: work hold, load product, churn hold, the longer presence hold.
Added: angle is not taken back while the wheel is past the angle the panda allows at this speed (_inside_panda_limit), and
torque is not resumed when it was released at high angle just before (_open_carry).
"""
import math
from collections import deque

import numpy as np

from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.rivian.ext_controller import (
  EPAS_FW_ANGLE_MARGIN, EPAS_FW_MAX_ANGLE_BP, EPAS_FW_MAX_ANGLE_V, ExternalController,
)
from opendbc.car.rivian.torque_rt import REF_AGE_FRAMES
from opendbc.car.rivian.values import CarControllerParams as CCP, RivianHandoverMode, RivianReleaseReason

# ACM_FeatureStatus, 2 while angle steers and 1 while torque does: the EPAS latches an error if it changes twice within about
# 0.25 s, and angle may be requested only once it has been 2 for a few frames
FEAT_DWELL_FRAMES = 25
EAC_ARM_LEAD_FRAMES = 6
EAC_DROPOUT_FRAMES = 15  # angle requested but the EPAS not steering on it: torque

# taking the wheel: a hand on it and a sustained push
TOUCH_CAP_RATIO = 0.7          # capacitive value against its calibration
TOUCH_FRAMES = 25
TOUCH_ATTACK_STEP = 6          # a hand landing is sensed in about 50 ms, a hand leaving in about 0.26 s
LEAN_TQ_ALPHA = 0.10           # ~0.1 s low-pass on the size of the driver's torque
TORQUE_ENTER_LEAN = 1.4        # Nm, low-passed
TORQUE_ENTER_FRAMES = 12
REARM_VETO_LEAN = 1.0          # Nm instead, in the first 0.8 s after a hand-back that began away from the target
# taking the wheel: a short pull, with some sign of a hand
YANK_TORQUE_BP = [8.0, 10.0, 16.0, 18.0]  # m/s
YANK_TORQUE_V = [2.6, 2.3, 2.3, 2.6]      # Nm, not filtered
YANK_FRAMES = 3
TOUCH_ONSET_CNT = 6            # sign 1: one touched sample
RISE_BAR_BP = [5.6, 6.8, 10.0]  # m/s
RISE_BAR_V = [0.20, 0.30, 0.40]  # sign 2: the capacitive ratio this far over its own median of 1.2 s, ending 0.3 s ago
RISE_HIST_FRAMES = 150
RISE_GAP_FRAMES = 30
WITNESS_GAP_DEG = 3.0          # sign 3: the wheel moves with the driver's torque while it follows the command closely
WITNESS_ANGLE_DEG = 120.0
WITNESS_SPEED_BP = [1.5, 8.0]
WITNESS_RATE_DEGS = 20.0
WITNESS_FRAMES = 7
# taking the wheel: a lot of force, whatever the capacitive sensor says
BACKSTOP_TORQUE = 4.0          # Nm
BACKSTOP_COUNT = 9             # counts weighted by force: with a hand sensed,
NOTOUCH_BACKSTOP_COUNT = 30    # and without, when it may be the wheel's own reaction to the rack
# a hand resting on the wheel at a crawl steers on torque
TORQUE_LOW_SPEED = 4.17        # m/s
TORQUE_LOW_SPEED_EXIT = 4.7
TOUCH_SUSTAIN_FRAMES = 40
CREEP_SPEED = 2.0              # m/s; below it a start with a hand on the wheel begins on torque,
CREEP_NOTOUCH_FRAMES = 50      # and the way back needs the hand gone

# the angle target holds still under sustained force while the rules above decide
FORCE_HOLD_TQ = 2.6            # Nm, same direction
FORCE_HOLD_RELEASE_TQ = 2.0
FORCE_HOLD_FRAMES = 3
FORCE_HOLD_MAX_FRAMES = 50

# giving the wheel back
MIN_TORQUE_FRAMES = 50
TORQUE_EXIT_QUIET_TQ = 0.9     # Nm
TORQUE_EXIT_QUIET_BP = [4.17, 8.33]  # m/s
TORQUE_EXIT_QUIET_V = [100, 60]      # frames of quiet, low-passed
RAW_QUIET_FRAMES = 10          # or this many not filtered, unless the driver was pushing until just now
REENTRY_RAW_QUIET_FRAMES = 50  # after a quick second grab: only this
EXIT_PROX_BP = [0.0, 4.17, 8.33]  # m/s
EXIT_PROX_V = [15.0, 12.0, 6.0]   # deg from the target,
EXIT_PROX_FRAMES = 30             # for this long
CMD_SETTLE_FRAMES = 50         # the target moved no more than this over the last 0.5 s
CMD_SETTLE_DEG = 8.0
RELEASE_NOTOUCH_FRAMES = 50    # hands off: the target doesn't matter
UNWIND_HANDOFF_DEG = 15.0
UNWIND_HANDOFF_RATE = 40.0     # deg/s
# "pushing until just now": the push rule above was met within PRESENCE_HOLD_FRAMES. Limited to PRESENCE_MAX_FRAMES, then off
# for PRESENCE_REFRACTORY_FRAMES
PRESENCE_HOLD_FRAMES = 100
PRESENCE_MAX_FRAMES = 300
PRESENCE_REFRACTORY_FRAMES = 200
PRESENCE_REENTRY_FRAMES = 200  # a grab this soon after a hand-back is a quick second one
PRESENCE_NEVER = 1 << 30
# on the frame angle would take over the wheel must be slow: wait for it this long, then back to torque
ARM_PENDING_MAX_FRAMES = FEAT_DWELL_FRAMES + EAC_ARM_LEAD_FRAMES
ARM_SETTLE_FRAMES = 3
# the angle command's largest step after that, up to CCP.ANGLE_LIMITS.MAX_ANGLE_RATE
REARM_RAMP_FRAMES = 80
REARM_RAMP_START = 0.25        # deg/frame

# taking the wheel again right after a hand-back: resume the torque there was
CARRY_MAX_FRAMES = 30
CARRY_MAX_CONSECUTIVE = 2
CARRY_WHEEL_TOL_DEG = 10.0
CARRY_CMD_DEADZONE = 0.02


class DriverDetector:
  """DD's reading of the driver's hands (_update_hands_on): force first, the capacitive sensor as evidence. Every threshold is
  on the torsion bar's own torque."""
  def __init__(self, touch_sensor: bool = True):
    self.touch_sensor = touch_sensor
    # capacitive
    self.touch = False
    self.touch_cnt = 0
    self.touch_run = 0
    self.notouch_cnt = 0
    self.ratio_hist: deque[float] = deque(maxlen=RISE_HIST_FRAMES)
    self.cap_rise = 0.0
    # force
    self.lean = 0.0
    self.lean_cnt = 0
    self.torsion_cnt = 0
    self.torsion_sign = 0
    self.backstop = False
    self.yank_cnt = 0
    self.yank_sign = 0
    self.witness_cnt = 0
    self.force_hold_cnt = 0
    self.force_hold_sign = 0
    self.force_hold_frames = 0
    # quiet
    self.quiet_cnt = 0
    self.raw_quiet_cnt = 0
    self.reset_presence()

  def reset_presence(self):
    self.presence_cnt = 0
    self.presence_hold = 0
    self.presence_total = 0
    self.presence_refractory = 0

  def reset_quiet(self):
    self.quiet_cnt = 0
    self.raw_quiet_cnt = 0

  def update(self, CS, angle_command: float | None, cheap_veto: bool):
    """angle_command: the angle on the wire last frame while angle steers, else None. cheap_veto: a hand-back that began away
    from the target is still speeding up."""
    torque = CS.out.steeringTorque
    self._update_touch(CS.sccm_wheel_touch if self.touch_sensor else None)
    self.backstop = self._update_backstop(torque, BACKSTOP_COUNT if self.touch else NOTOUCH_BACKSTOP_COUNT)
    self.lean += LEAN_TQ_ALPHA * (abs(torque) - self.lean)
    self.lean_cnt = self.lean_cnt + 1 if self.touch and self.lean >= (REARM_VETO_LEAN if cheap_veto else TORQUE_ENTER_LEAN) else 0
    self._update_presence()
    self._update_yank(CS, torque, angle_command)
    self._update_force_hold(torque)
    if self.lean < TORQUE_EXIT_QUIET_TQ:
      self.quiet_cnt = min(self.quiet_cnt + 1, max(TORQUE_EXIT_QUIET_V) + 50)
    else:
      self.quiet_cnt = max(self.quiet_cnt - 2, 0)
    self.raw_quiet_cnt = self.raw_quiet_cnt + 1 if abs(torque) < TORQUE_EXIT_QUIET_TQ else 0

  def _update_touch(self, sensor):
    value, calibration = 0.0, 0.0
    if sensor is not None:
      # DD reads the sensor as 12 bits: AdventurePilot's DBC calls the upper byte SCCM_WheelTouch_ResistiveValue
      value = float(sensor["SCCM_WheelTouch_CapacitiveValue"] + 256 * (int(sensor.get("SCCM_WheelTouch_ResistiveValue", 0)) & 0xF))
      calibration = float(sensor["SCCM_WheelTouch_Calibration"])
    touched = value > calibration * TOUCH_CAP_RATIO
    self.touch_run = min(self.touch_run + 1, 1000) if touched else 0
    self.touch_cnt = min(max(self.touch_cnt + (TOUCH_ATTACK_STEP if touched else -1), 0), TOUCH_FRAMES * 2 + 1)
    self.touch = self.touch_cnt > TOUCH_FRAMES
    self.notouch_cnt = 0 if self.touch else self.notouch_cnt + 1
    ratio = value / max(calibration, 1.0)
    self.ratio_hist.append(ratio)
    self.cap_rise = 0.0
    if len(self.ratio_hist) == RISE_HIST_FRAMES:
      self.cap_rise = ratio - float(np.median(list(self.ratio_hist)[:RISE_HIST_FRAMES - RISE_GAP_FRAMES]))

  def _update_backstop(self, torque: float, count: int) -> bool:
    pressed, sign = abs(torque) > BACKSTOP_TORQUE, int(np.sign(torque))
    if pressed and self.torsion_sign and sign != self.torsion_sign:
      self.torsion_cnt = 0
    else:
      self.torsion_cnt += max(1, math.ceil(abs(torque) / BACKSTOP_TORQUE)) if pressed else -1
      self.torsion_cnt = min(max(self.torsion_cnt, 0), count * 2 + 1)
    if pressed:
      self.torsion_sign = sign
    return self.torsion_cnt > count

  def _update_presence(self):
    # always against TORQUE_ENTER_LEAN: the lower bar after a hand-back is no sign of a working hand
    self.presence_cnt = self.presence_cnt + 1 if self.touch and self.lean >= TORQUE_ENTER_LEAN else 0
    pushing = self.presence_cnt > TORQUE_ENTER_FRAMES
    if self.presence_refractory > 0:
      self.presence_refractory -= 1
      self.presence_hold = 0
      self.presence_total = 0
      return
    was_held = self.presence_hold > 0
    if was_held or pushing:
      self.presence_total += 1
    if pushing and self.presence_total < PRESENCE_MAX_FRAMES:
      self.presence_hold = PRESENCE_HOLD_FRAMES
    elif self.presence_hold > 0:
      self.presence_hold -= 1
    if self.presence_total >= PRESENCE_MAX_FRAMES:
      self.presence_hold = 0
    if was_held and self.presence_hold == 0:
      self.presence_refractory = PRESENCE_REFRACTORY_FRAMES

  def _update_yank(self, CS, torque: float, angle_command: float | None):
    sign = int(np.sign(torque))
    if abs(torque) >= float(np.interp(CS.out.vEgoRaw, YANK_TORQUE_BP, YANK_TORQUE_V)) and self.yank_sign in (0, sign):
      self.yank_cnt += 1
      self.yank_sign = sign
    else:
      self.yank_cnt = 0
      self.yank_sign = 0
    moved_by_hand = (angle_command is not None and abs(angle_command - CS.out.steeringAngleDeg) <= WITNESS_GAP_DEG and
                     abs(CS.out.steeringAngleDeg) < WITNESS_ANGLE_DEG and
                     WITNESS_SPEED_BP[0] <= CS.out.vEgoRaw < WITNESS_SPEED_BP[1] and
                     int(np.sign(CS.out.steeringRateDeg)) == sign and abs(CS.out.steeringRateDeg) >= WITNESS_RATE_DEGS)
    self.witness_cnt = self.witness_cnt + 1 if moved_by_hand else 0

  def _update_force_hold(self, torque: float):
    sign = int(np.sign(torque))
    threshold = FORCE_HOLD_RELEASE_TQ if self.force_hold_cnt >= FORCE_HOLD_FRAMES else FORCE_HOLD_TQ
    if abs(torque) >= threshold and self.force_hold_sign in (0, sign):
      self.force_hold_cnt += 1
      self.force_hold_sign = sign
    else:
      self.force_hold_cnt = 0
      self.force_hold_sign = 0
      self.force_hold_frames = 0

  def takes_wheel(self, CS) -> RivianReleaseReason:
    """Why angle must let go now, NONE to keep steering."""
    if self.lean_cnt > TORQUE_ENTER_FRAMES:
      return RivianReleaseReason.DD_LEAN
    if self.yank_cnt >= YANK_FRAMES and (self.touch_cnt >= TOUCH_ONSET_CNT or self.witness_cnt >= WITNESS_FRAMES or
                                         self.cap_rise >= float(np.interp(CS.out.vEgoRaw, RISE_BAR_BP, RISE_BAR_V))):
      return RivianReleaseReason.DD_YANK
    if self.backstop:
      return RivianReleaseReason.DD_BACKSTOP
    if CS.hands_on_level > 1:
      return RivianReleaseReason.DD_EPAS_HANDS_ON
    if self.touch and self.touch_run >= TOUCH_SUSTAIN_FRAMES and CS.out.vEgoRaw < TORQUE_LOW_SPEED:
      return RivianReleaseReason.DD_LOW_SPEED_TOUCH
    return RivianReleaseReason.NONE

  def quiet(self, v_ego_raw: float, quick_second_grab: bool) -> bool:
    """The driver isn't pushing any more."""
    if quick_second_grab:
      return self.raw_quiet_cnt >= REENTRY_RAW_QUIET_FRAMES
    return (self.quiet_cnt >= float(np.interp(v_ego_raw, TORQUE_EXIT_QUIET_BP, TORQUE_EXIT_QUIET_V)) or
            (self.raw_quiet_cnt >= RAW_QUIET_FRAMES and self.presence_hold == 0))


class DDAngleController(ExternalController):
  handover_mode = RivianHandoverMode.DD_ANGLE

  def __init__(self, CP, *args, **kwargs):
    super().__init__(CP, *args, **kwargs)
    self.driver = DriverDetector(touch_sensor=not self.gen2)
    # ACM_FeatureStatus, sent by carcontroller
    self.feature_status = 0
    self.feat_held = 0
    # the way back
    self.handoff_torque = False      # decided for angle, torque still steering
    self.armed_online = False        # it began on the target
    self.prox_frames = 0
    self.desired_hist: deque[float] = deque(maxlen=CMD_SETTLE_FRAMES + 1)
    self.frames_since_handback = PRESENCE_NEVER
    self.quick_second_grab = False
    self.arm_pending_frames = 0
    self.arm_settled_frames = 0
    self.active_frames = 0           # frames angle has steered
    # torque kept through a short spell on angle
    self.carry_frames = 0            # length of the spell, 0 while torque is requested
    self.carry_open = False
    self.carry_run = 0
    self.carry_torque = 0
    self.carry_filter = 0.0
    self.carry_sent: list[int] = []
    self.carry_wheel = 0.0
    self.carry_sign = 0
    self.resync_owed = False         # the panda refused torque: the next start must be from zero

  # --- the driver -----------------------------------------------------------------------------------------------------
  def _update_hands_on(self, CS):
    super()._update_hands_on(CS)  # AdventurePilot's hands_on, for the wheel icon's hold and the forced paths
    self.driver.update(CS, self.apply_angle_last if self.angle_active else None,
                       self.angle_active and self.active_frames < REARM_RAMP_FRAMES and not self.armed_online)

  # --- who steers -----------------------------------------------------------------------------------------------------
  def _torque_requested(self) -> bool:
    return super()._torque_requested() or self.handoff_torque

  def _update_torque_active(self, CS, lat_active: bool, desired_angle: float, actuators):
    was_torque = self.torque_active
    self.desired_hist.append(desired_angle)
    near = abs(desired_angle - CS.out.steeringAngleDeg) < float(np.interp(CS.out.vEgoRaw, EXIT_PROX_BP, EXIT_PROX_V))
    self.prox_frames = self.prox_frames + 1 if near else 0
    if not lat_active:
      self.handoff_torque = False
      self.driver.reset_presence()
      self.frames_since_handback = PRESENCE_NEVER
      self.quick_second_grab = False

    if self.force_torque or self.low_speed_force:
      super()._update_torque_active(CS, lat_active, desired_angle, actuators)
      reason = RivianReleaseReason.FORCED_TORQUE
    else:
      self._reset_prearm()  # a forced switch that ended while torque was still building up under the angle
      self.torque_active_frames = self.torque_active_frames + 1 if self.torque_active else 0
      reason = self._decide(CS, lat_active, desired_angle)
      # counted only while angle is requested: not in the frames before, when the rack is not expected to be active
      self.eac_dead_frames = self.eac_dead_frames + 1 if self.angle_active and CS.eac_status != 2 else 0
      self.lat_active_last = lat_active

    if self.torque_active:
      self.handoff_torque = False
      if not was_torque:
        self._begin_torque(reason)
    else:
      self.frames_since_handback = min(self.frames_since_handback + 1, PRESENCE_NEVER)

  def _decide(self, CS, lat_active: bool, desired_angle: float) -> RivianReleaseReason:
    epas_ready = CS.eac_status == 1 and CS.eac_error_code == 0
    reason = RivianReleaseReason.NONE
    if not lat_active:
      self.torque_active = False
    elif self.handoff_torque and abs(CS.out.steeringTorque) >= TORQUE_EXIT_QUIET_TQ:
      reason = RivianReleaseReason.DD_HANDBACK_ABORTED
    elif not self.torque_active:
      reason = self.driver.takes_wheel(CS)
      if reason == RivianReleaseReason.NONE:
        if self.eac_dead_frames >= EAC_DROPOUT_FRAMES:
          reason = RivianReleaseReason.RACK_DROPOUT
        elif not self.lat_active_last and (not epas_ready or (CS.out.vEgoRaw < CREEP_SPEED and self.driver.touch)):
          reason = RivianReleaseReason.START_ON_TORQUE
    elif self.torque_active_frames >= MIN_TORQUE_FRAMES and epas_ready and self._may_return(CS, desired_angle):
      self.torque_active = False
      self.handoff_torque = True
      self.frames_since_handback = 0
      self.armed_online = self.prox_frames >= EXIT_PROX_FRAMES  # and quiet, which _may_return asked for
    if reason != RivianReleaseReason.NONE:
      self.torque_active = True
    return reason

  def _begin_torque(self, reason: RivianReleaseReason):
    """Torque took the wheel. The way back starts from no evidence."""
    self.quick_second_grab = self.frames_since_handback <= PRESENCE_REENTRY_FRAMES
    self.release_reason = reason
    self.driver.reset_quiet()
    self.prox_frames = 0

  def _may_return(self, CS, desired_angle: float) -> bool:
    d, v_ego, wheel = self.driver, CS.out.vEgoRaw, CS.out.steeringAngleDeg
    gap = abs(desired_angle - wheel)
    if not d.quiet(v_ego, self.quick_second_grab) or abs(CS.out.steeringTorque) >= TORQUE_EXIT_QUIET_TQ:
      return False
    # hands off, or a resting hand with the wheel on a target that isn't moving
    released = d.notouch_cnt >= RELEASE_NOTOUCH_FRAMES or (gap < UNWIND_HANDOFF_DEG and not d.touch)
    settled_target = len(self.desired_hist) <= CMD_SETTLE_FRAMES or abs(desired_angle - self.desired_hist[0]) < CMD_SETTLE_DEG
    if not (released or (self.prox_frames >= EXIT_PROX_FRAMES and settled_target)):
      return False
    unwinding = abs(desired_angle) < abs(wheel)
    return ((v_ego >= CREEP_SPEED or d.notouch_cnt >= CREEP_NOTOUCH_FRAMES) and
            (not d.touch or v_ego >= TORQUE_LOW_SPEED_EXIT) and
            abs(wheel) < float(np.interp(v_ego, EPAS_FW_MAX_ANGLE_BP, EPAS_FW_MAX_ANGLE_V)) * EPAS_FW_ANGLE_MARGIN and
            self._inside_panda_limit(CS) and
            abs(CS.out.steeringRateDeg) < UNWIND_HANDOFF_RATE and
            (released or not unwinding or gap < UNWIND_HANDOFF_DEG))

  def _inside_panda_limit(self, CS) -> bool:
    # not in DD: the first angle is the wheel's own, and the panda refuses one past its lateral acceleration limit. At the
    # speed the angle limiter goes by (_update_angle), which is a second ahead
    v_ahead = max(CS.out.vEgoRaw + max(CS.out.aEgo, 0.0), 1.0)
    return abs(CS.out.steeringAngleDeg) < get_max_angle_vm(v_ahead, self.VM_safety, CCP)

  def _update_release_reason(self, CS, eac_dead_frames: int):
    if not (self.torque_active or self.handoff_torque):
      self.release_reason = RivianReleaseReason.NONE

  # --- angle ----------------------------------------------------------------------------------------------------------
  def _update_feature_status(self, CS, lat_active: bool):
    if lat_active:
      wanted = 1 if self.torque_active else 2
    else:
      wanted = 1 if CS.out.cruiseState.enabled else 0
    self.feat_held += 1
    if wanted != self.feature_status and self.feat_held > FEAT_DWELL_FRAMES:
      self.feature_status = wanted
      self.feat_held = 0

  def _may_arm(self, CS) -> bool:
    """The frame angle would take over: the hand-back was decided up to 0.3 s ago, look again."""
    pushed = self.handoff_torque and abs(CS.out.steeringTorque) >= TORQUE_EXIT_QUIET_TQ
    if pushed or CS.eac_status != 1 or CS.eac_error_code != 0 or not self._inside_panda_limit(CS):
      self._abort_handback()
      self.driver.reset_quiet()
      return False
    if not self.handoff_torque:  # lateral just started: no torque to go on with
      return True
    # a moving wheel is waited for. Once refused, it takes ARM_SETTLE_FRAMES slow samples in a row
    moving = abs(CS.out.steeringRateDeg) >= UNWIND_HANDOFF_RATE
    self.arm_settled_frames = 0 if moving else self.arm_settled_frames + 1
    if not moving and (self.arm_pending_frames == 0 or self.arm_settled_frames >= ARM_SETTLE_FRAMES):
      return True
    self.arm_pending_frames += 1
    if self.arm_pending_frames > ARM_PENDING_MAX_FRAMES:
      self._abort_handback()
      self.driver.quiet_cnt = 0
    return False

  def _abort_handback(self):
    self.torque_active = True
    self.handoff_torque = False
    self.release_reason = RivianReleaseReason.DD_HANDBACK_ABORTED
    self.prox_frames = 0
    self.arm_pending_frames = 0

  def _update_angle(self, CS, lat_active: bool, desired_angle: float, desired_lat_accel: float):
    self._update_feature_status(CS, lat_active)
    ready = lat_active and not self.torque_active and self.feature_status == 2 and self.feat_held > EAC_ARM_LEAD_FRAMES
    if ready and not self.angle_active:
      ready = self._may_arm(CS)
      waiting = self.arm_pending_frames > 0 and not ready
    else:
      waiting = False
    if not waiting:
      self.arm_pending_frames = 0
      self.arm_settled_frames = 0
    if ready:
      self.handoff_torque = False  # angle has the wheel: torque stops on this frame
      self.release_reason = RivianReleaseReason.NONE
    self.active_frames = self.active_frames + 1 if ready else 0

    target, last = desired_angle, self.apply_angle_last
    if ready:
      if self.active_frames < REARM_RAMP_FRAMES:
        step = float(np.interp(self.active_frames, [0, REARM_RAMP_FRAMES], [REARM_RAMP_START, CCP.ANGLE_LIMITS.MAX_ANGLE_RATE]))
        target = float(np.clip(target, last - step, last + step))
      d = self.driver
      if d.force_hold_cnt >= FORCE_HOLD_FRAMES and d.force_hold_frames < FORCE_HOLD_MAX_FRAMES:
        d.force_hold_frames += 1
        target = last
    # AdventurePilot's limits on top; angle steers (angle_active) exactly when ready
    super()._update_angle(CS, ready, target, desired_lat_accel)

  # --- torque ---------------------------------------------------------------------------------------------------------
  def _update_torque(self, CS, actuators):
    if self.torque_refused:
      self.resync_owed = True
    request = float(actuators.torque)
    sign = int(np.sign(request)) if abs(request) > CARRY_CMD_DEADZONE else 0
    if not self._torque_requested():
      if self.carry_frames == 0:
        self._open_carry(CS, sign)
      self.carry_frames += 1
      if (self.resync_owed or not self.lat_active_last or self.carry_frames > CARRY_MAX_FRAMES or
          abs(CS.out.steeringAngleDeg - self.carry_wheel) > CARRY_WHEEL_TOL_DEG or sign not in (0, self.carry_sign)):
        self.carry_open = False
    elif self.carry_frames > 0:
      self._resume_carry(CS)

    from_zero = self.apply_torque_last == 0
    super()._update_torque(CS, actuators)
    if from_zero and self.toi_act_cmd:
      self.resync_owed = False  # the panda took a frame that doesn't depend on what it remembers

  def _open_carry(self, CS, sign: int):
    """Angle just took over: remember the torque, for a driver who takes the wheel right back."""
    torque_sign = int(np.sign(self.apply_torque_last))
    self.carry_torque = self.apply_torque_last
    self.carry_sent = list(self.rt_limiter.hist)
    self.carry_filter = self.torque_filter.x if self.torque_filter is not None else 0.0
    self.carry_wheel = CS.out.steeringAngleDeg
    self.carry_sign = sign or torque_sign
    self.carry_open = (self.apply_torque_last != 0 and sign in (0, torque_sign) and self.lat_active_last and
                       self.carry_run < CARRY_MAX_CONSECUTIVE and not self.resync_owed and
                       # the torque request is being released, or just was: the panda's real-time reference could be older
                       # than the limiter allows for
                       self.toi_clear_frames == 0 and self.toi_fault_frames == 0 and self.rt_limiter.frames_since_blip >= REF_AGE_FRAMES)

  def _resume_carry(self, CS):
    """Torque is back. The panda kept its last torque and its real-time reference through the spell, as through a 2-frame
    release, so the limiters go on from there; they still apply to every frame."""
    if self.carry_open and not self.resync_owed:
      cap = self.tune.steer_cap(CS.out.vEgoRaw)
      self.apply_torque_last = max(-cap, min(cap, self.carry_torque))
      self.rt_limiter.hist.extend(self.carry_sent)
      self.rt_limiter.blip()
      if self.torque_filter is not None:
        self.torque_filter.x = self.carry_filter
      self.carry_run += 1
    else:
      self.carry_run = 0
    self.carry_frames = 0
    self.carry_open = False
