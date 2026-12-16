import numpy as np
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.fm_soft_stop_fb import FmSoftStopFb, NO_LEAD

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LongCtrlState = car.CarControl.Actuators.LongControlState

# FM Pilot Soft Final Stop (FM_SoftFinalStop, Rivian only, off by default, Dec 2026; FM original, ported from FM Pilot
# c6f282951). In the stopping state (under ~0.3 m/s, the last ~0.6-0.9 s of a stop) the request normally ramps from the
# PID's last value toward stopAccel while the wheels still turn; the R1S brakes ~0.3 m/s^2 harder than asked, so that ramp
# became a firmer final squeeze than Frankie's one-pedal stops (Dec 7-9 fm-evp-dev logs: -0.30..-0.48 m/s^2 0.3 s before
# standstill vs his -0.24 median, release jerk 3.0-4.2 vs 1.8 m/s^3). With it on, the request is held (never above 0) until
# the wheels stop, then ramps as before; only while the plan isn't braking harder than SOFT_STOP_MIN_PLAN_ACCEL, the truck
# is still slowing by at least SOFT_STOP_MAX_AEGO (so a creep the plan stops, or a stop that stalls, ramps as stock) and for
# at most SOFT_STOP_MAX_TIME. A request already below stopAccel (real braking) is untouched.
# AdventurePilot's own stop handling in the Rivian car controller is separate and unchanged: StandstillHold
# (standstill_hold.py) only acts once the truck is at a standstill, where this has already let go, and the drag
# feedforward (CarControllerParams.ACCEL_FF_DRAG_*) is 0 below 0.8 m/s, above this window's 0.5 m/s.
SOFT_STOP_MAX_SPEED = 0.5         # m/s
SOFT_STOP_MIN_PLAN_ACCEL = -0.5   # m/s^2
SOFT_STOP_MAX_AEGO = -0.1         # m/s^2
SOFT_STOP_MAX_TIME = 1.0          # s


def soft_stop_hold(CS, a_target, stop_frames):
  """FM Pilot Soft Final Stop: whether it holds the request this frame (the caller checks the setting). Also the soft
  reference the Soft Final Stop feedback candidate logs (fm_soft_stop_fb.py)."""
  return (not CS.standstill and CS.vEgo < SOFT_STOP_MAX_SPEED and CS.aEgo < SOFT_STOP_MAX_AEGO and
          a_target > SOFT_STOP_MIN_PLAN_ACCEL and stop_frames * DT_CTRL < SOFT_STOP_MAX_TIME)


def long_control_state_trans(CP_SP, active, long_control_state,
                             should_stop, brake_pressed, cruise_standstill):
  # Gas Interceptor
  cruise_standstill = cruise_standstill and not CP_SP.enableGasInterceptor

  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)

  if not active:
    long_control_state = LongCtrlState.off

  else:
    if long_control_state == LongCtrlState.off:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      else:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.pid:
      if should_stop:
        long_control_state = LongCtrlState.stopping

  return long_control_state

class LongControl:
  def __init__(self, CP, CP_SP):
    self.CP = CP
    self.CP_SP = CP_SP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController(0.0, (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             rate=1 / DT_CTRL)
    self.last_output_accel = 0.0
    self.soft_stop = False  # FM Pilot Soft Final Stop, set by controlsd (Rivian)
    self.stop_frames = 0
    # FM Pilot Soft Final Stop feedback candidate (fm_soft_stop_fb.py): runs on every stop and logs what it would send; it
    # is sent only with fm_soft_fb_active (the hidden FM_SoftFinalStopFeedback param, Rivian). controlsd sets the inputs
    # each frame: fm_brake_fb (fmCarState's 0x152/0x208 while fresh, else None) and fm_lead (radarState's lead one, None
    # while radarState isn't alive/valid).
    self.fm_soft_fb = FmSoftStopFb()
    self.fm_soft_fb_active = False
    self.fm_brake_fb = None
    self.fm_lead = NO_LEAD
    self.fm_soft_fb_failed = False  # logged once

  def reset(self):
    self.pid.reset()

  def update(self, active, CS, a_target, should_stop, accel_limits):
    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    self.long_control_state = long_control_state_trans(self.CP_SP, active, self.long_control_state,
                                                       should_stop, CS.brakePressed,
                                                       CS.cruiseState.standstill)
    if self.long_control_state != LongCtrlState.stopping:
      self.stop_frames = 0
    soft_hold = soft_stop_hold(CS, a_target, self.stop_frames)
    try:  # FM Pilot: the shadow candidate must never break longcontrol; on an error the stock path runs
      soft_fb_accel = self.fm_soft_fb.update(self.long_control_state == LongCtrlState.stopping, float(self.last_output_accel),
                                             self.CP.stopAccel, CS.vEgo, CS.aEgo, CS.standstill, a_target, soft_hold,
                                             self.fm_brake_fb, self.fm_lead)
    except Exception:
      if not self.fm_soft_fb_failed:
        cloudlog.exception("FM Pilot Soft Final Stop feedback candidate failed")
      self.fm_soft_fb_failed = True
      self.fm_soft_fb.reset()
      soft_fb_accel = None
    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.

    elif self.long_control_state == LongCtrlState.stopping and self.fm_soft_fb_active and soft_fb_accel is not None:
      output_accel = soft_fb_accel
      self.stop_frames += 1
      self.reset()

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel
      if output_accel > self.CP.stopAccel:
        output_accel = min(output_accel, 0.0)
        if not (self.soft_stop and soft_hold):
          # TODO: can we just go straight to stopAccel?
          output_accel -= 1.0 * DT_CTRL  # m/s^2/s while trying to stop
      self.stop_frames += 1
      self.reset()

    else:  # LongCtrlState.pid
      error = a_target - CS.aEgo
      output_accel = self.pid.update(error, speed=CS.vEgo,
                                     feedforward=a_target)

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel
