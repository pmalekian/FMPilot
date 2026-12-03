#!/usr/bin/env python3
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop, smooth_value
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.controls.lib.fm_accel_boost_mode import FmAccelBoostMode
from openpilot.sunnypilot.selfdrive.controls.lib.fm_merge_caution import FmMergeCaution
from openpilot.sunnypilot.selfdrive.controls.lib.fm_long_mpc_mode import FmLongMpcMode, apply_gap_settings, lead_bridge

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt):
  target_accel = smooth_value(v_cruise - v_ego, a_cruise_prev, tau=1.0, dt=dt)
  target_accel = np.clip(target_accel, A_CRUISE_MIN, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    # FM Pilot: the Accel Boost picker (FM_AccelBoostMode, fm_accel_boost_mode.py) owns sunnypilot's
    # Acceleration Boost, EVP Set Speed, AP's Acceleration Control and OP Personality, and runs at most one of them
    self.accel_boost = FmAccelBoostMode(CP)
    self.merge_caution = FmMergeCaution()  # FM Pilot: Merge Watch holds acceleration
    # FM Pilot MPC picker (FM_LongMpcMode): Default MPC or OP MPC (openpilot #39445), read while driving
    self.mpc_mode = FmLongMpcMode()
    # each MPC has its own stop distance / following offset set (fm_long_mpc_mode.py); this replaces the one
    # LongitudinalPlannerSP read from sunnypilot's keys
    if CP.openpilotLongitudinalControl:
      apply_gap_settings(self.mpc, self.mpc_mode.gaps)

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.planner_reset()  # FM Pilot: as openpilot resets its AccelBoost and CurveSpeed here

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      # FM Pilot MPC picker: OP MPC also gets the model's lead prediction (openpilot #39445), Default MPC radar only
      self.mpc.set_mode(self.mpc_mode.update())
      apply_gap_settings(self.mpc, self.mpc_mode.gaps)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality, lead_bridge=lead_bridge(sm))
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, v_ego, self.a_cruise, prev_output_a_target, self.dt)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    # FM Pilot: the one boost picked (Off adds nothing). AP's Acceleration Control and Gas Override Boost used to run here
    # one after the other; Acceleration Control is a picker mode now and Gas Override Boost is gone.
    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, output_a_target_mpc, self.a_cruise,
                                                  self.scc.governor.throttle_scale())

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)
    # FM Pilot: Merge Watch: a car merging close ahead holds acceleration (never brakes)
    mc = getattr(self, 'merge_caution', None)  # absent on planners built without __init__ (tests)
    try:
      fm_fresh = bool(sm.seen['fmCarState'] and sm.alive['fmCarState'])
    except (KeyError, AttributeError, TypeError):
      fm_fresh = False  # a SubMaster without fmCarState (tests, other tools)
    if mc is not None and fm_fresh:
      self.output_a_target = float(mc.update(sm['fmCarState'], True, float(self.output_a_target), float(prev_output_a_target)))
    elif mc is not None:
      mc.active = False

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.accelBoost = float(self.accel_boost.applied)  # FM Pilot: what the picked boost added, every mode
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm, self.accel_boost.acceleration_control_boost)

    # FM Pilot: the Accel Boost mode in use (its amount is longitudinalPlan.accelBoost)
    fm_plan_send = messaging.new_message('fmPlan')
    fm_plan_send.valid = plan_send.valid
    fm_plan_send.fmPlan.accelBoostMode = int(self.accel_boost.mode)
    fm_plan_send.fmPlan.longMpcMode = int(self.mpc.mode)
    fm_plan_send.fmPlan.gapStopDistance = float(self.mpc.stop_distance)
    fm_plan_send.fmPlan.mergeCaution = bool(getattr(getattr(self, 'merge_caution', None), 'active', False))
    fm_plan_send.fmPlan.gapStopDistanceLinked = bool(self.mpc.personality_linked)
    fm_plan_send.fmPlan.gapFollowingOffsetPct = int(self.mpc.t_follow_offset_pct)
    fm_plan_send.fmPlan.gapFromOpMpc = bool(self.mpc_mode.op_used)
    pm.send('fmPlan', fm_plan_send)
