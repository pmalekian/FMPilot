#!/usr/bin/env python3
import math
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource, MPC_SOURCES
from openpilot.selfdrive.controls.lib.speed_boost import SpeedBoost
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP, NoCurveSpeed, \
  LongitudinalPlanSource as TargetSource
from openpilot.sunnypilot.selfdrive.controls.lib.set_speed_assist import SetSpeedAssist
from openpilot.sunnypilot.selfdrive.controls.lib.fm_evp_long_modes import ACCEL_EP_SET_SPEED, ACCEL_OFF, OP_BOOST_MODES, FmEvpLongModes
from openpilot.sunnypilot.selfdrive.controls.lib.fm_curve_boost import CurveAccelBoost, FmCurveBoost
from openpilot.sunnypilot.selfdrive.controls.lib.fm_camera_curve import CameraCurveComparison, FmCameraCurveSpeed

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

# sunnypilot "Use Legacy (Chill) Speed Control" on: the cruise limits of the Chill planner that upstream
# removed in #39097, restored unchanged.
A_CRUISE_MAX_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]
_A_TOTAL_MAX_V = [1.7, 3.2]
_A_TOTAL_MAX_BP = [20., 40.]
# With the model out, cruise is the only way Curve Speed Control, Smart Cruise Control (map and vision) and Speed Limit
# Assist can slow the car, and they plan for more than A_CRUISE_MIN (map 1.2, vision 1.0, curve 1.8 m/s^2). While one
# of them sets the target, allow the pre-#39060 limit. A lower set speed on the stalk keeps the gentle A_CRUISE_MIN.
A_CRUISE_MIN_SPEED_CAP = -1.2

# "Use Legacy (Chill) Speed Control" can be switched while driving (a tap on the MAX box). The planner picks it up within half
# a second, never below MODEL_SWITCH_MIN_SPEED while openpilot is controlling the speed (switching off at a red light
# with no lead would set off towards the set speed), and eases the change in at MODEL_SWITCH_JERK instead of jumping.
MODEL_SWITCH_REFRESH_FRAMES = 10  # 0.5 s at the 20 Hz planner rate
MODEL_SWITCH_MIN_SPEED = 5.0  # m/s, about 11 mph; the on-screen tap needs 20 mph / 30 km/h, this is the backstop
MODEL_SWITCH_JERK = 1.0  # m/s^3


def get_max_accel(v_ego):
  return np.interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)


def limit_accel_in_turns(v_ego, angle_steers, CP):
  # leave room in the total grip budget for the lateral acceleration of the current turn
  a_total_max = np.interp(v_ego, _A_TOTAL_MAX_BP, _A_TOTAL_MAX_V)
  a_y = v_ego ** 2 * angle_steers * CV.DEG_TO_RAD / (CP.steerRatio * CP.wheelbase)
  return math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.))


# v_ego here is the predicted speed (upstream #39589), which replaced the old 1 s smoothing of (v_cruise - v_ego).
# max_accel / min_accel are AP's: the turn-aware cap under legacy speed control and the speed-cap floor.
def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, max_accel=ACCEL_MAX, min_accel=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, min_accel, max_accel)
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
    self.curve_speed = CurveSpeed(dt)
    self._fm_init(dt)
    if CP.brand == "rivian" and CP.openpilotLongitudinalControl:
      self.fm_curve_comparison = CameraCurveComparison(dt)
    # Model off ("Use Legacy (Chill) Speed Control" on): the model's acceleration request is left out of the planner,
    # as in the old Chill mode. A key that was never written (fresh params, simulations, replay) reads as off, so the
    # model stays on, the upstream behaviour.
    self.params = Params()
    self.model_controls_speed = self._read_model_controls_speed()
    self.model_switch_frame = 0
    self.model_switch_blending = False
    # what the planner actually sent last frame. The easing works from this, not from a_prev: Smart Cruise Control
    # and Speed Limit Assist overwrite output_a_target with their own decel before a_prev is taken.
    self.model_switch_prev_a = init_a

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def _fm_init(self, dt: float) -> None:
    """FM Pilot longitudinal options, all at AdventurePilot's behaviour by default."""
    # Accel picker (FM_AccelBoostMode, fm_evp_long_modes.py): Off / EP: Set Speed (+ EVPilot's Set Speed Assist) /
    # OP: Boost (the default: AccelBoost alone) / Model: Speed Boost (OP: Boost + AdventurePilot's Model Speed Boost)
    self.fm_modes = FmEvpLongModes()
    self.accel_mode = self.fm_modes.accel_mode
    self.set_speed_assist = SetSpeedAssist()
    # AdventurePilot's Model Speed Boost (762cb1ae3 + c68b53455, speed_boost.py): the model cruises a set percentage faster
    # than it picks. FM Pilot: only with the Accel picker on Model: Speed Boost; any other choice gives it a zero fraction
    self.speed_boost = SpeedBoost(dt)
    # which candidate won last frame. Mid-update mpc.source only says which lead obstacle is nearer (always lead0 or
    # lead1, even with no lead), so "the follow planner is binding" has to come from the previous selection.
    self.last_plan_source = LongitudinalPlanSource.cruise
    # openpilot's AccelBoost (#39248); gate_floor 0 (every Curve Speed mode but Light Boost) is it exactly
    self.accel_boost = CurveAccelBoost()
    # Curve Speed dropdown (FM_CurveBoost, fm_curve_boost.py): Off (default) keeps openpilot's curve slowdown as is; Hold /
    # Light Boost swap in a later backstop, Light eases the boost gate; AP Curve Speed Control runs AP's controllers
    self.fm_curve_boost = FmCurveBoost(dt)
    # Camera Curve Speed (FM_CameraCurveSpeed, Rivian, fm_camera_curve.py): one of the extra acceleration caps below
    self.fm_camera_curve = FmCameraCurveSpeed(dt)

  def _read_model_controls_speed(self) -> bool:
    # the setting is "Use Legacy (Chill) Speed Control": off (the default) leaves the model in charge of the speed
    return not self.params.get_bool("LegacySpeedControl")

  def _update_model_controls_speed(self, v_ego: float, reset_state: bool) -> None:
    if self.model_switch_frame % MODEL_SWITCH_REFRESH_FRAMES == 0:
      wanted = self._read_model_controls_speed()
      if wanted != self.model_controls_speed and (reset_state or v_ego >= MODEL_SWITCH_MIN_SPEED):
        self.model_controls_speed = wanted
        # ease in only while openpilot is controlling the speed; otherwise the state reset below covers it
        self.model_switch_blending = not reset_state
        # the boost only acts on the model's request and is not updated while it is left out: start it from zero
        self.accel_boost.reset()
        self.speed_boost.reset()
        self._fm_reset_set_speed_assist(not reset_state)
    self.model_switch_frame += 1

  def _fm_reset_set_speed_assist(self, engaged: bool) -> None:
    # FM Pilot: Set Speed Assist starts clean, without its engage grace when openpilot is already engaged
    self.set_speed_assist = SetSpeedAssist()
    self.set_speed_assist.engaged = engaged

  def _fm_accel(self, sm, output_a_target_e2e: float, v_cruise: float) -> float:
    """FM Pilot Accel picker on the model's request. OP: Boost (the default) is exactly AdventurePilot's AccelBoost; EP: Set
    Speed runs it and then EVPilot's Set Speed Assist; Model: Speed Boost runs it and then AdventurePilot's Model Speed
    Boost; Off adds nothing. A switch starts the picked mode clean."""
    if self.fm_modes.accel_mode != self.accel_mode:
      if {self.fm_modes.accel_mode, self.accel_mode} != set(OP_BOOST_MODES):  # the personality boost is the same in those two
        self.accel_boost.reset()
      self.accel_mode = self.fm_modes.accel_mode
      self._fm_reset_set_speed_assist(sm['selfdriveState'].enabled)
      if self.accel_mode == ACCEL_EP_SET_SPEED:
        # to Set Speed Assist a speed boost in progress is dropped at once: the assist takes the truck on up toward the
        # set speed, and a scrub under it would first slow the truck by the boost (the assist follows the request it gets)
        self.speed_boost.reset()
    fm_curve = self.fm_curve_boost  # in Off and AP Curve Speed Control both offsets are openpilot's curve_offset
    boosted = 0.  # what the personality boost added, which Set Speed Assist counts toward its cap (EVPilot cf14dea03)
    if self.accel_mode != ACCEL_OFF:
      a_model = output_a_target_e2e
      output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, fm_curve.boost_curve_offset, fm_curve.gate_floor)
      boosted = output_a_target_e2e - a_model
    # Model: Speed Boost only (the fraction is 0 with every other choice, where this returns the request untouched; one
    # left mid-boost for Off or OP: Boost scrubs out as AdventurePilot's does when set to Off: it can only lower the
    # request while it does)
    self.speed_boost.set_fraction(self.fm_modes.speed_boost_fraction)
    self.speed_boost.set_speed_window(*self.fm_modes.speed_boost_window)
    output_a_target_e2e = self._apply_speed_boost(sm, output_a_target_e2e, fm_curve.boost_curve_offset, v_cruise)
    if self.accel_mode == ACCEL_EP_SET_SPEED:
      output_a_target_e2e = self.set_speed_assist.update(sm, output_a_target_e2e, self.a_cruise, fm_curve.assist_curve_offset,
                                                         boosted=boosted)
    return output_a_target_e2e

  def _apply_speed_boost(self, sm, a_e2e: float, curve_offset: float, v_cruise: float) -> float:
    if self.speed_boost.frac <= 0.0 and self.speed_boost.dv <= 0.0:
      self.speed_boost.reset()  # off and nothing to scrub, as SpeedBoost.update does, without reading the messages
      return a_e2e
    v_ego = sm['carState'].vEgo
    lead = sm['radarState'].leadOne
    # a lead that won the planner last frame, is within 2 s, or closes in under 8 s ends the boost at once
    lead_block = self.last_plan_source in MPC_SOURCES
    if lead.present:
      closing = v_ego - lead.vLead
      lead_block = lead_block or lead.dRel < 2.0 * max(v_ego, 1.0) or (closing > 0.5 and lead.dRel / closing < 8.0)
    md = sm['modelV2']
    pos_x_last = md.position.x[-1] if len(md.position.x) else 0.0
    pos_t_last = md.position.t[-1] if len(md.position.t) else 0.0
    return self.speed_boost.update(a_e2e, v_ego, v_cruise, md.velocity.x, md.orientationRate.z, pos_x_last, pos_t_last,
                                   bool(md.action.shouldStop), curve_offset, lead_block,
                                   bool(sm['carState'].leftBlinker or sm['carState'].rightBlinker))

  def _fm_accel_caps(self, sm, a_prev: float) -> list:
    """FM Pilot extra acceleration caps, each off by default. They join the min() of the candidates, so they only ever
    lower the output and the lowest cap wins, whatever the Curve Speed dropdown or a Smart Cruise Control source does.
    Reported as cruise limits, as on FM Pilot. Turn Slow (FM_TurnPlanSlow) adds its cap the same way, right after this
    hook in update()."""
    caps = []
    camera_cap = self.fm_camera_curve.update_from_sm(sm, a_prev)  # inf while off or not capping
    if self.fm_camera_curve.active:
      caps.append((camera_cap, LongitudinalPlanSource.cruise, False))
    return caps

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    self.fm_modes.update()
    self._update_model_controls_speed(v_ego, reset_state)

    if reset_state:
      self.model_switch_blending = False
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.speed_boost.reset()
      self.curve_speed.reset()
      self.fm_curve_boost.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    self.mpc.aggressive_smooth = self.fm_modes.aggressive_smooth  # FM Pilot FM_AggressiveSmooth (off: AP's 0.5)
    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality)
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
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    self.fm_curve_boost.update(sm, curve_offset, self.fm_modes.curve_mode, scc_vision=isinstance(self.curve_speed, NoCurveSpeed))
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + self.fm_curve_boost.slow_offset  # curve_offset unless Hold/Light
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    min_accel = a_cruise_min  # A_FORCE_DECEL_MIN while the driver is unresponsive (upstream #39574)
    if self.model_controls_speed:
      max_accel = ACCEL_MAX
    else:
      steer_angle_without_offset = sm['carState'].steeringAngleDeg - sm['vehicleParameters'].angleOffsetDeg
      max_accel = min(get_max_accel(v_ego), limit_accel_in_turns(v_ego, steer_angle_without_offset, self.CP))
      if self.source != TargetSource.cruise:
        min_accel = min(min_accel, A_CRUISE_MIN_SPEED_CAP)
    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, prev_output_a_target, self.dt,
                                     max_accel, min_accel)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)]

    if self.model_controls_speed:
      output_a_target_e2e = self._fm_accel(sm, output_a_target_e2e, v_cruise)
      if self.model_switch_blending:
        # just switched on: bring the model's braking in gradually. Only the model's request is held back;
        # braking for a lead car is never delayed.
        eased_e2e = max(output_a_target_e2e, self.model_switch_prev_a - MODEL_SWITCH_JERK * self.dt)
        self.model_switch_blending = eased_e2e != output_a_target_e2e
        output_a_target_e2e = eased_e2e
      candidates.append((output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e))

    candidates.extend(self._fm_accel_caps(sm, a_prev))
    # >>> FM Pilot Turn Slow (FM_TurnPlanSlow, off by default; fm_turn_plan.TurnSlowPlanner): one extra acceleration cap
    # for the route's next turn (fm_turnd; blinker + route, or route only), reported as a cruise limit. Off: None, nothing added.
    fm_turn_cap = self.fm_turn_slow.update_from_sm(sm, a_prev)
    if fm_turn_cap is not None:
      candidates.append((fm_turn_cap, LongitudinalPlanSource.cruise, False))
    # <<< FM Pilot Turn Slow

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.last_plan_source = self.mpc.source
    if self.model_switch_blending and not self.model_controls_speed:
      # just switched off: the model's braking went away, so let the acceleration rise gradually. This only ever
      # asks for less acceleration than the plan, never less braking.
      eased = min(output_a_target, self.model_switch_prev_a + MODEL_SWITCH_JERK * self.dt)
      self.model_switch_blending = eased != output_a_target
      output_a_target = eased
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)
    self.model_switch_prev_a = float(self.output_a_target)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

    # Logging only, after the final acceleration, stop decision and planner state are fixed.
    if self.fm_curve_comparison is not None:
      self.fm_curve_comparison.update(sm, a_prev)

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

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    # only where openpilot controls the speed, as the on-device set speed colour
    model_speed_off = not self.model_controls_speed and self.CP.openpilotLongitudinalControl
    self.publish_longitudinal_plan_sp(sm, pm, model_speed_off=model_speed_off)
