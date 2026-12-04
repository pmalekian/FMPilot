# FM Pilot (fm-dev-sync-a): AdventurePilot dev-a-src's angle/torque controller for the Rivian angle harness
# (AdventurePilotDev, ext_controller.py at 3a3e151f, Nov 29, 2026, MIT; derived there from xnor's / Lukas's work).
# FM changes: the torque channel uses FM Pilot's "Max Torque" exactly as FM's torque controller (carcontroller.py) does.
import math
from collections import deque
import numpy as np

from opendbc.car.lateral import (
  apply_driver_steer_torque_limits, common_fault_avoidance,
  apply_steer_angle_limits_vm, get_max_angle_delta_vm, get_max_angle_vm,
)
from opendbc.car.rivian.torque_rt import TorqueRtLimiter
from opendbc.car.rivian.values import CarControllerParams as CCP, RivianFlags
from opendbc.car.vehicle_model import VehicleModel

# EPAS angle envelope (EPAS_High_Angle_Cmd_Err)
EPAS_FW_MAX_ANGLE_BP = [0.0, 2.78, 5.56, 8.33, 12.50, 16.67, 22.22, 27.78]  # m/s
EPAS_FW_MAX_ANGLE_V  = [500, 500,  250,  150,  85,    56,    40,    25]  # deg

# EPAS windowed rate limit (EPAS_High_Actual_Angle_Rate_Err)
EPAS_FW_RATE_BP = [5.56, 8.33, 12.50, 16.67]  # m/s
EPAS_FW_RATE_V  = [4.50, 1.50, 0.60,  0.18]  # deg/frame

EPAS_FW_ANGLE_MARGIN = 0.98
EPAS_FW_RATE_MARGIN  = 0.94

# final per-frame cap inside panda's jerk limit
PANDA_STEP_MARGIN = 0.9

MIN_TORQUE_FRAMES = 50
HANDOFF_EXIT_DEG = 15.0      # hand back to angle when the wheel is within this of the commanded angle
UNWIND_HANDOFF_RATE = 40.0  # max wheel speed in deg/s to hand back to angle
EAC_RECOVER_FRAMES = 15     # angle frames with the EPAS EAC not active before falling back to torque (~0.15s, normal activation is under 0.05s)

# blip the TOI request bit at high angle so the EPAS does not latch ToiFlt
TOI_MAX_ANGLE_DEG = 90
TOI_MAX_ANGLE_FRAMES = 89        # frames held high before a blip (~0.9s)
TOI_BLIP_FRAMES = 2              # frames to release ACM_lkaActToi

# A latched EPAS ToiFlt does not time out: the EPAS ignored torque for 59 s and 75 s on route
# 2bba20cd6136cc27/0000007a--9d80d483b8 while openpilot showed engaged. It clears ~20 ms after any frame with the
# TOI request low (5 of 5 times on that route), so release the request for a blip once it has latched. Not while the
# panda is still refusing torque frames: the EPAS loses 0x120 again and the fault comes straight back.
TOI_CLEAR_LATCH_FRAMES = 3       # ToiFlt seen this many frames in a row before releasing
TOI_CLEAR_QUIET_FRAMES = 5       # and no panda refusal for this many frames
TOI_CLEAR_RETRY_FRAMES = 50      # at most one release every 0.5 s while it stays latched
# A release is itself a blip. Two blips inside one 250 ms panda interval leave its real-time reference older than
# TorqueRtLimiter allows for, and the resume is refused, so keep every release at least this far from any other blip.
TOI_CLEAR_BLIP_GAP_FRAMES = 30

# The EPAS can also stop taking torque with no ToiFlt at all. When the driver overpowers it hard enough that
# EPAS_HandsOnLevel reaches 2 it drops ToiActive and ignores torque until the request is released and sent again
# (12 of 12 times across 3 trucks). On route 2bba20cd6136cc27/000000ea--8e6d69adcc that lasted 231 s with no alert,
# until a high-angle blip happened to re-arm it. Release the request the same way when the rack stops taking torque.
TOI_DROPOUT_FRAMES = 30          # rack not taking torque this long, after it had taken it on this torque stint
TOI_START_FRAMES = 150           # the EPAS takes up to 1.1 s to start after a fresh request (route data): wait longer
TOI_DROPOUT_WARN_FRAMES = 70     # still not taking torque this long after the release point: warn the driver
# Keep the warning up after it turns lateral off, which would otherwise clear it on the next frame.
# Route 4440a486580ed7c6/00000038, 20 ms.
TOI_DROPOUT_WARN_HOLD_FRAMES = 300

# Above this wheel angle the rack is saturated >75% of the time (route data); cap output so the
# controller can recover from saturation faster when geometry eases
HIGH_ANGLE_THRESHOLD_DEG = 90
HIGH_ANGLE_CAP_FRAC = 0.95

# angle-channel saturation warning: sustained frames where the model's commanded angle exceeds the
# deliverable envelope (tighter of the EPAS absolute limit and the VM lateral-accel limit) while
# genuinely turning -> the stock "Take Control / Turn Exceeds Steering Limit" alert. The torque
# controller's own saturation is discarded in angle mode, so the angle channel must judge this itself.
ANGLE_SAT_MIN_LAT_ACCEL = 1.0   # m/s^2, the "turning" gate (matches selfdrived)
ANGLE_SAT_FRAMES = 30           # ~0.3 s sustained before warning (100 Hz loop)

# FM Pilot: driver override without the wheel's touch sensor. On Frankie's truck the capacitive sensor often doesn't
# see his hands; AP then only hands over at the 4 Nm torsion count, so the angle servo held the wheel until he pushed
# 3.5-5 Nm, and the release sprang the wheel 25-45 deg in 0.2 s (route 00000110--776324fe5b). A sustained push of
# OVERRIDE_TORQUE_NM for OVERRIDE_FRAMES hands over too (with the sensor it went at ~1-1.4 Nm and was smooth).
OVERRIDE_TORQUE_NM = 2.0
OVERRIDE_FRAMES = 5
# FM Pilot: after a driver handoff, the torque channel doesn't push against the driver while they steer: torque
# opposing their push is held to YIELD_OPPOSE_MAX, and comes back over YIELD_RAMP_FRAMES once they ease off.
# (After the snap the path was 25+ deg away and the torque ramped up to 240 against him.)
YIELD_OPPOSE_MAX = 30
YIELD_RAMP_FRAMES = 50
YIELD_DIR_TORQUE_NM = 1.0   # the yield follows the driver's push direction above this
# FM Pilot: a quick yank hands over at once (the 50 ms count let it reach 5-7 Nm first, route 00000113--a4a67f3938)
RAPID_TORQUE_NM = 3.0
RAPID_FRAMES = 2
# FM Pilot "give": on angle, a push above a resting hand moves the angle command toward it, so the wheel follows the
# hand like a soft spring instead of holding rigidly until the handover (which then sprang it loose). The panda's and
# the EPAS's angle limits apply after it. When the hand eases off, the command goes back to the path.
GIVE_DEADBAND_NM = 0.8
GIVE_RATE = 40.0           # deg/s per Nm above the deadband
GIVE_RETURN_RATE = 15.0    # deg/s back to the path once the push is under the deadband
GIVE_MAX_DEG = 45.0

# From EVPilot (evpilotgo/openpilot adbd5d2b "Rivian: angle control", Lukas Lotkolben, Oct 2026, MIT):
# - a torsion-bar observer: the angle servo moving the column twists the torsion bar through the wheel's own inertia,
#   which reads as hand torque; model the wheel and subtract it, so the low override thresholds above see the driver
#   and not the servo (e.g. a quick turn-in)
# - a hands "presence" latch (a light hand held a moment counts for a while), and back to angle only after a stretch
#   with no hands at all, and not mid-turn or past what the panda's lateral accel check allows
OBS_INERTIA = 0.0205      # kg*m^2
OBS_STIFFNESS = 51.0      # Nm/rad
OBS_DAMPING = 0.156       # Nm/(rad/s)
OBS_FRICTION = 0.141      # Nm, tanh-blended over 0.0066 rad/s
OBS_SUBSTEPS = 10
PRESENCE_TORQUE_THRESHOLD = 1.5
PRESENCE_MIN_FRAMES = 30      # frames above threshold to latch (0.3 s)
PRESENCE_HOLD_FRAMES = 100    # latch hold (1.0 s)
HANDS_OFF_EXIT_FRAMES = 75    # no hands this long before handing back to angle (0.75 s)
HANDOFF_MAX_ANGLE_DEG = 25.0  # no handing back to angle mid-turn

# FM Pilot "Smooth Return to Angle" (FM_AngleSmoothReturn, off by default, Dec 2026). Without it the angle channel only
# comes back once the wheel is within HANDOFF_MAX_ANGLE_DEG of center and HANDOFF_EXIT_DEG of the path, so a push in a
# turn left the rest of the turn on torque, where Dec 2's turns followed the request at 0.4-2.3x (1.00 +-0.05 on
# angle). With it: back to angle mid-turn too (inside the EPAS and lateral-accel envelopes, wheel within
# RETURN_MAX_GAP_DEG of the path), the command starting where the wheel is (as before), following the path's own motion
# and closing the gap at RETURN_RATE at most. Every limit below (panda jerk and lateral accel, EPAS rate budget and
# envelope) still applies after it. The torque request is released in the same frame as EacEnabled, as the stock
# handback does: the EPAS only enters angle (EacStatus 1 -> 2) with the TOI request low. A make-before-break overlap
# (torque held until the EPAS reported angle) was tried and refused on the road: route 00000123--3f6a43346e (Dec 3),
# 96 of 97 EacEnabled rises with the TOI request still high never reached EacStatus 2, against 37 of 37 with it low
# (Dec 2 and Dec 3); the eac_dead fallback then sent it back to torque and it retried every ~0.65 s. If returns still
# fail (eac_dead within RETURN_CHECK_FRAMES of one), mid-turn returns wait RETURN_RETRY_FRAMES, and after
# RETURN_MAX_FAILS in a row only the stock handback rule is used until a return takes.
RETURN_MAX_GAP_DEG = 90.0
RETURN_RATE = 60.0               # deg/s
RETURN_DONE_DEG = 0.5            # caught up with the path (under one frame of RETURN_RATE, so no step at the end)
RETURN_MAX_FRAMES = 400          # the gentle close ends after 4 s whatever happens (the normal limits stay)
RETURN_CHECK_FRAMES = EAC_RECOVER_FRAMES + 10  # a fallback to torque this soon after a return counts as a failed return
RETURN_RETRY_FRAMES = 300        # 3 s before the next mid-turn return after a failed one
RETURN_MAX_FAILS = 2
RETURN_ENVELOPE_MARGIN = 0.95    # mid-turn: the wheel inside this share of the lateral-accel limit at the look-ahead speed

# FM Pilot "Push Into the Turn Stays on Angle" (FM_AnglePushIntoTurn, off by default, Dec 2026). On Dec 2 the driver
# pushed the wheel into 36 of 49 openpilot-steered turns (median 0.7 s before turn-in), and each push handed the rest of
# the turn to torque. With it, a push toward the turn (the blinker's side; with no blinker the side the command already
# turns past INTO_TURN_MIN_ANGLE, or else the side the wheel is turned past INTO_TURN_WHEEL_ANGLE) stays on angle: the
# "give" moves the command with the hand, further than for a push against (INTO_GIVE_MAX, by speed), and after letting
# go the added angle stays while the path catches up, then returns at INTO_GIVE_RETURN_RATE. A push against the turn
# hands over exactly as before, and so does any push into it of INTO_TURN_ESCAPE_NM for INTO_TURN_ESCAPE_FRAMES or
# INTO_TURN_YANK_NM at once. The EPAS never left angle under the driver's hands on Dec 2 (up to 6.2 Nm with EacEnabled
# sent), so the angle channel can stay on.
INTO_TURN_MIN_ANGLE = 10.0
INTO_TURN_WHEEL_ANGLE = 30.0  # or, with neither, the side the wheel is turned past this
INTO_TURN_ESCAPE_NM = 3.5
INTO_TURN_ESCAPE_FRAMES = 5
INTO_TURN_YANK_NM = 5.0
INTO_GIVE_MAX_BP = [0.0, 4.5, 9.0]   # m/s
INTO_GIVE_MAX_V = [270.0, 180.0, 45.0]  # deg
INTO_GIVE_RETURN_RATE = 10.0          # deg/s, once the push has eased
INTO_GIVE_CAP_EASE = 60.0             # deg/s: a give above a shrinking cap (speed rising, the push option's cap gone) eases down
INTO_TURN_MAX_SPEED = 8.9             # m/s (20 mph, the turn desire's limit): above it pushes hand over as before (lane changes)

# FM Pilot "Curb Guard" (FM_AngleCurbGuard, off by default, Dec 2026): in a slow turn on angle, once the front
# park-assist sensors on the inside of the turn (side and corner, the red panda's park-assist tap) see something within
# CURB_STOP_M, the angle command may not turn further into the turn than it was then; it is free again once they read
# past CURB_CLEAR_M for CURB_CLEAR_FRAMES, the turn ends, or the speed passes CURB_MAX_SPEED. It never unwinds the
# wheel, and every other limit applies after it. Front sensors only: the inside rear wheel, which cuts further in, isn't
# watched. On Dec 2 the inside front side sensor saw curbs and posts at 0.8-2.7 m in right turns, intermittently, and a
# low curb not at all (handoff), so this guards a tighter Turn Path Tightest Radius more than Dec 2's turns.
# Gradual (Dec 3): from CURB_SLOW_M in, the command turns further in only by a share of what it would, falling from all
# at CURB_SLOW_M to none at CURB_STOP_M, where the hold above takes over; leaving the slow zone it eases back onto the path
# at RETURN_RATE. Squeeze: when the outside side or corner is also within CURB_SQUEEZE_M (a narrow gate or garage entrance:
# route 00000129 --49 +29 s, posts 0.62-0.78 m on both sides of a right turn openpilot took cleanly) it neither slows nor
# holds, since a wider turn only moves the truck toward the other side.
CURB_SLOW_M = 1.0
# Lefts sweep past median noses and islands and the model's line cuts them (route 00000138 --70 +30 s, Dec 3 17:37: the
# front-left side read 1.16 m as it turned in, and Frankie pushed the exit wide): on a left turn the slow zone starts here
CURB_SLOW_LEFT_M = 1.5
CURB_SQUEEZE_M = 1.0
CURB_STOP_M = 0.5
CURB_CLEAR_M = 0.7
CURB_CLEAR_FRAMES = 50
CURB_MAX_SPEED = 4.5  # m/s (10 mph)
CURB_MIN_VALID_M = 0.1  # a raw 0 (blocked or faulted sensor, unverified) is not a reading
CURB_SAT_DEG = 3.0      # holding the command back by more than this raises the take-control alert
CURB_INSIDE = {1: ("PAM_FrontLeftSide", "PAM_FrontLeftCorner"), -1: ("PAM_FrontRightSide", "PAM_FrontRightCorner")}

# FM Pilot "Smooth Turn-In" (FM_AngleSmoothTurnIn, off by default, Dec 3 2026): on angle under TURNIN_MAX_SPEED, the
# command's motion away from center is limited to TURNIN_RATE and may speed up or slow down by at most TURNIN_ACCEL, braking
# ahead of where it is heading so it arrives without a hard stop. Motion back toward center (unwinding, straightening) is
# never held back. 00000139--14 +37.6 s (18:10 left): the command spun the wheel 52 -> 278 deg at ~250 deg/s and stopped
# within 0.07 s; the stop's jolt plus the over-tight curve made Frankie pull against it, which handed steering to torque
# mid-turn. Logged turn-in commands on Dec 3 reached 630-1100 deg/s (00000139 --9, --10, --14). Replayed on the 8
# low-speed angle turns of 00000138/00000139 the limited command reaches half its peak 0.04-0.15 s later.
TURNIN_RATE = 200.0      # deg/s
TURNIN_ACCEL = 600.0     # deg/s^2
TURNIN_MAX_SPEED = 8.9   # m/s (20 mph)

# FM Pilot "Smooth Angle Steps" (FM_AngleSmoothSteps, off by default, Dec 3 2026): the request comes from the model 20
# times a second and clip_curvature spreads each new value over a few 10 ms frames, so on angle the command ran the
# 2.5 deg/frame cap for 2-3 frames and then stood still until the next model frame (0000013c --8 +23.6 s: steps of
# -2.5, -2.5, -0.8, 0, ...). Torque smoothed that out; angle passes it to the wheel as a buzz you can feel (wheel-rate
# jitter in angle turns 16-21 deg/s on Dec 2 without Turn Lead, 30-41 with it). With it, the angle asked for is the
# average of the last SMOOTH_STEPS_FRAMES requests: one model frame, so the 20 Hz steps cancel, for 20 ms of delay.
SMOOTH_STEPS_FRAMES = 5

# FM Pilot: the lateral-accel envelope is worked out at the speed one second ahead (v + aEgo, so the rate-limited angle
# comes down before the envelope shrinks). aEgo is noisy, and accelerating out of a tight turn that envelope swung
# 220-297 deg frame to frame while the wheel was at 271 (0000013b --4 +8.8 s, Dec 3 19:20 left, Frankie on the gas
# at ~2 m/s^2; bookmarked): the clip runs after the rate limit, so the wheel was pulled back ~45 deg in jerks of up to
# 4.8 deg/frame, which read as a yank and handed steering to torque. The look-ahead now uses the highest recent
# acceleration, easing down at ACCEL_HOLD_DECAY: never below aEgo, so the envelope is never wider than before, only
# steadier.
ACCEL_HOLD_DECAY = 0.3  # m/s^2 per s (slow, so aEgo's noise peaks don't saw the envelope up and down)

# make-before-break for a *predictable* forced angle->torque transition (low-speed threshold or the
# driver's force-torque toggle). The torque channel is rate-limited up from 0 at STEER_DELTA_UP and
# takes ~0.5s to reach the torque that holds the current curve; panda enforces the same limit, so we
# cannot warm-start it. Instead keep the EPAS angle servo holding the wheel (angle stays active) while
# torque ramps underneath it, then release angle once torque can carry the load. Without this the wheel
# is unsupported for the whole ramp and unwinds, then the ramping torque overshoots (the lateral jerk).
#
# Exit is by TORQUE ACHIEVED, not wall-clock: release angle once |apply_torque| reaches
# TORQUE_PREARM_EXIT_FRAC of the torque that holds the current curve. That fraction is relative, so it
# scales with curve sharpness and speed automatically - a sharp low-speed bend needs more torque and is
# allowed to ramp longer, a shallow one exits sooner. The frame cap is ONLY an absolute safety backstop
# so a stalled ramp (driver countering, TOI angle-limit blip) cannot pin the angle servo forever; it is
# sized to exceed the physical ramp time of the sharpest possible low-speed curve
# (0.85 * max STEER_MAX(385) / STEER_DELTA_UP(3) ~= 109 frames) with margin, so under a healthy ramp the
# fractional exit always fires first, on every curve. Do not tune the cap down to a curve-specific value
# - that reintroduces the exact speed/curve dependence this design removes.
TORQUE_PREARM_EXIT_FRAC = 0.85    # release angle once |apply_torque| >= this * |feedforward hold torque|
TORQUE_PREARM_MIN_HOLD = 20       # below this |hold torque| there is nothing to hold; switch immediately
TORQUE_PREARM_MAX_FRAMES = 150    # ~1.5s absolute backstop only; healthy ramps exit on EXIT_FRAC first
TORQUE_PREARM_STALL_FRAMES = 12   # consecutive no-new-peak frames that mark the torque ramp as stalled
TORQUE_PREARM_ABORT_LOCKOUT = 50  # frames to stay on angle after a stalled handoff before re-attempting


def smooth_turn_in_step(target: float, last: float, rate: float, max_rate: float = TURNIN_RATE,
                        max_accel: float = TURNIN_ACCEL, dt: float = 0.01) -> float:
  """Smooth Turn-In: the next angle command toward target from last (deg) when moving at rate (deg/s). Away from center
  it moves at most max_rate, changes speed by at most max_accel and brakes ahead of the target; toward center (or
  standing still) target is returned as is."""
  err = target - last
  if not (abs(target) > abs(last) and err * target > 0.0):
    return target
  d = 1.0 if err > 0.0 else -1.0
  # motion the other way (a frame passed straight through toward center) isn't carried into this: start from standing.
  # 0000013b --4 +14.91 s (Dec 3 19:20 right): one 1.9 deg step toward center was remembered as 188 deg/s inward, and
  # braking that at max_accel carried the command 30 deg the wrong way while the request asked 30 deg more.
  if rate * d < 0.0:
    rate = 0.0
  # the fastest it can go and still stop on the target braking at max_accel frame by frame (v^2/2a + v*dt/2 <= err)
  wanted = d * min(max_rate, max_accel * (math.sqrt(dt * dt / 4.0 + 2.0 * abs(err) / max_accel) - dt / 2.0))
  v = min(max(wanted, rate - max_accel * dt), rate + max_accel * dt)
  step = v * dt
  if d * step > abs(err):
    step = err
  return last + step

class _RateBudget:
  # sliding-window budget for the EPAS rate limit; history is CAN-quantized to 0.1 deg
  WINDOW_USER_FRAMES = 16
  WINDOW_TIME_S = 0.16

  def __init__(self):
    self.history = deque([0.0] * self.WINDOW_USER_FRAMES, maxlen=self.WINDOW_USER_FRAMES)

  def push(self, sent_angle: float) -> None:
    self.history.append(round(sent_angle * 10) / 10)

  def bounds(self, threshold_dps: float, margin: float):
    cmd_oldest = self.history[0]
    budget = threshold_dps * self.WINDOW_TIME_S * margin
    return cmd_oldest - budget, cmd_oldest + budget


def get_safety_CP():
  from opendbc.car.rivian.interface import CarInterface
  return CarInterface.get_non_essential_params("RIVIAN_R1")


class ExternalController:
  def __init__(self, CP):
    self.CP = CP
    self.steer_ratio = CP.steerRatio
    self.wheelbase = CP.wheelbase
    # Two vehicle models. Every limit is worked out on the safety model, which matches the panda and never sees a
    # VIN, so it stays on 3.08 m. The angle actually asked for comes from the car's own model, so an R1T (3.45 m from
    # its VIN) gets the angle its longer wheelbase needs; the limits then cap it as before. Identical on an R1S.
    self.VM = VehicleModel(get_safety_CP())
    self.VM_cmd = VehicleModel(CP)
    # without angle hardware this collapses to a plain torque controller: torque_active
    # is pinned while lateral is active and the angle channel never engages
    self.angle_supported = bool(CP.flags & RivianFlags.ANGLE_HARNESS)
    self.gen2 = bool(CP.flags & RivianFlags.GEN2)

    # hands-on
    self.wheel_touch_cnt = 0
    self.torsion_cnt = 0
    self.torsion_sign = 0
    self.hands_on = False

    # cooperative torque mode
    self.torque_active = False
    self.torque_active_frames = 0
    self.lat_active_last = False
    self.eac_dead_frames = 0
    # make-before-break: torque ramps up under a still-active angle command on a forced transition
    self.torque_prearm = False
    self.prearm_frames = 0
    self.prearm_torque_peak = 0     # highest |apply_torque| reached this handoff; stall = no new peak
    self.prearm_stall_frames = 0
    self.prearm_abort_lockout = 0
    # last-handoff telemetry for road-test triage (surface via logs / watch the rlog overlap)
    self.prearm_last_outcome = ""   # "reached" | "backstop" | "abort"
    self.prearm_last_hold = 0
    self.prearm_last_frames = 0
    self.prearm_last_peak = 0
    # driver-forced full-time torque: pin torque-only and never hand off to angle (set from a param
    # via CarController, resets each drive). Reuses the torque-only-hardware path, no new safety surface.
    self.force_torque = False
    # below the configured min angle speed: pin torque-only this frame (set from a param via
    # CarController). Same torque-only path as force_torque, no new safety surface.
    self.low_speed_force = False

    # angle command
    self.apply_angle_last = 0.0
    self.angle_active = False
    self.angle_saturated = False
    self.angle_sat_frames = 0
    self.rate_budget = _RateBudget()
    # vehicleParameters, pushed in from card each frame
    self.roll = 0.0
    self.angle_offset_deg = 0.0

    # cooperative torque
    self.apply_torque_last = 0   # rate-limiter memory; frozen through a blip
    self.torque_cmd = 0          # what actually goes on the wire (0 during a blip)
    # decoupled from torque_active so a blip does not flip angle or feature mode
    self.toi_angle_limit_counter = 0
    self.toi_act_cmd = False     # sent into ACM_lkaActToi, low for 2 frames during a blip
    self.rt_limiter = TorqueRtLimiter()  # keeps requests inside the panda's real-time check
    self.torque_refused = False  # the panda refused a torque frame: it has zeroed its torque memory
    # releasing the TOI request to clear a latched EPAS ToiFlt
    self.toi_fault_frames = 0
    self.frames_since_refusal = TOI_CLEAR_QUIET_FRAMES
    self.toi_clear_frames = 0    # release frames still to send
    self.toi_clear_cooldown = 0
    # the EPAS not taking the torque we request, with or without ToiFlt
    self.toi_seen_active = False  # the EPAS has taken torque since the torque channel came on
    self.toi_inactive_frames = 0
    self.toi_dropout_warn = False  # releases have not brought it back: carstate reports a steering fault
    self.toi_dropout_warn_hold = 0

    # FM Pilot: driver override and the yield after it; the torsion observer and presence latch (EVPilot)
    self.driver_torque = 0.0
    self.obs_wheel_angle = None  # rad
    self.obs_wheel_rate = 0.0    # rad/s
    self.obs_column_angle_last = 0.0
    self.presence_cnt = 0
    self.presence_hold = 0
    self.hands_off_frames = 0
    self.override_frames = 0
    self.rapid_frames = 0
    self.give_offset = 0.0
    self.firm_push = False
    self.yielding = False
    self.yield_dir = 0
    self.yield_scale = 1.0

    # FM Pilot Smooth Return to Angle and Push Into the Turn Stays on Angle (set by CarController from params)
    self.smooth_return = False
    self.push_into_turn = False
    self.returning = False
    self.return_frames = 0
    self.return_check = 0         # frames left to see whether the last mid-turn return took
    self.return_fails = 0         # mid-turn returns in a row the EPAS didn't take
    self.return_wait = 0          # frames until the next mid-turn return may be tried
    self.desired_angle_last = 0.0
    self.into_sign = 0           # +1 left, -1 right (angle sign): the side a push counts as into the turn
    self.into_push = False       # the driver is pushing into the turn, short of an escape
    self.into_escape_frames = 0
    self.into_give = False       # the give offset came from a push into the turn
    self.give_path_peak = 0.0    # the path's furthest point into the turn since the push (deg, toward the give)
    self.give_ref = 0.0          # the give left at that point (deg, toward the give)
    # FM Pilot Curb Guard (set by CarController from params)
    self.curb_guard = False
    self.smooth_turn_in = False
    self.turnin_rate = 0.0  # deg/s: how fast the angle command moved last frame
    self.smooth_steps = False  # FM Pilot Smooth Angle Steps (set by CarController from params)
    self.desired_hist = deque(maxlen=SMOOTH_STEPS_FRAMES)
    self.a_lookahead = 0.0  # m/s^2: the acceleration the lateral-accel envelope looks ahead with (held, easing down)
    self.curb_limit = None       # the most the command may turn toward curb_sign, deg (left-positive), while guarding
    self.curb_sign = 0
    self.curb_clear_frames = 0
    self.curb_limiting = False   # the hold is keeping the command more than CURB_SAT_DEG short of the path
    self.curb_shaped = False     # the slow zone held the command back last frame

    # FM Pilot "Max Torque", set by CarController from CarParamsSP (the panda enforces the same): with it above 385
    # the torque channel gets the higher low-speed cap, the faster ramp below 25 mph and the full cap past 90 degrees
    self.high_torque = False
    self.high_torque_lookup = None
    self.fast_ramp_params = type("FastRampParams", (CCP,), {"STEER_DELTA_UP": CCP.STEER_DELTA_UP_FAST})

  def update(self, CS, lat_active: bool, actuators):
    self._update_hands_on(CS)
    desired_angle = math.degrees(self.VM_cmd.get_steer_from_curvature(-float(actuators.curvature), CS.out.vEgo, self.roll)) + self.angle_offset_deg
    self.desired_hist.append(desired_angle)
    if self.smooth_steps:
      desired_angle = sum(self.desired_hist) / len(self.desired_hist)
    self.a_lookahead = max(max(CS.out.aEgo, 0.0), self.a_lookahead - ACCEL_HOLD_DECAY * 0.01)
    self._update_into_turn(CS, desired_angle)
    self._update_torque_active(CS, lat_active, desired_angle, actuators)
    desired_lat_accel = float(actuators.curvature) * CS.out.vEgo ** 2
    self._update_angle(CS, lat_active, desired_angle, desired_lat_accel)
    self._update_torque(CS, actuators)
    self.desired_angle_last = desired_angle

  def _update_into_turn(self, CS, desired_angle: float):
    """FM Pilot Push Into the Turn Stays on Angle: which side is into the turn, and whether the driver is pushing that
    way short of an escape (angle and hand torque both positive left)."""
    left, right = bool(getattr(CS.out, "leftBlinker", False)), bool(getattr(CS.out, "rightBlinker", False))
    if left != right:
      self.into_sign = 1 if left else -1
    elif abs(desired_angle) >= INTO_TURN_MIN_ANGLE:
      self.into_sign = int(np.sign(desired_angle))
    elif abs(CS.out.steeringAngleDeg) >= INTO_TURN_WHEEL_ANGLE:
      # the blinker cancelled mid-turn, the wheel still turned (only decides what a push counts as: the give's own
      # easing back follows the path, so a wheel turned by the give can't keep it alive)
      self.into_sign = int(np.sign(CS.out.steeringAngleDeg))
    else:
      self.into_sign = 0
    into = (self.push_into_turn and self.into_sign != 0 and self.driver_torque * self.into_sign > 0 and
            CS.out.vEgoRaw < INTO_TURN_MAX_SPEED)
    hard = into and abs(self.driver_torque) >= INTO_TURN_ESCAPE_NM
    self.into_escape_frames = self.into_escape_frames + 1 if hard else 0
    escape = self.into_escape_frames >= INTO_TURN_ESCAPE_FRAMES or (into and abs(self.driver_torque) >= INTO_TURN_YANK_NM)
    self.into_push = into and not escape

  def _update_wheel_touched(self, wheel_touched, wheel_touched_min_count):
    self.wheel_touch_cnt += 1 if wheel_touched else -1
    self.wheel_touch_cnt = int(np.clip(self.wheel_touch_cnt, 0, wheel_touched_min_count * 2 + 1))
    return self.wheel_touch_cnt > wheel_touched_min_count

  def _update_torsion(self, torque, torque_threshold, torsion_min_count):
    abs_torque = abs(torque)
    pressed = abs_torque > torque_threshold
    sign = int(np.sign(torque))
    # reset on sign flip, opposing torque applications shouldn't accumulate
    if pressed and self.torsion_sign and sign != self.torsion_sign:
      self.torsion_cnt = 0
    else:
      self.torsion_cnt += max(1, math.ceil(abs_torque / torque_threshold)) if pressed else -1
      self.torsion_cnt = int(np.clip(self.torsion_cnt, 0, torsion_min_count * 2 + 1))
    if pressed:
      self.torsion_sign = sign
    return self.torsion_cnt > torsion_min_count

  def _update_hands_on(self, CS):
    # hands-on if any of: capacitive sensor, EPAS-side level, or torsion bar
    # GEN2 (2025+) has no SCCM_WheelTouch on the bus (carstate leaves it None)
    if not self.gen2 and CS.sccm_wheel_touch is not None:
      calibration = CS.sccm_wheel_touch["SCCM_WheelTouch_Calibration"]
      wheel_touch = self._update_wheel_touched(CS.sccm_wheel_touch["SCCM_WheelTouch_CapacitiveValue"] > calibration * 0.9, 25)
    else:
      wheel_touch = False
    # the driver's own torque: the torsion bar minus what the servo's motion puts on it (EVPilot's observer)
    self.driver_torque = self._update_driver_torque(CS)
    torsion = self._update_torsion(self.driver_torque, 4.0, 9)
    self.override_frames = self.override_frames + 1 if abs(self.driver_torque) >= OVERRIDE_TORQUE_NM else 0
    self.rapid_frames = self.rapid_frames + 1 if abs(self.driver_torque) >= RAPID_TORQUE_NM else 0
    self.firm_push = self.override_frames >= OVERRIDE_FRAMES or self.rapid_frames >= RAPID_FRAMES
    presence = self._update_presence(self.driver_torque)
    self.hands_on = wheel_touch or torsion or CS.hands_on_level > 1
    self.hands_off_frames = 0 if (self.hands_on or presence or self.firm_push) else self.hands_off_frames + 1

  def _update_driver_torque(self, CS) -> float:
    """From EVPilot adbd5d2b (Lukas Lotkolben, MIT): the wheel as an inertia on the torsion bar, driven by the column
    angle; the bar torque that motion explains is subtracted from the measured torque."""
    column_angle = math.radians(CS.out.steeringAngleDeg)
    if self.obs_wheel_angle is None:
      self.obs_wheel_angle = self.obs_column_angle_last = column_angle
    h = 0.01 / OBS_SUBSTEPS
    for i in range(OBS_SUBSTEPS):
      c = self.obs_column_angle_last + (column_angle - self.obs_column_angle_last) * (i + 1) / OBS_SUBSTEPS
      bar_torque = OBS_STIFFNESS * (self.obs_wheel_angle - c)
      accel = (-bar_torque - OBS_DAMPING * self.obs_wheel_rate - OBS_FRICTION * math.tanh(self.obs_wheel_rate / 0.0066)) / OBS_INERTIA
      self.obs_wheel_rate += accel * h
      self.obs_wheel_angle += self.obs_wheel_rate * h
    self.obs_column_angle_last = column_angle
    return float(CS.out.steeringTorque) - OBS_STIFFNESS * (self.obs_wheel_angle - column_angle)

  def _update_presence(self, torque: float) -> bool:
    """a light hand held a moment, latched for a while (EVPilot)"""
    self.presence_cnt = self.presence_cnt + 1 if abs(torque) > PRESENCE_TORQUE_THRESHOLD else 0
    if self.presence_cnt >= PRESENCE_MIN_FRAMES:
      self.presence_hold = PRESENCE_HOLD_FRAMES
    elif self.presence_hold > 0:
      self.presence_hold -= 1
    return self.presence_hold > 0

  def _start_yield(self, CS):
    self.yielding = True
    self.yield_dir = int(np.sign(self.driver_torque))
    self.yield_scale = 0.0

  def _yield_limit(self, CS, new_torque: int, steer_cap: int) -> int:
    """the torque request with the push against the driver held back after a driver handoff (before the rate limits,
    so the result stays inside what the panda allows)"""
    if not self.yielding:
      return new_torque
    if CS.out.steeringPressed:
      self.yield_scale = 0.0
      if abs(self.driver_torque) >= YIELD_DIR_TORQUE_NM:
        self.yield_dir = int(np.sign(self.driver_torque))
    else:
      self.yield_scale = min(self.yield_scale + 1.0 / YIELD_RAMP_FRAMES, 1.0)
      if self.yield_scale >= 1.0:
        self.yielding = False
        return new_torque
    if self.yield_dir != 0 and new_torque * self.yield_dir < 0:
      limit = int(round(YIELD_OPPOSE_MAX + (steer_cap - YIELD_OPPOSE_MAX) * self.yield_scale))
      new_torque = int(np.clip(new_torque, -limit, limit))
    return new_torque

  def _reset_prearm(self):
    self.torque_prearm = False
    self.prearm_frames = 0
    self.prearm_torque_peak = 0
    self.prearm_stall_frames = 0

  def _end_prearm(self, outcome: str, hold_target: int):
    # record why the overlap ended so a road test can be triaged from the log
    self.prearm_last_outcome = outcome
    self.prearm_last_hold = hold_target
    self.prearm_last_frames = self.prearm_frames
    self.prearm_last_peak = self.prearm_torque_peak
    self._reset_prearm()

  def _update_torque_active(self, CS, lat_active: bool, desired_angle: float, actuators):
    self.torque_active_frames = self.torque_active_frames + 1 if self.torque_active else 0

    # torque-only hardware: no angle channel to fall back on, torque is the only lateral channel
    if not self.angle_supported:
      self.torque_active = lat_active
      self._reset_prearm()
      self.prearm_abort_lockout = 0
      self.eac_dead_frames = 0
      self.lat_active_last = lat_active
      return

    # driver forced full-time torque, or below the configured min angle speed: pin torque, but make
    # this a *make-before-break* handoff when the EPAS is actively holding an angle. Ramp torque up
    # under the still-active angle command (see _update_torque / _update_angle) and only release angle
    # once torque can carry the load, so the wheel is never left unsupported during the STEER_DELTA_UP
    # ramp. eac_dead_frames reset so a stale count doesn't bite when toggling back mid-drive.
    if self.force_torque or self.low_speed_force:
      self.eac_dead_frames = 0
      self.lat_active_last = lat_active
      if not lat_active:
        self.torque_active = False
        self._reset_prearm()
        self.prearm_abort_lockout = 0
        return
      if self.torque_active:
        self._reset_prearm()
        return
      # currently on angle. after a stalled handoff, stay on angle for the lockout before re-attempting
      if self.prearm_abort_lockout > 0:
        self.prearm_abort_lockout -= 1
        self._reset_prearm()
        return
      # decide whether to overlap (prearm) or switch immediately
      epas_holding = CS.eac_status == 2
      driver_took_over = self.hands_on and CS.out.steeringPressed
      steer_max = round(float(np.interp(CS.out.vEgoRaw, CCP.STEER_MAX_LOOKUP[0], CCP.STEER_MAX_LOOKUP[1])))
      hold_target = abs(int(round(float(actuators.torque) * steer_max)))
      if not epas_holding or driver_took_over or hold_target < TORQUE_PREARM_MIN_HOLD:
        # EPAS not holding (nothing to lose), driver already steering, or a near-straight wheel: switch now
        self.torque_active = True
        self._reset_prearm()
        return
      # overlap: torque ramps underneath the held angle
      self.torque_prearm = True
      self.prearm_frames += 1
      # track ramp progress: a new torque peak clears the stall count; no new peak = the ramp is stuck
      if abs(self.apply_torque_last) > self.prearm_torque_peak:
        self.prearm_torque_peak = abs(self.apply_torque_last)
        self.prearm_stall_frames = 0
      else:
        self.prearm_stall_frames += 1
      reached = abs(self.apply_torque_last) >= TORQUE_PREARM_EXIT_FRAC * hold_target
      stalled = self.prearm_stall_frames >= TORQUE_PREARM_STALL_FRAMES
      if reached:
        # bumpless: torque now carries the curve, release the angle servo. This is the exit on every
        # healthy ramp regardless of curve sharpness (relative threshold), not the frame cap.
        self.torque_active = True
        self._end_prearm("reached", hold_target)
      elif self.prearm_frames >= TORQUE_PREARM_MAX_FRAMES:
        # absolute backstop (~1.5s): cannot hold both channels forever. If the ramp stalled below the
        # hold torque, releasing angle now would reproduce the jerk, so ABORT back to angle (the servo
        # keeps holding the wheel) and lock out re-entry briefly; otherwise complete the switch. A stall
        # on a real curve should be rare (driver override is handled above).
        if stalled:
          self._end_prearm("abort", hold_target)
          self.prearm_abort_lockout = TORQUE_PREARM_ABORT_LOCKOUT
        else:
          self.torque_active = True
          self._end_prearm("backstop", hold_target)
      return

    # EPAS available and no published EacErrorCode
    epas_ready = CS.eac_status == 1 and CS.eac_error_code == 0
    # is the EPAS actually steering on angle
    eac_active = CS.eac_status == 2
    # how far the wheel is from the angle openpilot wants
    gap = abs(desired_angle - CS.out.steeringAngleDeg)

    if not lat_active:
      self.torque_active = False
      self._end_return()
    # enter torque the moment the driver touches the wheel, which is when the EPAS drops angle control
    # (FM Pilot Push Into the Turn Stays on Angle: not for a push into the turn while on angle, short of an escape)
    elif ((self.hands_on and CS.out.steeringPressed) or self.firm_push) and not (self.into_push and not self.torque_active):
      if not self.torque_active:
        self._start_yield(CS)
      self.torque_active = True
      self._end_return()
    # EPAS lost angle and won't recover, torque re-arms it
    elif self.eac_dead_frames >= EAC_RECOVER_FRAMES:
      if self.return_check > 0:  # FM Pilot Smooth Return: the EPAS didn't take this return
        self.return_fails += 1
        self.return_wait, self.return_check = RETURN_RETRY_FRAMES, 0
      if self.push_into_turn and not self.torque_active and abs(self.driver_torque) >= YIELD_DIR_TORQUE_NM:
        self._start_yield(CS)  # FM Pilot: kept on angle under a push into the turn, the torque doesn't fight the hand
      self.torque_active = True
    # fresh engage while EPAS is not ready yet
    elif not self.lat_active_last and not epas_ready:
      self.torque_active = True
    # hand back to angle once hands off and the wheel is settled near the commanded angle
    # (FM: not while still steering, and, from EVPilot, only after HANDS_OFF_EXIT_FRAMES with no hands at all and not
    # mid-turn or past the panda's lateral accel limit)
    elif (self.torque_active and self.torque_active_frames >= MIN_TORQUE_FRAMES and not self.hands_on and epas_ready and
          not CS.out.steeringPressed and self.hands_off_frames >= HANDS_OFF_EXIT_FRAMES):
      fw_max = float(np.interp(CS.out.vEgoRaw, EPAS_FW_MAX_ANGLE_BP, EPAS_FW_MAX_ANGLE_V)) * EPAS_FW_ANGLE_MARGIN
      iso_max = get_max_angle_vm(max(CS.out.vEgoRaw, 1.0), self.VM, CCP)
      # FM Pilot Smooth Return to Angle: mid-turn too, inside the EPAS and lateral-accel envelopes, the latter at the
      # speed the angle limiter looks ahead to (so the limiter won't unwind the wheel right after the handback); after
      # failed returns, the stock rule (RETURN_RETRY_FRAMES / RETURN_MAX_FAILS)
      smooth = self.smooth_return and self.return_wait == 0 and self.return_fails < RETURN_MAX_FAILS
      center_max = fw_max if smooth else HANDOFF_MAX_ANGLE_DEG
      if smooth:
        v_ahead = max(CS.out.vEgoRaw + self.a_lookahead, 1.0)
        iso_max = min(iso_max, get_max_angle_vm(v_ahead, self.VM, CCP) * RETURN_ENVELOPE_MARGIN)
      in_envelope = abs(CS.out.steeringAngleDeg) < min(fw_max, center_max, iso_max)
      # only once the wheel motion fits the EPAS rate budget
      thr_dps = float(np.interp(CS.out.vEgoRaw, EPAS_FW_RATE_BP, EPAS_FW_RATE_V)) * 100.0
      lo, hi = self.rate_budget.bounds(thr_dps, EPAS_FW_RATE_MARGIN)
      rate_settled = lo <= CS.out.steeringAngleDeg <= hi and abs(CS.out.steeringRateDeg) < UNWIND_HANDOFF_RATE
      max_gap = RETURN_MAX_GAP_DEG if smooth else HANDOFF_EXIT_DEG
      if in_envelope and rate_settled and gap < max_gap:
        self.torque_active = False
        if self.smooth_return:
          self.returning, self.return_frames, self.return_check = True, 0, RETURN_CHECK_FRAMES

    # count consecutive frames we are trying to steer on angle but the EPAS EAC is not active
    if lat_active and not self.torque_active and not eac_active:
      self.eac_dead_frames += 1
    else:
      self.eac_dead_frames = 0

    # FM Pilot Smooth Return to Angle: a return the EPAS took clears the failures
    if self.return_check > 0:
      if eac_active and not self.torque_active:
        self.return_check, self.return_fails = 0, 0
      else:
        self.return_check -= 1
    self.return_wait = max(self.return_wait - 1, 0)
    if not lat_active:
      self.return_fails, self.return_wait, self.return_check = 0, 0, 0

    self.lat_active_last = lat_active

  def _end_return(self):
    self.returning = False
    self.return_frames = 0

  def _update_angle(self, CS, lat_active: bool, desired_angle: float, desired_lat_accel: float):
    self.angle_active = lat_active and not self.torque_active

    # FM Pilot "give": follow a push (angle and hand torque are both positive left), ease back to the path after it
    if self.angle_active:
      excess = abs(self.driver_torque) - GIVE_DEADBAND_NM
      gs = int(np.sign(self.give_offset))
      if excess > 0.0:
        self.give_offset += float(np.sign(self.driver_torque)) * GIVE_RATE * excess * 0.01
        gs = int(np.sign(self.give_offset))
        if self.into_push and gs == self.into_sign:
          self.into_give = True
        elif gs != self.into_sign:
          self.into_give = False
        if self.into_give:
          self.give_path_peak, self.give_ref = gs * desired_angle, abs(self.give_offset)
      elif self.into_give and gs != 0:
        # Push Into the Turn, after letting go: the added angle stays while the path catches up (shrinking by what the
        # path gains), and as the path unwinds out of the turn it shrinks in proportion, gone when the path is straight;
        # always easing at INTO_GIVE_RETURN_RATE besides
        d, d_last = gs * desired_angle, gs * self.desired_angle_last
        g = abs(self.give_offset)
        if d >= d_last:
          g -= d - d_last
          if d >= self.give_path_peak:
            self.give_path_peak, self.give_ref = d, max(g, 0.0)
        else:
          g = min(g, self.give_ref * max(d, 0.0) / max(self.give_path_peak, 1.0))
        g -= INTO_GIVE_RETURN_RATE * 0.01
        self.give_offset = gs * max(g, 0.0)
        if self.give_offset == 0.0:
          self.into_give = False
      else:
        self.into_give = False
        self.give_offset -= float(np.clip(self.give_offset, -GIVE_RETURN_RATE * 0.01, GIVE_RETURN_RATE * 0.01))
      give_max = GIVE_MAX_DEG
      if self.into_give:
        give_max = max(GIVE_MAX_DEG, float(np.interp(CS.out.vEgoRaw, INTO_GIVE_MAX_BP, INTO_GIVE_MAX_V)))
      # above the cap (it shrinks with speed, and to GIVE_MAX_DEG when the push option lets go): ease down, never a snap
      if abs(self.give_offset) > give_max:
        self.give_offset = float(np.sign(self.give_offset)) * max(give_max, abs(self.give_offset) - INTO_GIVE_CAP_EASE * 0.01)
    else:
      self.give_offset = 0.0
      self.into_give = False

    apply_angle = desired_angle + self.give_offset
    saturated = False

    # FM Pilot Curb Guard: no further into the turn than when the inside front sensors saw something close (first, so a
    # release this frame already eases back through the smooth close below)
    apply_angle = self._curb_guard(CS, apply_angle, desired_angle - self.desired_angle_last)

    # FM Pilot Smooth Return to Angle: from where the wheel is (apply_angle_last is the measured angle while on
    # torque), move with the path and close the gap at RETURN_RATE at most; the limits below still apply after this
    if self.returning and self.angle_active:
      self.return_frames += 1
      follow = self.apply_angle_last + (desired_angle - self.desired_angle_last)
      apply_angle = follow + float(np.clip(apply_angle - follow, -RETURN_RATE * 0.01, RETURN_RATE * 0.01))
      if abs(desired_angle + self.give_offset - apply_angle) < RETURN_DONE_DEG or self.return_frames >= RETURN_MAX_FRAMES:
        self._end_return()
    elif self.returning:
      self._end_return()

    if self.curb_limit is not None and self.curb_sign * apply_angle > self.curb_sign * self.curb_limit:
      apply_angle = self.curb_limit

    # FM Pilot Smooth Turn-In (after the return's own close, which it leaves alone; a push of the driver's is never slowed)
    if (self.smooth_turn_in and self.angle_active and not self.returning and self.give_offset == 0.0
        and CS.out.vEgoRaw < TURNIN_MAX_SPEED):
      apply_angle = smooth_turn_in_step(apply_angle, self.apply_angle_last, self.turnin_rate)

    # use future v_ego so the jerk limit ramps the angle down before the lat-accel envelope shrinks
    v_lookahead = max(CS.out.vEgoRaw + self.a_lookahead, 1.0)
    apply_angle = apply_steer_angle_limits_vm(apply_angle, self.apply_angle_last, v_lookahead,
                                              CS.out.steeringAngleDeg, self.angle_active, CCP, self.VM)

    if self.angle_active:
      # EPAS absolute envelope
      fw_max = float(np.interp(CS.out.vEgoRaw, EPAS_FW_MAX_ANGLE_BP, EPAS_FW_MAX_ANGLE_V)) * EPAS_FW_ANGLE_MARGIN
      # deliverable steady-state angle is the tighter of the EPAS absolute limit and the VM lateral-
      # accel limit (the latter binds above ~8 m/s and is what the panda enforces). Commanding past it
      # while genuinely turning means the wheel can't reach the model's line -> saturation.
      angle_max = min(fw_max, get_max_angle_vm(max(CS.out.vEgoRaw, 1.0), self.VM, CCP))
      turning = abs(desired_lat_accel) > ANGLE_SAT_MIN_LAT_ACCEL
      saturated = (turning and abs(desired_angle) > angle_max) or self.curb_limiting
      apply_angle = float(np.clip(apply_angle, -fw_max, fw_max))

      # EPAS windowed rate budget
      thr_dps = float(np.interp(CS.out.vEgoRaw, EPAS_FW_RATE_BP, EPAS_FW_RATE_V)) * 100.0
      lo, hi = self.rate_budget.bounds(thr_dps, EPAS_FW_RATE_MARGIN)
      apply_angle = float(np.clip(apply_angle, lo, hi))

      # panda's per-frame jerk limit
      step = get_max_angle_delta_vm(max(CS.out.vEgoRaw, 1.0), self.VM, CCP) * PANDA_STEP_MARGIN
      apply_angle = float(np.clip(apply_angle, self.apply_angle_last - step, self.apply_angle_last + step))

    # debounce so a transient clamp/slew doesn't warn; counter resets whenever not saturated
    # (includes angle inactive and a handoff to the torque channel)
    self.angle_sat_frames = self.angle_sat_frames + 1 if saturated else 0
    self.angle_saturated = self.angle_sat_frames >= ANGLE_SAT_FRAMES

    # no wind-up: the give can't run ahead of what the limits let the command do
    if self.angle_active and self.give_offset != 0.0:
      self.give_offset = float(np.clip(apply_angle - desired_angle, min(0.0, self.give_offset), max(0.0, self.give_offset)))
    self.turnin_rate = (apply_angle - self.apply_angle_last) / 0.01
    self.apply_angle_last = apply_angle
    self.rate_budget.push(apply_angle)

  def _curb_guard(self, CS, apply_angle: float, path_step: float = 0.0) -> float:
    s = self.into_sign
    driver_adds = self.into_give and s * self.give_offset > 0.0  # the driver's own push into the turn is never held back
    self.curb_limiting = False
    if not (self.curb_guard and self.angle_active and s != 0 and CS.out.vEgoRaw < CURB_MAX_SPEED) or driver_adds:
      self._curb_release()
      return apply_angle
    if s != self.curb_sign:
      self._curb_release()
      self.curb_sign = s
    sensors = getattr(CS, "park_sensors", None) or {}

    def nearest(keys):
      return min((d for d in (sensors.get(k, math.inf) for k in keys) if d >= CURB_MIN_VALID_M), default=math.inf)

    near, far_side = nearest(CURB_INSIDE[s]), nearest(CURB_INSIDE[-s])
    if far_side < CURB_SQUEEZE_M:  # squeezed between two things: a wider turn is no better
      self._curb_release()
      self.curb_sign = s
      return apply_angle
    if self.curb_limit is None:
      if near < CURB_STOP_M:
        self.curb_limit = self.apply_angle_last
    else:
      self.curb_clear_frames = self.curb_clear_frames + 1 if near > CURB_CLEAR_M else 0
      if self.curb_clear_frames >= CURB_CLEAR_FRAMES:
        self._curb_release()
        self.curb_sign = s
    if self.curb_limit is not None:
      self.curb_shaped = False
      if s * apply_angle > s * self.curb_limit:
        self.curb_limiting = s * (apply_angle - self.curb_limit) > CURB_SAT_DEG
        return self.curb_limit
      return apply_angle
    # the slow zone: further in only by a share of the path's own step this frame, all of it at CURB_SLOW_M, none at
    # CURB_STOP_M (so it can't catch up while in the zone either); turning out is never held back
    slow_m = CURB_SLOW_LEFT_M if s > 0 else CURB_SLOW_M  # angle positive left: s = +1 is a left turn
    if near < slow_m and s * (apply_angle - self.apply_angle_last) > 0.0:
      share = float(np.clip((near - CURB_STOP_M) / (slow_m - CURB_STOP_M), 0.0, 1.0))
      self.curb_shaped = True
      step_in = min(max(s * path_step, 0.0) * share, s * (apply_angle - self.apply_angle_last))
      return self.apply_angle_last + s * step_in
    if self.curb_shaped and near >= slow_m:
      self.returning, self.return_frames = True, 0  # out of the slow zone: ease back onto the path, no jump
    self.curb_shaped = False
    return apply_angle

  def _curb_release(self):
    """End a hold; the command then eases back onto the path at RETURN_RATE (the smooth return's close), no jump."""
    if (self.curb_limit is not None or self.curb_shaped) and self.angle_active:
      self.returning, self.return_frames = True, 0
    self.curb_limit, self.curb_sign, self.curb_clear_frames, self.curb_shaped = None, 0, 0, False

  def notify_torque_refused(self):
    """The panda refused a 0x120 frame (echoed back on bus 192). On a refusal it zeroes its rate-limit and
    real-time memory, and refuses every request that is not within one rate step of zero, so the request must
    restart from zero or the refusals never end."""
    self.torque_refused = True

  def _update_toi_dropout(self, CS) -> bool:
    """True once the EPAS has not been taking the torque we request for long enough to release the request."""
    rack_active = getattr(CS, "toi_active", True)
    self.toi_seen_active = self.toi_seen_active or rack_active
    if rack_active or not self.torque_active or getattr(CS, "eac_status", 0) == 2:
      self.toi_inactive_frames = 0
    elif self.toi_act_cmd:
      # counts only frames that followed a sent request; our own release frames hold the count
      self.toi_inactive_frames += 1
    limit = TOI_DROPOUT_FRAMES if self.toi_seen_active else TOI_START_FRAMES
    if self.toi_inactive_frames >= limit + TOI_DROPOUT_WARN_FRAMES:
      self.toi_dropout_warn_hold = TOI_DROPOUT_WARN_HOLD_FRAMES
    elif rack_active:
      self.toi_dropout_warn_hold = 0
    self._count_down_toi_dropout_warn()
    return self.toi_inactive_frames >= limit

  def _count_down_toi_dropout_warn(self):
    # the warning outlives the torque stint it was raised in, and clears early only once the EPAS takes torque again
    self.toi_dropout_warn = self.toi_dropout_warn_hold > 0
    self.toi_dropout_warn_hold = max(self.toi_dropout_warn_hold - 1, 0)

  def _toi_clear_release(self, CS, toi_act: bool) -> bool:
    """True on the frames where the TOI request must be released to clear a latched EPAS ToiFlt, or to re-arm an EPAS
    that stopped taking torque without one. The release goes out as a blip (torque 0, request low), which the panda
    accepts at any time: it is not a steer_req mismatch."""
    self.toi_fault_frames = self.toi_fault_frames + 1 if getattr(CS, "toi_fault", False) else 0
    self.toi_clear_cooldown = max(self.toi_clear_cooldown - 1, 0)
    dropout = self._update_toi_dropout(CS)
    if (self.toi_clear_frames == 0 and self.toi_clear_cooldown == 0 and (self.toi_fault_frames >= TOI_CLEAR_LATCH_FRAMES or dropout) and
        self.frames_since_refusal >= TOI_CLEAR_QUIET_FRAMES and toi_act and
        self.rt_limiter.frames_since_blip >= TOI_CLEAR_BLIP_GAP_FRAMES):
      self.toi_clear_frames = TOI_BLIP_FRAMES
      self.toi_clear_cooldown = TOI_CLEAR_RETRY_FRAMES
      # the release also serves the high-angle blip, so restart that count: the next one is a full interval away
      self.toi_angle_limit_counter = 0
    if self.toi_clear_frames > 0:
      self.toi_clear_frames -= 1
      return True
    return False

  def _update_torque(self, CS, actuators):
    if not (self.torque_active or self.torque_prearm):
      self.yielding = False
      self.apply_torque_last = 0
      self.torque_cmd = 0
      self.toi_act_cmd = False
      self.toi_angle_limit_counter = 0
      self.rt_limiter.reset()
      self.torque_refused = False
      self.toi_fault_frames = 0
      self.toi_clear_frames = 0
      self.toi_clear_cooldown = 0
      self.toi_seen_active = False
      self.toi_inactive_frames = 0
      self._count_down_toi_dropout_warn()
      return

    if self.torque_refused:
      self.apply_torque_last = 0
      self.rt_limiter.refused()
      self.torque_refused = False
      self.frames_since_refusal = 0
    else:
      self.frames_since_refusal = min(self.frames_since_refusal + 1, TOI_CLEAR_QUIET_FRAMES)

    v_ego = CS.out.vEgoRaw
    steer_max = round(float(np.interp(v_ego, CCP.STEER_MAX_LOOKUP[0], CCP.STEER_MAX_LOOKUP[1])))
    # FM Pilot "Max Torque", as in carcontroller.py: steer_max scales the request, steer_cap is the most sent
    steer_cap = steer_max
    if self.high_torque:
      steer_cap = max(steer_max, round(float(np.interp(v_ego, *self.high_torque_lookup))))
    limits = CCP
    if self.high_torque and v_ego < CCP.FAST_RAMP_MAX_SPEED:
      limits = self.fast_ramp_params
    new_torque = self._yield_limit(CS, int(round(float(actuators.torque) * steer_max)), steer_cap)
    apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last,
                                                    CS.out.steeringTorque, limits, steer_cap)

    if abs(CS.out.steeringAngleDeg) > HIGH_ANGLE_THRESHOLD_DEG and not self.high_torque:
      cap = int(round(steer_cap * HIGH_ANGLE_CAP_FRAC))
      apply_torque = max(-cap, min(cap, apply_torque))
    apply_torque = self.rt_limiter.limit(apply_torque)

    # blip the TOI request when held at high angle so the EPAS does not latch ToiFlt.
    # apply_torque_last is FROZEN through the blip so torque resumes at the pre-blip value
    # (no assist sawtooth); the panda holds last torque for its rate limit through a
    # tolerated steer_req cut, so the resume passes safety (dev-shipped behavior).
    self.toi_angle_limit_counter, toi_act = common_fault_avoidance(
      abs(CS.out.steeringAngleDeg) >= TOI_MAX_ANGLE_DEG, self.torque_active or self.torque_prearm,
      self.toi_angle_limit_counter, TOI_MAX_ANGLE_FRAMES, TOI_BLIP_FRAMES)
    if self._toi_clear_release(CS, toi_act):
      toi_act = False
    self.toi_act_cmd = toi_act
    if toi_act:
      self.apply_torque_last = apply_torque
      self.torque_cmd = apply_torque
      self.rt_limiter.sent(apply_torque)
    else:
      self.torque_cmd = 0
      self.rt_limiter.blip()
