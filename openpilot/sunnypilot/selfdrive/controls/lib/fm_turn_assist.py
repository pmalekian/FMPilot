"""
FM Pilot: Turn Lead, Turn Hold, Smooth Turn Start and Finish Turn After Signal Cancels, for blinker turns at low speed,
and the Turn Assist log (fmControls.turnAssist).

Turn Lead and Turn Hold act only while a turn desire is active (the blinker turn that modeld's DesireHelper publishes as
modelDataV2SP.laneTurnDirection, from sunnypilot's Lane Turn Desire) or Finish Turn After Signal Cancels carries it, only
while openpilot is steering, and only at low speed: full below 15 mph, fading out by 20 mph. They fade with speed over
half a second. An active hold also fades over half a second when the turn desire ends. They only change the requested
curvature, so every steering limit after them still applies.

Turn Lead (FM_TurnLeadEnabled, off by default) starts the turn on time when a model turns in late. Between Turn Lead Min
Speed (FM_TurnLeadMinSpeed, 2 to 7 mph, default 7; full strength about 2.2 mph above it) and about 16 mph it reads the
curve of the planned path 1.3 s ahead (4 to 14 m) and, if that bends harder toward the turn than the model's request,
asks for 85% of it instead. It fades out as the truck's actual curve catches up (gone once the truck turns as tightly as
the path asks), and stays out when the truck is about to stop short of that point, the model steers away from the turn
or a lane change is under way. Its request never goes tighter than Turn Path Tightest Radius (FM_TurnPathMinRadius, 8 to
20 m, default 12; shared with Hold Path Source and Turn Nudge). Options (Turn Lead Settings, off by default):
  - Adaptive Look-Ahead (FM_TurnLeadAdaptive): instead of a fixed 1.3 s, it reads the path as far ahead as the steering
    actually lags: 0.5 s for a gentle curve (50 m radius or wider) up to 0.9 s for a tight one (12.5 m or tighter), never
    closer than 3 m, judged by the path's tightest bend toward the turn in the next 17 m. That is about openpilot's
    0.25 s steering delay plus the time the torque needs to build at the current ramp. A fixed 1.3 s at 12 to 16 mph
    asks for the turn 7 to 9 m before it starts (it cut the curb on 0000003a--83).
  - Wait for the Corner (FM_TurnLeadGate) and Turn Lead Start Distance (FM_TurnLeadGateDist, 3 to 10 m, default 5): Turn
    Lead only acts once the point where the planned path has turned more than 10 degrees toward the turn is within that
    distance (fading in over the 2 m before it). That point is 2 to 3 m into a 12 m corner, so at 5 m the lead starts
    about 2 to 3 m before the corner itself. Once the truck is turning, the path ahead bends right away, so the gate stays
    open; once the turn straightens out it closes.
  - Turn Lead Yields to Your Hands (FM_TurnLeadYield): a press against the turn while Turn Lead is adding (0.25 s, or
    1.5 Nm for 0.1 s) pauses Turn Lead before the truck has turned 10 degrees (back 0.5 s after you let go) and ends it for
    the rest of the turn after that, fading out over 0.4 s either way; a press before Turn Lead starts changes nothing. 000000af--8 +52.3 s: he pushed out
    at 1.75 Nm and Turn Lead kept adding 0.017-0.040 1/m.
Turn Lead runs before Turn Hold, so Turn Hold holds whatever Turn Lead asked for. Ported from StarPilot's Model Turn
Assist "turn lead" (openpilot/starpilot/lateral/model_turn_assist.py, Dom branch, Nov 2026, firestar5683 and StarPilot
contributors, MIT), with FM Pilot changes: a smooth speed fade in place of StarPilot's hard cutoff at 7 m/s, the low end
as a setting (StarPilot: fixed 3 m/s, about 6.7 mph) so it can reach turns pulling away from a stop, and the radius cap as
a setting (StarPilot: fixed 0.12 1/m, about 8 m) defaulting gentler, to 12 m. The look-ahead, gate and yield options are
FM Pilot's own.

Turn Hold keeps a model from letting go of a turn halfway (TSFDOM eases from about an 11 m radius to 30 m mid-turn). It
tracks the turn's peak request and keeps the request at no less than 90% of it, a floor that drops by 15% of the peak per
second after the peak. It releases for good once the truck has turned 75 degrees, after 8 s of moving, when the driver
steers against the turn, or when the turn ends. Built into it (fm-dev-sync folded these toggles, FM_FOLDED_DEFAULTS.md;
their old keys are not read):
  - Turn Nudge: a deliberate nudge into the turn (0.8 Nm for 0.15 s) at 2 to 8 mph, when the planned path right ahead
    already bends that way, adds up to 0.01 1/m for 0.6 s (less toward 8 mph). Steering against the turn, pressing
    into it, stopping or a lane change cancel it. It never feeds the hold's peak or its signal-cancel fade.
  - Hold Through Early Correction: at the start of a turn (under 5 mph and before the truck has turned 20 degrees),
    steering against the turn, for example straightening the truck before turning, doesn't release the hold. While you
    steer, the model's request passes through and the hold's fade is paused; once you let go it carries on from the
    same peak. Straightening doesn't count against the 75 degrees.
  - Ignore Brief Hand Blips: steering against the turn releases Turn Hold only once it has lasted 0.25 s, or at once
    with 1.5 Nm or more against the turn. A single frame read as pressed while your hand relaxes (00000070--77 +33.78 s:
    +0.14 Nm at 12.7 mph) used to release the hold for the rest of that turn.
  - Hold Starts at Turn-In: Turn Hold isn't used up before the turn. Its 8 s only count once the truck has turned 5
    degrees; until it has turned 10 degrees, steering against the turn (a hand resting on the wheel, or the wheel's own
    reaction as the blinker comes on) passes through like Hold Through Early Correction, at any speed Turn Hold works
    at, instead of releasing it. Before 10 degrees only a press against the turn lasting 1.5 s releases it (you aren't
    turning after all; 00000073's pre-turn presses lasted up to 0.97 s).
  - Hold Only Counts While Steering: while openpilot isn't steering (the truck stopped: no steering under 0.3 m/s; a
    steering fault; lateral paused) Turn Hold keeps no books: its peak, its 8 s and its 75 degrees stay as they were and
    it adds nothing. controlsd passes the truck's own curvature as the request then, which must not become the turn's
    peak.
  - Hold Ignores Crawl Spikes: below 5 mph the hold's peak only learns a request kept up for 0.3 s, so a split-second
    jump in the model's request while pulling away isn't held as the turn.
Options (Turn Hold Settings, off by default):
  - Hold Path Source: when starting a turn from a stop or a crawl (under about 2 mph), also take the turn from the planned
    path, so a model whose steering request still says straight there turns anyway. It uses 85% of the gentler of the
    path's curves at 4 m and 7 m, weighted down unless the path has already turned more than 10 degrees within 1.5 m
    (none past 5 m: the corner must be right there) and reaches at least 12 m ahead (none under 7 m), and never tighter
    than Turn Path Tightest Radius (FM_TurnPathMinRadius, 8 to 20 m, default 12; Turn Nudge's path uses it too). Turn
    Hold then holds that as usual. From StarPilot's Model Turn Assist curvature hold (plan source), same thresholds.
  - Hold Adds Your Steering: before the truck has turned 45 degrees, when you steer into the turn (hand torque toward
    the turn while the truck is turning that way), Turn Hold takes the truck's current curve as the turn to hold, up to
    full lock (Turn Path Tightest Radius doesn't apply: it is your curve), instead of releasing, so it keeps the help
    you gave once you let go and doesn't push back toward a wider turn while you hold the wheel in. Before 45 degrees
    steering into the turn never releases it, even before the truck has started turning; steering against the turn still
    releases it as above. Once the truck has passed 45 degrees (remembered for the rest of that turn, even if heading
    later dips below 45 degrees), it stops latching new driver input (whatever was added before 45 degrees stays frozen
    in the peak and exits normally) and driver pressure into the turn no longer blocks exit or release. Hand torque
    toward the turn is the same direction openpilot steers, so the wheel's own reaction (which reads against openpilot)
    can't trigger it. From StarPilot's Model Turn Assist curvature hold (driver-confirmed wind).
  - Hold Follows the Model's Exit: once the truck has passed 45 degrees in the turn, when the model asks for less than
    half of the hold's peak (it is letting go of the turn), Turn Hold fades out over half a second instead of keeping
    its floor until 75 degrees. In 00000073 (--8 +34.8 s, --8 +46.5 s, --2 +45.8 s) the floor kept the request 1 to 2.5 s
    tighter than the model until he steered out.
  - Stop Before Turning Starts Over: a stop before the truck has turned 10 degrees (a queue, a creep to the line) starts
    the turn over, so nothing learned on the way (the hold's peak, a release, Turn Lead paused or switched off by your
    hands) carries into the turn.

Smooth Turn Start (FM_TurnPhaseIn, off by default): whatever Turn Lead, Turn Hold and Turn Nudge add on top of the model's
request eases in over about 0.3 s (a 0.12 s low-pass) instead of arriving in one step; it still drops at once, so handing
back to the model is never delayed. A step makes openpilot's torque controller saturate and then swing the other way as
the truck catches up (00000068--1 +24.3 s: Turn Lead stepped from 0.016 to 0.050 1/m in 0.1 s, the request went to the
cap, then briefly steered out of the left turn at +25.4 s). The model's own request is never filtered.

Finish Turn After Signal Cancels (FM_TurnCarryThrough, off by default; works with Turn Hold or Turn Lead on): when the
turn desire ends while the truck is still turning that way (at least 0.01 1/m, a 100 m radius), for example the blinker
cancelling or self-cancelling mid-turn, Turn Assist keeps the turn going until the truck straightens out (under 0.008
1/m), for at most 6 s. It ends at once on steering against the turn (0.25 s, or 0.5 Nm), openpilot not steering, a lane
change or 20 mph. Only Turn Assist's own idea of the turn is kept: the model's desire, the "Turning" alert and lane
changes follow the blinker as before. Turn Lead and Turn Hold carry on with the carried turn; when it ends, an active hold
fades over 0.5 s as for a cancel. In 00000070--77 +25.8 s and --78 +56.7 s the blinker went off just as the truck turned in
and the request fell back to the model's nearly straight one. Built in (folded, always on with it; its old key
FM_TurnCarryTurnInOnly is not read):
  - Carry Only at Turn-In: no carry when the turn desire ends after the truck has turned 45 degrees, or once it is
    already straightening out (turning less than 70% as tightly as at the turn's tightest): that blinker cancel is the
    end of the turn, so an active hold fades out over 0.5 s as usual.

Turn Lead, Hold Path Source and Hold Adds Your Steering come from StarPilot's Model Turn Assist "turn lead" and curvature
hold (openpilot/starpilot/lateral/model_turn_assist.py, Dom branch, Nov 2026, firestar5683 and StarPilot contributors,
MIT). Ported from fm-dev-nav-settle ca08aac9 (fm_turn_assist.py) with the toggles above folded; Turn Boost is dropped.
"""
import math
from collections import deque

import numpy as np

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib.fm_math import step_toward

TurnDirection = custom.ModelDataV2SP.TurnDirection

PARAM_HOLD = "FM_TurnHoldEnabled"
PARAM_HOLD_PATH = "FM_TurnHoldPathSource"
PARAM_HOLD_DRIVER = "FM_TurnHoldDriverAdds"
PARAM_HOLD_FOLLOW_EXIT = "FM_TurnHoldFollowExit"
PARAM_RESTART_AFTER_STOP = "FM_TurnRestartAfterStop"
PARAM_PHASE_IN = "FM_TurnPhaseIn"  # Smooth Turn Start
PARAM_MIN_RADIUS = "FM_TurnPathMinRadius"  # Turn Path Tightest Radius (Turn Lead, Hold Path Source, Turn Nudge)
PARAM_LEAD = "FM_TurnLeadEnabled"
PARAM_LEAD_MIN_SPEED = "FM_TurnLeadMinSpeed"  # mph
PARAM_LEAD_ADAPTIVE = "FM_TurnLeadAdaptive"  # Adaptive Look-Ahead
PARAM_LEAD_GATE = "FM_TurnLeadGate"  # Wait for the Corner
PARAM_LEAD_GATE_DIST = "FM_TurnLeadGateDist"  # Turn Lead Start Distance, m
PARAM_LEAD_YIELD = "FM_TurnLeadYield"  # Turn Lead Yields to Your Hands
PARAM_LEAD_FOLLOW = "FM_TurnLeadFollowPath"  # Turn Lead Follows the Path (made for angle steering)
PARAM_CARRY = "FM_TurnCarryThrough"  # Finish Turn After Signal Cancels
PARAM_LEAD_ANGLE = "FM_TurnLeadAngleLookAhead"  # Turn Lead on Angle: 0 Off (as on torque), 1 0.5 s, 2 0.3 s
PARAM_PULL_HOLD = "FM_TurnPullAwayHold"  # Keep the Curve Pulling Away Mid-Turn
PARAM_FOLLOW_PLAN = "FM_TurnFollowPlan"  # Follow the Plan in Turns
# Folded on fm-dev-sync (always on): six into Turn Hold, Carry Only at Turn-In into Finish Turn After Signal Cancels.
# Their old keys stay declared and are never read.
FOLDED_KEYS = ("FM_TurnNudgeEnabled", "FM_TurnHoldEarlyCorrection", "FM_TurnHoldReleaseDebounce",
               "FM_TurnHoldStartsAtTurnIn", "FM_TurnHoldSteeringOnly", "FM_TurnHoldSteadyPeak", "FM_TurnCarryTurnInOnly")

FULL_SPEED = 15 * CV.MPH_TO_MS
MAX_SPEED = 20 * CV.MPH_TO_MS
FADE_TIME = 0.5  # s
HOLD_RATIO = 0.9
HOLD_DECAY = 0.15  # fraction of the peak per second, after the peak
HOLD_MAX_HEADING = math.radians(75.)
HOLD_MAX_TIME = 8.0  # s of moving
HOLD_MOVING_SPEED = 0.5  # m/s
HOLD_EARLY_MAX_SPEED = 5 * CV.MPH_TO_MS  # Hold Through Early Correction: the start of a turn is under this speed
HOLD_EARLY_MAX_HEADING = math.radians(20.)  # and before the truck has turned this much
# Ignore Brief Hand Blips: steering against the turn releases Turn Hold only once it lasts this long, or at once past
# HOLD_AGAINST_TORQUE_FIRM against the turn (00000070--77 +33.78 s: one 10 ms frame read pressed at +0.14 Nm, 12.7 mph)
HOLD_AGAINST_TIME = 0.25  # s
# Hold Follows the Model's Exit: past this much turned, once the model asks less than this share of the hold's peak (and
# you aren't pressing into the turn), Turn Hold fades out over FADE_TIME. 00000073: --8 +34.8 s, --8 +46.5 s and
# --2 +45.8 s the model let go and the floor kept the request 1-2.5 s tighter until he steered out.
HOLD_EXIT_TURNED = math.radians(45.)
HOLD_EXIT_FRAC = 0.5
# Hold Starts at Turn-In: Turn Hold isn't spent before the turn. 00000073: --3 +13.4 s the 8 s ran out on the approach
# (blinker on at 20 mph), --8 +13.44 s a 0.62 Nm press as the blinker came on, --5 +8.64 s one 10 ms frame at 1.01 Nm
# (most likely the wheel's reaction to openpilot's torque) each released it before the truck had turned.
HOLD_CLOCK_TURNED = math.radians(5.)   # the 8 s only counts once the truck has turned this much
HOLD_START_TURNED = math.radians(10.)  # before this, a press against the turn passes through without releasing
HOLD_AGAINST_TORQUE_FIRM = 1.5  # Nm: a press against the turn this firm releases at once (else after 0.25 s)
HOLD_START_RELEASE_TIME = 1.5  # s: before HOLD_START_TURNED, a press against the turn this long still releases (you
                               # aren't turning after all); 00000073's pre-turn presses lasted up to 0.97 s
# Hold Ignores Crawl Spikes: below this speed Turn Hold's peak only learns what has been asked for HOLD_STEADY_TIME
HOLD_STEADY_MAX_SPEED = 5 * CV.MPH_TO_MS
HOLD_STEADY_TIME = 0.3  # s
HOLD_STEADY_FRAMES = int(round(HOLD_STEADY_TIME / DT_CTRL))

# Turn Lead Yields to Your Hands: a press against the turn while Turn Lead is adding (HOLD_AGAINST_TIME, or
# HOLD_AGAINST_TORQUE_FIRM at once) pauses it before the truck has turned HOLD_START_TURNED, until you have let go
# for LEAD_YIELD_RESUME; past that it ends Turn Lead for the turn. 000000af--8 +52.3 s: he pushed out at 1.75 Nm and
# Turn Lead kept adding 0.017-0.040 1/m.
LEAD_YIELD_RESUME = 0.5  # s
LEAD_YIELD_NONE, LEAD_YIELD_PAUSED, LEAD_YIELD_OFF = 0, 1, 2
# Road fix (Dec 3 evening review): the yield fired on the wheel's own motion. All 18 yields while steering on angle on
# Dec 2-3 came from a press "against" the turn lasting 10-50 ms (1.5-7.5 Nm) with the wheel turning at 100-280 deg/s, the
# servo winding it in under a resting hand, and each cut Turn Lead to 0 in one frame (00000139 --26 +16.1 s, Dec 3 18:22
# right: 0.037 -> 0, the wheel kicked back ~30 deg; Frankie bookmarked it). Only 2 of 24 yields since Dec 2 lasted longer
# (160 and 500 ms, on torque). So a firm press counts once it has lasted LEAD_YIELD_FIRM_TIME (any press still after
# HOLD_AGAINST_TIME), and what Turn Lead added then fades out over LEAD_YIELD_FADE_TIME instead of dropping at once.
LEAD_YIELD_FIRM_TIME = 0.1  # s
LEAD_YIELD_FADE_TIME = 0.4  # s
# Turn Lead ends smoothly when the signal cancels (Dec 4, 2026): the turn desire ending mid-turn (no Finish Turn carry, no
# Turn Hold exit) used to return the model's request at once, so what Turn Lead added vanished in one frame. 0000013d --2
# +18.0 s (09:05 right, angle): the blinker cancelled with the wheel at 268 deg and Turn Lead adding 0.040 1/m (~107 deg);
# the wheel unwound to 182 deg in 0.4 s, then turned back in to 204 as the model's own request kept rising. Now what was
# applied last frame stays as a floor under the model's request and comes down over LEAD_SIGNAL_END_FADE_TIME (at least as
# fast as the model itself unwinds; LEAD_YIELD_FADE_TIME with a press against the turn); it ends once the model's request
# reaches it, and at once with lateral off, a lane change, a new turn desire or the model steering the other way.
LEAD_SIGNAL_END_FADE_TIME = 1.0  # s

# Finish Turn After Signal Cancels: keep the turn going while the truck is still turning that way
CARRY_START_CURVATURE = 0.01  # 1/m (100 m): the truck must be turning at least this tightly when the turn desire ends
CARRY_END_CURVATURE = 0.008  # 1/m (125 m): the turn is done once the truck straightens past this
CARRY_MAX_TIME = 6.0  # s
HOLD_AGAINST_TORQUE = 0.5  # Nm: a press against the carried turn this firm ends the carry at once (else HOLD_AGAINST_TIME)
# Carry Only at Turn-In (folded): no carry once the truck has turned this far, or is already straightening out (its curve
# below this share of the turn's tightest) when the turn desire ends. 00000073--8 +35.2 s: the blinker self-cancelled
# 51 deg into a left, as the wheel unwound (16 m vs 9 m at the tightest), and the carry kept Turn Hold's floor 2 s past
# the model.
CARRY_TURN_IN_MAX = math.radians(45.)
CARRY_UNWIND_FRAC = 0.7

# Turn Lead (from StarPilot's TURN_LEAD_*)
LEAD_TIME = 1.3  # s of travel to the path point it reads
LEAD_DIST = (4.0, 14.0)  # m
LEAD_PROBE_SPAN = 3.0  # m: a second point this much further, the gentler of the two is used
LEAD_MIN_SPEED_LIMITS = (2.0, 7.0)  # mph, Turn Lead Min Speed setting; 7 is about StarPilot's 3 m/s
LEAD_MIN_SPEED_DEFAULT = 7.0  # mph
LEAD_FADE_IN = 1.0  # m/s (about 2.2 mph) from the min speed to full strength
LEAD_FULL_TO, LEAD_MAX_SPEED = 6.0, 7.0  # m/s, about 13.4 and 15.7 mph
LEAD_SCALE = 0.85
LEAD_ENGAGED_FRAC = 0.5  # full until the truck turns half as tightly as the path asks, gone when it turns as tightly
# Turn Lead Follows the Path (FM_TurnLeadFollowPath, off by default, Dec 2026): Turn Lead asks for the path's whole curve
# (no LEAD_SCALE) and keeps asking while the path bends harder than the model, instead of handing back as the truck's
# own curve catches up. The hand-back suits torque, where the wheel lags the request; on angle steering the truck
# follows the request within ~0.1 s (Dec 2), so the hand-back settles where engaged = (1 - engaged) / (1 -
# LEAD_ENGAGED_FRAC), at 2/3 of what Turn Lead asks (57% of the path's curve with LEAD_SCALE), and the turn runs wide
# whenever the model asks less than that. With it on the path itself ends Turn Lead: as it straightens out of the
# corner its curve drops below the model's.
LEAD_FOLLOW_SCALE = 1.0
# Road fix (route 00000123--3f6a43346e, Dec 3): the path ahead still bends after the model has started unwinding, so
# Follows the Path kept adding 0.03-0.065 1/m for ~1 s past the apex (Frankie pulled out at ~2.5 Nm, the truck
# S-wobbled), and it switched on and off frame to frame while slowing into a turn (the stop gate). So with it: once the
# truck has turned LEAD_FOLLOW_EXIT_TURNED and the model's request drops under LEAD_FOLLOW_EXIT_FRAC of its peak in this
# turn, Turn Lead fades out over LEAD_FOLLOW_EXIT_TIME and stays out for the turn; and what it adds never drops faster than
# LEAD_FOLLOW_DROP_RATE (the driver's hands and a lane change still end it at once).
LEAD_FOLLOW_EXIT_TURNED = math.radians(10.0)
LEAD_FOLLOW_EXIT_FRAC = 0.9
LEAD_FOLLOW_EXIT_TIME = 0.25  # s: the fade once past the apex
LEAD_FOLLOW_EXIT_MIN = 0.01   # 1/m: a model peak this tight before its unwinding counts
LEAD_FOLLOW_DROP_RATE = 0.25  # 1/m per s
LEAD_MODEL_OPPOSE = 0.003  # 1/m: no Lead while the model steers away from the turn by more than this; Turn Nudge needs
                           # more room than this between the path and the request
LEAD_STOP_MARGIN = 1.5
LEAD_DECEL_GATE = -0.5  # m/s^2: braking harder than this counts as stopping (Turn Lead, Turn Nudge)
# Adaptive Look-Ahead: seconds of travel to read ahead, by how tight the path bends there (1/m)
LEAD_ADAPTIVE_CURVATURE = (0.02, 0.08)  # 50 m and 12.5 m radius
LEAD_ADAPTIVE_TIME = (0.5, 0.9)  # s
LEAD_ADAPTIVE_DIST = (3.0, 14.0)  # m
# Turn Lead on Angle (FM_TurnLeadAngleLookAhead, Off by default, Dec 3 2026). Two things made Turn Lead start turns early
# and too tight on angle (00000139--14 +37.6 s, 18:10 left: it asked for the 12 m cap while the model asked 36 m and
# whipped the wheel to 278 deg at 250 deg/s; --9 +22.7 s and --10 +46 s turned in before the corner):
# - The circle through a planned point (2y/d^2) overstates the curve. The plan's positions are the comma's, at the
#   windshield about 2.5 m ahead of the rear axle, and that point swings sideways as soon as the truck yaws, so 4 m ahead
#   the circle reads about twice the plan's own curve (at +38.0 s: circle 0.087, the plan's yaw rate / speed 0.052 at
#   0.6 s). On torque the 85% scale and the hand-back hid most of it; Follows the Path, made for angle, didn't.
# - The look-ahead (0.5-1.3 s) makes up for the torque channel's lag; on angle the wheel follows within ~0.05 s and the
#   model's request already leads by its 0.3 s action time.
# So on angle it reads the plan's own curve (its yaw rate over its planned speed, as modeld turns a plan into a request)
# this many seconds ahead, the gentler of that and LEAD_ANGLE_SPAN later (StarPilot's dual probe, in time). On torque
# Turn Lead is unchanged, except in a turn that was steered on angle: after a handover to torque mid-turn (a push) it keeps
# reading the plan's own curve; the circle added 0.05-0.09 1/m (up to the radius cap) on top of the driver's push in every
# such Dec 2-3 turn (00000123, 0000011d, 0000013b/13c), against 0.02-0.04 on angle.
LEAD_ANGLE_TIMES = (None, 0.5, 0.3)  # s: setting 0 Off, 1, 2
LEAD_ANGLE_SPAN = 0.3  # s
LEAD_ANGLE_DIST = (1.5, 8.0)  # m: the distance the stop check reads to
# Keep the Curve Pulling Away Mid-Turn (FM_TurnPullAwayHold, off by default, Dec 3 2026): action-head models (Chronos)
# output a lateral accel that modeld divides by the speed squared. Pulling away briskly from a stop in the middle of a
# turn, the speed squared grows faster than the model's lateral accel does, so the curve it asks for collapses while its
# own planned path still turns: 00000139--12 +58.8 s (18:09 right) asked 0.079 -> 0.017 1/m in 1 s (wheel 199 -> 21 deg,
# 14 deg into the turn), the plan still bending 0.05-0.08 1/m; the blinker then self-cancelled. After a near stop
# (under PULL_STOP_SPEED) once the truck has turned PULL_ARM_TURNED and is asking at least PULL_ARM_CURVATURE toward the
# turn, the request toward the turn is kept at no less than the gentler of what was applied the frame before and the
# planned path's tightest curve over PULL_PATH_T of travel (orientation rate / planned speed). So it only ever slows the
# unwinding to the pace the path itself straightens; it never adds curve. It ends once the model's request catches up,
# at PULL_END_SPEED, after PULL_MAX_TIME moving, at 75 deg turned, on a press against the turn, a lane change or
# openpilot not steering.
PULL_STOP_SPEED = 1.0  # m/s
PULL_ARM_TURNED = math.radians(5.0)
PULL_ARM_CURVATURE = 0.02  # 1/m
PULL_PATH_T = (0.3, 1.0)  # s
PULL_PATH_MIN_SPEED = 1.0  # m/s: the planned speed the path's curvature is worked out with is floored here

# Follow the Plan in Turns (FM_TurnFollowPlan, off by default, Dec 4 2026): during a blinker turn (Turn Assist's speed fade:
# full under 15 mph, gone by 20) the model's request is kept within a band around its own planned path's curve FOLLOW_PLAN_LOOK
# ahead (plan_yaw_curvature: yaw rate over planned speed, as modeld turns a plan into a request; low-passed over
# FOLLOW_PLAN_TAU): within FOLLOW_PLAN_BAND of it plus FOLLOW_PLAN_MARGIN, on either side, so never steering against a
# plan that turns. Why (Chronos on angle, Dec 4): its request and its own plan disagreed in the bad turns while the plan
# stayed sane: 00000141 --1 +21 s a crawl into a queue asked 0.44-0.60 1/m (full lock) with the plan at ~0.13;
# 00000140 --1 +5.5 s a pull-away asked 0.097 RIGHT while the plan turned hard LEFT (desire left); 00000142 --4 +51 s
# the request turned in ~1 s before the plan curved (cut in tight); 00000142 --4 +21.5 s and 0000013e --5 +45.9 s it
# asked a third to half of the curve Frankie then drove, the plan close to it. Over 19 openpilot turns on Dec 4, in the 12
# he corrected the plan's curve (0.3 s ahead) was within 0.011 1/m of what he drove on average, the request 0.034. The
# plan partly follows what the truck already does, so it guards the request rather than replacing it: where the two agree
# (most good turns) nothing changes. Applied first, before Turn Lead and Turn Hold, faded in and out with the turn.
FOLLOW_PLAN_LOOK = 0.3     # s ahead on the plan
FOLLOW_PLAN_BAND = 0.2     # the request may differ from the plan's curve by this share of it...
FOLLOW_PLAN_MARGIN = 0.01  # ...plus this (1/m): near-straight plans still leave room for lane keeping
FOLLOW_PLAN_TAU = 0.15     # s: low-pass on the plan's curve (20 Hz model, steps between frames)
PULL_END_SPEED = 6.0  # m/s, about 13 mph
PULL_MAX_TIME = 4.0  # s moving
PULL_MAX_TURNED = math.radians(75.0)
# Wait for the Corner (Start Distance gate)
LEAD_GATE_HEADING = 10.0  # deg toward the turn: where the path counts as turning
LEAD_GATE_DIST_LIMITS = (3.0, 10.0)  # m, setting
LEAD_GATE_DIST_DEFAULT = 5.0
LEAD_GATE_FADE = 2.0  # m: from no lead to full lead

# Turn Hold path source (from StarPilot's CURVATURE_HOLD_PLAN_* / ONSET_* / REACH_*)
HOLD_PATH_MAX_SPEED = 2.0 * CV.MPH_TO_MS
HOLD_PATH_LOOKAHEAD = (4.0, 7.0)  # m
HOLD_PATH_SCALE = 0.85
HOLD_PATH_ONSET_HEADING = 10.0  # deg
HOLD_PATH_ONSET = (1.5, 5.0)  # m: full weight if the path starts turning within 1.5 m, none past 5 m
HOLD_PATH_REACH = (7.0, 12.0)  # m: none if the path reaches less than 7 m ahead, full from 12 m

NUDGE_MIN_SPEED = 2.0 * CV.MPH_TO_MS
NUDGE_MAX_SPEED = 8.0 * CV.MPH_TO_MS
NUDGE_MIN_TORQUE = 0.8  # Nm into the signaled turn
NUDGE_CONFIRM_TIME = 0.15
NUDGE_DURATION = 0.6
NUDGE_FADE_TIME = 0.15
NUDGE_MAX_CURVATURE = 0.01  # 1/m added to the normal request

HOLD_DRIVER_MIN_CURVATURE = 0.003  # 1/m: the truck must already be turning the turn's way (StarPilot's CONFIRM_MIN)
HOLD_DRIVER_MAX_CURVATURE = 0.25  # 1/m (4 m): beyond the R1S's full lock (about 6.6 m), only guards a bad reading

# Smooth Turn Start: first-order low-pass on the extra request while it rises (about 90% after 0.3 s)
PHASE_IN_TAU = 0.12  # s
PHASE_IN_ALPHA = DT_CTRL / (PHASE_IN_TAU + DT_CTRL)

MIN_RADIUS_LIMITS = (8.0, 20.0)  # m
MIN_RADIUS_DEFAULT = 12.0

# Logged in fmControls.turnAssist: where the turn came from and why Turn Hold let go (same numbers as the log enums).
# SOURCE_CARRY is Finish Turn After Signal Cancels.
SOURCE_NONE, SOURCE_DESIRE, SOURCE_CARRY = 0, 1, 2
RELEASE_NONE, RELEASE_DRIVER, RELEASE_TURNED, RELEASE_TIME, RELEASE_MODEL_EXIT = 0, 1, 2, 3, 4


def plan_circle_curvature(xs, ys, lookahead: float) -> float:
  """Curvature of the circle from the truck through the first planned point at least `lookahead` m away (2y/d^2,
  positive to the right like desiredCurvature). From StarPilot's _plan_circle_curvature."""
  px, py = 0.0, 0.0
  for x, y in zip(xs, ys, strict=False):
    try:
      x, y = float(x), float(y)
    except (TypeError, ValueError, OverflowError):
      return 0.0
    if not (math.isfinite(x) and math.isfinite(y)):
      return 0.0
    px, py = x, y
    if math.hypot(x, y) >= lookahead:
      break
  d2 = px * px + py * py
  if d2 < 1.0:
    return 0.0
  return 2.0 * py / d2


def plan_turn_onset(model_v2) -> float:
  """Distance to the first planned point where the path heads more than 10 degrees off straight. From StarPilot."""
  xs, ys = model_v2.position.x, model_v2.position.y
  for i in range(2, min(len(xs), len(ys))):
    dx, dy = xs[i] - xs[i - 1], ys[i] - ys[i - 1]
    if abs(dx) < 0.001 and abs(dy) < 0.001:
      continue
    if abs(math.degrees(math.atan2(dy, dx))) > HOLD_PATH_ONSET_HEADING:
      return math.hypot(xs[i], ys[i])
  return math.inf


def plan_turn_onset_toward(model_v2, sign: int, heading_deg: float = LEAD_GATE_HEADING) -> float:
  """Distance to the first planned point where the path heads more than heading_deg toward the turn (right for sign +1:
  the calibrated frame's y is to the right), or inf."""
  try:
    xs, ys = model_v2.position.x, model_v2.position.y
    for i in range(1, min(len(xs), len(ys))):
      dx, dy = float(xs[i]) - float(xs[i - 1]), float(ys[i]) - float(ys[i - 1])
      if abs(dx) < 0.001 and abs(dy) < 0.001:
        continue
      if sign * math.degrees(math.atan2(dy, dx)) > heading_deg:
        return math.hypot(float(xs[i]), float(ys[i]))
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    pass
  return math.inf


def plan_max_curvature(model_v2, sign: int, max_dist: float, spacing: float = 1.5) -> float:
  """Tightest bend toward the turn (>= 0, 1/m) along the planned path within max_dist: heading change between points
  at least `spacing` m apart, over the distance between their segment midpoints."""
  try:
    xs, ys = model_v2.position.x, model_v2.position.y
  except AttributeError:
    return 0.0
  pts = [(0.0, 0.0)]
  for x, y in zip(xs, ys, strict=False):
    try:
      x, y = float(x), float(y)
    except (TypeError, ValueError, OverflowError):
      return 0.0
    if not (math.isfinite(x) and math.isfinite(y)):
      return 0.0
    if math.hypot(x - pts[-1][0], y - pts[-1][1]) >= spacing:
      pts.append((x, y))
    if math.hypot(x, y) > max_dist:
      break
  best, prev, s = 0.0, None, 0.0
  for (x0, y0), (x1, y1) in zip(pts, pts[1:], strict=False):
    seg = math.hypot(x1 - x0, y1 - y0)
    heading, mid = math.atan2(y1 - y0, x1 - x0), s + seg / 2.0
    if prev is not None:
      best = max(best, sign * (heading - prev[0]) / (mid - prev[1]))
    prev, s = (heading, mid), s + seg
  return best


def plan_dual_probe(model_v2, d_near: float, d_far: float) -> float:
  """The gentler of the path's curvature at two distances, 0 if they disagree on direction. From StarPilot."""
  try:
    xs, ys = model_v2.position.x, model_v2.position.y
  except AttributeError:
    return 0.0
  near = plan_circle_curvature(xs, ys, d_near)
  far = plan_circle_curvature(xs, ys, d_far)
  if near * far <= 0.0:
    return 0.0
  return near if abs(near) < abs(far) else far


def plan_yaw_curvature(model_v2, t: float) -> float:
  """The planned path's own curve t s from now (1/m, positive right): its yaw rate over its planned speed (floored at
  PULL_PATH_MIN_SPEED), interpolated. 0 without a plan."""
  try:
    ts, yr, vx = model_v2.orientationRate.t, model_v2.orientationRate.z, model_v2.velocity.x
    n = min(len(ts), len(yr), len(vx))
    if n == 0:
      return 0.0
    k = [float(yr[i]) / max(float(vx[i]), PULL_PATH_MIN_SPEED) for i in range(n)]
    out = float(np.interp(t, [float(ts[i]) for i in range(n)], k))
    return out if math.isfinite(out) else 0.0
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return 0.0


def plan_path_curvature(model_v2, sign: int, t_from: float, t_to: float) -> float:
  """Tightest curve toward the turn (>= 0, 1/m) the planned path drives between t_from and t_to s from now: its yaw rate
  over its planned speed (floored at PULL_PATH_MIN_SPEED). 0 without a plan."""
  try:
    t = model_v2.orientationRate.t
    yr, vx = model_v2.orientationRate.z, model_v2.velocity.x
    best = 0.0
    for i in range(min(len(t), len(yr), len(vx))):
      ti = float(t[i])
      if ti < t_from:
        continue
      if ti > t_to:
        break
      k = sign * float(yr[i]) / max(float(vx[i]), PULL_PATH_MIN_SPEED)
      if math.isfinite(k):
        best = max(best, k)
    return best
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return 0.0


def turn_sign(direction) -> int:
  """Curvature sign of a turn. desiredCurvature is positive to the RIGHT (calibrated frame is forward-right-down;
  controlsd's curvature is -VM.calc_curvature of a left-positive steering angle), so a right turn is +1."""
  if direction == TurnDirection.turnRight:
    return 1
  if direction == TurnDirection.turnLeft:
    return -1
  return 0


class FmTurnAssist:
  def __init__(self, params):
    self.params = params
    self.hold_enabled = False
    self.hold_path = False
    self.hold_driver = False
    self.hold_follow_exit = False
    self.restart_after_stop = False
    self.phase_in = False
    self.max_curvature = 1.0 / MIN_RADIUS_DEFAULT
    self.lead_enabled = False
    self.lead_min_speed = LEAD_MIN_SPEED_DEFAULT * CV.MPH_TO_MS
    self.lead_adaptive = False
    self.lead_gate = False
    self.lead_gate_dist = LEAD_GATE_DIST_DEFAULT
    self.lead_yield = False
    self.lead_follow = False
    self.lead_angle_time: float | None = None
    self.angle_active = False  # openpilot is steering on the angle channel (fmCarState.angleActive)
    self.pull_hold = False
    self.follow_plan = False
    self.carry_enabled = False
    self.carry_sign = 0  # Finish Turn After Signal Cancels: the turn being carried, 0 when none
    self.carry_time = 0.0
    self.carry_done = False  # the carry for this turn has ended; wait for a new turn desire
    self.carry_against = 0.0
    self.restarts = 0  # Stop Before Turning Starts Over: times this turn was started over (logged)
    self.amount = 0.0  # 0..1 fade
    self._end_clear()
    self._reset_turn(0)
    self._clear_log(0.0)
    self.read_params()

  def read_params(self) -> None:
    was_enabled = self.enabled
    self.hold_enabled = self.params.get_bool(PARAM_HOLD)
    self.hold_path = self.params.get_bool(PARAM_HOLD_PATH)
    self.hold_driver = self.params.get_bool(PARAM_HOLD_DRIVER)
    self.hold_follow_exit = self.params.get_bool(PARAM_HOLD_FOLLOW_EXIT)
    self.restart_after_stop = self.params.get_bool(PARAM_RESTART_AFTER_STOP)
    self.phase_in = self.params.get_bool(PARAM_PHASE_IN)
    try:
      radius = float(self.params.get(PARAM_MIN_RADIUS, return_default=True) or MIN_RADIUS_DEFAULT)
    except (TypeError, ValueError):
      radius = MIN_RADIUS_DEFAULT
    if not math.isfinite(radius):
      radius = MIN_RADIUS_DEFAULT
    self.max_curvature = 1.0 / float(np.clip(radius, *MIN_RADIUS_LIMITS))
    self.lead_enabled = self.params.get_bool(PARAM_LEAD)
    self.lead_min_speed = self._read_float(PARAM_LEAD_MIN_SPEED, LEAD_MIN_SPEED_DEFAULT, LEAD_MIN_SPEED_LIMITS) * CV.MPH_TO_MS
    self.lead_adaptive = self.params.get_bool(PARAM_LEAD_ADAPTIVE)
    self.lead_gate = self.params.get_bool(PARAM_LEAD_GATE)
    self.lead_gate_dist = self._read_float(PARAM_LEAD_GATE_DIST, LEAD_GATE_DIST_DEFAULT, LEAD_GATE_DIST_LIMITS)
    self.lead_yield = self.params.get_bool(PARAM_LEAD_YIELD)
    self.lead_follow = self.params.get_bool(PARAM_LEAD_FOLLOW)
    try:
      i = int(self.params.get(PARAM_LEAD_ANGLE, return_default=True) or 0)
    except (TypeError, ValueError, OverflowError):
      i = 0
    self.lead_angle_time = LEAD_ANGLE_TIMES[i] if 0 <= i < len(LEAD_ANGLE_TIMES) else None
    self.pull_hold = self.params.get_bool(PARAM_PULL_HOLD)
    self.follow_plan = self.params.get_bool(PARAM_FOLLOW_PLAN)
    self.carry_enabled = self.params.get_bool(PARAM_CARRY)
    if was_enabled and not self.enabled:
      self.reset()

  def reset(self, desired_curvature: float = 0.0) -> None:
    """Clear active turn, carry and published log state when the last Turn Assist feature is disabled."""
    self.carry_sign = 0
    self.carry_time = 0.0
    self.carry_against = 0.0
    self.carry_done = True
    self.restarts = 0
    self.amount = 0.0
    self._end_clear()
    self._reset_turn(0)
    self._clear_log(desired_curvature)

  def _read_float(self, key: str, default: float, limits) -> float:
    """A number setting, clipped to its limits; unset, unreadable or not finite -> default (as fm-dev-nav-settle)."""
    try:
      value = float(self.params.get(key, return_default=True) or default)
    except (TypeError, ValueError):
      value = default
    if not math.isfinite(value):
      value = default
    return float(np.clip(value, *limits))

  def _reset_turn(self, sign: int) -> None:
    self.sign = sign
    self.peak = 0.0
    self.since_peak = 0.0
    self.heading = 0.0
    self.turn_time = 0.0
    self.hold_released = False
    self.hold_exit_curvature = 0.0
    self.hold_exit_amount = 0.0
    self.turn_ended = False
    self.nudge_time = 0.0
    self.nudge_remaining = 0.0
    self.against_time = 0.0
    self.extra = 0.0  # Smooth Turn Start: what is applied on top of the model's request, toward the turn
    self.turned = 0.0  # rad the truck has turned toward the turn since it started (every turn, hold or not)
    self.past_exit_turned = False  # once the truck passes HOLD_EXIT_TURNED (45 deg), it stays crossed for this turn
    self.peak_actual = 0.0  # 1/m: the truck's tightest curve toward the turn so far
    self.release_reason = RELEASE_NONE
    self.exit_fade = 0.0  # Hold Follows the Model's Exit: 1 -> 0 while the released hold fades out
    self.exit_fade_curvature = 0.0  # toward: what was applied when it started
    self.applied = 0.0  # toward: what the last frame applied (after Smooth Turn Start)
    self.steady = deque(maxlen=HOLD_STEADY_FRAMES)  # Hold Ignores Crawl Spikes: the last 0.3 s of the hold's input
    self.lead_prev = 0.0  # Turn Lead Yields to Your Hands: what Turn Lead added last frame
    self.lead_against = 0.0
    self.lead_paused = False
    self.lead_resume = 0.0
    self.lead_off = False
    self.lead_firm = 0.0        # s the current firm press against the turn has lasted
    self.lead_fade_step = 0.0   # 1/m per frame: Turn Lead fading out after yielding to your hands (0: not fading)
    self.lead_angle_turn = False  # this turn has been steered on angle: Turn Lead on Angle keeps its probe after a handover
    self.follow_model_peak = 0.0  # Follows the Path: the model's tightest request toward this turn
    self.follow_fade = 1.0        # 1 until past the model's apex, then down to 0 over FADE_TIME
    self.follow_last = 0.0        # what Follows the Path added last frame
    self.settle_armed = False  # Settle After Turn / Early Right Push: must be seen idle during this turn first
    self.pull_state = 0      # Keep the Curve Pulling Away: 0 idle, 1 armed (stopped mid-turn), 2 holding, 3 done
    self.pull_prev = 0.0     # toward: what was applied last frame (the floor never rises above it)
    self.plan_filt = None    # Follow the Plan in Turns: the low-passed plan curve (toward), None until the turn's first frame
    self.pull_time = 0.0     # s moving since the stop
    self.pull_against = 0.0  # s the current press against the turn has lasted
    self.pull_added = False  # it has held the request up at least once since the stop

  def _clear_log(self, desired_curvature: float) -> None:
    """Per-frame record of what Turn Assist did, for fmControls.turnAssist. Nothing here feeds back into control."""
    self.log_source = SOURCE_NONE
    self.log_in = self.log_out = float(desired_curvature)
    self.log_lead = self.log_driver = self.log_path = self.log_floor = 0.0
    self.log_nudge = self.log_smooth_cut = self.log_exit = self.log_floor_level = 0.0
    self.log_early = False
    self.log_pull = 0.0
    self.log_follow = 0.0  # Follow the Plan in Turns: what it changed (toward: + more into the turn, - less)
    self.log_plan = 0.0    # and the plan's curve it used (toward)

  @property
  def enabled(self) -> bool:
    return self.hold_enabled or self.lead_enabled or self.pull_hold or self.follow_plan

  def lead_curvature(self, model_v2, sign: int, v_ego: float, a_ego: float, actual_curvature: float) -> float:
    """Turn Lead's request toward the turn (>= 0, before the fade), or 0."""
    lo = self.lead_min_speed
    speed_w = float(np.interp(v_ego, [lo, lo + LEAD_FADE_IN, LEAD_FULL_TO, LEAD_MAX_SPEED], [0.0, 1.0, 1.0, 0.0]))
    if model_v2 is None or speed_w <= 0.0:
      return 0.0
    d_near = self.lead_distance(model_v2, sign, v_ego)
    if a_ego < LEAD_DECEL_GATE and v_ego ** 2 / (2.0 * -a_ego) < LEAD_STOP_MARGIN * d_near:
      return 0.0  # stopping short of the point it reads
    scale = LEAD_FOLLOW_SCALE if self.lead_follow else LEAD_SCALE
    if self.lead_angle_mode:  # Turn Lead on Angle: the plan's own curve
      near = plan_yaw_curvature(model_v2, self.lead_angle_time)
      far = plan_yaw_curvature(model_v2, self.lead_angle_time + LEAD_ANGLE_SPAN)
      lead = sign * (0.0 if near * far <= 0.0 else (near if abs(near) < abs(far) else far)) * scale
    else:
      lead = sign * plan_dual_probe(model_v2, d_near, d_near + LEAD_PROBE_SPAN) * scale
    lead = min(lead, self.max_curvature)
    if lead <= 0.0:
      return 0.0
    engage_w = 1.0
    if not self.lead_follow:
      engaged = max(sign * actual_curvature, 0.0) / lead
      engage_w = float(np.clip((1.0 - engaged) / (1.0 - LEAD_ENGAGED_FRAC), 0.0, 1.0))
    gate_w = 1.0
    if self.lead_gate:
      onset = plan_turn_onset_toward(model_v2, sign)
      gate_w = float(np.interp(onset, [self.lead_gate_dist, self.lead_gate_dist + LEAD_GATE_FADE], [1.0, 0.0])) \
        if math.isfinite(onset) else 0.0
    return lead * speed_w * engage_w * gate_w

  @property
  def lead_angle_mode(self) -> bool:
    """Turn Lead on Angle reads the plan's own curve: on angle, and for the rest of a turn that was steered on angle."""
    return self.lead_angle_time is not None and (self.angle_active or self.lead_angle_turn)

  def lead_distance(self, model_v2, sign: int, v_ego: float) -> float:
    """How far ahead Turn Lead reads the path: a fixed 1.3 s of travel, or with Adaptive Look-Ahead 0.5 to 0.9 s by how
    tightly the planned path bends toward the turn anywhere in the next 17 m."""
    if self.lead_angle_mode:
      return float(np.clip(self.lead_angle_time * v_ego, *LEAD_ANGLE_DIST))  # Turn Lead on Angle
    if not self.lead_adaptive:
      return float(np.clip(LEAD_TIME * v_ego, *LEAD_DIST))
    bend = plan_max_curvature(model_v2, sign, LEAD_DIST[1] + LEAD_PROBE_SPAN)
    lead_time = float(np.interp(bend, LEAD_ADAPTIVE_CURVATURE, LEAD_ADAPTIVE_TIME))
    return float(np.clip(lead_time * v_ego, *LEAD_ADAPTIVE_DIST))

  def hold_path_curvature(self, model_v2, sign: int) -> float:
    """Turn Hold's path source toward the turn (>= 0, before the fade), or 0."""
    try:
      xs = model_v2.position.x
      reach = float(xs[-1]) if len(xs) else 0.0
      path = sign * plan_dual_probe(model_v2, *HOLD_PATH_LOOKAHEAD) * HOLD_PATH_SCALE
      onset = plan_turn_onset(model_v2)
    except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
      return 0.0
    if not (math.isfinite(reach) and math.isfinite(path)) or path <= 0.0:
      return 0.0
    onset_w = float(np.interp(onset, HOLD_PATH_ONSET, [1.0, 0.0])) if math.isfinite(onset) else 0.0
    reach_w = float(np.interp(reach, HOLD_PATH_REACH, [0.0, 1.0]))
    return min(path, self.max_curvature) * onset_w * reach_w

  def turn_nudge(self, out, sign, v_ego, a_ego, model_v2, steering_pressed, steering_torque, lat_active, lane_changing):
    """Turn Nudge (always on with Turn Hold): a deliberate nudge into the turn adds a little, briefly."""
    stopping = a_ego < LEAD_DECEL_GATE and v_ego ** 2 / (-2.0 * a_ego) < HOLD_PATH_LOOKAHEAD[0]
    hand_torque = sign * steering_torque
    if (not self.hold_enabled or not lat_active or lane_changing or stopping
        or not NUDGE_MIN_SPEED <= v_ego < NUDGE_MAX_SPEED or (steering_pressed and hand_torque > 0.0)):
      self.nudge_time = self.nudge_remaining = 0.0
      return out

    room = self.hold_path_curvature(model_v2, sign) - max(0.0, sign * out)
    if room <= LEAD_MODEL_OPPOSE:
      self.nudge_time = self.nudge_remaining = 0.0
      return out

    if steering_pressed and hand_torque <= -NUDGE_MIN_TORQUE:
      if self.nudge_time < NUDGE_CONFIRM_TIME:
        self.nudge_time += DT_CTRL
        if self.nudge_time >= NUDGE_CONFIRM_TIME:
          self.nudge_remaining = NUDGE_DURATION
    else:
      self.nudge_time = 0.0

    speed_weight = (NUDGE_MAX_SPEED - v_ego) / (NUDGE_MAX_SPEED - NUDGE_MIN_SPEED)
    fade = min(self.nudge_remaining / NUDGE_FADE_TIME, 1.0)
    self.nudge_remaining = max(0.0, self.nudge_remaining - DT_CTRL)
    return out + sign * min(room, NUDGE_MAX_CURVATURE) * speed_weight * fade

  def update(self, desired_curvature: float, turn_direction, v_ego: float, actual_curvature: float,
             steering_pressed: bool, lat_active: bool, model_v2=None, a_ego: float = 0.0,
             lane_changing: bool = False, steering_torque: float = 0.0, queue_hold: bool = False,
             settle_active: bool = False, angle_active: bool = False) -> float:
    """angle_active: openpilot is steering on the angle channel (fmCarState.angleActive), for Turn Lead on Angle.
    queue_hold: Queue Guard (fmModel.queueGuard) is holding the turn back, its desire hidden: never a carry.
    settle_active: Settle After Turn / Early Right Push (fmModel) is active; once active for the current turn, Turn
    Hold ends its floor with a 0.5 s fade and does not restart for that turn."""
    self._clear_log(desired_curvature)
    self.angle_active = bool(angle_active)
    desire_sign = turn_sign(turn_direction) if self.enabled else 0
    # Finish Turn After Signal Cancels: once the desire ends, the carried turn's sign while it lasts
    sign = self._carry(desire_sign, v_ego, actual_curvature, steering_pressed, steering_torque, lat_active, lane_changing,
                       queue_hold)
    self.log_source = SOURCE_DESIRE if desire_sign != 0 else (SOURCE_CARRY if sign != 0 else SOURCE_NONE)
    step = DT_CTRL / FADE_TIME
    if sign == 0 and self.hold_exit_amount > 0.0:
      self.turn_ended = True
      # Only carry the last applied hold into the exit. Do not update its peak.
      self.amount = max(self.amount - step, 0.0)
      self.hold_exit_amount = max(self.hold_exit_amount - step, 0.0)
      driver_opposes = steering_pressed and not (self.hold_driver and not self.past_exit_turned
                                                 and self.sign * steering_torque < 0.0)
      if (self.hold_enabled and lat_active and not driver_opposes and not lane_changing
          and v_ego < MAX_SPEED and self.hold_exit_amount > 0.0):
        toward = self.sign * desired_curvature
        correction = max(self.hold_exit_curvature - toward, 0.0)
        self.log_exit = correction * self.hold_exit_amount
        self.log_out = desired_curvature + self.sign * self.log_exit
        return self.log_out
      self._reset_turn(0)
      return desired_curvature

    if sign != 0:
      self._end_clear()
    elif self.sign != 0 and self.lead_prev > 0.0 and not self.turn_ended:
      # the signal cancelled while Turn Lead was adding: start from what was applied last frame, never a step
      self.end_sign = self.sign
      self.end_floor = self.applied
      self.end_model_prev = self.applied - self.extra  # the model's request last frame (applied = model + extra)
      self.end_gap = max(self.extra, 0.0)
    if sign != self.sign or self.turn_ended:
      self._reset_turn(sign)
      self.restarts = 0
    elif (self.restart_after_stop and sign != 0 and not lat_active and v_ego < HOLD_MOVING_SPEED
          and self.turned < HOLD_START_TURNED
          and (self.peak > 0.0 or self.hold_released or self.lead_off or self.lead_paused or self.turned > 0.0)):
      # Stop Before Turning Starts Over: stopped before the truck has turned 10 degrees (a queue, a creep to the line):
      # nothing learned on the way (hold peak, a release, Turn Lead paused or switched off by a press) carries into the turn
      self._reset_turn(sign)
      self.restarts = min(self.restarts + 1, 255)
    if sign != 0:
      self.lead_angle_turn = self.lead_angle_turn or self.angle_active
      self.turned += sign * actual_curvature * v_ego * DT_CTRL
      if self.turned >= HOLD_EXIT_TURNED:
        self.past_exit_turned = True
      self.peak_actual = max(self.peak_actual, sign * actual_curvature)
      if not settle_active:
        self.settle_armed = True

    # the speed fade is only worked out during a turn: this line runs on every control step of every drive
    target = float(np.interp(v_ego, [FULL_SPEED, MAX_SPEED], [1.0, 0.0])) if (sign != 0 and lat_active) else 0.0
    self.amount = step_toward(self.amount, target, step)
    self.hold_exit_amount = 0.0
    if self.amount <= 0.0 or sign == 0:
      self.extra = 0.0
      if sign == 0 and self.end_sign != 0:
        return self._signal_end(desired_curvature, lat_active, lane_changing, steering_pressed, steering_torque)
      self.lead_prev = 0.0  # nothing added this frame (a later signal cancel has nothing to fade)
      return desired_curvature

    out = desired_curvature
    toward = sign * out  # positive when the request turns the turn's way

    # Follow the Plan in Turns, first: Turn Lead and Turn Hold build on the guarded request
    if self.follow_plan and lat_active and not lane_changing and model_v2 is not None:
      toward = self._follow_plan(toward, sign, model_v2)
      out = sign * toward

    # Turn Lead, before Turn Hold, so Turn Hold holds whatever it asked for
    lead_yields = self.lead_enabled and self.lead_yield and self._lead_yield(sign, steering_pressed, steering_torque)
    lead_ok = self.lead_enabled and not lane_changing and toward > -LEAD_MODEL_OPPOSE
    if not (lead_ok and not lead_yields):
      self.follow_last = 0.0  # your hands, a lane change or the model steering away end it, nothing to carry
    if lead_ok and not lead_yields:
      self.lead_fade_step = 0.0
      lead = self.lead_curvature(model_v2, sign, v_ego, a_ego, actual_curvature)
      if self.lead_follow:
        lead = self._follow_shape(lead, toward)
      if lead > max(toward, 0.0):
        out = sign * (toward + (lead - toward) * self.amount)
        self.log_lead = sign * out - toward
        toward = sign * out
    elif lead_ok and self.lead_prev > 0.0:
      # yielding to your hands: what Turn Lead added fades out over LEAD_YIELD_FADE_TIME, never a step (a lane change or
      # the model steering away still end it at once)
      if self.lead_fade_step <= 0.0:
        self.lead_fade_step = self.lead_prev * DT_CTRL / LEAD_YIELD_FADE_TIME
      self.log_lead = max(self.lead_prev - self.lead_fade_step, 0.0)
      toward += self.log_lead
      out = sign * toward
    self.lead_prev = self.log_lead

    if self.pull_hold:
      out, toward = self._pull_away_hold(out, toward, sign, v_ego, model_v2, steering_pressed, steering_torque,
                                         lat_active, lane_changing)

    before_hold = out
    model_toward = sign * desired_curvature
    # Hold Only Counts While Steering: with lateral off the request coming in is the truck's own curvature, not a
    # request, so the hold neither learns from it nor adds to it
    if self.hold_enabled and not self.hold_released and lat_active:
      if v_ego >= HOLD_MOVING_SPEED and self.turned >= HOLD_CLOCK_TURNED:
        self.turn_time += DT_CTRL  # time stopped (waiting to turn) and before turn-in doesn't count toward the 8 s
      self.heading += sign * actual_curvature * v_ego * DT_CTRL
      # Hand torque is positive to the LEFT and curvature positive to the RIGHT, so torque into the turn is sign * torque < 0
      # Before 45 deg, steering into the turn never releases the hold (you often start turning the wheel before the truck
      # turns) and adopts the truck's curve once turning that way. Once 45 deg is passed (remembered for the rest of the
      # turn), Hold Adds Your Steering stops latching new input and driver pressure into the turn no longer blocks exit
      # or release.
      into_turn = steering_pressed and self.hold_driver and not self.past_exit_turned and sign * steering_torque < 0.0
      driver_adds = into_turn and sign * actual_curvature > HOLD_DRIVER_MIN_CURVATURE
      against = steering_pressed and not into_turn
      self.against_time = self.against_time + DT_CTRL if against else 0.0
      if against:
        # Ignore Brief Hand Blips: a press against the turn only counts once it lasts or is firm
        against = self.against_time >= HOLD_AGAINST_TIME - 1e-6 or sign * steering_torque >= HOLD_AGAINST_TORQUE_FIRM
      pressing_against = steering_pressed and sign * steering_torque > 0.0
      early_correction = pressing_against and (
        (v_ego < HOLD_EARLY_MAX_SPEED and self.heading < HOLD_EARLY_MAX_HEADING and self.turn_time < HOLD_MAX_TIME)
        or (self.turned < HOLD_START_TURNED and self.against_time < HOLD_START_RELEASE_TIME))
      if early_correction:
        # Straightening before the turn: pass the request through, pause the fade, keep the peak; don't release
        self.heading = max(self.heading, 0.0)
        self.log_early = True
      elif against or self.heading >= HOLD_MAX_HEADING or self.turn_time >= HOLD_MAX_TIME:
        self.hold_released = True
        self.release_reason = (RELEASE_DRIVER if against else
                               RELEASE_TURNED if self.heading >= HOLD_MAX_HEADING else RELEASE_TIME)
      elif settle_active and self.settle_armed:
        # Settle After Turn / Early Right Push is active for this turn: end the hold with a 0.5 s fade and stay out
        self.hold_released = True
        self.release_reason = RELEASE_MODEL_EXIT
        if self.peak > 0.0:
          self.exit_fade, self.exit_fade_curvature = 1.0, self.applied
      elif (self.hold_follow_exit and self.past_exit_turned and not into_turn and self.peak > 0.0
            and model_toward < HOLD_EXIT_FRAC * self.peak):
        # the model is letting go of the turn: fade the hold out from what was applied, instead of keeping the floor
        self.hold_released = True
        self.release_reason = RELEASE_MODEL_EXIT
        self.exit_fade, self.exit_fade_curvature = 1.0, self.applied
      else:
        if driver_adds:
          wound = min(sign * actual_curvature, HOLD_DRIVER_MAX_CURVATURE)  # your curve, not the slider's
          if wound > toward:
            out = sign * (toward + (wound - toward) * self.amount)
            self.log_driver = sign * out - toward
            toward = sign * out
        if self.hold_path and model_v2 is not None and v_ego < HOLD_PATH_MAX_SPEED:
          path = self.hold_path_curvature(model_v2, sign)
          if path > toward:
            out = sign * (toward + (path - toward) * self.amount)
            self.log_path = sign * out - toward
            toward = sign * out
        # Hold Ignores Crawl Spikes: under 5 mph the peak only learns what has been asked for 0.3 s
        self.steady.append(toward)
        learn = min(self.steady) if v_ego < HOLD_STEADY_MAX_SPEED else toward
        if learn >= self.peak:
          self.peak, self.since_peak = learn, 0.0
        else:
          self.since_peak += DT_CTRL
        floor = self.peak * max(HOLD_RATIO - HOLD_DECAY * self.since_peak, 0.0)
        self.log_floor_level = floor
        if toward < floor:
          out = sign * (toward + (floor - toward) * self.amount)
          self.log_floor = sign * out - toward

    if self.exit_fade > 0.0:
      self.exit_fade = max(self.exit_fade - step, 0.0)
      correction = max(self.exit_fade_curvature - toward, 0.0) * self.exit_fade
      if lat_active and correction > 0.0:
        out = sign * (toward + correction)
        self.log_exit = correction
        toward = sign * out

    if lat_active and sign * (out - before_hold) > 0.0:
      self.hold_exit_curvature = sign * out
      self.hold_exit_amount = 1.0 if self.exit_fade <= 0.0 else self.exit_fade  # a signal cancel continues this fade
    # The timing nudge never feeds the hold peak or its signal-cancel fade.
    before_nudge = out
    out = self.turn_nudge(out, sign, v_ego, a_ego, model_v2, steering_pressed, steering_torque, lat_active, lane_changing)
    self.log_nudge = sign * (out - before_nudge)
    self.log_out = self._smooth_start(desired_curvature, out, sign)
    return self.log_out

  def _pull_away_hold(self, out: float, toward: float, sign: int, v_ego: float, model_v2, steering_pressed: bool,
                      steering_torque: float, lat_active: bool, lane_changing: bool) -> tuple[float, float]:
    """Keep the Curve Pulling Away Mid-Turn (see PULL_STOP_SPEED's notes): (out, toward) after it."""
    # a press against the turn counts as Turn Hold's does: once it lasts HOLD_AGAINST_TIME or is HOLD_AGAINST_TORQUE_FIRM
    # (a hand settling on the wheel at the stop is neither), and only once it is holding
    pressing = steering_pressed and sign * steering_torque > 0.0
    self.pull_against = self.pull_against + DT_CTRL if pressing else 0.0
    against = pressing and (self.pull_against >= HOLD_AGAINST_TIME - 1e-6 or sign * steering_torque >= HOLD_AGAINST_TORQUE_FIRM)
    if self.pull_state == 3 or lane_changing or (against and self.pull_state == 2) or self.turned >= PULL_MAX_TURNED:
      self.pull_state = 3 if self.pull_state else 0
      return out, toward
    if v_ego < PULL_STOP_SPEED:
      # stopped or crawling mid-turn: (re)arm with what is asked now
      if self.turned >= PULL_ARM_TURNED and toward >= PULL_ARM_CURVATURE:
        self.pull_state, self.pull_prev, self.pull_time, self.pull_added = 1, toward, 0.0, False
      elif self.pull_state == 2:
        self.pull_state = 3
      return out, toward
    if self.pull_state == 0:
      return out, toward
    self.pull_state = 2
    self.pull_time += DT_CTRL
    if not lat_active or v_ego >= PULL_END_SPEED or self.pull_time > PULL_MAX_TIME:
      self.pull_state = 3
      return out, toward
    floor = min(self.pull_prev, plan_path_curvature(model_v2, sign, *PULL_PATH_T), self.max_curvature)
    if toward >= floor:
      if self.pull_added:
        self.pull_state = 3  # the model has caught up
      else:
        self.pull_prev = toward  # not unwinding yet: follow it
      return out, toward
    self.pull_added = True
    self.log_pull = (floor - toward) * self.amount
    toward += self.log_pull
    self.pull_prev = toward
    return sign * toward, toward

  def _follow_plan(self, toward: float, sign: int, model_v2) -> float:
    """Follow the Plan in Turns: the request (toward) kept within a band around the plan's own curve, faded with amount."""
    plan = sign * plan_yaw_curvature(model_v2, FOLLOW_PLAN_LOOK)
    if self.plan_filt is None:
      self.plan_filt = plan
    else:
      self.plan_filt += (plan - self.plan_filt) * min(DT_CTRL / FOLLOW_PLAN_TAU, 1.0)
    p = self.plan_filt
    room = abs(p) * FOLLOW_PLAN_BAND + FOLLOW_PLAN_MARGIN
    guarded = min(max(toward, p - room), p + room)
    new = toward + (guarded - toward) * self.amount
    self.log_follow, self.log_plan = new - toward, p
    return new

  def _end_clear(self) -> None:
    self.end_sign = 0         # Turn Lead ending after the signal cancelled: the turn's sign, 0 when not fading
    self.end_floor = 0.0      # toward: the floor under the model's request, coming down
    self.end_model_prev = 0.0  # toward: the model's request last frame
    self.end_gap = 0.0        # toward: floor minus the model's request when the signal cancelled

  def _signal_end(self, desired_curvature: float, lat_active: bool, lane_changing: bool, steering_pressed: bool,
                  steering_torque: float) -> float:
    """After the signal cancels mid-turn: what was applied comes down to the model's request (LEAD_SIGNAL_END_FADE_TIME)."""
    s = self.end_sign
    toward = s * desired_curvature
    if not lat_active or lane_changing or toward <= -LEAD_MODEL_OPPOSE:
      self._end_clear()
      return desired_curvature
    against = steering_pressed and s * steering_torque > 0.0
    fade_time = LEAD_YIELD_FADE_TIME if against else LEAD_SIGNAL_END_FADE_TIME
    step = max(self.end_gap * DT_CTRL / fade_time, self.end_model_prev - toward)
    self.end_floor -= step
    self.end_model_prev = toward
    if self.end_floor <= toward:
      self._end_clear()
      return desired_curvature
    self.log_lead = self.end_floor - toward
    self.log_out = s * self.end_floor
    return self.log_out

  def _follow_shape(self, lead: float, model_toward: float) -> float:
    """Turn Lead Follows the Path: out once the model is past its apex (fading over LEAD_FOLLOW_EXIT_TIME), and never dropping faster
    than LEAD_FOLLOW_DROP_RATE (see LEAD_FOLLOW_SCALE's notes)."""
    self.follow_model_peak = max(self.follow_model_peak, model_toward)
    if (self.follow_fade >= 1.0 and self.turned >= LEAD_FOLLOW_EXIT_TURNED and self.follow_model_peak >= LEAD_FOLLOW_EXIT_MIN
        and model_toward < LEAD_FOLLOW_EXIT_FRAC * self.follow_model_peak):
      self.follow_fade = 1.0 - DT_CTRL / LEAD_FOLLOW_EXIT_TIME
    elif self.follow_fade < 1.0:
      self.follow_fade = max(self.follow_fade - DT_CTRL / LEAD_FOLLOW_EXIT_TIME, 0.0)
    shaped = max(lead * self.follow_fade, self.follow_last - LEAD_FOLLOW_DROP_RATE * DT_CTRL)
    self.follow_last = max(shaped, 0.0)
    return self.follow_last

  def _lead_yield(self, sign: int, steering_pressed: bool, steering_torque: float) -> bool:
    """Turn Lead Yields to Your Hands: True while Turn Lead must not add this frame. Only a press against the turn
    made while Turn Lead is adding counts, so pressing before it starts (straightening, a creep) changes nothing."""
    if self.lead_off:
      return True
    against = steering_pressed and sign * steering_torque > 0.0
    engaged = against and (self.lead_prev > LEAD_MODEL_OPPOSE or self.lead_paused)
    self.lead_against = self.lead_against + DT_CTRL if engaged else 0.0
    self.lead_firm = self.lead_firm + DT_CTRL if (engaged and sign * steering_torque >= HOLD_AGAINST_TORQUE_FIRM) else 0.0
    if engaged and (self.lead_against >= HOLD_AGAINST_TIME - 1e-6 or self.lead_firm >= LEAD_YIELD_FIRM_TIME - 1e-6):
      if self.turned >= HOLD_START_TURNED:
        self.lead_off, self.lead_paused = True, False  # into the turn: you are steering it, for the rest of it
      else:
        self.lead_paused, self.lead_resume = True, LEAD_YIELD_RESUME  # before turn-in: back once you let go
      return True
    if self.lead_paused:
      self.lead_resume = LEAD_YIELD_RESUME if against else self.lead_resume - DT_CTRL
      if self.lead_resume <= 0.0:
        self.lead_paused = False
    return self.lead_paused

  def fill_log(self, msg) -> None:
    """Write this frame's record into fmControls.turnAssist. msg is a fresh message, so a field at its default (0,
    False, none) is left alone: with no turn only the request in and out are written, 2 fields instead of 22, on every
    control step."""
    if self.sign == 0 and self.log_source == SOURCE_NONE and self.amount == 0.0 and self.log_exit == 0.0:
      # no turn and nothing fading: _reset_turn(0) and _clear_log() left every other field at 0
      if self.log_in:
        msg.requestIn = float(self.log_in)
      if self.log_out:
        msg.requestOut = float(self.log_out)
      return
    for name, value in (
      ("sign", int(self.sign if (self.log_source != SOURCE_NONE or self.log_exit > 0.0) else 0)),
      ("source", int(self.log_source)),
      ("amount", float(self.amount)),
      ("requestIn", float(self.log_in)),
      ("requestOut", float(self.log_out)),
      ("lead", float(self.log_lead)),
      ("driverAdds", float(self.log_driver)),
      ("holdPath", float(self.log_path)),
      ("holdFloor", float(self.log_floor)),
      ("nudge", float(self.log_nudge)),
      ("smoothCut", float(self.log_smooth_cut)),
      ("exitFade", float(self.log_exit)),
      ("holdActive", bool(self.hold_enabled and self.sign != 0 and not self.hold_released and self.log_source != SOURCE_NONE)),
      ("holdPeak", float(self.peak)),
      ("holdFloorLevel", float(self.log_floor_level)),
      ("turned", float(math.degrees(self.turned))),
      ("holdTurned", float(math.degrees(self.heading))),
      ("holdTime", float(self.turn_time)),
      ("releaseReason", int(self.release_reason)),
      ("earlyCorrection", bool(self.log_early)),
      ("againstTime", float(self.against_time)),
      ("leadYield", LEAD_YIELD_OFF if self.lead_off else (LEAD_YIELD_PAUSED if self.lead_paused else LEAD_YIELD_NONE)),
      ("restarts", int(self.restarts)),
      ("pullAwayHold", float(self.log_pull)),
      ("followPlan", float(self.log_follow)),
      ("planCurvature", float(self.log_plan)),
    ):
      if value:
        setattr(msg, name, value)

  def _next_carry(self, sign: int, v_ego: float, actual_curvature: float, steering_pressed: bool, steering_torque: float,
                  lat_active: bool, lane_changing: bool, queue_hold: bool = False) -> tuple[int, float, float, bool]:
    """Compute the next carry state (carry_sign, carry_time, carry_against, carry_done) without mutating self."""
    if sign != 0 or not self.carry_enabled or not self.enabled:
      return 0, 0.0, 0.0, sign == 0  # a carry only follows a turn desire seen while this was on

    if queue_hold:
      # Queue Guard hides the turn desire while the truck waits behind a car: that is a wait, not the blinker cancelling
      # mid-turn, so it never starts (or keeps) a carry. The turn comes back as a fresh turn when the hold lets go.
      return 0, 0.0, 0.0, True

    carry_sign, carry_time, carry_against, carry_done = self.carry_sign, self.carry_time, self.carry_against, self.carry_done
    if carry_sign == 0:
      # the turn desire just ended: start only if a turn was active and the truck is turning that way now
      if (carry_done or self.sign == 0 or self.turn_ended
          or self.sign * actual_curvature < CARRY_START_CURVATURE):
        return 0, carry_time, carry_against, True
      # Carry Only at Turn-In (folded): past 45 deg, or already straightening out, the cancel is the end of the turn
      if self.turned >= CARRY_TURN_IN_MAX or self.sign * actual_curvature < CARRY_UNWIND_FRAC * self.peak_actual:
        return 0, carry_time, carry_against, True  # the usual cancel fade
      carry_sign, carry_time, carry_against = self.sign, 0.0, 0.0

    s = carry_sign
    against = steering_pressed and s * steering_torque > 0.0
    carry_against = carry_against + DT_CTRL if against else 0.0
    carry_time += DT_CTRL
    if (not lat_active or lane_changing or v_ego >= MAX_SPEED or carry_time > CARRY_MAX_TIME
        or s * actual_curvature < CARRY_END_CURVATURE
        or carry_against >= HOLD_AGAINST_TIME - 1e-6 or (against and s * steering_torque >= HOLD_AGAINST_TORQUE)):
      return 0, carry_time, carry_against, True
    return s, carry_time, carry_against, carry_done

  def will_carry(self, turn_direction, v_ego: float, actual_curvature: float, steering_pressed: bool,
                 steering_torque: float, lat_active: bool, lane_changing: bool = False, queue_hold: bool = False) -> bool:
    """Read-only check: True if Finish Turn After Signal Cancels will carry this control step."""
    if not self.enabled or not self.carry_enabled:
      return False
    carry_sign, _, _, _ = self._next_carry(turn_sign(turn_direction), v_ego, actual_curvature, steering_pressed,
                                           steering_torque, lat_active, lane_changing, queue_hold)
    return carry_sign != 0

  def _carry(self, sign: int, v_ego: float, actual_curvature: float, steering_pressed: bool, steering_torque: float,
             lat_active: bool, lane_changing: bool, queue_hold: bool = False) -> int:
    """Finish Turn After Signal Cancels: when the turn desire ends (blinker cancelled or self-cancelled) while the truck
    is still turning that way, keep the turn going for Turn Assist until the truck straightens out. Returns the turn's
    sign to use this step."""
    self.carry_sign, self.carry_time, self.carry_against, self.carry_done = self._next_carry(
      sign, v_ego, actual_curvature, steering_pressed, steering_torque, lat_active, lane_changing, queue_hold)
    return sign if sign != 0 else self.carry_sign

  def _smooth_start(self, desired_curvature: float, out: float, sign: int) -> float:
    """Smooth Turn Start: the extra request toward the turn rises through a low-pass and drops at once."""
    target = sign * (out - desired_curvature)
    if self.phase_in and target > self.extra:
      self.extra += (target - self.extra) * PHASE_IN_ALPHA
    else:
      self.extra = target
    self.log_smooth_cut = max(target - self.extra, 0.0)
    self.applied = sign * desired_curvature + self.extra
    if self.hold_exit_amount > 0.0:
      # a blinker cancel fades out from what was actually applied, never from more
      self.hold_exit_curvature = min(self.hold_exit_curvature, sign * desired_curvature + self.extra)
    return desired_curvature + sign * self.extra
