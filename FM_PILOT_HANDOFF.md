# FM Pilot: handoff for new chats (short)

## Dec 30: fresh AdventurePilot port (`fm-ap/dec29-port`)

**INSTALLED Jan 1, 2027 20:38 CST by Frankie (verified live 20:40): `c9a7f3c149`** = `9fb668f657` + three commits. **`FM_FollowPathSmoothEnd` and `FM_FinishTurn` both turned ON at his request, read back; the other settings and Crumbly Cheddar survived.** Params backup: `/data/fm-bak/params-before-finish-turn.tgz`. Driven once (`65`, below). Follow the Right Curb stays ON (his decision Jan 1: "it wasn't so bad where I'd want it off").
- **Curb rule in left bends and at forks (`73aabe7fa1`, `fm_curb.py`, no new toggle):** with the model steering left it acts only from 3.0 m from the curb, takes at most 15 % of the model's own curvature, and lets go where the curb's bend is under 0.25-0.4 of the model's. Replay (`fork3.py`): at the fork `64--2` nothing from +19.5 on (was 4 to 5.5e-3 for 2.5 s), at most 2.8e-3 on the three other passes. In most left bends the curb is 2.5-2.9 m away, so there it now does nothing: **staying left in left bends is the model's and is not solved by this.** The curb's shape alone tells the fork only late (ratio 0.44 down to below 0; plain left bends 0.43 and up).
- **Smooth End of Follow Path (`FM_FollowPathSmoothEnd`, off, `50ad27fc42`):** lets go over 1.0 s in lefts, 0.67 s in rights (curb on the inside) instead of 0.25 s. 18 logged turns, open loop (`fpend2.py`): the biggest 0.4 s drop is up to 14e-3 smaller where Follow Path was helping, for 2-4 deg more turn. Fading by the degrees still to go was no better and turned more. **Watch: the inside curb in right turns** (`62--3 +57` would have turned about 1.7 deg more).
- **Finish the Turn (`FM_FinishTurn`, off, `c9a7f3c149`, `fm_turn/finish_turn.py`):** the design below, as proposed: rights steer, lefts and "off" only log (`carControlSP.fmFinishTurn` 0 idle / 1 total known / 2 steering / 3 would, `fmFinishTurnCurvature`, `fmTurnTurned`, `fmTurnPlanned`, `fmTurnTotal`). On all 91 signaled turns of 45 deg and more in `56`-`62` and `64` (`finishcheck.py`, 100 Hz, built code) it steers at `62--2 +38.0` (34 -> 95e-3) and, in a turn cut short by the signal, `58--0` (at `--1 +3.1`); the exit-from-30-deg part changes three rights from a stop (`5b--1`, `5c--4`, `5e--2`). Differs from the prototype: a push, the brake, the signal or the plan going away, or the model steering away take it out at 0.4 1/m per s, not at once. **Main risk: a plan dropped because something is in the way looks the same as a forgotten turn.** First try: daylight, no traffic, hands on.
- Tests: new ones pass (62 curb, 29 Finish the Turn, 3 Smooth End), and those of the turn modes, first drive, Blendful, stored settings and comma 4 page. Failing: the 9 known `test_following_distance`, and Sunnylink's `test_parked_only_list_comes_from_the_schema` on `SPStopDistance`, whose entry is the same in `9fb668f657`. Broad suites not run.
- **First drive on it: `00000065`, Jan 1 20:41, 4 min, 1.4 mi, dark (Frankie: "better drive").** Crumbly, DD-Angle, crawl hold on. Scripts in `~/fm-scratch/dec30-turnjerk/`: `ov65.py`, `exit65.py`, `curb65.py`, `cmd65.py`, `pass65.py`.
  - Eight signaled turns: three without hands, four with a brief push, the last (`--3 +46`, parking) mostly by hand.
  - **Turn ends are gentler:** over the seven turns before parking, against seven in `64`: what Follow Path takes out in the worst 0.4 s is 11e-3 on average (was 17), lateral jerk peaks 2.2 m/s3 (was 3.1), wheel unwinding 227 deg/s (was 254; the one he unwound himself left out). Other turns, small sample. The rest of the unwinding is the model's own.
  - **Finish the Turn never acted** (lowest ledger 88 %, trigger 75 %): no false trigger, and still not tried on a real failure. The corner of `62--2` was only passed the other way, as a left.
  - The curb rule stood down for two parked cars in a left bend (`--2 +59.7..--3 +4.8`, seen on video). **Not passed: the fork and the bend before the driveway.**
  - Hands: `--1 +2.4`, right turn from 1.7 m/s, he opened it (model 105-138e-3, Follow Path at most 8): the model's line was too tight. `--1 +33.4`, end of a right turn, a light nudge outward while Smooth End still held 18e-3: watch for more of these. `--2 +54.5`, left turn, "turn exceeds limit": request 2.9 m/s2 while speeding up from 3 to 6 m/s, the wheel stayed at about 2.5; he helped it round. `--0 +47`, left turn, a brief push.

**Installed Jan 1, 2027 19:59 to 20:38 CST: `9fb668f657`** = `1ca1111b36` + fixes 1 to 3 below (`fm_curb.py`, `blendful.py`). No new keys, no log schema or compiled code: quick install. With it, at his request: `RivianOfftrackCompensationEnabled` turned on, gain 0.50. Params backup: `/data/fm-bak/params-before-9fb668f657.tgz`. Driven once (`64`, below).
- On the logs (`~/fm-scratch/dec31-build/curbreplay3.py`, `spots3.py`): the three false "parked" are gone, the real ones all still seen; over 2.5 m from the curb in left bends the rule acts 48 % of the time (was 25 %); beside the first parked car 4.8e-3 toward the curb becomes 1.2e-3; letting go is at most 0.7 m/s3 (was 2.0). At his driveway it only helps part of the way (-28.7 -> -20.9e-3, then out: too tight).
- **First drive on it: `00000064`, Jan 1 20:04, 5 min, dark, off-tracking 0.50** (`tw.py`, `fpend.py`, `lookr.py` in `~/fm-scratch/dec30-turnjerk/`). Curvatures in 1e-3 1/m.
  - **Rough unwind and turns going wide have one cause: EVP Follow Path lets go too early and too fast.** It ends once the model's request is under 80 % of its peak and is gone in 0.25 s. In the hands-off turns that was with 21 to 37 deg still to go by the model's own plan (`t64/run64.py`): the request drops 12-33 in 0.4 s and the wheel unwinds at 266-283 deg/s. The two lefts with little Follow Path in `62` and `64` unwind at 69-81 deg/s.
  - His 4th turn (`--2 +42`) went wide right there (85 -> 59 in 0.4 s at 54 deg turned) with a car coming; he took it. Right turns also sit at Follow Path's cap of 80 (`TURN_RIGHT_MIN_CAP`) for a second or more (`--1 +0`, `--3 +27`). Off-tracking at 0.50 only takes about 1.5 off.
  - **Driveway bend again (`--4 +21..+24`):** the model follows the road round to the left and cuts in, up to 60; the curb rule held 0.47 m/s2, then stood down (tighter than its corner limit). No false parked car this time. His right signal came on about 3.5 s after the pull began, in both drives.
  - **The curb rule steered him toward a cul-de-sac at a fork, `--2 +18..+22.5` (Frankie: the road forks, it tried to go right; he pushed left).** The road goes on in a left bend, the right curb leads into the cul-de-sac. Same spot on four passes (`fork.py` finds them by GPS, `forkcmp.py`): the model alone asks for 18-20 left every time. In `57`, `5f` and `62` the rule was out through the bend and the truck stayed on the road. In `64` it took 4 to 5.5 of that away for about 2.5 s (18.2 -> 12.7), the truck ended up pointing at the cul-de-sac, and then the model went for it too. **In `62` a false "parked" had switched the rule off right there: the fix in `9fb668f657` took that accidental protection away.**
- **Turns that don't start: design by a separate agent, built in `c9a7f3c149`: `~/fm-scratch/jan1-turnstart/DESIGN.md`.** `62--2` is that corner, not the dark (he had to help there in daylight too: `57--1 +47`, `5f--2 +30`): the model planned it too wide and gave it up after about 10 deg. Crawl hold never acted (replay). Rivian's sensors see nothing useful in a turn. Proposal "Finish the Turn" (`FM_FinishTurn`): degrees turned + degrees still planned stays near 90 in a good turn; when it breaks, go on turning (95) until the model is back, he pushes against it, brakes or the signal goes off. Also: Follow Path's exit rule switches it off at pull-away (7 of 17 turns from a stop); count it from 30 deg turned. On `64`, which it was not tuned on: quiet in all 8 turns, as it should be.
- **Was proposed here, built in `c9a7f3c149` (top; the fade is by time, not by degrees):** (1) Follow Path hands over over the rest of the turn instead of in 0.25 s, by the degrees still to go; (2) Finish the Turn with the exit fix; (3) **first, it is a safety fix:** in left bends the curb rule acts only from 3 m off the curb and takes at most 15 % off the model's steering; it lets go where the curb peels off to the right of the model's road (a fork, a side street).

**Installed Jan 1 19:31 to 19:59: `1ca1111b36`** = `63e2d09b1b` + two changes. One new param key (`FM_GiveWay`) and log fields: slow install. **Not driven.**
- **Follow the Right Curb reworked (`fm_curb.py`, same toggle and distance).** A parked car stops the push until it is passed: standing radar points between path and curb up to 35 m (3 frames), or a car the model sees there. Also out when the model's faint right line leaves over 1.3-1.6 m to the curb. While the model steers away from the curb it is held parallel at most. No push at or inside the distance. Bends count (corners tighter than about 30 m don't), and so does the middle of an empty street. Log: `fmCurbParked`, `fmCurbTrust`.
  - Checked on logs: no push beside the two cars it failed on (`5e--1`, `5f--4`), gone about 2 s before the one at `5b--2`; acts on the empty streets it skipped (`5f--4 +17`, `57--4 +34`, `5e--1 +3`).
  - **Left bends are only partly covered:** over 2.5 m from the curb in left bends it acts 25 % of the time (half of it counts as parked cars, not checked on video). It would NOT have helped at `60--6 +2` (parked car just passed, curb lost in the headlights).
- **Give Way to Your Hand (`FM_GiveWay`, default off, turned ON for him Jan 1, `fm_give_way.py`):** his push against the torque takes it off, all at 1.6 Nm, either direction, fades out from 29 to 36 mph. Log: `carStateSP.fmGiveWay`.
- Lean tests only, at his request: the tests of the changed code pass; the broad suites were not run.
- **First drive on it: `00000062`, Jan 1 19:31, 8 min, dark (Frankie: "it was better"). All five settings on, DD-Angle, Crumbly.** Scripts: `~/fm-scratch/dec30-turnjerk/` (`look62.py`, `parked62.py`, `flags.py`, `bump.py`).
  - Parked cars (`--1 +51`, `--3 +24` on a bend): the curb rule let go 2-3 s before both. **At the first the model itself steered back right while still alongside** (`--1 +53.5`, 5e-3, no push from the rule): too close for him.
  - **Jerk before a turn, `--2 +13.3`: the curb rule's doing.** It held 0.5 m/s2 right against the model's pull to the left at a T junction, then dropped it within 0.25 s on a false "parked": wheel 33 -> 61 deg left, then he signaled right.
  - **False "parked" three times, no car there: `--2 +13.3` (T junction), `--3 +33` (left bend), `--5 +30.7` (left bend at his driveway: the model went to the far left, 5 m from the right curb, the signal came on 3 s later).** `flags.py`: at real cars the curb at that distance has moved -0.1 to +1.7 m sideways and the path is 3.6-4.0 m from it; at the false ones the curb has come 2.1-3.6 m to the left and the path is 5-13 m from it.
  - **Right turn that didn't start, `--2 +35..+39`:** crawling at 2.4-4 m/s, signal and hint on, curb not seen (std 2-4): the model asked 17-34e-3 1/m, Follow Path added 16e-3 and faded; he took the wheel to -458 deg. None of the new settings acted. Same weakness as `00000058--0` (weak turns from a crawl).
  - **Over the inside curb: right turn `--3 +57`,** two bumps 0.8 s apart (accelerometer) at 5 m/s. The model asked 102e-3, Follow Path kept 12e-3 more on the way out; the turn began 2.1-2.5 m from the curb. `RivianOfftrackCompensationEnabled` is off.
  - Oncoming car `--4 +28`: the truck was 2.1-2.5 m from the curb and the plan stayed there. Give Way took openpilot's torque to 0 against his 3.2 Nm push.
  - **1 to 3 built in `9fb668f657`:** (1) no "parked" where the curb ahead comes over 2 m to the left or the path is over 4.8 m from it; (2) let go over about 1 s; (3) while alongside a parked car, and until the truck's rear is past its front, hold the model's move to the curb at parallel; (4) off-tracking compensation on, gain 1.0; (5) separately: turns from a crawl.

**Installed Dec 31 19:41 to Jan 1 19:28: `63e2d09b1b`** = `e8c19c869c` + four features, all off by default. Six new param keys and a log schema change: full rebuild on the comma (slow install). **None of it driven.** **All four turned ON over SSH at his request** (distances 2.0 / 1.8 m); model Crumbly Cheddar survived; `FM_HandoverMode` back to 1 (DD-Angle) at his request Dec 31 evening; it was 0 (Stock AdventurePilot) from 18:45 that day, during drive `0000005d`. Params backup: `/data/fm-bak/params-before-63e2d09b1b.tgz`.
- **Hold the Wheel at a Stop (`FM_HoldWheelAtStop`, `a217f7bcd2`).** Drive `0000005d`, stop `--1 +33 s` to `--2 +49 s`: below 0.3 m/s modeld freezes the request (here 147 deg left, from a signaled left begun at 3 mph), and DD-Angle hands back to angle once hands are off whatever the gap, so the wheel went back to about 144 deg six times. Not crawl hold: the request freezes with it off too. On: once he steers at a stop the request is the wheel where he leaves it. Replay of that stop: right at all six.
  - Without the feature: switching steering off and on at the stop clears the request. Handover Mode Stock AP / EVPilot only hand back within 15 deg of the request (from the code, not tried).
- **Blendful: Follow the Right Curb (`FM_BlendfulRightCurb`, distance 2.0 m) and Center Line Distance (`FM_BlendfulCenterLine`, 1.8 m), `0d94f4b5d6`, `fm_curb.py`.** Replaces the Keep Right port proposed below: no map. Only ever push right, up to about 35 mph. Replay on `57`-`5d`: the curb rule acts 30 % of the straight no-line time (the rest mostly settling after a let-go, an unsure curb, or already right of 2.0 m), adds at most 0.36 m/s2, and stays out beside the parked cars except a short 0.17 m/s2 push at `5b--2 +8`. A plan over 1.4 m left of the rule counts as going around something, so the very worst left spots are not corrected.
  - Crawl Hold swallows Blendful below 3 m/s, as before.
- **Smooth Exit After a Correction (`FM_SmoothExit`, `63e2d09b1b`, `fm_smooth_exit.py`).** After his push ends, 4 counts per deg/s of wheel speed (relative to openpilot's angle) come off the torque request, before every limit. Wheel model fitted to his logs (held-out R2 0.83-0.93 on the larger drives), real controller + hand-over + panda code, his 29 corrected turns: past the target a median 8 deg vs 40 with it off (logged 25); over 15 deg in 34 % vs 90 %; 0.3 s later at the target but settled sooner (1.3 vs 1.8 s); no panda refusals. Turns he lets go of with the wheel already moving fast still go past. Log: `carStateSP.fmExitDamping`.
- Tests: about 2,500 in the changed areas pass; the 12 failures are the known ones (9 `test_harness_configs`, 2 `test_torque_equivalence`, `test_action_curvature_floor`), the same without these changes. Rig and replays: `~/fm-scratch/dec31-build/`.
- **Jan 1, 2027 drives `0000005f` (17:27) and `00000060` (17:37), all four on, both on `63e2d09b1b`, dusk / dark, Crumbly, DD-Angle:**
  - **Right curb pushed toward a parked car again: `5f--4 +10..+12.5`.** The model already asked left (-1.7e-3), the rule's 0.28 m/s2 made it right (+1.4e-3) until about 1 s before the car; he steered left. Radar had the car from 31 m, 2.3 s before. **Recommended: off until fixed.** Otherwise it works when it acts (`60--3 +34`, 17 s: 2.4 -> 2.1 m).
  - **The model treats the whole unmarked street as one wide lane (his impression):** at the left spots its faint lines are 3.7-4.2 m apart around the middle of the road, the right one still within about 1.2 m of the curb; not the curbs themselves. In general the faint lane is 3.3 m wide and sits on the right.
  - **Gap between the model's faint right line and the curb ~15 m ahead (`disc.py`): up to about 1.2 m on empty streets, 1.5-3 m beside parked cars.** Tells "in the middle for no reason" from "going around something", but changes only 1-3 s before the car: not enough alone.
  - **Left bends:** plan to curb 15 m ahead median 2.9 m, p90 4.2. `60--6 +2..+4`: after passing a parked car the model stayed 4.3 m from the curb in a left bend with an oncoming car; he pushed right at 1.6 Nm against 508 counts.
  - In `5e--1 +14.5` the pull back to the right beside the parked car was the model's own request; the curb rule had let go by then.
  - Smooth Exit over `5e` + `5f` + `60`: 16 torque exits, median 3 deg past, 3 over 15 deg (two at 96 and 110 deg, he was steering on through).
  - **New design, BUILT Jan 1 (top of this section):** (1) parked car from the radar (standing track between path and curb, up to 45 m) or the model's own car ahead: no push, let go before the model swerves; (2) never turn a model request that moves left into one to the right; (3) no push at or inside the set distance at the truck itself; (4) with the gap small and no car, act on plans further left than now, straight and in bends, distance measured square to the path; (5) back in quickly after a parked car; (6) openpilot's torque gives way when he pushes right, away from oncoming traffic.
- **First drive with all four on: `0000005e`, Dec 31 20:32, 8 min, night, DD-Angle, Crumbly** (logs in `~/fm-logs/ap-dec30/`; scripts in `~/fm-scratch/dec30-turnjerk/`: `new.py`, `cl.py`, `why5e.py`, `pc.py`, `rad.py`, `ovr.py`):
  - Smooth Exit: 5 torque exits, a median 8 deg past openpilot's angle (as simulated), 1 of 5 over 15 deg (Dec 30: 21 deg, 20 of 29). Small sample.
  - Hold the Wheel: three stops, the wheel stayed where he left it each time.
  - Center Line Distance: `--5 +45` to `--6 +11` the line went from 1.28 to a median 1.69 m away, curb 1.9 m: mid-lane.
  - **Follow the Right Curb: NOT GOOD ENOUGH. `--1 +5..+12.4`, a right bend at 20 mph: it kept pushing right (0.1-0.2 m/s2) with the truck already 1.5-2.0 m from the curb, until about 1.5 s before a parked car; he steered left around it.** Causes: it judges the distance ~15 m ahead and not where the truck is, it acts in bends up to 0.01-0.02 1/m, and nothing looks for a parked car: it relies on the model swerving first.
  - It also stayed out on an empty street for about 11 s (`--0 +53` to `--1 +4`, 3.0-3.3 m from the curb): the plan was 0.9-1.4 m left of the rule, which the going-around guard treats as a reason. He pushed right himself at `--1 +25.7` and `--6 +41.3`, both after parked cars.
  - Simple radar check (standing track 0.3-2.6 m inside the curb): saw 4 of 5 parked cars at 26-44 m, missed the one in the bend, one hit on a street that looks empty.
  - First idea (stay out of bends) **rejected by Frankie Jan 1: bends are the biggest problem area**; new design in the next block.
  - Openpilot's torque against his push reached 400+ counts at `--1 +25.7`, `--2 +3.3`, `--6 +17.6`, `--6 +41.3`. Assist Yield only acts past 30 deg of wheel and when he tightens a turn. Not analysed further.

**Dec 30 19:24 CST (verified live): the comma runs `e8c19c869c`** = `8c932e5b86` + most settings changeable while driving. No new keys, no compiled code: quick install. Driven once: `0000005c` (Dec 30 19:32).
- At once: crawl hold, low-speed smoothing / softness, saved steering values (ramp over 1 s, read within ~2 s), assist yield, smoothing-isn't-a-limit, stop / following distance, speed correction, cruise button offset, resume, max cruise speed, MADS minimum engage speed. Only unlocked: steering mode, always-torque speed, off-tracking, legacy speed control, custom ACC steps.
- Once openpilot hasn't steered for 0.5 s: handover mode, angle-torque overlap, steering controller. Still per drive: torque tune (panda limits), enhanced MADS, brake mode, V0 / jerk / NNLC, self-tune settings.
- **Settings per segment:** CarParams / initData no longer tell what crawl hold and smoothing were later in a drive. modeld and controlsd log a warning `FM Pilot: low-speed smoothing ... crawl hold ...` on each change (logMessage); handover, softness, controller and values are in carStateSP / carControlSP.
- Tests: new mid-drive tests pass; hand-over, overlap, closed loop, first drive, stock equivalence, turn modes and the rest of `fm_tests`' changed areas: all 1,563 pass (10 processes, 6 min). UI / controls / car groups fail only where the clean base does. Params backup: `/data/fm-bak/params-before-e8c19c869c.tgz`.
- Frankie changes settings in Sunnylink himself (Dec 30: crawl hold off and on again, low-speed smoothing): read them live.

**Dec 30 09:35 CST (verified live): the comma runs `fm-ap/dec29-port` `ef2feb9110`** (= `2b3e77f280` + EVPilot repeat rule: a same-side signal within 2 s after a turn is delayed, not dropped). Settings changed after the first two drives (routes `00000057`, `00000058`, logs in `~/fm-logs/ap-dec30/`): `FM_AngleCrawlHold` off, `FM_TurnMode` 2 (EVP Follow Path). Findings from those drives: rolling turns good; from a stop the model's planned path turns (0.07-0.11 1/m) but its action-based command is 2-6x weaker and fades as speed rises, so the wheel unwinds mid-turn (`00000058--0 +57.6s`): EVP Follow Path is being tried for that; openpilot longitudinal was never engaged (MADS only); `AlphaLongitudinalEnabled` was found removed once after the 07:50 update (cause not found) and set again. **Pushed after drive 3 (assume installed): `8c932e5b86`** = `ef2feb9110` + tests for the new rules (`c67a11c2d3`) + a fix: the 2 s wait after a turn stood still while the turn stop check held the hint at a stop (hint up to 1.5 s late after moving off), and the settings text for both rules. Fast install (no new param). Turn tests 474 passed. Still as before: with Automatic Turn Initiation, EVPilot repeat drops a signal for 5 s after a turn (`AFTER_TURN_NS`; he doesn't use it). **Drive 3 (route `00000059`, 347 s, EVP Follow Path, crawl hold off; Frankie: much better, but a wheel kickback after each turn):** left turns stayed on angle with no hand input (0 of 6 clean ones) and settle within about 15-30 deg of centre. On 8 of 9 right turns over 150 deg he steered tighter or held the wheel against the unwind (3-8 Nm, e.g. `--1 +54.7s` wheel at the command -247 deg, he took it to -326; `--2 +53.3s` he held it while the command unwound): Angle-Torque Overlap released to torque (reason 2 IMPULSE), Assist Yield held the torque at 0 for 0.8-2.6 s, and when he let go torque (request pinned 1.32, output 0.8-0.9) swung the wheel 45-72 deg past centre the other way. That swing matches the model's own plan (+49/+56, +47/+45, +61/+69, +72/+72 deg plan/wheel), so torque is tracking the plan, not overshooting it (**corrected Dec 30 evening: only partly true, see "jerk after a corrected turn" below**); the one right turn he didn't touch (`--0 +51.4s`) had no swing. In both timelines read closely the Follow Path command was at its right-turn cap (`TURN_RIGHT_MAX_RATIO` 1.3 x the model's action, EVPilot's value, a constant in `fm_turn/evp_turn.py`) when he pushed; left turns ran up to 1.8 x. Hypothesis (not proven): right turns run wide at the cap, he tightens, the truck ends off the model's line and the model steers back = the kickback. Next: he drives right turns hands-off to confirm; if wide, make the cap a setting (new param = slow install). Analysis: `~/fm-scratch/dec29-apport/drive1/turns3.py`, `rows3.pkl`. Earlier that morning: `2b3e77f280` = `df4abe2a08` + the turn stop check made standstill-only (StarPilot's stop latch removed from `FM_TurnStopCheck`: on a rolling stop it held the hint for the whole turn; Frankie's request; updated through the normal updater). First install Dec 30 about 02:30 CST: `df4abe2a08` on AGNOS 20.8. All manager processes run offroad (ui, pandad, models manager); no offroad alerts; **not driven yet**.
- How it was installed (StarPilot's updater refuses any branch without its `upstream-sync.json` manifest: "Source manifest must be a tracked regular file"): cloned next to the running install with the same steps as AdventurePilot's `updated.py` (`/data/fm-install-fetch.sh`: clone depth 1 without the LFS filter, `git submodule update --init --recursive`, `tools/lfs.sh pull`; 0 unresolved LFS pointers), then `mv /data/openpilot /data/openpilot.sp-bak; mv /data/openpilot.new /data/openpilot; sudo reboot`.
- The AGNOS updater screen (20.8.3 -> 20.8) waits for a tap on Install; started the same flash over SSH: `openpilot/common/hardware/comma/agnos.py --swap openpilot/system/hardware/comma/agnos.json` (env `PYTHONPATH=/data/openpilot`), then reboot. The on-device build took about 2 minutes.
- **StarPilot leaves cached params in its own wrapper** (`SPCACHE` header + JSON + capnp payload): `CarParamsPersistent`, `CarParamsPrevRoute`, `CalibrationParams`, `LiveParametersV2`, `LiveDelay`, `LiveTorqueParameters`. AdventurePilot's ui crashed on the first one (ui exit 1, manager does not restart it: reboot needed). All six are backed up in `/data/fm-bak/stale-starpilot-params-20261230/`. Unwrapped and kept: calibration (calibrated, 50 blocks), vehicle parameters (steer ratio 15.37), lateral delay (0.298 s). Removed so this build regenerates them: both CarParams caches and the torque learner state. Until the first start with the truck on, the comma 4 Steering panel is hidden (no CarParams yet).
- Rollback: StarPilot's checkout is still at `/data/openpilot.sp-bak` (7.7 GB; delete it once the new build is accepted); params backups `/data/fm-bak/params-before-dec29-port-20261230.tgz` (also `~/fm-backups/before-dec29-port-20261230/`) and the Dec 29 StarPilot backup. Going back also means AGNOS 20.8.3 again.
- All 609 drive-log segments (video included, 52 GB) were copied to `C:\fm-data\comma-realdata-20261229\` and verified (sizes for all 4,088 files, sha256 for all logs and one video in ten); nothing was deleted on the comma.

**Settings on the comma:** set over SSH Dec 30 and read back after a reboot (model survived): model **Scarab (Crumbly Cheddar) Nov 24** (`8892f177ea11`); Steering Mode angle; Torque Tune **FM Max v2** (`RivianSteerTune` 5); `FM_TorqueSmoothingNotLimit` on; `FM_SteerController` 1 (StarPilot Tuned) with `FM_SteerValuesApply` on (his nine values); `FM_SmoothingMode` 1 (AdventurePilot); `FM_AngleCrawlHold` on; `FM_HandoverMode` 1 (DD-Angle); `FM_AngleTorqueOverlap` on; `FM_AssistYield` on; `FM_TurnDesire` 1 (Lane Turn Desire); `FM_TurnMode` 1 (StarPilot Turn Assist); `FM_RepeatDesires` 2 (EVPilot: chosen over Stock because Stock keeps hinting through a full circle with Lane Turn Desire); `FM_TurnStopCheck` on (his choice; costs the hint on rolling stops); `FM_StarPilotLowSpeedCurvature` off; `FM_WobbleDamping` off; `Blendful` on at `FM_BlendfulMinSpeed` 0.6 with `FM_BlendfulTurnRelease` on (`LaneCenteringEnabled` off); `FM_SetSpeedAssist` on with the engage grace; `FM_CrawlGuard` on; `CustomLeadSensitivity` on with camera-only 45 / radar-matched 35; `RivianEnhancedMads` and `RivianResumeEnabled` on; `AlphaLongitudinalEnabled` carried over (on).

**Nothing on this build has been driven.**

### Dec 30 (evening): jerk after a corrected turn, and sitting left on residential streets (logs only, nothing built)

Frankie: turns he corrects always jerk back afterwards, untouched ones don't; on unmarked roads (and some marked) the truck stays left. Logs: `00000057`-`0000005c` in `~/fm-logs/ap-dec30/`, all Crumbly Cheddar. Scripts and frames: `~/fm-scratch/dec30-turnjerk/`.
- **Jerk = torque steers the exit after a correction and overshoots openpilot's own target.** At the wheel's low point after the unwind (`split.py`): torque exits a median 21 deg past the target (20 of 29 over 15 deg), angle exits 1 deg (0 of 15). Turns of 140+ deg at 9+ mph (`agg.py`): swing back over 20 deg in 68 % of torque exits vs 12 % on angle; peak lateral jerk 4.3 vs 2.7 m/s3.
- **Why:** when he lets go the wheel is far tighter than the model wants, so the request pins at full torque out of the turn. When the wheel reaches the target (100-400 deg/s) often 150-420 counts are still pushing out; at 7 counts a frame that takes 0.2-0.6 s to remove. The StarPilot Tuned law has no damping. DD-Angle can't hand back to angle while the wheel moves over 40 deg/s, so torque has the whole unwind.
- Clearest: `5b--2 +46 s` (wheel 375 -> 2 deg while openpilot wanted 92 left, back to 122, then -35), `5c--6 +0.8`, `5c--3 +38.6`, `5a--1 +37.6`.
- **The model's share is real too:** in 28 % of torque exits it wanted over 15 deg the other way itself (`59--3 +42.8` -72, `59--2 +51.3` -50). A torque fix won't remove that part.
- **Built Dec 31 (`FM_SmoothExit`), see the top:** in torque, after a hand correction, back the torque off early from wheel angle + wheel speed x the ramp-down time. Only ever less torque or sooner: no panda change. Own toggle, off.
- **Left on residential streets: confirmed (`left.py`, frames `sheet1.png`, `sheet2.png`).** 498 s without a usable lane: against his own hand rule (d = -0.60 + 0.409 W from the right edge) a median 0.16 m left, over 0.5 m left 26 % of the time, up to about 2 m. Part of it is passing parked cars (`58--1 +28`, `57--2 +40`), part is an empty road (`58--0 +42`, `57--4 +34`, `58--4 +10`).
- It is the model's own line: Blendful adds almost nothing there. **This port doesn't have Keep Right / Parked Car Room** (`FM_KeepRight`, on `fm-ap/w-junction` `c89ae79db`, on since Dec 18 on that build).
- **Marked case:** with only a centre line it holds about 1.4 m from that line whatever the width; on the wide road at `57--4 +4..15` the curb was 3.3-3.5 m away.
  Here Blendful does act (trust up to 0.8): with one line it aims half its remembered lane width from it, 2.85 m from the last marked lane, so about 1.4 m, and ignores the curb (12.8 s with the curb over 3 m away: aim 1.43 m, truck 1.40 m).
- **Blendful by road type (`bf.py`, trust over 0.3):** both lines 94 % of 56 s, off centre by a median 0.04 m; left line only 63 % of 183 s; no lines 1 % of 360 s. So it works where there are lines, and Keep Right is only for where there are none.
- **Built differently Dec 31 (inside Blendful, without a map), see the top.** First idea: port Keep Right + Parked Car Room and add the centre-line-only case. Its two-way check came from `fmTurnPlan` (map), which this port lacks: needs a map source or another way to rule out one-way roads.

### Dec 30: `~/fm-train/radar_research` evaluated against this port (logs + radard replay, nothing built)

- **Its decoding and its negative results hold; its first proposal is not worth building.** Radar sees rails, walls and cars, not curbs. Keep the port's short-range filter.
- **"Lead continuity in turns" (bridge short-range-only radar gaps):** the port's `radard` replayed on the 439 local segments with openpilot long and a lead. His settings (Custom Lead Sensitivity 45/35, Smooth Lead Handoffs, Ghosts) already cut radar-to-camera lead switches with long active from 8,518 to 1,223; bridging removes 50 more and moves the lead over 0.3 m for 392 frames (about 20 s). The study didn't look at this port or at Smooth Lead Handoffs.
- On the three Dec 30 drives long was active 37 s of 801 s moving, never with a lead, so no radar lead change could have been felt.
- **Rivian's object list as a lead backup: also no.** It has one matching object in 27 % of camera-only lead frames (chance level about 8 %).
- **Edges during a right turn are blind:** wheel past 150 deg, comma's right edge is confident (std < 0.5) in 0.3 % of frames, Rivian's right boundary in 3 %.
- **Useful part: comma's right edge just before and after a turn measures how wide it ran** (within 3 s each side, std < 0.8; 71 % of openpilot right turns have both). Exit minus entry distance, median: he steers alone +0.10 m (n 19), openpilot hands off +0.79 (n 34), hand on 5-30 % of the turn +0.36 (n 69), more +0.12 (n 202). Rivian's boundary: +0.53 (n 21), +0.98, +0.65, +0.23, so its manual control is weaker.
- **This port, hands-off rights: 4 of 4 exit wider, +0.57 to +1.47 m** (`00000057--1 +25`, `00000058--0 +36`, `00000058--4 +4`, `00000059--0 +50`); the 9 he helped: median 0.0. Only the last one was in EVP Follow Path, so this supports "rights run wide", not yet "the 1.3 cap causes it". Not excluded: he may leave alone the turns with a wide exit lane.
- Next: run `turns.py` on his hands-off Follow Path rights before making `TURN_RIGHT_MAX_RATIO` a setting. Scripts: `~/fm-scratch/dec30-radar-check/` (times in segment 0 there start at the first radarState, 2.5-6.3 s after the log start).

### Dec 30: new-feature ideas from the truck's own sensors, tested on local logs (ideas only, nothing built)

Frankie asked for open-ended ideas (not tied to the port or the wide rights). Offline tests, scripts and pictures in `~/fm-scratch/dec30-radar-check/`:
- **Road Memory (strongest):** the radar's standing reflectors (poles, signs) form a repeatable fingerprint of a road. 980 same-road pairs from different drives (125 routes): matched in two neighbouring 60 m windows, the along-road shift agrees within 1 m for 77 % (chance 16 %); with match r > 0.6: 61 % accepted, 91 % agree, wrong road accepted 0.4 %. Shift vs GPS 2.5 m median, 7 m p90. Long uniform rails / walls are ambiguous. Straight driving over 4 m/s only (`idea3.py`).
- **Bump memory:** spots over 1.5 m/s2 vertical on two drives were rough on a third 80 % of the time (n 113) vs 5 % elsewhere.
- **Second car ahead:** radar tracks a car beyond the lead in 47 % of radar-lead time. Lead brakes (> 1.2 m/s2) within 4 s: 43 % when the second car slows > 0.6 m/s2 (n 174), 64 % when > 1.2 (n 36), 4 % otherwise. Median head start 1.5 s; in 44 of 66 cases with openpilot long the plan had not eased 0.3 m/s2 before the lead braked. Tracks are often short (median 2.7 s) (`idea1*.py`).
- **Next-lane speed:** above 40 mph the radar knows a next-lane car's speed 30-33 % of the time.
- **Weak:** crossing traffic at a stop (seen only within about 40 deg, about 1.5 s before it is in front); parking-gap finder (rear side sensor repeats the front one on 139 of 686 stretches).

### Dec 30: idea "Left Turn Wait" (hold a left for oncoming cars), feasibility on local logs, nothing built

- **Oncoming cars with the left signal on, truck under 7 m/s (92 cars): radar or Rivian's camera list saw 85 % at least 4 s and 68 % at least 5 s before they were level with the bumper**; radar alone 77 % / 59 %, Rivian alone 55 % / 35 %. Use both. 14 of the 29 seen under 5 s checked on video: 8 were turning or crossing cars, 5 real oncoming ones were seen at 4.4-4.8 s, one at 2.7 s (behind another oncoming car). Cars that neither sensor ever saw can't show up in this test.
- **Crossing traffic looks "oncoming" by speed alone:** require small sideways motion (ground track within about 10 deg of our road), or it gives false waits at red lights.
- 282 signaled lefts: wheel past 60 deg and back takes 5.2 s median (6.0 from a stop). He started right behind a passing car or with 7 s or more; none between 3.6 and 7.1 s (few samples). So the sensors see less far ahead than he does: a "wait" aid only, never an "all clear".
- openpilot had the speed in 9 of the 282, so today it could mostly only chime. A hold needs openpilot long on, from a stop, before the wheel is turned in; gas always overrides; never brake mid-turn.
- **Frankie's decisions (talk only, no go-ahead to build):** only with openpilot on both steering and speed; MADS stays exactly as it is (no slowing, no wheel hold, no chime). Once it has slowed for an oncoming car it always waits for his gas tap, even if the car passes before a full stop; it never goes by itself.
- He almost always disengages well before a left in traffic (hence 9 of 282 with openpilot on speed), so the thing to beat is him driving the turn, not "never waits". The would-have-waited decision can be logged silently in any mode, and checked on the 282 logged lefts, without him staying engaged; only the easing-off needs engaged lefts.
- Proposed, not yet confirmed by him: ease off early when rolling up (most of his lefts), wheels straight while waiting, no braking once it can't stop gently before the oncoming lane, gas cancels the wait for that turn, off by default with its own toggle.
- Scripts: `left.py`, `left3.py`, `frames2.py` in `~/fm-scratch/dec30-radar-check/`.

### What it is
- Base: AdventurePilot `upcoming/dev` `7176ee58a`. HEAD `df4abe2a08` (pushed to origin), 87 commits on the base.
- First 8 commits: the dual-panda angle harness (red panda on USB in host mode, buses 4-6 listen-only, the longitudinal kit's black panda left alone,
  red panda mirror-only safety mode, harness detection, angle copies on the front-object network, mirror panda left out of the controls-allowed checks, a ruff fix).
- Then features and their tests: torque tunes, hand-over modes, Angle-Torque Overlap, StarPilot Tuned controller and saved values, turn settings,
  Blendful settings, Set Speed Assist, Crawl Guard, wobble damping, DD Softness.

### Where things are
- Worktree `~/fm-ap-dec29`. Clean baseline for comparisons: `~/fm-ap-dec29-base` (detached at `7176ee58a`, never edit).
- `~/fm-scratch/dec29-apport/`: `CONTRACTS*.md` (final names of settings, log fields, modules), `PLAN.md`, `REVIEW-integration.md`, `REVIEW-final.md`,
  `TESTING-NOTES.md`, `testing/results/final/`, `INSTALL-SETTINGS.md`, `recon-*.md`, `DESIGN-overlap-study.md`.
- StarPilot backup: comma `/data/fm-bak/starpilot-20261229/`, PC `~/fm-backups/starpilot-20261229/`, code on `backup/starpilot-2026-12-29` (see the Dec 29 section).
- His StarPilot steering tunes: `~/fm-scratch/dec29-apport/comma-tunes/` (private: CarParams inside, never on GitHub). Notes: `recon-B-comma-tunes.md`.
- The comma's drive logs: `C:\fm-data\comma-realdata-20261229` (about 49 GB; the log, video and size lists match the comma's).

### New settings
Every value at its default = AdventurePilot (differences listed below). Rows are on the comma 4 and Sunnylink; the comma 3X panel has only some.

**Steering**

| Key | Choices | Default | Meaning |
|---|---|---|---|
| `RivianSteerTune` (existing) | 0 Stock, 1 Highway, 2 Aggressive, 3 Custom, **4 FM Max, 5 FM Max v2** (new) | 0 | torque tune; all offered on the angle harness too (applies whenever torque steers) |
| `FM_SteerController` | 0 Stock, 1 StarPilot Tuned | 0 | torque controller |
| `FM_SteerValuesApply` | off / on | off | apply the saved steering values to the selected controller |
| `FM_SteerVal_<name>` (30) | percent, step 0.25 | nine at 0.5, rest 0 | the saved values (defaults = his StarPilot export) |
| `FM_TorqueSmoothingNotLimit` | off / on | off | a tune's torque low-pass no longer counts as a limit (integrator and saved values keep acting) |
| `FM_WobbleDamping` | off / on | off | DD damping of a 2-5 Hz weave, stock torque controllers, about 10-45 mph |
| `FM_SmoothingMode` | 0 Off, 1 AdventurePilot, 2 DD Softness | 1 | low-speed smoothing on the angle harness (2 shapes the angle command only) |
| `FM_SoftnessLevel` | 1 Light, 2 Medium, 3 Heavy | 2 | with `FM_SmoothingMode` 2 |
| `FM_AngleCrawlHold` | off / on | on | AP's crawl hold below 3 m/s |

**Hand-over (angle <-> torque)**

| Key | Choices | Default | Meaning |
|---|---|---|---|
| `FM_HandoverMode` | 0 Stock AP, 1 DD-Angle, 2 EVPilot | 0 | who takes the wheel and when angle returns |
| `FM_AngleTorqueOverlap` | off / on | off | earlier release on a push, torque prepared under the angle, 0.5 s blend back |
| `FM_AssistYield` | off / on | off | under 9 m/s, on torque: stops pulling back when he steers tighter into a turn |

**Turns (Rivian)**

| Key | Choices | Default | Meaning |
|---|---|---|---|
| `FM_TurnDesire` | 0 Off, 1 Lane Turn Desire (AP), 2 Automatic Turn Initiation (StarPilot) | 0 | signal hint to the model; on a Rivian it stands in for `LaneTurnDesire` |
| `FM_TurnHintOnSignal` | off / on | on | with 2: below 20 mph the signal alone picks the side |
| `FM_RepeatDesires` | 0 Off, 1 Stock, 2 EVPilot | 1 | send the hint again |
| `FM_TurnStopCheck` | off / on | off | with Lane Turn Desire: no hint or Follow Path while stopped or stopping |
| `FM_TurnMode` | 0 Off, 1 StarPilot Turn Assist, 2 EVP Follow Path | 0 | steering help in signaled turns |
| `FM_StarPilotLowSpeedCurvature` | off / on | off | StarPilot's 2.5 m/s curvature floor and creep turn correction |

**Lane keeping**

| Key | Choices | Default | Meaning |
|---|---|---|---|
| `FM_BlendfulMinSpeed` | 0.3-5.0 m/s | 5.0 | Blendful's minimum speed |
| `FM_BlendfulTurnRelease` | off / on | off | Blendful lets go for a signal below 20 mph or a turn the model predicts |

**Speed (openpilot longitudinal)**

| Key | Choices | Default | Meaning |
|---|---|---|---|
| `FM_SetSpeedAssist` | off / on | off | raises the model's accel toward the set speed (EVPilot) |
| `FM_SetSpeedAssistEngageGrace` | off / on | on | with the assist: 3 s of extra accel after engaging |
| `FM_CrawlGuard` | off / on | off | below 1 m/s a braking plan never comes out as throttle |

`FM_LiveTorqueParametersByScale` is learner state, not a setting.

### Always on (no toggle)
- The dual-panda harness support.
- Learned torque values are saved per torque scale (the stock scale keeps AP's key, so existing values carry over).
- openpilot #39549: a lane change nudge only counts from a steering press that began after engaging.
- controlsd runs on core 7 on the Rivian.
- MADS lateral mismatch count: each agreeing step pays one back (a sustained refusal still trips at 2.0 s).
- Two fixes to AP's hand-over: an unfinished angle-to-torque overlap is cancelled when torque is no longer forced; Stock waits for the panda's
  angle limit before returning to angle.
- The angle-limit warning is judged on openpilot's angle, not the hand-over mode's eased one.

### Panda safety changes (approved by Frankie, Dec 29; `rivian.h`)
1. Mirror-only mode for the red panda (it can send only the matching copies of the angle command and ACM status).
2. Extended torque limits (Highway / Aggressive / Custom) allowed with the angle channel on.
3. FM Max (SP flag 4), also with the angle channel: 9 / 25 / 27 m/s = 580 / 295 / 275; up 5 below 12.5 m/s else 3, down 5.
4. FM Max v2 (SP flag 8): 9 / 21.354 / 27 m/s = 580 / 359.9 / 305; up 5 below 12.5 m/s else 4, down 7.
   The panda's table holds 3 points, so it sits up to 0.55 below the larger of the FM Max and extended sets (at 25 m/s), never above.
- Two or more torque flags, or none, = stock limits. Angle limits, real-time limit, driver-torque rule, longitudinal limits and driver monitoring unchanged.
- Both pandas reflash on install.

### Differences from stock AdventurePilot with everything at default
- The "Always on" list above, plus pandad's harness changes (the comma's side USB-C port is in host mode).
- On a Rivian `LaneTurnDesire` no longer acts; `FM_TurnDesire` does. A one-time migration sets it to 1 if `LaneTurnDesire` was on.
  Sunnylink hides the old toggle; the comma 3X still shows it, where it does nothing.
- controlsd also subscribes `modelDataV2SP`, both modelds `longitudinalPlan` (inert).
- A garbled stored value in a default-on switch reads as on.

### Tested (bench only)
- Parity vectors recorded from the source forks (StarPilot, EVPilot, DD-Angle), closed loop through the real panda safety code, equality with the clean
  base at default settings, his first-drive settings from model to panda.
- Final run: safety 1502 passed (349 skipped), closed loop 256, hand-over 255 + 42 parity, turn modes 221, first drive 61, stock equivalence 75,
  low-speed 114, extras 78, StarPilot law / turn parity 599, comma 4 panel smoke 2.
- Overlap tests: 461 passed in the earlier round (production `5dee012eb1`); final full suite on `e717ed9d1a` (code identical to the installed `df4abe2a08`): overlap 534 passed; in total 5,567 passed, 393 skipped, 50 failed + 17 errors, every one of them failing the same way on the clean base.

### Failures that also happen on the clean base
| Group | Count | What |
|---|---|---|
| controls | 9 | `test_following_distance` |
| opendbc rivian | 11 | `test_harness_configs` 9, `test_torque_equivalence` 2 |
| sunnypilot controls | 16 | planner SP targets 8, model controls speed 7, speed limit Rivian cap 1 |
| modeld | 1 | curvature floor, stock modeld |
| sunnypilot UI | 12 | SLA badge 9, MAX box tap 2, SLA pause button 1 |
| system | 1 | `test_manager` default values |
| sunnypilot car / mapd | 17 errors | pytest-mock missing (`mocker`) |

### First drive: watch
1. controlsd's rate on core 7 next to modeld (carControl at 100 Hz, no camera resyncs, no modelLagging).
2. Engage grace: engage while slowing toward a red light with no lead (`longitudinalPlanSP.fmSetSpeedAssistState` 3).
3. Stop check: rolling right turns in MADS (`modelDataV2SP.fmTurnStopHeld`, `fmTurnHintReason` 4).
4. FM Max v2 with smoothing-isn't-a-limit: overshoot or weave in turn-in below 45 mph (`carStateSP.fmRequestReported`, `carControlSP.fmValuesActive`).
5. Overlap: preload duty with nobody touching the wheel, and the rack's reaction to torque under an active angle (`fmOverlapState`, `fmPreloadTorque`).
6. Crawl Guard in stop-and-go: launches not late (`carControlSP.fmCrawlGuard`).
7. No `controlsMismatchLateral` in MADS-only driving; no refused 0x120 / 0x110 frames.
8. After reboot: the active model is the chosen one (`ModelManager_ActiveBundle`), and both pandas report.
- Also unknown until driven: how each hand-over mode feels, and the rack with resumed torque above 385.

### Known caveats
- **Turn stop check:** a stop asked for while the signal is on holds the hint until a real standstill or the signal ends. Roll through without stopping
  and that turn gets no more hints. The row text ("start again as you move off") doesn't say this.
- **Engage grace:** can speed up for 3 s against mild model braking, then hand back in one step. Lead braking, the set speed and stop requests still win.
  `FM_SetSpeedAssistEngageGrace` 0 turns just that off.
- **Blendful below 7 mph** needs crawl hold off (crawl hold replaces the request on a straight plan).
- **EVP Follow Path** has no stop check of its own; only `FM_TurnStopCheck` (with Lane Turn Desire) or Automatic Turn Initiation holds it.
- **Comma 3X panel** has no rows for turns, smoothing, smoothing-isn't-a-limit, wobble damping, Set Speed Assist, Crawl Guard or low-speed curvature;
  FM Max v2 shows there as Stock but drives.
- **FM Max v2's panda table** has 3 points (above).
- Refused or unsupported saved values show only in the log (`carControlSP.fmValuesStatus`).
- Blind spot comes from the longitudinal kit's bus; without the kit the turn blind-spot checks never act.
- AP behavior, unchanged: a rack that never goes active on angle is retried over and over with no alert.
- Not checked: Jetlink models with the new modeld code.

### Parked for the next round
- DD / FM Softness: DD's angle softness plus AP-style smoothing for torque only.
- "Stay on angle and tighten when steering into a wide turn". Stability from `DESIGN-overlap-study.md` (yield gain k, deg/s per Nm, under 8 m/s):
  largest stable about 60 with a normal hand, 26 firm, 14-15 braced; k = 6 keeps margin 2.4 / 60 deg with a braced hand, k = 12 only 1.2 / 19 deg.
  Against a hard grab k = 6 did nothing useful (it would have needed about 40), so this is for gentle assist only and needs its own design.
- A turned-latch for Stock repeat (with Lane Turn Desire it keeps hinting through a full circle).
- A latch for short stalk presses.
- DD's wait-before-headroom idea on top of FM Max's extra torque, only if FM Max is ever seen pulsing.
- From `recon-J-fork-features.md`: Aggressive jerk 0.75; 4 KiB USB reads for the red panda; FM's per-bus CAN parsing; NaN guard in the lead MPC;
  EVPilot's 10-minute shutdown after an unattended boot; ACC-ended-by-truck alert; Sunnylink map download fix; always-show set speed;
  DD's boot cruise-fault hold (only if he sees boot faults).
- The panda stop-mode wake fix stays parked (firmware: his call).

### Housekeeping
- `~/fmpilot`'s automatic gc fails with "bad tree object fbb8c4c6...". Don't run gc / prune there.
- D: is nearly full; the WSL disk file needs compacting. Don't copy built trees.
- AdventurePilot's `Params().all_keys(flag)` returns garbage names on the PC build (`all_keys()` without a flag is fine).
- A Params destructor race can abort a test process (exit 134); it's in the base.

State as of Nov 28, 2026: **the Nov 28 sunnypilot sync (PR #35) is merged into `fm-dev-sync` at `5332fc67`**, followed by two onroad UI crash fixes and the MPC picker (PR #36, `4f1d891`) after an independent safety review (below). **Next: Frankie installs it (first boot updates AGNOS to 20.6, see below), drives and shares rlogs.** Earlier: plan PRs 1-18 merged and M3 full suites passed Nov 25 (`023ff40f`). Built PR by PR from the agreed plan (project docs
`claude/FM_DEV_SYNC_BUILD_PLAN.md`, `claude/FM_DEV_SYNC_INVENTORY.md`, `claude/FM_FOLDED_DEFAULTS.md`; repo copy
`FM_FOLDED_DEFAULTS.md`). Planning and building are finished: don't re-plan. The Nov 27 upstream PRs #29–#33 landed before the Nov 28 sync described below. History before `fm-dev-sync` (every earlier branch, build
and drive analysis, the old handoff word for word) is in `FM_PILOT_FINDINGS.md`: read it only when a task needs it.
Features, settings and credits: `FM_PILOT.md`. Log tools: `tools/fm/README.md`.

**Nov 27, 2026 upstream check** (openpilot master `05c5c54f` Nov 24 -> `e7d349f8`; nightly = v0.11.3 `0ee1c770`, master as
of Nov 26 `c65119ce`; sunnypilot master only bumped opendbc since `c410198c`). Taken as PRs #29-#32 (below), merged Nov 27
with Frankie's explicit go-ahead. Frankie chose (Nov 27) to match openpilot's personality retune fully, incl. Relaxed 1.45 s, with the curve gate as a setting that defaults on. Not taken: tinygrad bump #39484 (new modeld/tinygrad API and
re-exported models: wait for sunnypilot), device-permission removal #39485 and the rest of #39481 (need AGNOS newer
than 19.9), opendbc #4102 heartbeat reset on every engagement (panda safety: Frankie's call), opendbc #4045 `ToiFlt`
(FM has its own debounced version), comma four UI and test changes. Crumbly Cheddar became openpilot's default model
(#39451). Next check starts from openpilot `e7d349f8` and commaai/opendbc `66b40028`.

**Correction (Nov 28):** FM gets openpilot only through sunnypilot, and the base's sunnypilot `c410198c` had last synced
openpilot around Oct 17 (AGNOS 19.9, tinygrad `92b742f`). So the Nov 27 check (from openpilot Nov 24) missed ~5 weeks
of openpilot: AGNOS 20.1-20.6, DM model Super Leicht 2, tinygrad/modeld updates, low-speed curvature thresholds #39182,
planner processingDelay fix #39210, radard/plannerd off the UI core #39432, soundd driver-critical sound, comma's first
model-lead MPC try #37824 and its revert #39433. sunnypilot master synced openpilot through `c65119ce` (Nov 26) on
Nov 27 (#2094, `efad504`; AGNOS 20.6, tinygrad `3589d75`), plus modeld_v2 custom model handling #2097 and tinygrad
emulator support #2096. Since Nov 27 openpilot master added only #39445 (MPC uses the model's lead prediction, the
reworked second try) and a CI script #39492; opendbc nothing; nightly `b3b11cb1` (Nov 28) predates #39445.
The Nov 28 sync decision is recorded below. The OP MPC picker (#39445) is PR #36, **merged** Nov 28 at `4f1d891` with Frankie's go-ahead; see below.

## Dec 30: "Supervised driving" (sunnypilot HF -956, Dec 28): what it is (files only, not replayed, not on the FM list)

By discountchubbs (ref 522c1b7e4), after "Do not drive" (-953, Dec 25) and "Do Not Drive v1" (-954, Dec 27), all from the Kronos
line. ONNX in `~/fm-scratch/dec11/kronos/onnx/{dnd,dnd1,sd}`, scripts `~/fm-scratch/kronos-tools/`.
- Two full policies since -953 (~75 M params, 179 MB, vs 45 M for Alpha large Kronos v1.2): one steers; `long_policy` sets the
  acceleration and is a frozen copy of Alpha large Kronos v1.1's (named weights 99 % identical).
- -956 vs -954: the steering policy's supervised half tuned ~3 %, light encoder ~10 %, and `residual_action_lat` set to
  exactly 0, so the learned steering correction on top is off. Likely the reason for the name (inferred).
- No `action_curvature_speed` marker: steering is scaled by v^2 again. Same inputs as v1.2 (foveated view, limit + radar).
- `fm-ap/dec29-port` `2b3e77f280` (live Dec 30) has no foveated view: it can't run it. `fm-ap/clean-fullframe` can.
- sunnypilot `full-frame-modeld` since Dec 24: one commit, 6a24740e9 (more BEAM table entries).

### Dec 30: Supervised driving replayed on 28 of his turns (open loop, his request)

`~/fm-scratch/kronos-tools/sdtest/` (`run.py`, `report.py`, `early.py`; `fov.py` = sunnypilot's foveated view in numpy, 99.999 %
of pixels equal to its own code). 14 left + 14 right turns under 21 mph (65+ deg), comma 4 video, ref = driven curvature.
| | asked / driven (median) | turns under 70 % | already asking > 0.03 before the turn |
|---|---|---|---|
| Supervised driving | 68 % | 16 / 28 | 8 / 28 |
| Alpha large Kronos v1.2 | 33 % | 28 / 28 | 0 |
| Alpha large Kronos v1.1 | 63 % | 17 / 28 | 3 |
| Crumbly Cheddar | 73 % | 10 / 28 | 1 |
- The replay reproduces v1.2's weak turns on the truck (26 % on Dec 21), so the setup is sound.
- Supervised beats v1.2 in 28 / 28 turns; vs v1.1 +0 points (95 % -3..+5), vs Crumbly -4 (-11..+4): no real difference.
- It reacts to the turn desire (68 % with, 53 % without; v1.2 33 / 31 %).
- The 9 turns driven mostly by hand (no model's own path): Supervised 55 %, v1.1 57 %, Crumbly 55 %, v1.2 34 %.
- Not tested: closed loop, lane keeping, braking / stops, run time on the comma. speed_limit input was zeros.

## Dec 24: why Alpha large Kronos v1.2 didn't turn (Dec 21 drives on `fm-ap/clean-fullframe` `8df8ddf68`)

Only qlogs survive (2 Hz model data; rlogs and HD video never uploaded, gone from the comma): `~/fm-logs/ff-dec21`, scripts
`~/fm-scratch/kronos-tools/ff*.py`. v1.2 drove `000001b9` + `000001bc`, Crumbly drove `000001ba` + `000001bd` (same build,
same morning, angle steering on, Turn Desire on with a 20 mph limit).
- **The steering output is too weak at low speed.** In v1.2's 9 signaled turns it asked for 10-30 deg of turns that took
  39-92 deg; he took the wheel in all 9. Requested / driven curvature 0.26 (Crumbly 1.02); peak request 0.034 1/m vs 0.134 driven.
- **Its own plan mostly made the turn** (~55-60 deg in 2 s once turning, like the truck). Request / plan slope: 8-11 mph
  0.11 (Crumbly 0.54), 11-15 mph 0.34 (0.64), 20-29 mph 0.69 (0.49).
- **Turn desire was active in all 9**, 1.7-3.8 s before the turn. Before he took the wheel the plan was already turning in 4 of
  the 8 checked frame by frame.
- **Not the `action_curvature_speed` decode:** a scale error would give request / plan = (v/40)^2 (0.01 at 10 mph, 0.07 at
  25 mph). No dropped frames, 35.5 ms per frame (Crumbly 27.6). The residual head's tanh was removed in v1.2's graph, so no clamp.
- Unverified: different turns per model, no A/B on the same frames (needs the foveated warp in the replay tool + video).

## Dec 29: full StarPilot backup; Frankie is about to try a different fork

- Backup of `947265cb71` with every setting, tune, learned value and model: comma `/data/fm-bak/starpilot-20261229/`, PC `~/fm-backups/starpilot-20261229/`
  (private: Wi-Fi / Bluetooth data inside, never on GitHub). Code: branch `backup/starpilot-2026-12-29`. Changes over StarPilot: `FM_PILOT_STARPILOT_CHANGES.md`.
- **Restore** (parked, truck off, Wi-Fi, >= 3 GB free): `bash /data/fm-bak/starpilot-20261229/restore.sh` on the comma (`restore.sh check` changes nothing). If the
  comma was reset, copy the PC folder back to `/data/fm-bak/` first. It keeps the other fork's settings, then reboots; the build is slow, and AGNOS returns to
  20.8.3 by itself if the fork changed it. `check` and the code download were tested, a real restore was not.
- Live settings at the backup: RivianSteerMode 1 (Torque + angle), FM Max, Blendful on (0.6 m/s), Lane Centering off, Turn Assist on, Enhanced Stops on, Scarab.
- **Check the installed fork live before assuming anything about the comma from here on.**

## Dec 28 (8:57 AM): `947265cb71` INSTALLED (live check): desire repeat ON; Blendful ON, Lane Centering OFF; not driven yet

- Only change from `8f006686f7`: `REPEAT_HINT = True` (below 20 mph, every 3 s until the turn starts). Blendful minimum speed 0.6 m/s, Turn Assist ON.
- **Built, tested, NOT installed (his call: no time for a slow install):** `546ad3b68f` on `fm-sp/turn-toggles` (worktree `~/fm-sp-blendful`): toggles
  Desire Repeat (`TurnHintRepeat`, default off) and Turn Desire on Signal (`TurnHintOnSignal`, default on), Steering & Torque page + Galaxy, live.
  Fast-forward of `fm-sp/dual-angle`; pushing it there makes it available to the comma, so only push with his OK. New param keys = slow
  install (~6-10 min). After installing set `TurnHintRepeat=1` so the repeat stays on.
- Drives of Dec 27 evening / Dec 28 morning on `8f006686f7` (routes 42-47 or so) are not analysed yet.

## Dec 27 (17:53): `8f006686f7` was installed: turn hint fixes

- `RIVIAN_LOW_SPEED_CONFIDENCE = 0` (below 20 mph the signal alone hints the turn, R1 Gen 1) and the stop latch fix (new hint after a stop unless the
  turn is 60 deg round). Replay of 29 turns (Dec 24b + 27): hint within 0.3 s on 28, 21 before. Watch: signals that aren't turns (pulling over).
- Settings: Stock torque, FM Max, Scarab, Turn Assist ON, Lane Centering ON, Blendful OFF (its minimum speed set to 0.6 m/s at his request), repeat OFF. Compare turn starts and hold-through on the next drive.

## Dec 27 (noon): `210cb36d65` was installed (Blendful added, OFF; Lane Centering ON); turn regression found

- **Turn regression = the StarPilot 7.1.5 sync `f49a8d2814` (Dec 23 evening).** Before it a signal below 20 mph sent the turn desire at once (31 of 31 turns within
  0.3 s); after it `signal_desire` waits for the model's own forecast (18 of 49 on Dec 24). Truck started 11 of 24 turns before, 10 of 49 on Dec 24.
- Fixes (installed 17:53, above): (1) no forecast needed below 20 mph on the R1 Gen 1 (replay: 53 of 56 turns within 0.3 s, 39 with today's
  code); (2) stop latch bug: steering is off at a standstill, so `signal_desire` returns before its standstill handling and the hold can stay latched.
  Keep a "turn already started" check. Later ideas: 1.0 m/s curvature floor at a crawl (StarPilot 2.5, AP 1.0).
- Turn Assist: turned off Dec 21 by "Prep My Vehicle for Tuning"; Frankie turned it back on Dec 27 11:43. It does little on the Rivian (mostly less
  resistance when he adds steering); not why turns stopped starting. Restore only this one, don't switch the preparation off.
- Not holding through: no build change explains it; the model asks for less curvature than tight corners need, on every build.
- Blendful: Driving Controls > Lane Centering > Use Blendful instead; `Blendful`, `BlendfulMinSpeedMps` (5.0). Lane Centering wins when both are 1. Runs in
  controlsd; logged in `starpilotLateralState.blendful`. Not driven. Review scripts (keep off GitHub, GPS): `~/fm-scratch/dec27-turn-review`.

## Dec 27: `1328a1b982` was installed 11:36 AM: turn hint repeat OFF again

- He drove `24e6722658` (repeat on) once, 11:21-11:26 AM (route 3e, logs in `~/fm-logs/sp-dec27`): it "wasn't initiating turns"; he asked for the repeat off.
- He feels a multi-day regression: turns don't start and don't hold through; torque was good "a few days ago". Constant since Dec 21, so ruled out:
  latAccelFactor 2.8 / friction 0.07 (learner never valid); learned delay 0.28-0.30 s since Dec 23. Suspected then (since refuted, see above): on Dec 21, same build and model, route 02
  (Turn Assist ON, AP extended tune) started 9 of 10 turns itself, route 05 (Turn Assist OFF, FM Max) 4 of 11; Turn Assist has been off since. Data: `~/fm-scratch/dec27-params`.

## Dec 27: `24e6722658` was installed 11:20 AM: turn hint repeat on

- Frankie asked for it. Only change from `1d3371a3d2`: `REPEAT_HINT = True` (below 20 mph, R1 Gen 1: again every 3 s until the turn starts).
  Still a code constant; add a toggle with the next slow install.
- `1d3371a3d2` was driven Dec 25-27 (routes up to 3c); those logs are not analysed.

## Dec 25: `1d3371a3d2` was installed. Tuning TORQUE for now

- **Frankie, Dec 25: torque feels a lot smoother than angle.** He tunes torque (Stock torque, FM Max) for now and tries angle again when
  full-frame models come out. Don't suggest the angle modes meanwhile.
- He said the drives of the evening of Dec 24 (`4759c3ab27`, routes 2c / 2f) "didn't want to start any of the turns". Turns the truck started before
  he steered: 4 of 27 earlier Dec 24 (.6 rule), 5 of 10 in the afternoon (.1), 3 of 13 in the evening. Same build and settings, but NOT
  the same model (corrected Dec 27: routes 2a / 2c / 2e were Polaris Thuban, 2f Scarab)
  as the afternoon; cause unproven. On some turns the desire came fast and the model still asked for little curvature.
- New: below 20 mph (R1 Gen 1) the model leaning the other way (> .2) no longer blocks the signaled turn; it still needs .1 for the
  signaled side. Replayed on 23 turns of Dec 24: 0.1-1.3 s earlier on 6, no change on 17. It also hints earlier on signals that end in < 50 deg (2 of 4).
- **Hint repeat was built OFF (on for one drive Dec 27)** (`REPEAT_HINT` in `openpilot/starpilot/navigation/intent.py`): again every 3 s until the turn starts. A code
  constant, no toggle: a new param key forces a full rebuild, so add the toggle with the next slow install. Don't turn it on without his go-ahead.
- Torque reached ~70-90 % of the commanded curvature early in those turns: the next torque thing to look at.

## Dec 24 (afternoon): `4759c3ab27` was installed (live check): earlier turn desires below 20 mph; not driven yet

- `14992f50a6` was driven and "all went well" (speed control). Turn desires felt worse: StarPilot 7.1.5 wants a .6 turn forecast before a
  signal counts below 20 mph. 27 turns on Dec 24: hint 0.3 s (median) before the wheel turned, after it on 7, never on 1 (old
  rule on the Dec 21 drives: 1.8 s). The Rivian now takes .1 below 20 mph (signal_turn.py): 1.8 s on the same turns.
- Open: lane changes below 20 mph; only one non-turn signal in the logs (.1 ignored it, the signal-only rule wouldn't).

## Dec 24 (13:00): `14992f50a6` INSTALLED (live check): speed control like AP; Standard, Enhanced Stops off; not driven yet

- Why (route `0000001a`, ~1.6 min of cruise): the truck slowed 0.15-0.2 m/s2 more than asked (AP ~0.02) and StarPilot's boost adds
  nothing behind a slower car far ahead. Fixes, Gen 1 only: AP's longitudinal ki 0.2 + stopAccel -0.2; Add Extra Boost
  (ConvergeToSetSpeed) runs EVPilot's Set Speed Assist (0.7 / 0.5 / 0.3 by personality).
- Independent review (scripts + before/after table in `~/fm-scratch/dec24-long-review`): found the assist's 3 s grace restarting on every gas
  release (fixed), an engage riding through hard model braking (fixed; AP still does), and the standstill hold not releasing for
  a launch in `starting` (fixed; simulation only).
- Known trade-off, same as AP: less margin toward stopped traffic at highway speed than the previous build (sim, 60 mph, stopped
  car: 5.2 m left vs 10.2 m; AP 5.5 m).
- Watch: no surge after a gas tap, stops ~5-6 m behind a lead, pulls away within ~1 s, integrator (uiAccelCmd) ~0.1-0.2.

## Dec 24 (10:28): `100933eef3` INSTALLED (live check): Go Offroad in Park for the Rivian, setting ON; not tried on the truck yet

- Rivian ignition = VDM_EpasPowerMode (0x152), on in Park until unbuckle + door, so model changes needed getting out.
  StarPilot's TeslaParkOffroad now also covers the R1 Gen 1: 10 s in Park, wakes on 0x150 gear. Off by default. Python only
  (quick install, no panda reflash). 340 tests pass; one upstream test (test_hardware_lifecycle) fails without it too.
- Starting while driving works on the truck: routes `00000016` (33 mph) and `00000017` (60 mph), ready in ~11 s, no EAC error.
- The drive state had been left forced **Onroad** (Dec 23 19:12 to Dec 24 05:56): the comma stayed onroad all night, 12V down to
  ~12.1 V under load. Back on Auto. Model since Dec 23: Polaris Thuban (`spz_polaris_thuban`); steering mode Stock torque.

## Dec 23 (19:00): StarPilot testing sync `f49a8d2814` INSTALLED (live check), not driven yet; he is on Stock torque (mode 0, set Dec 22), FM Max

- Merge of StarPilot testing `802edc898c` (Dec 23, 7.1.5; ~190 commits since our stable base) into `cc3385b2e8`. Method: the
  upstream tree as one snapshot commit on top of `fab51a1cf5`, then a normal merge. Next sync: same, parent = `af0bf8de71`.
- 5 conflicts (gas-pressed AOL grant: upstream made the same fix; radard; pandad debug reads; settings owner; a test).
- Upstream items that matter here: signaled low-speed model turn guidance now needs a matching turn forecast (was: any signal
  under 20 mph), optional Early Radar Leads (off; adapted to our two-config harness), lane centering minimum speed (off),
  gentler Faster Takeoffs queue creep, smoother boost after coasting, Enhanced Stops changes, reorganized Galaxy settings.
- Checks: full scons build incl. panda firmware; 727 Rivian / panda safety / FM feature tests pass; ~1,150 shared test files
  compared with untouched upstream for non-other-car files: no failures of our own left. No node on this PC (Galaxy JS untested).
- Pushed to `fm-sp/dual-angle`. Way back: `cc3385b2e8`; settings backup on the comma in `/data/fm-bak`. The build took ~10 min after the reboot.

## Dec 22 (00:20): `cc3385b2e8` INSTALLED (live check): review fixes; not driven yet

15 commits on `3a8e651855`, pushed to `fm-sp/dual-angle`. Pushed builds still download by themselves but now wait for a restart.
- Real set speed (dash speed at engage, right wheel button +/-1, held = next 5 mph, stalk down raises it, 20-85 mph).
- Gas / brake in cruise keep the steering latch; engaging with gas pressed grants steering (one panda condition); rack torque
  pause with a pedal down keeps the latch. Blind spot from 0x350 (bus 5, or 0x1350 bus 1). Accel cap 2.0 m/s2.
- First angle frame after permission is inactive; saturation alert on angle in mode 1; torque learning kept per tune + mode;
  Turn Assist headroom; Highway Smoothing in mode 1; automatic downloads no longer reboot the comma.
- Custom Lead Sensitivity: one toggle, off by default, fixed 45 % camera / 35 % radar, handoffs + ghost guard always with it
  (Long Planner page). Credit: FrogPilot's Lead Detection Sensitivity (FrogAi, MIT); handoffs and ghost guard from FM Pilot on AP.
- Left alone: Automatic Turn Initiation under 20 mph (any signal = turn; 30 of 143 logged signals weren't), red panda lost
  mid-drive (no torque fallback), sendcan keepalive during a >30 ms card stall.
- Checks: full suite no new failures vs `3a8e651855`; main session re-ran Rivian + safety + lead tests and replayed 4 routes.

## Dec 21 (night): independent review of `3a8e651855`; fixes built, see above

Scripts: `~/fm-scratch/dec21-review` (local). [V] = also checked in the code or log by the main session; the rest is the reviewer's.
The two undriven fixes hold up offline (AP hand-backs: rack takes angle in 16-43 ms, 135 of 135). Main problems are stock StarPilot:
1. [V] With openpilot long, the set speed is a constant 145 km/h / 90 mph (rivian/carstate.py, TODO upstream) and Converge to Set
   Speed (default on) pulls toward it: `00000006--0 +58.4..59.5s`, model -0.08, plan +0.52 m/s2, until he cancelled. Until fixed:
   Converge off. Fix: port AP's set speed (carstate_ext.py, 0x31a scroll clicks, bus 5).
2. [V] Cruise + gas while steering clears the AOL latch; the next brake then drops all steering: `00000002--7` latch lost
   +11.2, steering lost +14.6 for ~2.6 s, TAKE CONTROL. aol/transport_pause.py `early_long` has no Rivian case. Host-side.
3. Braking out of cruise drops steering in 2 of 10 timing phases (rig). Also rivian/aol.py retained_brake_lateral_intent
   checks controlsAllowed on the red panda's mirror too (this branch).
4. [V, code] First cruise engage with gas pressed: panda gives no steering grant (rivian_stock_aol.h). Panda change: ask first.
5. [V, code] No blind-spot data (rivian/carstate.py commented out); lane changes and turn initiation have no blind-spot check.
   0x350 is on bus 5, as AP reads it.
6. Smaller: stalk up during cruise ends steering too; accel limit 3.5 m/s2 vs AP 2.0; no saturation alert on angle in mode 1;
   red panda lost mid-drive = steering off with an alert, no torque fallback; torque learning shared between tunes.
7. [V, code] updated.py maybe_restart reboots by itself after a finished download when parked.

## Dec 21 (18:24): `3a8e651855` INSTALLED (live check), hand-back fix + angle errors no longer cut torque; not driven yet

- `3a8e651855` (panda change, Frankie's OK): an EacErrorCode only withdraws 0x110 angle requests (after 100 ms); the torque
  grant and torque limits are unchanged. carstate no longer reports it as a steering fault; the hand-over goes to torque.
- To check on the next drive: hand-backs reach EacStatus 2, torque holds through EacErrorCode 3 / 9, no refused 0x110.
- The comma restarts by itself soon after a staged update (17:28 and 18:16): expect it, warn Frankie first.

## Dec 21: drive on `ab00654aed`, what the two fixes above are for

- Drive on `ab00654aed` (route `00000008--16037c0fca`, Torque + angle, FM Max, steering-only): angle works with cruise
  off (EacStatus 2 within ~30 ms, tracks within ~1 deg). Frankie: "not a great experience".
- Hand-back torque -> angle failed 18 of 18 times: the rack won't take angle while the torque request (0x120 ActToi) is
  on, and the port kept it on until the rack confirmed. ~0.4 s with no torque each time (`--2 +158.5s`: wheel fell from
  -25 to -3 deg with -25 wanted). Fixed in `1378e246db`: request off on the same frame. Rivian tests 213 pass; not driven.
- Fixed in `3a8e651855`: EacErrorCode 9 / 3 (angle channel, EacStatus 0) cuts all steering, torque too: 7
  times on this drive, 2 on the Stock torque drives (routes 2 and 5). ToiFlt / ToiUnavailable never set in any of today's
  logs. Most came with the wheel at 270-485 deg/s; two (`+117.96`, `+158.86`) came ~40 ms after a failed hand-back. Cut by
  `rivian_aol_eps_ok` (rivian_stock_aol.h, StarPilot's own rule) and carstate's steerFaultTemporary. Idea: an EAC error
  blocks 0x110 only, torque stays. Evidence (150 segments of
  AP builds, Dec 17-20, 111 min steering): the same error came up 36 times while on torque, lateral never dropped, and
  the rack kept ToiActive on through it (35 of 36 fully, one 27 of 30 frames). AP's panda doesn't cut steering on it.
- Open: after 2 of the 7 errors (hands off > 1.5 s) steering stayed off until the stalk was pressed: the latch cleared as
  the error cleared, probably on a stale steerTempUnavailable soft-disable event. Stock torque mode always needs the
  stalk, because carstate reports the pause only in the angle modes.

## Dec 21: `ab00654aed` INSTALLED (live check after reboot, ~17:47), fixes steering-only in the angle modes

- First drive in Torque + angle (routes `00000006--e65ff94a5a`, FM Max): steering without cruise (AOL, stalk up) did
  nothing. carControl.latActive was true, but 0x110 EacEnabled, 0x100 status and the torque request all stayed off. With
  cruise engaged (`--0 +52.4s`) the rack went to angle (EacStatus 2) within ~40 ms, and a light push moved it to torque.
- Cause (port bug): the Rivian car controller read the AOL flag at construction, before card adds it to CarParams, so it
  waited for cruise. Read live now. The lifecycle test drives the simulated rack from the sent 0x110 and fails on the
  old code. 212 Rivian tests pass. Not verified on the truck yet: that the rack takes angle with stock cruise off.
- Corrected: the steering dropouts on the Stock torque drives were not ToiFlt; see the EacErrorCode item above.

## Dec 21 (evening): `12571295c4` INSTALLED (live 17:33 CST), Torque + angle selected with FM Max, angle not driven yet

- `2c2ef577c`: the red panda's USB jam (LIBUSB overflow, pandaStates stopped for both pandas) is isolated: no debug reads
  from it, 30 ms timeouts, reset + reconnect with the car off. Driven in Stock torque; full log review still to do.
- On `2c2ef577c` **both angle modes refuse to engage with Always On Lateral on** (controlsMismatch): the AOL check compared
  the internal panda's param with the last safety config, the red panda's mirror. Fixed in `56803f3d7`.
- `481c9bac5`: a rack pause (EAC error incl. hands-on 12, ToiFlt) in the angle modes keeps the steering latch; before, steering
  stayed off until re-engaged. The panda still pauses lateral while the error is present.
- `12571295c4`: onroad wheel green on angle, blue on torque (AP colors; angle modes only, `ui/rivian_wheel_tint.py`).
- Today's Stock torque drives (33 min, AP extended + FM Max): no panda / USB faults. Two ToiFlt (0.11-0.14 s) while the
  wheel unwound ~470 deg/s from 186 / 132 deg at 14-16 mph; steering stayed off 2.3-4.3 s after each. Open.
- Checks: 711 targeted tests pass; the engagement lifecycle test now runs in both angle modes against the real panda code.
  Angle modes not driven yet.
- Learners: torqued's cache is shared by all four torque tunes, lagd's by all modes (relearn after a switch); Auto Learn
  (FLM) is keyed to the full CarParams, so per mode + tune. Offered: per-tune / per-mode caches (not built).

## Dec 21 (later): `fm-sp/dual-angle` `5aca26ee7` (superseded): fault guards

Audit against AP / EVPilot found gaps in `801038811`: FM Max refused by the panda's 250 ms limit below 25 mph (~215, then
every frame); torque without the lane-keep symbol when steering without cruise (ToiFlt); no ACC cancel / no-entry block
under Alpha Long (ACM fault until sleep); 90 deg release ramped from zero. All fixed plus AP's standstill hold and drag
compensation (PR #40 has the list). The new closed loop (`opendbc/car/rivian/tests/test_fm_fault_guards.py`, car code vs
panda with Alpha Long + AOL + stalk) also found two angle-stream breaks: stalk cancel without AOL, and engaging cruise
while already steering. Lesson: the first smoke ran with Alpha Long and AOL off. AP's "why the truck refused the ACC
press" message is not ported. Don't drive `801038811` with Alpha Long.

## Dec 21: comma INSTALLED on StarPilot port `fm-sp/dual-angle` `8010388` (live check 15:09 CST), AGNOS 20.8.3

Installed over SSH at Frankie's request, parked on home Wi-Fi: updater staged it (StarPilot's AGNOS 20.8.3 image from its
Hugging Face mirror stalled once at 8 KB/s, the updater's retry got ~2 MB/s), reboot, first-boot source build ~10 min.
Params backed up first: `/data/fm-bak/params-before-starpilot-20261221.tgz` (274 keys; earlier backup today:
`params-before-clean-ff-20261221.tgz`). After start: both pandas seen (cuatro + redPanda, side port `host`), settings
RivianSteerMode 0, RivianTorqueTune 0, RivianStalkSteering 1, AlwaysOnLateral 1, AlphaLongitudinalEnabled 1 (carried
over). Not driven yet. Way back: UpdaterTargetBranch `fm-ap/clean-fullframe` (flashes AGNOS 20.8) + restore the backup.

### Idea (discussed Dec 21, not started): free the side port for Jetlink

Red panda as a standalone CAN relay (no USB to the comma): its tap moves from park-assist (M2 9/11) to the primary
network's rack side (box #1), it copies our 0x110/0x100 onto front-object. Costs the comma buses 4-6. Compact summaries
of the front-object lanes / objects could go back on primary. Measured on 000001b5 --4 (classic 500k, estimated): primary
~66 % loaded, HS ~78 %, park-assist ~59 %. HS already carries `0x1350` (blind spot) and `0x131a`. Ultrasonics (0x636-0x639)
need a 4th channel, i.e. a second small CAN board. Open: does the red panda run on harness power alone? Alternative:
powered USB 3 hub with Ethernet, Jetlink over TCP (458 KB/frame).

### Dec 21: StarPilot port `fm-sp/dual-angle` `8010388` built + pushed, PR #40

Frankie asked for the latest StarPilot (stable `fe2b7d289`, Dec 20) adapted only for the dual-intercept angle harness,
"the ideal stock StarPilot experience", all steps built before his first try. Repo: `~/fm-sp` (own clone; remotes
origin = firestar5683/StarPilot, fm = his fork). Base branch `fm-sp/starpilot-stable` = StarPilot tree as ONE snapshot
commit (`fab51a1cf`, no history: StarPilot's history is too big to push); PR #40 `fm-sp/dual-angle` -> that base
documents every change (settings table, credits, checks, risks: read it first).
- Settings (Vehicle Settings, comma + Galaxy, apply next drive): `RivianSteerMode` 0 Stock torque (default) / 1 Torque +
  angle (declared torque, car code steers by angle, StarPilot torque controller = fallback) / 2 Angle + torque fallback
  (declared angle, car-code fallback loop); `RivianTorqueTune` 0 StarPilot (default) / 1 AP / 2 AP extended / 3 FM Max
  580 + Headroom; `RivianStalkSteering` (default ON, his call): stalk up from idle toggles steering (AP Enhanced MADS) on
  StarPilot's Always On Lateral (`AlwaysOnLateral`, StarPilot default on). His AP loadout (live Dec 21): Mads 1,
  unified engagement 1, RivianEnhancedMads 1, MadsSteeringMode 0 (remain on brake), openpilot long (alpha).
  On StarPilot he needs "Alpha Longitudinal" on for openpilot long.
- Hand-over design (`opendbc/car/rivian/angle_steer.py`): ANGLE / TO_TORQUE (torque builds under the held angle when
  he starts to push) / TORQUE / TO_ANGLE (torque held until EacStatus Active, then ramps out). Thresholds = AP's, to
  tune by drive. Measurement behind it (drive 000001b5, AP w-lateral): driver grabs released angle at once with the
  rack still in angle, torque from 0 to 80 % in 0.34-1.07 s; hand-back dropped torque 10-50 ms before angle; script
  `~/fm-scratch/dec21-handover/handover.py`.
- Bits: CarParams flags DUAL_INTERCEPT 1<<8, modes 1<<9/1<<10, tune 1<<11/12, stalk 1<<13; safety param SECONDARY_TX 2
  (red panda, only in angle modes), ANGLE_CONTROL 32, tune 64/128, stalk 256 (kept off StarPilot's refused flag 2 /
  param 4). Stock torque mode = one safety config: red panda silent, relay off, front-object passes through.
- Build: `prebuilt` marker removed, so the comma builds from source at first start (StarPilot stable ships binaries).
  Install also flashes AGNOS 20.8.3 (AP's updater reads `openpilot/system/hardware/comma/agnos.json`, present).
  Going back to AP flashes 20.8. StarPilot's first-start migration archives params it doesn't know: back up
  `/data/params` before installing (`/data/fm-bak/`).
- Checks: 547 targeted tests pass (7 = missing x86 `_visionipc.so`), panda H7 firmware + pandad build, open-loop smoke
  on 000001b5 CAN (`~/fm-scratch/dec21-handover/sp_smoke.py MODE TUNE rlogs`): panda accepted 100 % of frames. x86 test
  copy recipe: `/tmp/fm-sp-settings-build/` (libparams/_ipc/_raylib x86 builds; rsync worktree to `/tmp/fm-sp-test`).
- Risks: red panda USB drop = whole pandad restart (CAN gap) -> possible latched EPS fault in angle modes; ADB on the
  side port needs StarPilot `JetlinkMode`; mode 1 has no angle-limit alert; keep StarPilot LKAS button unassigned.

## Dec 21 (earlier): `fm-ap/clean-fullframe` `8df8ddf68` was installed, model Alpha large Kronos v1.2 (way back to AP)

Installed over SSH Dec 21 ~14:50 CST, parked at home, at Frankie's request (AGNOS 20.8, no OS update). Params backed up
first: `/data/fm-bak/params-before-clean-ff-20261221.tgz` (334 keys). AP resets an active model that isn't in its list,
so `8df8ddf68` adds the FM model list commit (cherry-pick of bfbc755bb: comma + Sunnylink read `driving_models_fm.json`;
no driving change); the list was refreshed with ALK v1.2 (fm-models 406fd6537, index 91 = HF -952). ALK v1.2 selected via
`ModelManager_DownloadRef`; file on the comma sha 0c2f778d (matches HF); first-start warmup ran. Not yet driven. Back to
FM: switch to `fm-ap/w-lateral` (FM settings are still in params; backup above if needed).

### Dec 20: `fm-ap/clean-fullframe` `bebebe844` = clean AdventurePilot + red-panda harness + sunnypilot full-frame

Frankie asked for a clean AP copy to try the full-frame models (Alpha large Kronos v1.2). Worktree `~/fm-ap-clean-ff`.
- Base: AP `dev-a-src` `5c571d789` (Dec 20). No FM features.
- Harness E1-E7 (same commits as fm-ap-dev-src; conflicts only in test_rivian.py and carstate.py, both kept both sides).
  `rivian.h` diff identical to the version Frankie approved Dec 15. AP's new extended-torque flag lives in
  `safety_param_sp` bit 2, separate from SECONDARY_TX (param bit 2): no collision. Max Torque slider NOT included.
- Full-frame: the installed line's AP-adapted ports (PR #2144 incl. speed limit + radar input, foveated view, fidx;
  foveated warp pkls; BEAM table; tinygrad f1c55823; launch cache) + sunnypilot `full-frame-modeld` 3fb643dd9 (GPU priority
  1: NO EFFECT here, tinygrad f1c55823 doesn't read QCOM_PRIORITY; see the Dec 24 note below), b314f1782 (true-speed key), d35f17aa3 (`action_curvature_speed` decode: needed by ALK v1.2), 81b724e24 (cand4x BEAM).
  foveation.py, speed_limit_input.py, frame_fusion.py, beam_table.*, compile_warp.py, compile_modeld_v2.py and the warp
  pkls are byte-identical to sunnypilot's branch tip; modeld.py / helpers.py differ only by AP's own features and the
  harness's panda-on-USB chestnut check. Models without the marker keep AP's 1.0 action floor (AP 590ee556f).
- Checks: scons OK except the two stock model compiles (LFS pointers in this worktree, as Dec 15); ruff clean on changed
  files (one pre-existing AP E116); 1158 passed in safety test_rivian, dual-intercept copies/detection, USB panda/host,
  MADS mirror, modeld_v2 floor/parse/plain-artifact; 1 failure = AP's own stock-modeld floor 2.5 (same on AP base).
  Not run: device build, MISRA, broad suites, any model replay (the tuner can't build the foveated warp).
- Model choice: this build reads sunnypilot's v27 list (no Kronos), so ALK v1.2 would be set over SSH: pkl -952
  `driving_alpha_large_kronos_v1_2_december_20_2026_tinygrad.pkl` (sha256 0c2f778d...ee8c, 113 MB) into the model folder +
  `ModelManager_ActiveBundle` in the CCM format above (generation 12, like the FM list's Kronos entries).

### Dec 24: sunnypilot `full-frame-modeld` since our port (81b724e24 -> 62d10af30; read only, nothing ported)

- 72ccc75cf: drops `fidx` (no Kronos model uses it); caps PlainJit's launch-cache set at 256; speed limit input also needs
  longitudinalPlanSP alive; tinygrad 7902adad9 reads `QCOM_PRIORITY` again (missing in our f1c55823, so our priority
  line does nothing) and scopes + bounds the global launch cache.
- 62d10af30: tinygrad 904e360e4 (AMD/chestnut cache fix; barrier elision removed, it was off by default).
- Via master: a5e55a425 #2205 clears a stale turn desire once the turn is finished (`fm-ap/clean-fullframe` lacks it);
  fa0c401a4 #2209 no-reserve mmap (AP has its own); b22968ab9 #2206 stock modeld only.
- No change to foveation.py, the warp pkls, the BEAM table entries or the `action_curvature_speed` decode.

## Dec 20: Alpha large Kronos v1.2: policy retrained + steering output rescaled: NOT safe on the installed build (files only)

HF -950 and -952 (same ONNX eb9133e4, ref 941e389, parent = ALK v1.1). First Kronos where the **policy itself** was
fine-tuned: temporal summarizer (all 59 tensors), off-policy (80 of 99), residual hydra lat + long, action encoder, light
encoder. New `grid_reader`: cross-attention from the scene summary over a new recurrent `state_grid_q` [8, 48, 512] (the
vision head's 48 spatial tokens per frame; it reads 3 frames = 144 tokens) instead of only the pooled features.
`lowspeed_lat` removed. **The model metadata adds an `action_curvature_speed` marker (0, 40): its lateral action is
curvature x 40^2 at every speed.** sunnypilot's `full-frame-modeld` decodes that (b314f1782 "True-speed action key",
d35f17aa3 "Action curvature speed"; legacy models: curvature x max(v, 2.5)^2). The comma runs `fm-ap/w-lateral`
`7f0ef3bf5` (live check), whose modeld.py:263 divides by max(1, v)^2: with v1.2 the curvature would be (40/v)^2 too large
(16x at 10 m/s, 4x at 20 m/s). **Don't drive v1.2 until that decode is ported** (that build has foveation,
speed_limit_input and the BEAM table already). Not ported.

## Dec 20 evening: `fm-ap/w-lateral` `f8bc84a2c` INSTALLED (verified live, Crumbly, settings unchanged): Start the Turn at the Corner

`FM_JunctionTurnBlinkerStart` (Sunnylink Steering, "Junction Turn: Start the Turn at the Corner", **off**; left off on his
comma, his choice): with the blinker on the junction's side, Junction Turn's entry is also laid out by distance from the
map path's turn-in point (`junction.turnInX`), kappa(s) = min(s / Lc, 1) / R, until the heading profile takes over at
psi_c; raises only, within the cornering limit; hand-back / exit settle / override release apply. Turn-in point is the
map's, not moved by Corner Radius (a 170 % left arc would start 13-38 m out). Not on service roads. Logged:
`fmJunctionTurn.turnInDistance`, `entryByDistance`. On 000001b5's 8 junction turns the map's turn-in sat 9-23 m before
the node, after where the truck began turning in 5 (`~/fm-scratch/dec20-lateral/turnin_check.py`). Answers the open item
below (turns the model never starts). **Unverified:** not driven; GPS / node error is a few m (the ~0.5 s steering lag
puts the applied start a few m later than commanded). Also installed: `df6757a87`, `1451c7e81` (below).
Without a nav destination: Junction Turn and this option work from OSM with the blinker on (the nearest road on that
side); with no destination and no blinker there is no junction, so nothing acts.

## Dec 20 evening: drive `000001b5` reviewed (on `69df8f73b`, Crumbly, verified live); `fm-ap/w-lateral` `1451c7e81` pushed (installed with f8bc84a2c)

Frankie: "much better, except the end". 11 openpilot turns >= 40 deg; segments 0-23 needed input only on --2 (17 mph left,
slight) and --9 (27 mph right, above Junction Turn's range). The end (--24/--25, home off the route): **(1)** --24 +53 right
onto Gatewood ~10 s after the left onto Fairfax: the model didn't start it (request ~0 with the blinker on until he
steered), and Junction Geometry was stuck on the route's next turn (a left 336 m ahead) while Turn Plan already said
"turn right, osm, 30 m"; the junction came 9 m out with the truck ~35 deg into the turn. **(2)** Joined mid-turn, Junction
Turn took the turn for half done and kept adding right (+15..+24e-3) for 3.6 s while he steered left to straighten
(--24 +57.2..--25 +0.8); the hand-back rose 0.20 -> 0.46 as his steering lowered the heading count. **(3)** --25 +17 left
onto Winston: the model swung right (+10..+16e-3, held to 3e-3 by No Swing-Out) and never started the left; Junction
Turn armed but waits for the model or the heading to start. **(4)** --25 +50: a left into an unmapped driveway (no junction).
Fixes (`df6757a87`, `1451c7e81`): the junction follows the blinker when Turn Plan does; a junction learned mid-turn
(>= 15 deg in 4 s and still >= 0.02 1/m) is skipped; steering against the turn for 0.2 s ends it (exit settle too), eased
out at 250 deg/s; the hand-back fades by the peak heading. Open loop on the logged inputs (`~/fm-scratch/dec20-lateral/`):
stays out with the old feed; with the new feed arms 29 m out and lets go 0.2 s after he steers left. 174 targeted tests
pass, ruff clean. **Open:** turns the model never starts ((1), (3)): a "start the turn at the corner" option (blinker +
junction turn-in distance, off by default) is the next proposal; not built.

## Dec 20: `fm-dev-sync-agnos` `057b38d45`, pushed (assume installed once Frankie switches): the Nov 30 torque branch on today's AGNOS

Frankie wants to re-drive the old torque experience on his loop for comparison, with a clean install (no dual-boot, no
profile toggle). `fm-dev-sync` `d61fc0a54` + the AGNOS 20.7 / 20.8 / 20.8-sunnypilot.1 commits (cherry-picked clean; agnos
and partition manifests identical to fm-ap's, so installing it flashes no OS) + `tools/fm/fmds_settings_restore.py`.
That script writes the Dec 1 settings (initData of 0000010c, the last fm-dev-sync drive; 179 keys) with TorqueControlTune
0.0 (v0, his choice; Dec 1 ran v1) and JetlinkLink 0. On Dec 1 the Jetlink big model (Fairy Tale v1.1) steered ~30 % of the
time; he doesn't want Jetlink, so this is Crumbly-only. Max Torque 580 (FM_CustomMaxTorque, same as W-Lateral now).
Hardware read from code: fm-dev-sync connects only the internal panda, so the red panda isn't used (silent, relay off,
stock front-object network); the xnor long box gets the same firmware blob; EPS R1TS_v4.5.1 then and now (fuzzy fingerprint).
**Unverified:** fm-dev-sync never ran on AGNOS 20.8 or on the dual-intercept harness (closest: fm-dev-sync-a torque drives
Dec 1-2). The old FM keys are gone from the comma (fm-ap removed them). Research notes: `~/fm-scratch/dec19-ab/PROPOSAL.md`.
Install: UpdaterTargetBranch `fm-dev-sync-agnos`; after the first boot, offroad:
`cd /data/openpilot && /usr/local/venv/bin/python tools/fm/fmds_settings_restore.py && sudo reboot`.

## Dec 20 ~14:12 CST: `fm-ap/w-lateral` `69df8f73b` INSTALLED over comma prime (verified live): Junction Turn hand-back

Drives 000001b2 / 000001b3 / 000001b4 (9c5a4a9ae, Strength 70 at start, now 50; qlogs only, the prime link ran ~0.23 MB/s;
`~/fm-scratch/dec18-lateral/qturns.py`): 37 openpilot turns, input on 33; rights 11 of 14 tightened (0 widened); lefts 16
of 23 tightened, 6 widened (Lefts 170 % + Strength 70 under-asked). His words: "starts the turn wide, then ramps up and
tightens too quickly mid turn". Logs: from a stop the model's request collapses at roll-off (North York -> West 3rd: 0.046
at standstill, ~0 at 2-5 m/s) and Junction Turn builds slowly at walking pace -> wide start; late in the turn Junction
Turn kept adding toward the map's corner while the model straightened (Cottage Hill -> Adelaide: +0.025..0.035 at 70-80
deg; West Park -> Maple: map ~117 deg vs ~85 driven, +0.035..0.045 past the corner) -> squeeze, he pulled wider.
Built `69df8f73b`: FM_JunctionTurnHandBack / Width (fade the addition from 45 to 70 deg; 0 = off). Set: Hand Back 45,
Width 25, Strength 100, Corner Radius (rights) 110 %, Lefts 170 % (others unchanged). Open: the wide start from a stop
(model collapse at roll-off + slow low-speed build-up). Next: score his next drive (lefts / rights, early vs late part).

## Dec 19 ~22:39 CST: `fm-ap/w-lateral` `9c5a4a9ae` INSTALLED (verified live): settle fix + Corner Radius for Lefts

Drives 000001b0 / 000001b1 (c00312ce3; `turn_score_*.txt`): 0 camera stalls in 32 min and no lag / comm alerts (the core-7
move looks right), carControl 101-104 Hz, DM 20 Hz; Soft Final Stop feedback active on 2 stops, both eased, jerk 1.6-2.0.
Turns: 16 of 20 openpilot turns had input. He widened 5 of 6 lefts Junction Turn raised (North Ave -> York, York,
Army Trail -> Kuhn, Woodhill -> Buckingham, Buckingham -> Mayfair: command up to 0.081 vs model 0.061); he tightened most
rights, which still let go early (Corner Radius 140 % had put Junction Turn's target under the model's on rights).
Bug: the exit settle held the right onto Regency at 0.009 (model 0.05, blinker on) after the left onto Buckingham.
Built `0c9b5afeb` (settle lets go on an opposite blinker or an opposite junction arming; replay of that moment: 0.009 ->
the model's 0.028 / 0.055) and `9c5a4a9ae` (`FM_JunctionTurnRadiusScaleLeft`, 0 = same). Set at his request: Corner
Radius 120 % (rights), Lefts 170 %, Turn End 90 %, Cornering Limit 28, Settle After the Turn on; Max Sideways 33, Steer
Earlier 5 (his), Turn Slow by Shape on, Soft Final Stop feedback on, Screen 30 fps unchanged. Next: score his next drive
by side (lefts / rights) with turn_score.

## Dec 19 ~21:18 CST: settings at his request: Soft Final Stop feedback ACTIVE, Screen Frame Rate 30, Rivian lane lines off

Evaluation first (`~/fm-scratch/dec18-lateral/softstop_eval.py`, 62 drives Dec 15-19): only 14 openpilot-long stops to
standstill (he mostly drives MADS with his own speed). Today's Soft Final Stop engaged in 7 (the other 7: plan braking
harder, stock ramp by design); final jerk p95 median 2.0 vs 3.3 m/s^3 stock, friction landing ~0.2 s after standstill
instead of at it, roll -0.03..-0.04 m/s either way, hold 0.54 vs 0.47 s. The shadow feedback candidate eased in the same
7 stops and its command at the stop was within 0.04 m/s^2 of Soft's (floor -0.05 vs -0.02); its extra exits never fired
(one early exit: stalled). He chose to try it: `FM_SoftFinalStopFeedback` = 1 (hidden param; longcontrol then sends the
candidate in the stopping state; FM_SoftFinalStop stays 1). Also `FM_UiFps` = 30 and `FM_LaneLinesUI` = 0 (Stock); comma
rebooted so the UI reads 30 fps. Keep fmCarState at 100 Hz (the active candidate reads 0x152 at 100 Hz). Next: check his
long-active stops (state / reason / jerk / roll) with softstop_eval.py.

## Dec 19 ~21:00 CST: `fm-ap/w-lateral` `c00312ce3` INSTALLED (verified live): CPU review + savings

CPU review (procLog over drive 000001af; `~/fm-scratch/dec18-lateral/cpu_profile.py`, `card_profile.py`): total ~385 % of
800 (normal); cores 4 (card + selfdrived, 86 %) and 5 (UI, 77 %) near saturation, cores 6-7 light. vs another R1S on
openpilot 0.11.3 / sunnypilot: card 54.5 % vs 27.5 / 40.5 (FM: 10 CAN parsers incl. bus 4/5/6 + radar, dual-intercept
angle controller sending ~6 checksummed frames per step twice), UI 61 % vs 45 / 52, controlsd 26 vs 17-20, loggerd 27
vs 18-29 (~1.1 MB/s: CAN ~530 KB/s with the second panda's buses, carControlSP ~42 and fmCarState ~36 KB/s at 100 Hz).
Control timing is healthy (card / controlsd 100 Hz, p99 gaps 15-18 ms vs 12-13 stock, ~3 ms card slack). Kernel
display-rotator error spam (~23/s) also on the openpilot 0.11.3 R1S: comma 4 quirk, left alone. Built: `290cf68ea`
sunnylinkd metered-state log once (was 10/s on the hotspot); `7c7d9af32` CAN parsers get only their bus + clear only what
they filled (CarState identical over 3000 replayed steps; card -4 to -5 %); `c00312ce3` Screen Frame Rate setting
`FM_UiFps` (default unchanged; recommend 30). Not done (risk > gain): fmCarState to 20 Hz (Soft Final Stop and others
read it every frame).

## Dec 19 ~17:29 CST: `fm-ap/w-lateral` `26b85db9e` INSTALLED (verified live): Rivian controlsd on core 7

camerad FIFO 54 (c0d5543df) did NOT help: drive 000001af (8 segs) still had one stall (--0 +36.8 s, camera 0 first).
Reverted (2d91e070e). Decisive data (`camsync_old.py`): Crumbly drives with controlsd on core 4 (Nov 30 - Dec 9, ~3.6 h)
had 0 stalls; since 8dcc602ff (Dec 16, controlsd on core 6) every Crumbly drive has 1. Core 6 = isolcpus, camera IRQs
(ife, cpas-cdm), per-CPU crm_workq work in SCHED_OTHER kworker/6:*H that FIFO tasks preempt. Fix `26b85db9e`: Rivian
controlsd on core 7 (modeld FIFO 54 + dmonitoringmodeld FIFO 5, ~16-30 % busy). Verify on the next drive (onroad
only): controlsd affinity 7, carControl ~100 Hz, driverStateV2 rate unchanged, 0 camera resyncs.

## Dec 19 ~17:19 CST: `fm-ap/w-lateral` `c0d5543df` installed then reverted: camerad at FIFO 54

Model Lagging root cause (drive 000001ae --4 +33.6 s repeated it on 269277b84): the ISP bubble ("camera 1 IFE sync
failed after 60 ms" is the kernel signalling an error, not camerad's 100 ms timeout) comes from camerad, non-RT on core
6 by upstream design (isolcpus), being preempted by plannerd / radard (FIFO 51) and, on Rivian, controlsd (FIFO 53,
8dcc602ff Dec 16). Camera IRQs (ife, cpas-cdm) are on core 6 too; core 6 averages 46-64 % busy. Not temperature (Alpha
Kronos drives ran as hot, 0 resyncs); all resyncs on Crumbly drives (phase of the 20 Hz bursts vs the frame, likely).
Fix `c0d5543df`: camerad SCHED_FIFO 54 (above all three; realtime.py notes camerad = 54 from before isolcpus); verified
on the comma (chrt: SCHED_FIFO 54). Crumbly + lateral settings intact. Next: confirm 0 resyncs over the next drives
(`~/fm-scratch/dec18-lateral/temp_vs_sync.py <routes>`) and that controlsd still holds 100 Hz.

## Dec 19 afternoon: Model Lagging / Low Communication on drive `000001ac` (be453ab38) - diagnosed; comm fix pushed

- **Low Communication = manager freeze, fixed (`efb7b85e7` + `269277b84`; INSTALLED Dec 19 ~17:03 CST over comma prime, verified live,
  Crumbly + lateral settings intact; Navigation and Follow Rivian Navigation are off as he left them):** Sunnylink turned
  Navigation + Follow Rivian Navigation off at --4 +53.1 s; fm_rivian_navd took 3 s to exit (websocket close handshake
  over LTE) and the manager's non-blocking stop blocked on its second call (join_process 5 s) -> managerState gap ->
  commIssue. Fix: non-blocking stop never waits (SIGKILL after 5 s, still non-blocking); navd closes with timeout 0.2.
- **Model Lagging = camera ISP stall, not our code:** --4 +19.8 s camerad "camera 1 IFE sync failed after 60.04ms" ->
  clear + requeue both road cameras (~270 ms without frames). Model exec normal, CPU per process = old build. comma's
  rule frameDropPerc > 1 (upstream #38127) with a 10 s filter turns 5 dropped frames into ~9 s of modeldLagging.
  Camera resyncs: 0 in 35 drives up to Dec 18 morning (Alpha Kronos, incl. 77 min of 00000193), then 2 (0000019c), 2
  (000001a8), 1 burst (000001ac) - all Crumbly drives, but confounded with time; camera processing time is the same on
  both models (wide p50 ~23 ms, max 47-58 ms); display rotator kernel errors (~20/s) are on every drive (noise); FM has
  upstream's camerad fixes (#39378 FSIN, #39376). Open: cause of the IFE stall; mitigation options need his OK
  (shorter frame-drop memory = loosening comma's safety alert). Scripts: `~/fm-scratch/dec18-lateral/lag_diag.py`,
  `camsync_scan.py`, `rotator_scan.py`.

## Dec 19 ~14:41 CST: `fm-ap/w-lateral` `be453ab38` INSTALLED (verified live, at his request), new settings ON

Installed over home Wi-Fi while parked; Crumbly Cheddar survived the reboot. Set at his request: Corner Radius 140 %
(`FM_JunctionTurnRadiusScale`), Turn End 80 % (`FM_JunctionTurnEnd`), Cornering Limit 3.2 (`FM_JunctionTurnAlat` 32), Max
Sideways Acceleration 3.3 (`FM_MaxLateralAccel` 33), Extra Lateral Delay 100 ms (`FM_LatDelayExtra` 10), Turn Slow by
Corner Shape on. Left off: Predictive Steering Request, Low-Speed Geometry. Everything else as before (Junction Turn,
Keep Right, Parked Car Room, exit settle on; AP Lane Centering; Queue Guard off). Next: score his drive with
`tools/fm/turn_score.py <route> --ref 0000019e--fbfa8ebb72` against the Dec 18 baseline drives.
(Note: `pkill -SIGHUP -f system.updated.updated` inside a one-line ssh command also kills that ssh shell; it still worked.)

## Dec 19 (overnight, Frankie asleep with a standing go-ahead): `fm-ap/w-lateral` built, pushed

Comma still on `fm-ap/w-junction` `8bf4fe245` (nothing on the comma was touched). Plan state: `~/fm-train/LATERAL_PLAN.md`
section 0; proposed loop test: section 5. Branch `fm-ap/w-lateral` (worktree `~/fm-ap-w-lateral`) = 8bf4fe245 + 8 commits,
every setting off / unchanged by default (independent review: default path bit-identical; its 6 findings fixed in d5b483e46):
`FM_LatDelayExtra` (cc221310d, 27d8bcc31: leads turns by reading the plan further ahead, since Crumbly ignores action_t),
`FM_LowSpeedGeometry` (8c7a01ee8), `FM_JunctionTurnAlat` (37cb75388), `FM_LatPredictive` (9e8fc1ded),
`FM_JunctionTurnRadiusScale` + `FM_JunctionTurnEnd` (631217d44), `FM_TurnPlanSlowGeometry` (aa915b7cd), review fixes
(d5b483e46); tools cherry-picked on top (`tools/fm/latency.py`, `tools/fm/turn_score.py --ref 0000019e`, which reads each turn's
settings and tables results by settings): **tip `be453ab38`, pushed (assume installed; the live check decides; Dec 19 morning the comma was still on 8bf4fe245)**.
- Dec 19 (Frankie): he'll run the loop test (plan section 5); he drives MADS with manual speed (Turn Slow by Corner Shape
  rarely applies); more hand laps coming; asked for headroom to 3.25 m/s^2 -> `FM_MaxLateralAccel` (`ffc58f23b`,
  clip_curvature's 3.0 as a setting, default unchanged; panda 3.59 unchanged). On the loop, commands pile up at Junction
  Turn's 2.5 (p95 2.50-2.52); clip_curvature rarely binds.
- Turns run ~0.5 s late at 6-10 m/s (action -> command ~0.25 s + command -> applied ~0.23 s, rate limits); straights on time.
- Lag-aligned on the loop: Crumbly 0.87-1.0x his curvature on clean passes, 0.36-0.66x at the failing corners
  (Fairfax -> Gatewood left, Gatewood -> Fairfax right, Wildberry -> Fairfax right). 44/67 openpilot turns had input.
- Junction Turn over-asks mid-turn (map R 1.35x small); open-loop fit: Corner Radius 130 % + Turn End 80 % -> rmse 22.7 -> 19.1e-3.
- Fairfax -> Gatewood left: Turn Slow aimed 13.6 mph, arrived 15-18 (his 12.1) -> Turn Slow by Corner Shape.
- C0 probe (`~/fm-train/c0_probe/`): no-go for a learned head on frozen Crumbly; its plan beats its action open loop.
- Corner Memory parked (corrected passes deviate more than the model). Lane scale 0.84x is lateral metres only.
- FM Bench: Crumbly replays fixed for models without a light input (`~/fmbench` 32ef0cd).

## Dec 18 (night): new lateral plan for Crumbly Cheddar (`~/fm-train/LATERAL_PLAN.md`, local; read it first for lateral work)

Comma verified live on `fm-ap/w-junction` `8bf4fe245`. Plan tracks: M measure (turn scorecard, latency card, the loop as
a course), A plumbing (true lateral delay, plan-predictive 100 Hz sampling, geometric low-speed mode, Crumbly layer
profile), B Junction Path (one fused reference: map geometry weighted against the model by its plan std and exit
visibility, replacing Junction Turn / No Swing-Out / exit settle when on), C learned junction head on frozen Crumbly
(only if a probe passes), S unused sensors. Findings (drives 000001a8, 0000019c; scripts `~/fm-scratch/dec18-lateral/`):
- EPS tracks the applied angle in 50 ms, 0.8 deg rms; commanded curvature -> yaw/v gain 0.98-0.99: the actuator and VM
  are not the problem. The angle path is pure feedforward (ext_controller).
- **Timing:** LagdToggle is off, so modeld uses LagdValueCache 0.2 s (lagd estimates 0.214). Model action -> achieved
  curvature measures 0.31-0.47 s (median ~0.38, pure-delay fit) + ~0.05 s frame age vs action_t 0.275 s: ~0.15 s late.
- Wheel jitter (1.5-8 Hz) under openpilot equals the model action's own: it comes from the 20 Hz output, not controls.
- Crumbly runs 27.7 ms median (p99 30): ~20 ms headroom on the comma.
- Stock ACM still sends 0x110/0x120 on bus 2 but idle (EAC 0, torque 0): no OEM teacher.
- **Hand lap `0000019e` = the reference** (Frankie: his other manual stretches are mostly corrections). 11 junction corners
  vs 40 openpilot passes (019c/1a8/1aa/1ab; `~/fm-scratch/dec18-lateral/corners.py`): he turns at a near-constant 3.25 m/s^2
  peak (12-16 mph apex), so R ~ v^2/3.25; Junction Geometry R is 1.35x too small. Junction Turn caps 2.5 m/s^2, clip_curvature
  3.0. Crumbly's request on clean passes vs what he achieved 0.3 s later: 0.86x at 20-45 deg of heading, 0.93x at 60-75 deg;
  rights unwind early (0.52-0.78x on 3 of 4), lefts don't (corners_v2.py; a same-instant comparison had said 0.72x).
  26/40 passes had driver input. Final left off Hawk Hollow: the model asks to go right.

## Dec 18 (evening): Crumbly Cheddar focus; loop near home; `c89ae79db` INSTALLED (verified live), Keep Right + Parked Car Room + exit settle ON

Frankie gave up on Chronos / Kronos: **tune around Crumbly Cheddar** (CLAUDE.md, memory). He drove a loop of unmarked two-way
residential streets near home (Hawk Hollow, Gatewood, Village, Sparrow, Wildberry, Fairfax, Stockton, Winston): routes
`0000019c` (Crumbly, ~3 laps, Blendful then Lane Centering), `0000019d` (OPM16D, 1 lap), `0000019e` (Crumbly loaded, **driven
by hand** = reference), `0000019b` (Kronos, drive home before the laps). All on bdf22efd9, Queue Guard off.
- **Lateral position:** by hand d = -0.60 + 0.409 W from the right edge (d/W 0.34, corr 0.77); openpilot d/W 0.26-0.49 (middle on
  Gatewood end, Hawk Hollow home stretch); Blendful centres between the model's lines (near the curbs there), AP Lane Centering
  rarely active (needs lines). A few spots openpilot 0.6-0.9 m closer to the curb than him.
- **Parked white pickup (019c --1 bookmark):** Rivian camera saw it (28 -> 5 m, 3-5 m right, stopped), radar didn't; the comma's
  road edge ran through it and its path moved toward it on a right bend; he took over ~2 s before.
- **Gatewood -> Winston left:** the model turns ~30 % tighter, then steers right +0.021..+0.028 for ~20 m with hands off (his
  manual pass <= +0.012); on the OPM16D pass the right swing was his correction (45 % hands, torque 8.6).
- **Jitter:** wheel jitter in turns 4.2 deg vs 2.0 by hand; Junction Turn is active in most turns but its request is smooth (the
  added part mirrors the model's 20 Hz steps); jitter not attributed yet: measure on the next drive with a better metric.
- **Built `c89ae79db` (off by default):** Keep Right (`FM_KeepRight`), Parked Car Room (`FM_ParkedCarRoom`), Junction Turn exit
  settle (`FM_JunctionTurnExit`), Junction Turn adjustment rate-limited. Open-loop replays + closed-loop sims in the commit message;
  scripts in `~/fm-scratch/dec18-junction/` (loop_lateral.py, kr_replay.py, bend_compare.py, parked_bm.py, jitter*.py).
  Unknown: what Rivian's object "lateral" points at (centre vs near side; OBJ_HALF = 1.0 m assumed): calibrate on passes by hand.
- **`8bf4fe245` INSTALLED Dec 18 evening over comma prime (verified live; Crumbly, settings unchanged, Strength 100):** Junction Turn's added steering builds up at 20 + 25 v deg/s of wheel (gentler
  pulling away; Hawk Hollow right replay 0.081 -> 0.067 at the takeover, same peak later) + `FM_JunctionTurnStrength` slider
  (0-100 %, default 100). The Fairfax/Sparrow "bends" are real 90 deg corners (OSM legs straight); by hand R ~13 m at 14-15 mph
  vs map 7-8 m (residential lefts: map radius ~1.5x too small; JT's a_lat cap holds R >= 16 m at 14 mph). Lane-position maps
  (private pages) parked: Frankie says they're not accurate yet.
- **Dec 18 evening drive `000001a8--71897f52e2` (c89ae79db, Crumbly, Keep Right / Parked Car Room / exit settle / JT on,
  Blendful off + AP Lane Centering on):** 9 interventions, mostly in turns with Junction Turn active. Map radius vs driven:
  rights 8.8/9.1, 9.3/9.8, 9.2/7.5 (he tightened), 9.0/8.9 (last turn onto Hawk Hollow, "really nice", hands 4 %); Gatewood ->
  Winston left 13.5/13.3 (hands 5 %). Fairfax / Sparrow "lefts" at 14-18 mph are road bends: map R 6.6-8.2 vs driven 16-68 m
  (JT added <= 0.017, speed-capped). Hawk Hollow right after a near-stop (seg 4 +42): model dipped to 0.017-0.025 while JT
  ramped the request 0.03 -> 0.085 in 0.5 s; he pulled it wider. **modeldLagging soft-disable at seg 7 +28.9 s = both road
  cameras stalled 282 ms** (modelV2, cameraOdometry, deviceMotion all gap; locationd error too); model exec normal; one core 98 %
  then; no per-process CPU change. Keep Right active 27 % (one intervention while on). Script: drive_review.py.
- **Dec 18 ~15:10 CST installed `c89ae79db` over home Wi-Fi at his request; `FM_KeepRight`, `FM_ParkedCarRoom`,
  `FM_JunctionTurnExit` ON.** Live: model Crumbly Cheddar (CCM), Junction Turn on, Turn Follow Off, Turn Boost 100, Queue Guard
  off, **Blendful off, AP Lane Centering on** (his switch; Keep Right stays out where real lane lines exist).

## Dec 18 (current state, morning): comma on `fm-ap/w-junction` `bdf22efd9` (worktree `~/fm-ap-w-junction`), installed by Frankie

Branch = fm-ap-dev-src `65daa316e` (AGNOS 20.8-sunnypilot.1, Minimal Cam) + the nav/junction work below. Model: Alpha
large Kronos v1.1 + Turn Boost (ALKTB). Verified Dec 18 ~13:20 CST: 71 steering/turn settings as listed in the bullets of
the next section (Turn Follow **Off**, Turn Boost 100 %, Repeat FM Pilot (3), Forget a Cancelled Turn on, Crawl Hold on,
No Swing-Out on, **Junction Turn on**, Junction Geometry Log + Turn Plan (Desire, Slow) on, **Queue Guard off on purpose**
to collect turn data without it, Rivian Nav on).
- **Standing direction (Dec 17): design from logs + math + code; replays are smoke tests, not pass/fail gates** (CLAUDE.md).
- **Built on this branch (details in the next section):** Junction Geometry log (fmTurnPlan.junction: Mapbox steps via
  navd `FM_NavManeuvers` + FM OSM file + Rivian camera lanes); FM OSM file (`tools/fm/osm_extract.py`, Illinois copy on
  the comma at `/data/media/0/osm/fm_osm/`); Minimal Cam lane strip from OSM turn:lanes; navd drops vias that detour
  (express/local lanes); No Swing-Out fixes; **Junction Turn** (`FM_JunctionTurn`: request toward a junction turn raised
  to the geometric curve by heading turned, a_lat <= 2.5 m/s^2, never lowers / away, yields to Queue Guard holds).
- **Findings that drive this:** on ALKTB the model's turn request is ~2.5x too loose at tight corners (0.045 vs 0.11 1/m)
  and its plan lags at turn starts then overshoots, so the Tracker / FM Pilot followers start turns late and pull tight;
  junction geometry predicted R and turn speed well (R ratio 0.96, v 1.01 on drive 00000193); GPS-based heading-to-go is
  useless (corr 0.03); check settings **per turn** (he changes Turn Boost, Crawl Hold, etc. mid-drive).
- **Open:** first drive data on bdf22efd9 + Queue Guard off (check swing-out, tightness, a_lat, Junction Turn states per
  turn); swings that begin before the blinker (No Swing-Out acts from the turn desire on); per-model follower profile.
  Analysis scripts for these evals (junction eval, per-turn settings, Tracker check, Junction Turn / No Swing-Out
  replays, bookmark timelines, launch jerk, Crawl Hold sim): `~/fm-scratch/dec18-junction/` (local, README lists them).

## Dec 17-18: Junction Geometry log and the turn work (details, newest bullets first). Started as branch `fm-ap/w-junction` `64ac9046a`.

Frankie's direction (Dec 17, standing): design from logs + math + code again; replays are smoke tests, not pass/fail gates.
Phase 1 of the nav plan: **logging only, `FM_TurnJunction` off by default** (Sunnylink: Steering > Turn Plan > Junction
Geometry Log; needs `FM_TurnPlan` on). fm_turnd fills `fmTurnPlan.junction` (new `FmJunction`) at 5 Hz:
- **Mapbox (route) first:** navd writes `FM_NavManeuvers` once per route (headings in/out, approach lanes valid/active,
  junction legs, signal/stop/yield, road class, through lanes on the receiving road, gap from the previous junction, the
  100 m after each maneuver). The comma's proxy passing `intersections` fields through is **unverified** (check
  `junction.lanesApproach` / `signal` on the first navigated drive).
- **OSM:** receiving road lanes / one-way / divided (opposite carriageway search; a left onto a divided road uses the far
  node), maxspeed; no-route mode from the blinker. **Rivian camera:** measured lane width, curb / leftmost-lane flags ->
  `inTargetLane` (move toward the turn side first: Frankie said yes to lane changes BEFORE a turn, not after).
- **Math** (`fm_junction.py` docstring): arc tangent to approach + landing lane lines, R bounded by the entry gate (curb
  return Rc tan(D/2), or 3 m for a left) and the inside corner; turn-in with a clothoid at 250 deg/s wheel rate;
  v = sqrt(2.4 R). Arterial right -> 12.9 mph, left with median -> 13.8 mph (his medians 12.5 / 13.7). In the turn:
  kappa_geo = (1 - cos psi_e) / y_e (integrated yaw + GPS) next to the measured curvature.
- **Smoke check** (Dec 16 drives, OSM + blinker mode, PC tiles): 121 blinker-side lookups all valid; only 3 turns
  latched (R_geo/R_meas 0.88-1.3, v 0.84-0.92); early in the turn kappa_geo reads ~2.4x the measured curvature (the
  truck is behind the pure arc, or GPS offset): calibrate from logged drives. Script: scratchpad `junction_smoke.py`
  (not kept).
- Checks: 190 unit tests (test_fm_junction, turn plan, navd, sunnylink) + build + ruff + Sunnylink compile/validate.
- **FM OSM file (`6c1648c2e`, same branch):** `tools/fm/osm_extract.py` builds, from the full Illinois OSM file, one
  .npz per area with what mapd's tiles drop (turn:lanes per direction, lanes:forward/backward, class, width, parking,
  lane_markings, roundabouts; signals/stops/crossings/calming/rail points; turn restrictions). Built: `~/fm-osm/out/fm_osm`
  (304 areas, 76 MB). **Copied to the comma Dec 17** over comma-prime (ssh.comma.ai relay, phone hotspot; checksums match) at `/data/media/0/osm/fm_osm/`; to refresh: `ssh comma 'mkdir -p /data/media/0/osm/fm_osm' && scp -O
  ~/fm-osm/out/fm_osm/*.npz comma:/data/media/0/osm/fm_osm/`. OSM turn:lanes pick the approach lane where Mapbox has none
  (`laneSource`). Coverage on Dec 16 junction approaches: secondary 7/9, tertiary 3/6, residential 0/7 have turn:lanes.
  Other session's note (Dec 17): Mapbox had lane data only on a few highway parts of his suburban routes.
- **On the comma Dec 18 ~00:25 (installed `64ac9046a`, verified live):** Turn Plan + Junction Geometry Log on; FM OSM file
  loads on device (1.7 s, signals/class/turn lanes OK); comma's Mapbox proxy DOES pass intersection data (18-maneuver
  route: lanes on 14, signals 3, legs on all, road classes, receiving-road lanes on 11). GPS had 0 satellites in a
  downtown garage, locked ~90 s after leaving it; navd then routed and fmTurnPlan.junction went valid. CPU: fm_turnd 1.8 %,
  navd 0.2 %, fm_rivian_navd 6.5 %.
- **Route mismatch on the Kennedy (Dec 18 ~00:33, open):** Rivian's route was stable (63.2 km via I-90) but navd's via
  route left it 1.6 km ahead ("Exit 45C Belmont", 77.4 km remaining; 340 navd points > 150 m off Rivian's). Suspect a via
  snapping to the parallel express / local lanes. Downtown before that Rivian itself sent new routes every ~10 s
  (50.9-63.2 km) while GPS was poor. Analyse from this drive's rlogs (navRoute, navInstruction, NavDestination).
  **Fix `582aba7b9` (same branch, pushed):** navd's `detour_vias()` drops vias where Mapbox's route goes > 100 m off
  Rivian's (+-500 m) and asks again (3 requests max). **Hot-patched on the comma while driving at his request** (navd.py +
  route_vias.py copied, originals in `/data/fm/navd-backup/`, navd restarted by toggling NavigationEnabled 0 -> 1); the
  comma's tree is dirty until he installs `582aba7b9`. Right after: navd route = Rivian's (53.4 km both, 2 of 207 points
  > 150 m off). Frankie turned off the phone app's "follow" (only fm_rivian_navd writes NavDestination now).
- **Dec 18 afternoon drive `0000019a--c1dd64bb0c` (2 bookmarks) -> `bdf22efd9` pushed, NOT installed** (also has `4ce13cf2e`
  queue-hold yield): --1 left: swing began ~1 s before the blinker (No Swing-Out base learned it), Queue Guard hold
  (17:45:03, before he turned it off at 17:46:24) dropped the desire with the blinker on, guard lifted, 75 deg swing;
  Junction Turn armed (R 7.3 m) but aborted at 8 deg wrong-way (same on the right turn before). --6 left from a stop:
  Junction Turn held R 9.3 m while speeding up to 21 mph (4-8 m/s^2 asked). Fixes: JT lateral-accel cap 2.5 m/s^2,
  speed-sized ramp, swing-out no longer aborts (30 deg), start from the most-swung heading; No Swing-Out base frozen
  while JT armed, guard kept through a dropped desire while the blinker stays on. Replay: 76 -> 35 deg; a_lat <= 2.5.
  Still open: swings that start before the blinker (No Swing-Out acts from the turn desire on). Frankie installing
  `bdf22efd9` himself (Dec 18 ~13:15 CST); Queue Guard OFF on purpose to collect turn data without it.
- **Junction Turn `77a5e8c4a` (fm-ap/w-junction) INSTALLED Dec 18 ~11:40 over comma prime (parked, he was away); `FM_JunctionTurn` turned ON at his request. **Fix `4ce13cf2e` pushed, NOT installed: Junction Turn yields to a Queue Guard hold** (it ran after Keep Straight and could raise a held turn). **At his request while driving: FM_TurnFollowPlan 0 (Off), FM_TurnQueueGuard 0 (no holds, so no Junction Turn / hold conflict until 4ce13cf2e is installed; Keep Straight stays 1 but only acts in holds)**. Recommended Turn Follow Off (FM Pilot's band around the lagging plan can block starts like the Tracker; Junction Turn now covers under-turn):** raises the request
  toward a junction turn to the geometric curve kappa(psi turned) = (1/R) min(1, psi/psi_c, (psi_total-psi)/psi_c) from
  fmTurnPlan.junction (R, 0.9 x turn angle), by integrated yaw (no GPS); never lowers / away / above 1/R; survives the
  desire dropping. Open loop on 00000196 --13/--15: 0.047 -> 0.111 and 0.038 -> 0.084 1/m. Tests: 6 new (closed loop on a
  kinematic truck) + controls suites; pre-existing PC failures: test_model_controls_speed (7), test_latcontrol_torque_ext
  (8), test_latcontrol (5), all failing without the change too; the full selfdrive/controls/tests run hung (0 % CPU) when
  run together, fine one file at a time. Install when parked, then: Turn Plan + Junction Geometry Log + Junction Turn on.
- **Dec 18 morning drive `00000194--2e378d1009` (ALKTB, b9781980b): "doesn't want to start turns".** Per turn (settings
  read per frame): Turn Boost kept 0 % on all turns but one (10 %), Crawl Hold on but never holding. Causes, from logs:
  (1) **Tracker** (FM_TurnFollowPlan 3) clamps the request to 0.9-1.0x the plan's curve 0.5 s ahead; on ALKTB the plan
  stays straight while the action climbs to +0.05 for ~2 s at right-turn starts, then jumps to 0.11-0.15 (2x the
  action): late start, then pulled tight (route +158 s, +242 s); (2) Turn Boost 0 % removes the turn head (up to 0.065
  1/m) on top; (3) +137/+139 s: Queue Guard held a right turn ~1.5 s (rule 3, a stationary radar object 18 m ahead for
  ~1 s), Keep Straight capped it at 0.0100. Tracker was tuned on Chronos 1.1 / Smoked; not valid for ALKTB.
  **Dec 18 ~10:30 at his request: FM_TurnFollowPlan 0 (Off), FM_TurnBoostScale 100, FM_TurnDesireRepeat 3 (FM Pilot)**; ~10:45 Turn Follow -> 1 (FM Pilot) after 00000196 --13/--15: action peaks ~0.045 vs 0.11 needed (junction R 9.0 m vs 8.4 m driven), turn desire dropped mid-turn (--13 +2 s) (clean model baseline for turns;
  No Swing-Out and Queue Guard unchanged). Next: compare turn starts / tightness vs 00000194; per-model follower profiles.
- **Dec 18 ~02:40: comma INSTALLED `b9781980b`** (junction log wrote numpy bools on divided roads: 5483 frames of drive
  00000193 lost every field after outDivided, incl. the path; fixed + test). Settings and ALKTB unchanged.
- **Junction Geometry evaluation, drive `00000193--a5905bb4e2` (77 segs, ALKTB, 64ac9046a; scratchpad
  `junction_eval.py`):** junction valid 83 % of frames (navOsm 72 %, nav 28 %). 28 turns >= 45 deg; segs 3-8 = 15
  human-driven garage spirals / downtown with no GPS (excluded); 13 openpilot-steered turns, 7 with a prediction 10-80 m
  before turn-in. Misses: 2 ramps (no path by design), 2 onto divided roads (the bug above), 1 off-route (log said the
  route's turn was 380 m ahead), 1 final turn after "arrive". On the 7: **R_pred/R_meas median 0.96 (IQR 0.78-1.05),
  v_pred/v_apex 1.01 (0.98-1.15), turn-in point: truck 3 m earlier than the geometry (rights +0.8 m, lefts -7.7 m)**;
  turn angle |error| median 11 deg (measured angle drops the low-curvature tails, so likely smaller). **Heading-to-go
  with GPS lateral position: no correlation (0.03)**: GPS error 3-5 m is the size of y_e itself, so phase 2 should drive
  the geometric profile by heading turned (integrated yaw, exact) and use vision (comma lane lines / road edges, Rivian
  lines) for the landing lane, not GPS. Lanes known on ~46 % of approach frames (Mapbox 39 %, OSM turn:lanes +7 %);
  inTargetLane decidable at 2 of 7 (both in lane).
- **Dec 18 ~01:45: comma INSTALLED `fm-ap/w-junction` `b1f3de8f8`** (parked, home Wi-Fi; clean tree, ALKTB survived,
  Crawl Hold + No Swing-Out on). Adds the navd detour fix (`582aba7b9`) and the **No Swing-Out fix** (`b1f3de8f8`): its
  10 m window ended before turn-in (window now 80 m, ends at 30 deg of wheel into the turn) and its base learned the
  swing between blinker and turn desire (base now only with no blinker). Replay of every turn desire on drive
  `00000193` (10 Hz qlogs, scratchpad `swing_all.py`): swing-out --72 R 57 -> 16 deg, --73 L 81 -> 16, --74 R 34 -> 8,
  --74 L 21 -> 15, --14 R 28 -> 16; the rest unchanged (< 11 deg). Not verified: a drive on it.
- **Left jerk when pulling away from a stop (Dec 18 drive `00000193--a5905bb4e2`, ALKTB):** the model's own
  `action.desiredCurvature` swings left for ~1.5 s at 0.3-2 m/s at every launch (seg 25 +14.8 s: +87 deg wheel; seg 26
  +29.1 s: +31; seg 31 +52.3 s: +98 before a right turn); controls pass it through (cmd = model). Amplified by modeld's
  `action / max(1.0, v)^2` floor (FM keeps 1.0; upstream 2.5). His `FM_AngleCrawlHold` was 0; **turned ON at his request Dec 18 ~00:50 over comma-prime while driving (modeld reports state 2 = on)**. Open-loop sim of CrawlHold
  (hold speed 3.0) on those launches: +87 -> +6, +31 -> +5, +98 -> +43 deg; it lags real crawl-speed turns (max
  59-72 deg of wheel in those segments). Script: scratchpad `crawl_sim.py`. Next: a launch-only settle (ramp by distance
  travelled since standstill, not damping toward the blinker side) if Crawl Hold isn't enough.
- **Minimal Cam lane strip (`64ac9046a`):** when navd's banner has no lanes, it draws the lanes from
  `fmTurnPlan.junction` (Mapbox intersection lanes or OSM turn:lanes) for the route's next maneuver (distance within 50 m,
  same side, log < 1.5 s old). Needs Turn Plan + Junction Geometry Log on; banner lanes still win. UI subscribes fmTurnPlan.
- Next: Frankie installs, turns on Turn Plan + Junction Geometry Log, drives a navigated route; then calibrate A_LAT /
  gates from logged R vs measured, and build phase 2 (pre-turn lane change from `laneTarget`/`inTargetLane`; heading-to-go
  blended with the plan on the angle path).

## Dec 17: Alpha large Kronos (v1.0 Dec 15, v1.1 Dec 17) = Large Kronos + stop-sign module; full-frame-modeld branch updates (files only)

**ALK (HF -938, ref 23606ba, parent = LK)**: adds a stop-sign detector `sign.*`: a narrow trunk on the light crop and a wide
trunk on the top 128 rows of the foveated wide view, pooled (max + mean + 4-way spatial attention) into a 3-output head; a
new recurrent `state_sign` [1,5] keeps a smoothed detection, a decaying memory after the sign leaves view (x0.905 or
x0.995 per frame), a distance-like value (-10..100), a latch and a timer (+0.05/frame). It is encoded (`sign_encoder`
5->512) and feeds **only `stop_long`** (net and gate), which was retrained from scratch-like (corr ~0.1, output bias
0.018 -> -0.139). Policy, vision (LK's foveated fine-tune), steering add-ons, pace_long identical to LK.
**ALK v1.1 (-941, ref c1ddc68, parent = ALK)**: light module fine-tuned (light.o.0 16 %), nothing else. Compiled with the
branch's new CI flags (FUSE_CALLS, NO_MEMORY_PLANNER): 280 GPU launches vs 424, buffers 128 MB vs 110 MB; same
`SPTGPLN1` format and only "program" calls, so our modeld_v2 runner handles it. Both run on the installed `1c110d9ae`
(the new `state_sign` is paired automatically; foveated + speed_limit inputs present). Not replayable in the tuner yet
(foveated warp). Impala v1.2 / v1.3 = big models, skipped.

**sunnypilot `full-frame-modeld` since what we merged (`64ad29ff7`):** a precomputed tinygrad BEAM kernel table for the
comma GPU, applied when compiling models (`beam_table.py/json`, compile_modeld_v2; "bit-exact" = same outputs, faster
kernels); CI compiles with FUSE_CALLS + NO_MEMORY_PLANNER; tinygrad bumped twice; `Launch cache` (helpers.py: skip
re-checking realized tensors each frame); `QCOM_PRIORITY=1` for the driving model; camera-offset fix #2197
(actual_camera_offset starts at the configured offset instead of ramping from 0); plus a master sync (openpilot 1.0,
comma's Scarab / Springbock models and #39534 in the STOCK modeld, not modeld_v2). foveation.py and speed_limit_input.py
unchanged. Not merged into our branches.

## Dec 17: Rivian route matching VERIFIED on Dec 16 drives (fm-ap-dev-src)

7 navigated drives on Dec 16 (`00000176`, `00000178`, `0000017a`, `0000017c`, `0000017f`, `00000182`, `00000186`): comma's
Mapbox proxy accepted the vias every time ("navd: route through 4-13 vias", never "refused"). navd's route after the
first recompute sat within 7 m (max 21 m) of Rivian's route on every drive. Where the truck kept to Rivian's route, it
drove within ~2-10 m of it (median); on `00000182` it left the route for part of the drive. The comma's own listener
(`fm_rivian_navd`) wrote first each time and navd started from its route (same length as the app's); the phone app (0.3)
also sent the same route ~0.4 s later, so a listener-only drive is still untested. Known gap: on `00000178` and `0000017a`
the FIRST route left Rivian's for 60-680 m right after the start (no via that close to the truck; AHEAD_M 150), fixed by
navd's recompute 10-20 s later. Not measured: how often plain Mapbox (no vias) would differ (needs a plain query
through the proxy). Scripts: `~/fm-scratch/dec17-signin/routecmp.py`, `where.py`.

## Dec 17: Rivian Sign-In by QR code (no app), branch `fm-ap/w-rivian-signin` `a3a9ded6c`, NOT installed

Comma still on `fm-ap-dev-src` (this is one commit on top of `24d2a05f7`). Lets anyone sign in for Follow Rivian
Navigation from any phone's browser (iPhone too), no FM Pilot app:
- **Use:** with `FM_RivianNav` on, Settings > rivian sign-in on the comma, or Sunnylink > Developer > Rivian Sign-In
  (one-shot; parked only). The comma shows a QR code; the phone must be on the same network (its hotspot, or home
  Wi-Fi). Page: email + password -> Rivian's code (resend) -> vehicle pick if several -> done. The comma signs in itself
  and writes only the session token to `/data/fm/rivian_session.json`; `fm_rivian_navd` reconnects on the file change.
- **Security:** 256-bit key in the QR `#` fragment (never sent to the server); every request/answer sealed with
  ChaCha20-Poly1305 (page has its own JS, since browsers block WebCrypto on plain http); replays and wrong keys refused;
  server (port 8083, in the UI process) only while the dialog is open, closes after 10 min or 20 bad requests.
- **Files:** `sunnypilot/fm_rivian_nav/{rivian_login.py,signin_server.py,signin_page.html,tests/test_signin.py}`,
  `selfdrive/ui/sunnypilot/mici/widgets/rivian_signin_dialog.py`, mici settings button, `FM_RivianSignIn` param.
- **Checked:** unit tests (28 in `fm_rivian_nav/tests`), ruff, Sunnylink compile/validate; headless Chromium e2e
  against a fake Rivian; Login/CSRF queries validate on Rivian's server with a made-up account; dialog rendered at
  536x240 and its QR decodes. **Not checked:** a real account sign-in, on the comma, and an iPhone reading the inverted
  QR (stock pairing uses the same style). Next: install, sign in with his account, confirm navd connects.

## Dec 16 (afternoon): comma on `fm-ap-dev-src` `8dcc602ff`; core-6 fix verified; Large Kronos lag = GPU oversubscribed

**CPU fix works.** `8dcc602ff` (controlsd on core 6) on `0000017f--ac37a50097` --1..4 (model OP Model 16 Deep, not
MMMK): carControl / controlsState 100-102 Hz while steering (was 53.7 Hz on `00000178--291a000f60--3`, 62.6 on the old
EVP build). Core 4 91-93 % (was 100), core 6 32-54 %. Cost: plannerd / radard publish 3-6 ms later (rates still 20 Hz),
no commIssue / lagging. Left: 11-20 % of card cycles get no new carControl (and as many get two) because selfdrived
is still on the busy core 4; moving it too is an option (not done). sunnypilot #2146 (core-4 CPU) is already on the branch.

**Large Kronos still lags** (`0000017e--4a1fb34f3c--0`: 46.7 ms, 19.1 Hz, 3.8-4.6 % dropped). Cause: the GPU is
oversubscribed. It is shared with the driver-monitoring model (DM, ~15 ms alone; its frames arrive ~25 ms after the road
frames). Faster models finish before DM starts. Large Kronos always overlaps it: LK starts while DM is still on the GPU
(5-10 ms) and DM waits behind LK (DM 51 ms, ~19 Hz: driver monitoring is also slowed while LK runs). LK alone is ~44 ms,
plus ~5 ms of modeld CPU work per frame: 52 ms per 50 ms frame. Needs ~3-4 ms off (5-6 for margin). Not CPU, thermals or
memory. Scripts: `~/fm-scratch/apport/lag/` (cpufix, latency, stale, gpu_share, dm_phase, dm_wait).
- The LK file on the comma was compiled by sunnypilot CI run 937 (master, tinygrad 8ece4637) WITHOUT the BEAM table.
  Run 938 (full-frame-modeld, with the table) built "Alpha large Kronos" (ALK, new onnx 23606ba6), not in the FM list.
- BEAM table vs LK (offline mock compile, `~/fm-scratch/apport/beam/RESULT.md`): 12 of 16 entries hit LK (~31 % of
  est. FLOPs), identically on our tinygrad 611a8f6b (direct parent of 8ece4637). The two heaviest kernel groups (~29 %)
  are not in the table. Speed on the comma not measured; plausible gain 2.5-5 ms.
- Next (needs truck parked + his go): compile LK on the comma with and without the table (`compile_modeld_v2.py`
  prints benchmark ms), list it with `add_local_model.py --source qcom --like LK` if it helps. Options beyond: a real
  BEAM search on the comma for the untuned kernels; GPU pwrlevel 0 (+~5 % clock, which commaai #35630 dropped for
  onroad overheats).
- **BEAM table compile done on the comma (Dec 16 evening):** Large Kronos compiled on the comma with the table runs 43.1 ms vs
  48.0 without (-4.9 ms, model-only benchmark); the no-table build is bit-identical to the downloaded file, the table build
  differs only by FP16 rounding. Listed in the on-device picker as "Large Kronos (BEAM table, Dec 15)" (short LKBT, folder
  "Compiled on this comma"; Sunnylink does not list local models). Dec 17: made ACTIVE over comma prime SSH at his request. Next: he drives it; check modelExecutionTime / frameDropPerc and DM timing.
- `24d2a05f7` (pushed, not installed): Navigation Chevrons only in the Camera navigation view (were in Map and Minimal too).
- Dec 17 morning lag/locationd errors (also on Chronos 1.1): road cameras stall 0.1-0.35 s while the comma is busier (Map view mapsd, loggerd spikes, core 4 at 100 %); root cause not proven. Details in picks.md.
- **`65daa316e` (pushed, not installed): Camera view fixes + Minimal Cam.** e57855c88 Camera view (2) locked to the narrow camera while a destination is set (the wide/narrow switch at 5/10 m/s doubled the focal length and the wide fisheye isn't undistorted: the "glitch"); 7d07b6cb2 turn sign / chevrons stay up through turns (the "Turning Right" alert used to hide ALL guidance at every signalled turn; instruction held 6 s with distance carried at vEgo, until 10 m past; route stale 30 s; chevrons to the turn + 15 m; sign pinned when the turn is closer than the visible road; 60 fps motion; TURN_RANGE 60 m); 65daa316e Minimal Cam (FM_NavView 3). Open: navd blocks 1-9 s during each route fetch (no navInstruction then; a reroute just before a turn costs the marker); fix = threaded route request (affects fm_turnd) -> ask. No pixel check yet. Replay: ~/fm-scratch/camview/. Lanes: Mapbox sends them on highways (00000190: 54/79 with lanes), OSM turn:lanes cover ~50 % of his arterials (~/fm-scratch/osmlanes) -> proposed OSM lane fallback.
- **`073a703b6` (pushed, not installed): mapsd draws the map only for the Map view.** It rendered at 20 Hz whenever a route was set, even in Camera / Minimal view (40-77 % of a core on cores 0-3 on the Dec 16-17 drives with camera stalls / System Lagging). Minimal and Camera views now cost almost nothing; the Map view now renders at 5 Hz instead of 20 (next commit).
- **Dec 17 late night: `fm-ap-dev-src` = `6a26bbe27`, pushed, NOT installed.** + sunnypilot #2160 (GPS port finder; `find_diag_port()` run on the comma -> /dev/ttyUSB0), #2187 Bluetooth for the sunnypilot phone app (open PR; bluetooth_manager on cores 0-3, ignored for processNotRunning; Bluetooth params.set refuses parked-only settings while driving; sunnylink can no longer write DoReboot/DoShutdown/DoUninstall), **AGNOS 20.8-sunnypilot.1** (#2177): installing this build REFLASHES AGNOS (boot 14 MB + system 482 MB from huggingface.co/sunnypilot/agnos; all 31 URLs reachable). Install at home on Wi-Fi. Settings backup before the flash: ~/fm-backups/comma-settings-20261217-1640/ (restore.sh <host>). Going back = a pre-6a26bbe27 build -> reflashes comma 20.8.
- **Dec 17 night: `fm-ap-dev-src` = `3ef6d286e`, pushed, NOT installed.** On top of another session's `078c288c8` (Rivian lane overlay fix + Borrow/curve comparison logs): 14 upstream PRs (openpilot #39600, #39586, #39602, #39408, #39601+#39603 (own commit: locationd tolerates 0.5 s bad input), #39599, #39640, #39658, #39631, #39626 (DM CPU; outputs byte-identical on the comma's GPU), #39464; sunnypilot #2186, #2197, #2182) + FM: sunnylinkd proxy timeout, Borrow comparison moved to a worker process on cores 0-3 (modeld side 4.1 -> 0.9 ms/frame). Pending: #2160 (ports checked OK, not merged), Bluetooth #2187 + sunnypilot AGNOS 20.8-sunnypilot.1 (needs his OK for the OS flash). Skipped: #39630, #39497, #2143, #1811, AGNOS #699.
- **Dec 17 evening:** `fm-ap-dev-src` = `9ccf08b5d` (tinygrad -> sunnypilot f1c55823 with fused calls / launch cache, BEAM table 32, modeld launch cache), INSTALLED by Frankie Dec 17 ~20:30. ALKTB "Alpha large kronos v1.1 + Turn Boost (Dec 17)" compiled on the comma (fused, 32 table): 38.4 ms compile bench vs LKTB 43.05; outputs bit-identical to sunnypilot's v1.1 + fm_turn_boost; in the picker, not selected. Also C11TB "Chronos 1.1 + Turn Boost (Dec 02)" (exact C1.1 onnx, 33.7 ms compile bench; vs the downloaded C1.1 only fp16 rounding, steering action <= 1e-4). FM list adds Alpha large Kronos (Dec 15) and v1.1 (Dec 17). Offroad bench: ALK v1.1 CI pkl ~3.6 ms faster than LKTB, ~11 ms faster than CI LK (relative harness). Next after install: compile ALK v1.1 + Turn Boost on the comma with FUSE_CALLS (files in /data/fm/beam).
- **AP upstream port (Dec 17, pushed, NOT installed; fm-ap-dev-src = f5d6c4010):** Accel picker 4th option "Model: Speed Boost" (`FM_AccelBoostMode` 6; `ModelSpeedBoost` 10 %, 20-80 mph), crawl hold rework (live toggle kept; `fmCrawlHold` 4 = any crossfade out; Turn Boost zeroed while the hold is in the output), MADS blocked-ACC fix (behaviour already on FM), SLA onroad UI (comma 3X only: no effect on his comma 4). Untested on the truck; AP device buttons for Speed Boost not ported (Sunnylink only).
- **Turn Boost slider** (`da6f43910`, pushed, NOT installed; Frankie skipped the FM Bench check): `FM_TurnBoostScale`
  (0-100 %, default 100 = unchanged) scales the model's turn head (a 64-unit GRU adding up to 3 m/s² while a turn desire
  is in the 6.6 s history), removed in controlsd after Tracker. Needs a model compiled with the extra output:
  "Large Kronos (BEAM + Turn Boost, Dec 15)" (LKTB) is on the comma (43.05 ms; shared outputs bit-identical to LKBT).
  Logged: modelDataV2SP fmTurnBoost / fmTurnBoostScale / fmTurnBoostAvailable. ONNX tool:
  `openpilot/sunnypilot/modeld_v2/fm_expose_turn_boost.py` (PC, needs `onnx`). Chronos 1.1 version not built yet.
- StarPilot 7.1.2 runs its extra vision models on the 845's DSP (Qualcomm SNPE, INT8). FM has no CPU-run models to move; the only
  related idea is DM on the DSP to free the GPU for Large Kronos (safety-critical: parity test + his decision first). Notes in picks.md.

## Dec 16 (11:05): comma on `fm-ap-dev-src` `ed040bed3` (78 commits)

Since the first install (`834cba519`, below): `1fed7382c` Follow Rivian Navigation read `IsOnroad`, which is not a param
on this line (every connection ended with UnknownKeyName; now `IsOffroad`; after the update the comma shows "Connected");
`8018b6cfb` Camera navigation + AR chevrons (another session); `cd01eaac8` Turn Slow: `FM_TurnPlanSlowBlinker` (default
on = blinker AND route, gas pauses, blinker off cancels; off = route only, gas cancels); `752e9a78d`..`ed040bed3` six
steering settings read while driving with eased transitions (`FM_AngleHandBack`, `RivianAngleSteerMinSpeed`,
`RivianOfftrackCompensationEnabled` / `Gain`, `FM_AngleLowSpeedSmoothing`, `FM_AngleCrawlHold`); new log fields
`modelDataV2SP.fmLatSmoothScale @25` and `fmCrawlHold @26` (0 not reported, 1 off, 2 on, 3 holding, 4 fading). Mid-drive
changes of hand-back, Always-Torque and off-tracking are NOT logged (initData start value only). Boot check OK: MMMK,
both pandas, all processes. On the comma at 11:05: Blendful Minimum Speed 2 mph (0.9), crawl hold on (I had set 0.7 mph
and off at 09:00; changed since, not by me).

## Dec 16: comma INSTALLED on `fm-ap-dev-src` `834cba519` (FM Pilot on AdventurePilot `dev-a-src`); not driven yet

Switched over SSH ~08:40 CST, parked at home (staged in ~3 min, on-device build ~8 min). After boot: MMMK still the
active model, `pandaStates` has both pandas (cuatro noOutput; red panda `silent`, harness flipped, 14.3 V), every
manager process running, no tombstones. **His settings carried over** (same param names): Tracker, Repeat = FM Pilot,
Forget a Cancelled Turn, Queue Guard + options, No Swing-Out, Turn Plan + Desire + Slow, Lane Guard + side sensors,
Borrow a Line, Low-Speed Blind Spot, Curb Guard front + rear, Let Me Tighten, Soft Final Stop, Accel = EP: Set Speed,
Blendful, off-tracking 0.75, Lane Turn Desire on. New options sit at their defaults: Blendful Minimum Speed 11 mph (he
ran 0.7), crawl hold on, hand-back AdventurePilot, torque limit AdventurePilot, Speed Limit mode Information. Fallback
build: `fm-sync/evp-turn-tracker` `1c110d9ae`. Not checked yet: ignition on (harness detection -> angle offered on the
wheel icon, the red panda's mirror config), a drive.

## Dec 15 (night): `fm-ap-dev-src` = FM Pilot rebuilt on AdventurePilot `dev-a-src` (build notes)

New branch `fm-ap-dev-src` (worktree `~/fm-ap-dev-src`), 64 commits (66 since Dec 16) on AP `dev-a-src` `a7f1617a7` (Dec 14). The comma is
still on `fm-sync/evp-turn-tracker` `1c110d9ae`. Frankie picked each feature from a 54-row list comparing AP / EVPilot /
FM Pilot (AP is the default wherever it has a version); his picks and the build log are in `~/fm-scratch/apport/picks.md`
(PC only). Features and settings: `FM_PILOT.md`, section "Branch `fm-ap-dev-src`".

- **Built from `c6f282951`**, plus (Dec 16, `834cba519`, 71 commits) the three navigation features added to the EVPilot
  line after it: navd follows the route sent with the destination, Follow Rivian Navigation (`FM_RivianNav`,
  `fm_rivian_navd`) and Navigation View (`FM_NavView`), ported unchanged from `fm-sync/evp-rivian-route-tt`. Not carried:
  Smooth the Turn Request, the separate left off-tracking gain, FM's lead-planner (MPC) picker, EVPilot's longitudinal
  tuning (his picks: None / AP).
- **Rivian sign-in.** As on the EVPilot line: the app sends only the session token + vehicle id through comma connect
  (`fmSetRivianSession`, not logged), kept in `/data/fm/rivian_session.json` (0600), never in Params. New here
  (`5f44a6fb8`): sunnylinkd's debug line (`ws_recv.recv`, which reaches the rlog as logMessage) leaves out such a
  message, in case one is ever sent over the Sunnylink socket. **The EVPilot line still has that gap.**
- **Harness.** AP only knew the xnor box. Added: red panda on USB in pandad (buses 4-6), side USB-C host mode, the panda's
  mirror-only mode for the red panda (safety param flag 2: only the 0x110 / 0x100 copies, angle within +-500 deg),
  detection (`RivianFlags.DUAL_INTERCEPT`, front-object traffic on bus 4 without the park-assist signature), bus-4 copies
  with the stock `ACM_Unkown1` from bus 6, MADS / selfdrived skip the mirror panda. The dual-intercept harness gets exactly
  the angle setup AP gives the xnor box (`_apply_angle_caps`). Panda and control wheelbase are 3.08 m (the old build's
  safety model used 3.45).
- **Max Torque.** Torque Limit picker (AP / EVPilot / FM Max Torque). With FM Max Torque the panda limit follows the slider
  385-580 (same formula and bits as `fm-dev-sync-a`; Frankie approved Dec 15). 385 or another option = AP's limits.
- **Also in:** sunnypilot PR #2144 (speed limit + radar input, fidx, foveated view code) and AP PR #40's Rivian Speed Limit
  Assist (its two comma 3X screen items left out). The two foveated warp files (for a `view = "foveated"` model: Large
  Kronos) are in since `bd9a4d885` (Dec 16). **LFS note:** they 404 on the git-lfs endpoint, but the tree's LFS client
  (`lfs.py`) reads sunnypilot's Hugging Face *bucket* first (`huggingface.co/buckets/sunnypilot/sunnypilot-lfs/resolve/
  sha256/<oid>`), where both exist; the comma already holds them from `1c110d9ae`. Check new LFS oids against the bucket,
  not only the batch API. Also in (`16b9f9ee4`): sunnypilot's BEAM table for on-device model compiles (`5373f27d1c`).
- **Log schema.** FM's numbers are kept (ModelDataV2SP @10-24, CarControlSP @6-7, Event @137 / @142) except two that AP
  already uses: `CarControlSP.laneGuard` is @8 here (@5 on the EVPilot line, where @5 here is AP's laneCentering) and
  `LongitudinalPlanSP.fmCameraCurve` is @10 (@9 there). New: `LaneGuardState.centeringCut @13`,
  `SpeedLimit.follow @2`, events `accTurnedOffByCar @38` / `speedLimitFollowPending @39`. `tools/fm/steer_report.py`
  on the branch reads logs from both lines.
- **First boot.** Everything FM is off. To drive as today: Lane Turn Desire on (all turn features need it; off by default
  on AP), Turn Follow = Tracker, Forget a Cancelled Turn on, Blendful Minimum Speed 0.7 mph (default is AP's 11 mph), then
  whichever other features he uses. Check the active model survived, both pandas connect and the wheel icon offers angle.
- **Checks (PC).** Full scons build incl. panda firmware (only the two stock model compiles fail: LFS pointers in the
  worktree). Broad suite: 3157 passed; every failure is AP's own on untouched `a7f1617a7` (7 `test_model_controls_speed`,
  9 `test_harness_configs`, `test_action_curvature_floor` for stock modeld, `test_manager` ScreenSaverCustomText, 2
  `test_max_box_tap`) or this PC's setup (pytest-mock, Jetlink submodule, LFS). Rivian safety tests 1214 passed.
- **Controls replay vs the EVPilot builds** (open loop, 39 segments of routes 160-173, `~/fm-scratch/apport/replay/`):
  controlsd gives the same curvature (only Lane Guard's new rule differs); car port the same angle on straights (max
  0.9 deg), slightly less in sharp turns (max 4.9 deg, 261 vs 266: the 3.08 m safety model's limits are ~11 % tighter);
  AP's default hand-back returns to angle 0.25-0.8 s later (the EVPilot option matches the logs to the frame); harness
  detected and bus-4 copies identical on every log; no crash on real data. **AP's crawl hold** (new, on by default,
  `FM_AngleCrawlHold`) froze a mid-curve request into a stop in 3 episodes (~120 deg of wheel at
  `00000160--4269f9b0d9--9 +33.8s`, where the old request unwound): suggest off for the first drive. Not covered:
  longitudinal, model-side features, highway, closed loop, the truck.
- **Lane Guard changed.** Blendful adds to `action.desiredCurvature`, not to the plan Lane Guard reads, so on the EVPilot
  line the two pushes add up. Here Lane Guard checks its line gaps on the path the centering (Blendful or AP Lane
  Centering) is steering to: same direction = the larger push, opposite = held at the margin; edge / side-sensor pushes
  in full. Simulated only.
- **Follow / stop distance settings (AP's).** openpilot's 245 lead maneuvers only run at defaults. With AP's Following
  Distance Offset at -20 % two fail (67 mph, lead brakes -5 m/s^2, model mispredicts: 0.35 m). Capped at -15 % (passes all,
  0.63 m; Frankie's call). Minimum Stop Distance 4.5 m passes. Scripts `~/fm-scratch/apport/followstop/`.
- **AP issues found, for upstream:** PR #40's resolver reads `sm.logMonoTime`, which AP's maneuver harness did not supply
  (fixed here in `maneuver.py`; AP's `test_longitudinal` / `test_following_distance` fail on `upcoming/dev`); with Unified
  Engagement Mode on and MADS off, a refused ACC press (brake held) turned MADS on (fixed here with EVPilot's handling).
- **Next:** install parked, set the settings above, first drive with crawl hold off; then a replay / drive check of Lane
  Guard with centering, Turn Plan CPU on the comma, MMMK download + load on this build, the foveated warp files.

## Dec 15 (evening): comma on `fm-sync/evp-turn-tracker` `1c110d9ae` (sunnypilot PR #2144 merged by Frankie) + MMMK: inputs verified

Drive 00000173--3ed4a19105 (18:18) ran `1c110d9ae` = `c6f282951` + PR #2144's 11 commits (full_img, foveated warps,
fidx, speed limit input), model MMMK (ActiveBundle checked). MMMK declares `speed_limit [1,162]`, no `fidx`, no
foveated view, so for it only `speed_limit_input.py` matters (normal warp; `ModelFidx`=3 unused).
Rebuilt the input frame by frame from rlogs --22/--23 through a real SubMaster + `SpeedLimitInput(162)`
(`~/fm-scratch/dec15/mmmk/replay_input.py`): limit 55 mph valid 100 % (resolver), radarTracks alive+valid 100 %,
4-19 tracks packed per frame (none empty), no frame drops, run time 35.6 ms median. Field 3 of each track (aRel) is
always 0: the Rivian radar doesn't fill `deprecated.aRel`. Rivian route branch (`7c520983a`) is off `c6f282951` and
lacks #2144 (MMMK would get zeros there).

## Dec 15 (late, 2): Navigation View picker (Map / Minimal) on `fm-sync/evp-rivian-route-tt` `1961139f8` (NOT installed)

Sunnylink Developer > Navigation View (`FM_NavView`, Map default). Minimal = 132 px column: arrow + distance to the
turn + trip minutes. Preview rendered with the real UI code at 536x240 (`~/fm-scratch/navview/render_minimal.py`,
xvfb; needs real fonts copied into an LFS-skipped worktree) -> `fmbench/previews/FM-nav-minimal-preview.png`. The
preview caught `rl.draw_triangle` missing from raylib_nb (would have crashed on device). Not seen on the comma yet.

## Dec 15 (late): Follow Rivian Navigation on the comma: `fm-sync/evp-rivian-route-tt` `bac58a7a6` (pushed, NOT installed) + app 0.4

Frankie asked to move the Rivian listener from the phone to the comma, with the phone only for setup (Sunnylink can't
take a login: its widgets are toggle / option / multiple_button / button / info, no text input).
- Comma: `fm_rivian_navd` (`sunnypilot/fm_rivian_nav/`), runs while `FM_RivianNav` is on (Sunnylink Developer, off by
  default, Rivian + comma 4 only), status in `FM_RivianNavStatus`. Session from the app via athena
  `fmSetRivianSession(userSession, vehicleId)`; athena's call log is redacted for it (athena logs every call's data,
  so setNavDestination's coordinates/route were already in swaglog, as upstream). Stored in
  `/data/fm/rivian_session.json` 0600 (Params would leak it: initData, Sunnylink `getParams`, backups).
  Also `fmClearRivianSession`, `fmRivianNavStatus`. Branch = `822a337cf` (navd vias) + this on turn-tracker `1c110d9ae`.
- Checked: 76 tests (new `fm_rivian_nav/tests`, nav, athena), ruff, Sunnylink compile + validate; the listener's socket
  code ran 40 s live against his Rivian account from the PC (connected, subscribed, "no navigation"). Not checked:
  on the comma (scons on device builds the two new params_keys entries), LTE behaviour, Mapbox proxy with vias.
- App 0.4: "Send sign-in to the comma" (then turns the phone's Follow off), comma status in the status card, "Remove
  the sign-in from the comma". 0.3.2 fixed the Android 17 crash (insets controller before setContentView).
- To use: install the branch, Sunnylink Developer: Navigation (Alpha) on + Follow Rivian Navigation on, app: Send
  sign-in to the comma.

## Dec 15 (night): comma follows Rivian's route: `fm-sync/evp-rivian-route` `7c520983a` (pushed, NOT installed) + app 0.3

**Update:** install `fm-sync/evp-rivian-route-tt` `822a337cf` = the same commit on top of turn-tracker `1c110d9ae` (what
the comma runs now; nav + athena tests 67 passed). `fm-sync/evp-rivian-route` (on `c6f282951`) is stale: don't install
it (it lacks the foveation commits). App 0.3 closed on opening on his phone (cause unknown); 0.3.1 shows any error on
screen with a Share button, masks the password again, and pings via a broadcast alarm.

Frankie: the app's Rivian destination worked on the road (the comma's nav waited for a GPS fix downtown, then routed).
He asked for the whole route to match Rivian's, and a nicer app with the keyboard not covering the login fields.
- Comma: branch `fm-sync/evp-rivian-route` off `c6f282951` (turn-tracker FM tip; origin turn-tracker has 11 newer
  non-FM foveation commits since, not included), worktree `~/fm-evp-rr`. athena `setNavDestination(lat, lon, route)`;
  navd asks Mapbox through up to 23 silent vias (`waypoints=0;N`, bearings, radiuses 30) picked mid-stretch on the next
  25 km of Rivian's route, re-asked every 10 km; plain routing off-route / without a route / if Mapbox refuses (4xx:
  not asked again for that route). Tests: nav + athena 67 passed (new `test_route_vias.py`), ruff clean. NOT verified:
  comma's Mapbox proxy (`api.commadotai.com/v1/nav`) accepting `waypoints`/`radiuses`/25 coordinates (needs the device
  token; the comma was offline). If it refuses, navd logs "navd: via route refused" and routes plainly.
  On his captured 74 km route: 20-23 vias per window, median spacing ~1 km.
- App 0.3 (`apps/fm-pilot-android`, APK in `release/` + Windows Downloads): sends Rivian's route (3.10, cut at the
  next stop) with the destination, re-sends on reroute (>150 m), falls back to destination-only on old comma builds.
  New card UI + keyboard fix. Not checked on a phone (no emulator on the PC).

## Dec 15: Rivian maps route from the Rivian cloud (test works on the Gen 1 R1S; PC only, nothing built)

Frankie wants Rivian-map navigation to reach the comma without sharing from Google Maps to the FM Pilot app.
Test script `~/fm-rivian-nav/rivian_nav_watch.py` (local, outside the repo: it holds his Rivian login) logs in
with rivian-python-client and subscribes to the `parallaxMessages` topics
`navigation.navigation_service.trip_info` + `trip_progress`. Confirmed live on his 2022 R1S:
- trip_info arrives within seconds of starting, changing, adding a stop to or ending a route (empty = not navigating).
- It carries the whole planned route: per stop (3.3.1) name, place id, coords + entrance coords, ETA; per route
  section (3.4) metres, seconds, road name, Google-encoded polyline; full-route polyline at 3.10 (962 points for 46 mi).
  3.4.10 holds index ranges into the polyline (meaning unknown). Sections are coarse (2 per leg), not maneuvers:
  turns would come from the polyline (+ OSM), as in the Turn Plan work.
- trip_progress every ~5 s: 4 = leg metres left, 5 = leg seconds left (doubles), 6 = GPS fix.
Layout credit: walthowd/rivian-gen2-key-poc, zentered-studios/rivian-mcp.
**Built (same day): FM Pilot Android app 0.2 "Follow Rivian navigation"** (`apps/fm-pilot-android`, APK
`release/FM-Pilot-0.2.apk`, also in his Windows Downloads). Sends the next named stop via athena `setNavDestination`;
comma side unchanged (needs `NavigationEnabled`). Checked: Gradle build + lint (0 errors), the app's Rivian classes on
a desktop JDK (live subscribe ~100 s through pings; decode of his capture matches the Python). NOT yet checked on the
phone: in-app login/2FA, the foreground service, doze keep-alive, boot restart. Route polyline is not sent to the
comma yet (it only takes a destination); that needs a comma-side change.

## Dec 15: Boost in Curves picker `FM_CurveBoost` (`c6f282951` on fm-sync/evp-turn-tracker, pushed, not installed)

- Why: Frankie felt OP: Boost got weak in curves. Upstream comma unchanged since Dec 5; the change came with the Dec 11
  EVPilot dev merge (`99d642a5e`): comma's #39248 boost + #39307 curve slowdown (-0.5 at 2.8 m/s^2 predicted). On his
  drives the boost is cut in curves mostly by #39248's plan-ahead gate (66-92 % of curve frames), not the 2.8 check.
- Picker (Cruise, off by default): 0 Off = openpilot; 1 Hold = no 2.8 slowdown, backstop -0.5 from 3.2; 2 Light Boost =
  Hold + half the boost (gate floor 0.5) in curves 1.0-1.5 m/s^2 predicted, fading to 0 at 2.0, >25 mph, no lead,
  no blinker, model >= -0.5. Never less boost than Off; Set Speed Assist keeps the 2.8 check; SCC vision on = no backstop.
- Limits from 1067 segs (`~/fm-scratch/dec15-curveboost/report.txt`): prediction runs 0.2-0.4 under realised; manual
  p95/p99 per-curve peak 2.64/3.24 (25-45 mph), 2.22/2.93 (45-65). No openpilot-long data above 65 mph.
- Open-loop planner replay vs Off (routes 15d, 15e, 160, accel 3 and 5): Light adds <= +0.14 m/s^2 in gentle curves
  (<= +1.1 mph per curve); Hold's largest change is dropping the 2.8 slowdown (+1.7 mph in a 16 mph, 3.18 m/s^2 turn).
  Closed-loop / bench not run. Tests: 59 pass (test_fm_curve_boost, test_fm_evp_long_modes, test_curve_speed_swap).
  `~/fm-evp-tt` tests need a libparams built with the new key (built by hand in /tmp; symlink restored to fm-evp-tp's).

## Dec 14 (evening): Turn Slow needs blinker AND route (`dc10a1de3`, pushed, not installed)

- Frankie: route-only slowing (bb4f3d01f) slowed too early. Now FM_TurnPlanSlow acts only with the blinker on and the
  route's next turn that way within 300 m; blinker + OSM alone no longer slows. Limit -1.5 kept. Replay: 28 mph left
  (blinker 56 m) 12.4 mph at the corner vs 15.6 logged; 40 mph right (blinker 96 m) hardest -2.8 vs -3.5 logged.

## Dec 14 (later): Repeat the Turn Desire "FM Pilot" option + Smooth the Turn Request (`d499f244c`, pushed)

- `FM_TurnDesireRepeat` 3 = FM Pilot: EVPilot's repeat, but none while stopped (< 0.25 m/s until > 0.6 m/s), one right
  away on moving off unless one went out < 1.5 s ago. Why: at a light EVPilot's 3 s repeats made Chronos eager / tight.
- `FM_TurnDesireSmooth` (off): 0.1 s low-pass on the model's curvature request during a blinker turn (controlsd,
  before Turn Follow / No Swing-Out), any repeat choice.
- Unit tests (new `test_fm_turn_repeat_stop.py` + desire tests) pass; controlsd compiled only (worktree unbuilt).
  Not verified: how Chronos / Kronos respond (model input; needs a drive). Both off by default.

## Dec 14 (afternoon): Turn Slow slows for the route's turn before the blinker (`bb4f3d01f`, INSTALLED Dec 14)

- Frankie (Dec 14 drives): nav turns slow down too late and turn too hard. Logs: Turn Slow waited for the blinker
  (50-100 m out) and was capped at -1.0 m/s^2; 09:29 drive seg 4 left reached the corner at 16.8 vs 13.6 mph target;
  09:19 drive seg 6 40 mph right: model braked -3.5 m/s^2 (Turn Slow off there). **The 09:29 drive ran Medium large
  Kronos, not Chronos 1.1** (the other three drives Chronos 1.1). Most other turns today he drove himself.
- `fm-sync/evp-turn-tracker` `bb4f3d01f`: with a route, FM_TurnPlanSlow slows for the route's next turn from up to
  300 m out (starts once -0.5 m/s^2 is needed, up to 45 mph) without the blinker; limit -1.5; gas cancels for that
  turn, a lane change / blinker the other way pauses route slowing. New fmTurnPlan navAngle / navSlight. 24 unit tests
  pass, ruff, Sunnylink compile OK. Offline replay (logged plan + model accel, closed-loop speed; approximate, not a
  model replay): 40 mph right: start 278 m, hardest -1.8 vs -3.5 logged; 28 mph left: 12.7 mph at the corner vs 15.6,
  hardest -1.3 vs -2.1. Unverified: a real drive; turns where the route's maneuver point is off from the corner.
- Installed over SSH Dec 14 afternoon; after reboot: bb4f3d01f, Medium large Kronos (on purpose, Frankie), Turn Plan + Slow + Desire on, Tracker (3), No Swing-Out on (it runs after any follower incl. Tracker; it cut in 09:29 drive segs 3-4). Test worktree `~/fm-evp-tt` has no submodules: tests ran with a
  libparams symlink and `~/fm-evp-tp`'s repos on PYTHONPATH.

## Dec 14 (morning): Sunnylink model list = v27 + Kronos + Hugging Face extras; comma build `31f836ecc`

- Published `driving_models_fm.json` (fm-models `107f9093a`, 112 small models): sunnypilot v27 (83), v26's extras
  (Pace experiment, Baby / Medium / Medium Kronos Milkshake / Medium large Kronos, folder "Tests") and 24 small models
  in sunnypilot's HF batch (`models/recompiled1`) that no list carries (folder "Hugging Face extras"; short names that
  clashed get the build number, e.g. `SCM871`). Big models (Impala, Springbock, Warthog...) skipped. Untested extras:
  experiments, not vetted by sunnypilot.
- The EVP line only read v27 (no Kronos) and advertised v27 to Sunnylink. `fm-sync/evp-turn-tracker` `31f836ecc` makes
  the comma read and advertise the FM list (fallback v27 only if it fails and nothing is cached). **Installed Dec 14 morning** (Chronos 1.1 kept; comma list = Sunnylink list, 112);
  not on `fm-sync/evp-rivian-sensors` or other EVP branches (carry it when rebasing). After this build, new models need
  only `refresh-models`, no build.

## Dec 14 (overnight, models session): side-view add-on = no-go; Tracker tuning sweeps found nothing to ship

**Nothing changed on the comma or in any FM branch.** Comma still runs `fm-sync/evp-turn-tracker` `b5f255fd6`.
All runs were on RunPod with the FM Bench closed loop (pod-only overlays; `~/fmbench` untouched). Plans, scripts
and tables: `~/fm-train/SIDEVIEW_PLAN.md`, `~/fm-train/tracker/` (PC only).
- **Decision set:** 281 community turns, 31 openpilot-steered dropped; 204 human turns on four trucks ("train"), 39 on
  the two held-out trucks ("sealed"). Good = within 1.5 m / 12 deg of the human path. The bench's own ceiling
  (replaying the human's steering) is 117 / 204 and 27 / 39, so the score is noisy.
- **Installed Tracker (baseline):** 50 / 204 train, 9 / 39 sealed good; 37 + 6 lost; misses 106 wide / 48 inside (train).
- **Side-view add-on (a small net that tells the Tracker where the exit lane is): NO-GO.** Step 0: knowing the true
  landing point lifts 50 -> 73 (and needs it within ~3 deg / 2 m). Step 2 (Gemini session, DINOv2 ViT-L upper bound on
  965 comma5k segments + community turns): the wide camera adds nothing over Chronos's own features (4.90 deg both
  ways leave-one-truck-out; sealed trucks got worse). Comma timing (offroad, standalone compile path): Chronos alone
  45.5 ms median; + a small wide-only net 51.2 ms; + fastvit 74.4 ms. Not pursued.
- **Tracker diagnosis:** the Tracker follows Chronos's plan at ~0.9x in every group; angle limits are the main cause
  in only 4 of 125 analysed misses (the vehicle-model limit binds often but costs < 1 deg). Most misses are the plan
  itself turning at a different moment than the human: late when slowing into the turn (wide), early when
  pulling away (inside).
- **Sweeps (bench-only tunable copy of fm_follow_plan.py, identical to installed when untuned):**
  - r1 band level by speed: best 65 / 204 train (+21 / -6) but 4-6 / 39 sealed (base 9), inside cuts on the sealed
    trucks doubled (11 -> 21). Every "follow more of the plan above 9 mph" variant did this. Rejected.
  - r2 (partial, 148 turns) read-ahead 0.3-0.6 s, averaging 3-10 frames, band width: all within noise.
  - r3 read the plan by distance instead of by time (to fix the timing): 48 / 204, 9 / 39. No gain.
- **Conclusion:** the Tracker's band, read-ahead and averaging are not where the remaining turn error is; don't re-run
  these sweeps. What is left is when Chronos starts the turn, which a follower can't fix without knowing the exit.
  Caveats: the bench replays the human's speed, and Frankie's own truck is not in this set.
- **Next candidates (none started):** score his own Tracker-on drives since Dec 12 with `turns.py`; the Turn Plan
  shadow logs (does nav / map give turn-start timing?); the full-frame model (`~/fm-train/PLAN.md`).

## Dec 13 (evening, models session): full-frame model trial started; 36 turn-study "human" turns were openpilot-steered

Frankie wants to train FM's own **full-frame driving model** (wider view than the stock 512x256 crop). Notes, scripts
and findings: `~/fm-scratch/dec13-models/NOTES.md` (PC only). Training work lives in `~/fm-train/` (PC only; community
data is fine to process in the cloud, just never publish raw videos on a public GitHub).
- Why full-frame: Chronos sees +-29 deg of the wide camera (comma 4 sensor ~+-55). On 238 community turns the exit lane
  sits ~52 deg off-axis at turn-in and enters the model's view only after ~46 deg of rotation; at the same turn stage
  Chronos's plan expects 0.88-0.94x the human's rotation while the exit is hidden vs 1.02-1.07x once visible.
- Nobody has publicly released a full-frame openpilot model. sunnypilot's `full-frame-modeld` branch (PR #2144; tip
  `fc86a6c8c` Dec 13) is car-side plumbing only: 512x352 foveated canvas, `fidx` input, speed limit + 32 radar tracks
  input. Recipe: comma's openpilot.distill (MIT) + cristianku's fork (export) + sahilapage's fork (DAgger/eval).
- **Step 1 done (Dec 13):** comma's localizer ran on 1,029 comma 4 community segments with HD video: 877 ok (130
  failures are parked segments). Per-frame human mask from `carControl.latActive`. Lists in `~/fm-train/data/splits.json`:
  777 teacher segments, 510 path segments (~8 h human-steered), two held-out test trucks (one R1S, one R1T).
  Frankie's own drives are NOT used for training.
- **Finding for every turn session:** Gemini's "manual" labels and the turn study's "manual" filter missed sunnypilot's
  steering-only mode (MADS). **36 of the 302 turn-study turns had openpilot steering on** (28 for >25 % of the window;
  mostly two of the trucks). List: `~/fm-train/step1/turns_with_op_steering.json`. Bench "human" results that
  include these turns are slightly contaminated; exclude them in new runs. One community truck is only ~10 % human-steered.

## Dec 12 (21:40, turns fork): comma now runs `fm-sync/evp-turn-tracker` `b5f255fd6` (Tracker + Forget a Cancelled Turn)

**Installed on the comma (Dec 12 21:40 CST): `fm-sync/evp-turn-tracker` `b5f255fd6`** = evp-turn-plan c707ad2b + two
new FM features, both off by default, both turned ON on his truck. Chronos 1.1 confirmed active after the reboot.
- **Turn Follow = Tracker** (`FM_TurnFollowPlan` 3, `649e9513e`, fm_follow_plan.py): during the turn desire the request
  is held within -10 % / +0 % of the plan's curvature 0.5 s ahead, averaged over 6 model frames. Keeps the queued-car
  gate, the near-stop scale-out and the 0.5 s fade.
- **Forget a Cancelled Turn** (`FM_TurnDesireClear`, `b5f255fd6`, desire_helper.py + modeld_v2/fm_turn_clear.py): when
  the turn request ends before the turn started (blinker cancelled / timed out / back above 20 mph; started = heading
  30 deg or wheel 150 deg, or wheel 30 deg into the turn), modeld zeroes turnLeft / turnRight in Chronos's desire
  history (state_desire_q). Fixes the Dec 12 00000163 --10 +38.6 s incident (cancelled blinker, Chronos kept turning
  for 4 s): replay with the clear, turnLeft 1.00 -> 0.001 within 0.4 s. On 280 community turns it changed no outcome.
- **Settings set over SSH:** Repeat = Off; Turn Plan = On (shadow logging only); Turn Plan Desire / Slow = Off; the
  rest unchanged (No Swing-Out, Queue Guard, Lane Guard, Blendful on). He keeps sending nav routes, so the shadow logs
  record what nav would do.
- **Bench evidence (FM Bench closed loop, real build code, Chronos 1.1, installed limits, 273 community turns):**
  turns staying within 1.5 m / 12 deg of the human path: Tracker build 66 vs today's stack 25 (FM follower) / 31
  (EVPilot follower, Dec 11); inside cuts unchanged (64 vs 63); fewer lost (48 vs 53). From-stop turns 23 vs 7 close.
  His own 13 Dec 12 turns: median max wide 0.7 vs 1.1 m, heading error 5 vs 15 deg, 1 regression (00000163 --10
  ~38 s left). Nav desire emulation: neutral. Details:
  `~/fm-scratch/dec11-turnfork/CLOSED_LOOP.md` and FM Bench jobs 33-37.
- **Open:**
  - from-stop turns can still over-rotate (Tracker doesn't fix that fully; a pull-away ease-in only traded tight for
    wide);
  - the real-code Tracker scores below the bench prototype (66 vs 81); look at desire / lag profile differences;
  - EVPilot's software angle limits block human-like turns in ~40 % of community turns (panda-only preset: human floor
    247 vs 166). They're fork limits, so changing them is possible, but discuss first.

## Dec 12 (14:00): FM Bench, the shared replay bench (`~/fmbench`, local git only)
Every session now submits replays to one bench instead of running its own workers: open-loop replay (all E2 desire
variants, lat smoothing on/off, full per-frame record) and closed-loop turn simulation.
- Plant presets: as_installed (EVPilot's car-side limits asserted against the real code, lat smoothing, measured
  servo), panda_only, physics_only, legacy.
- Controllers: human, action, clean, current, tracker variants.
- Infrastructure: SQLite job queue, GPU/RAM-aware scheduler (2 GPU workers), watchdog, result cache stamped with
  config + code + input files, status page on localhost:8790.

Usage: `~/fmbench/README.md`; CLI `~/fmbench/bin/fmbench submit|status|wait|report|results|log`.
- Acceptance 1-7 passed on NVIDIA driver 621.47 (log `~/fmbench/var/log/acceptance.log`). The old closed-loop
  outputs (cl/c11) and the E2 baseline reproduce bit-identically.
- "As driven" (added 14:30): the closed loop runs the logged build's real DesireHelper + controlsd lateral chain
  with Frankie's settings (`~/fmbench/profiles/asdriven-2026-12-11.json`, from 00000160--9), one feature off at a time
  for ablation. Checked bit-identical to the tuner's turn_chain.replay on 00000160 --3/--8.
- His Dec 11 settings differ from the old bench's "current" controller: Turn Follow = EVPilot (2), Repeat = EVPilot
  (2), No Swing-Out on, off-tracking 0.75, Lane Guard on, Live Delay off.
- First as_driven turn (f31268b4…2_18.3, as_installed): action 7.4 m wide, as driven 3.1 m, EVPilot follower off
  5.4 m.
- Not modeled yet: Blendful, Lane Guard; closed loop on Frankie's own drives.
- Finding: under as_installed even the human's own path goes wide on tight turns (7-15 m on 3 of the few turns
  tried). clip_curvature's 3.0 m/s^2 cap plus EVPilot's EPAS envelope bind; physics_only human floor is 0.4-0.5 m.
- New FM features: add a line to `~/fmbench/FEATURES.md` (CLAUDE.md rule). `fmbench features <ref>` lists unknown
  `FM_*` params; fm-sync/evp-turn-plan's 3 `FM_TurnPlan*` params aren't covered yet.
- The bench manages resources, not permission: ask Frankie before full-set runs.

## Dec 12 (02:15): E2 done: the Turn Tracker cuts turn error to about a third (open loop); MLP not needed yet

E2 (Frankie's go-ahead, 3 workers, then GPU at his request): Chronos 1.1 + Smoked Cheddar on the 280 community turns,
1404/1410 runs (2 turns have no video). Full plan, lanes and desire are saved per frame:
`~/rivian-community-logs/turn_study/e2/` (FORMAT.md, results.md). Summary in SOLUTIONS.md 6c.
- **Chronos, error vs the human (RMS / human peak):**
  - action (today) 0.17, mid-turn 0.72x, timing spread 0.75 s
  - FM Follow the Plan as built 0.12 (0.79x); EVPilot's follower as built 0.14 (0.86x)
  - **Tracker (plan 0.6 s ahead, 0.3 s average, request held within +/-10 %) 0.06, 0.98x, lag 0.00 s**
  - MLP (leave-one-truck-out) 0.05: too small a gain to ship; the rule wins
- **Smoked:** the action is softer (0.64x), but the same Tracker read-ahead wins (0.06); only the band differs (+/-5 %).
  The plan is a target that works for any model, so the per-model table needs a band setting, not a new design.
- **Expired desire (n = 69):** the plan doesn't fade (1.07x); only the action does (0.61x). Tracker alone: 0.97x with 3
  overshoots; adding a re-pulse (repeat-sp): 0.99x with 12. With the Tracker, Repeat the Turn Desire should be off
  (or EVPilot's before-the-turn rule).
- action_t 0.6 s is not a lever.
- Still open: exit ~0.15 s early, peak ~1.06x; closed loop unverified.
- **After the bench review (REVIEW_BENCH.md):**
  - Re-baselined for modeld's missing lat smoothing (+ action_t), from existing files: the plan barely moves
    (0.1 %). Action 0.75x / 0.160; Tracker unchanged at 1.00x / 0.062. The conclusions hold.
  - The fork's closed loop (Tracker 89/273 turns near the human path vs 35 for the Dec 11 settings) found an early
    inside cut (~1 s after turn-in). Fix that on the closed-loop bench before E4.
  - The EPAS angle envelope (EVPilot's unverified values) is tighter than the humans' own path in 186/280 turns, so
    part of "wide" may be the envelope. That's a steering-limit question for Frankie.
- **Next (each needs Frankie's OK):** E4, a tuner chain regression on his Chronos turns vs what the comma runs (now
  `fm-sync/evp-sensor-ui` `70778be0`); then E5, build the Tracker as a third Turn Follow option (off by default).
  FM Turn Plan (`fm-sync/evp-turn-plan`) decides when the desire is sent; the Tracker shapes the curvature, so they
  complement each other.
- GPU replay pipeline: `~/fm-scratch/dec11-turnsol/e2_gpu_replay.py` (NVDEC decode bit-identical to the CPU, models on
  CUDA, claim-based workers; 5 GPU + 2 CPU workers ~26 runs/min vs ~18 CPU+GPU before), watchdog
  `e2_gpu_watchdog.sh`, live status page `e2_status.py` (localhost:8765).

## Dec 12 (04:45, turns fork): closed-loop turn bench; the Tracker fixes the wide bias but cuts inside more often

From the forked turns session. The new closed-loop bench drives the 273 community turns with Chronos 1.1 seeing its
own path: nearest-pose re-projection of the recorded frames, plant = clip_curvature + 250 deg/s + 0.25 s delay.
Details, validation and caveats: `~/fm-scratch/dec11-turnfork/CLOSED_LOOP.md`. Code: `cl_core.py`, `cl_bench.py`,
`gpu_state.py` (GPU-resident model state: 20.7 -> 5.5 ms per step, bit-identical; reuse it for any GPU replay).

| stays within 1.5 m / 12 deg of the human path through the turn | turns (of 273) |
|---|---|
| human (bench floor) | 224 |
| Chronos alone | 17 |
| Dec 11 settings (FM Follow the Plan + sunnypilot Repeat) | 35 |
| Tracker (plan@0.6 avg6 +/-10 %) | 89 |

- Chronos alone and the Dec 11 settings run wide / under-turn in closed loop too: max 3.7 m and 2.2 m wide (median).
  The Tracker: 0.8 m.
- The Tracker's exits are balanced: 96 wide/under vs 88 inside/over. It cuts inside about twice as often as the
  Dec 11 settings (45 vs 28 exits), early (~1 s after turn-in). On the truck that is a left toward oncoming traffic /
  a right toward the curb.
- Next before he drives a Tracker: bench variants (read-ahead 0.4/0.5 s, no lift above 1.0x the plan, turn-state
  gating) and Smoked. No lane check yet ("inside of the human" is not "out of lane").

## Dec 12 (01:30, turns fork): an expired turn desire causes soft turns on Chronos; Smoked Cheddar responds differently

From the forked turns session (the Turn Tracker session continues separately). Data: E2 open-loop replay of 275
community turns, Chronos 1.1 + Smoked Cheddar, with two desire variants. Details:
`~/fm-scratch/dec11-turnfork/E2_VARIANTS.md` (scripts in the same folder); E2 files in `turn_study/e2/` (FORMAT.md).
- **Causal:** in turns where the desire was older than 6.6 s at the sharpest point (72 of 275), re-sending it took
  Chronos's mid-turn curvature from 0.62x to 0.81x (sunnypilot Repeat) / 0.86x (fresh pulse 3 s before turn-in) of the
  human. The heading shortfall dropped from -24 deg to -4 / -1 deg. Turns with a fresh desire didn't change.
- **Repeat = sunnypilot already does this on Chronos.** On fm-evp-sync / evp-sensor-ui, modeld sets the period from the
  model's desire queue (132 - 2 = 130 frames, ~6.5 s), not 4.9 s. Costs (open loop, unverified on the truck):
  - overshoot (> 10 deg past the human) rose from 4 to 19 of 72 turns;
  - a re-pulse while stopped at the light makes Chronos request much more curvature before the turn
    (median +0.043 1/m).
- **Smoked Cheddar:** softer baseline (0.65x, heading -29 deg) whatever the desire age. Re-sending does ~nothing. Same
  132-frame queue, different response, so turn fixes need per-model numbers
  (`~/fm-scratch/dec11-turnfork/DESIGN.md`: read structure from the model file, measure each model on the community
  turns, one control law using the measured profile).
- **Remaining gap with a fresh desire:** Chronos ~0.82x, Smoked ~0.67x; both compress harder turns while their plans
  stay ~1.0x. Next target. action_t 0.6 s is not a lever (+0.03).
- GPU replay: onnxruntime-gpu env `~/venvs/replay-gpu` (CUDA via WSL driver; matches CPU, corr >= 0.99997). The Turn
  Tracker session built the NVDEC + CUDA E2 path (`~/fm-scratch/dec11-turnsol/e2_gpu_replay.py`).

## Dec 12 (overnight): FM Turn Plan built on `fm-sync/evp-turn-plan` (pushed, NOT installed; all off by default)

**Installed on the comma (athena getVersion, Dec 12 01:00): `fm-sync/evp-sensor-ui` `70778be0`**, not fm-evp-sync.
**FM Pilot Android app** (`apps/fm-pilot-android/`, APK `FM-Pilot-0.1.apk` in Windows Downloads): Google Maps Share ->
comma nav destination via athena `setNavDestination` (queued 15 min if offline). Needs Navigation (Alpha) on (it is,
Dec 12). Send path verified end-to-end Dec 12 01:15: the app's exact RPC set NavDestination on the comma (read back over
SSH), then clearNavDestination removed it. Untested: a real Maps share, a route on the road, the offline queue.

Branch rebased onto `fm-sync/evp-sensor-ui` `70778be0` (what the comma runs as of Dec 12, 01:00), worktree `~/fm-evp-tp`. Frankie asked (Dec 11 night) for
blinker + navigation + OSM -> a proper turn desire, plus slowing for the turn, all decided by Claude, then an
independent review. Head: see `git log origin/fm-sync/evp-turn-plan`. Details, numbers and limits: `FM_EVP_DEV.md` on the branch (top section).
- **Toggles (Sunnylink > Steering > Turn Plan):** `FM_TurnPlan` (runs `fm_turnd`, logs `fmTurnPlan`, shadow only),
  `FM_TurnPlanDesire` (above the turn-desire speed a planned turn = turn desire from ~5.5 s out, no lane change; map
  alone <= 35 mph, route <= 45 mph; nudge = lane change), `FM_TurnPlanSlow` (cap to 12.5/13.7 mph at the turn, <= -1 m/s^2).
- **Map:** mapd's offline OSM tiles already on the comma (`OsmLocal=1`, IL downloaded) read with mapd's schema; no
  file to copy. **Nav:** comma navd is on the branch but `NavigationEnabled=0` on his comma, so it's OSM-only for now.
- **Logs:** `fmTurnPlan` = Event **@137** (CustomReserved11). @138 is map-lanes' `fmMap`, @143 the FM line's `fmPlan`;
  the parked Nov `fm-dev-nav*` used @137 for fmJetlinkStatus (its old logs would misread). The FM line's schema should
  give @137 the same struct before it reads these logs.
- **Offline (his 537 blinker events, mapd tiles):** >= 20 mph turn desire on 75 % of turns (median 4.5 s ahead), 0/40
  lane changes; 0/40 lane changes blocked. Slowdown peaks at the -1.0 cap with late blinkers. Daemon on the PC: map in
  1-2 s, ~110 MB RSS. 589 controls tests pass; Sunnylink compile/validate pass; ruff clean (upstream tools/scripts
  aside); scons OK except model pkls (LFS skipped in this worktree).
- **Review (independent agent):** 2 blockers (fm_turnd missing from selfdrived's ignored processes; Event slot clash)
  and 8 should-fixes (lane change abort/flicker, block speed limit, latch outliving the junction, slowdown ignoring lane
  changes and stepping, map build cost, failed-area retry): all fixed + tested in `36ccc525`.
- **Before he drives it:** install, turn on only `FM_TurnPlan` first (shadow) for a few drives; check `fm_turnd` CPU
  (`top` on the comma), that `fmTurnPlan.mapValid` is true, and compare `desireShadow` / `slowCapShadow` to the turns.
  Unverified: on-device CPU/memory/map load, closed-loop driving, nav.
- Scratch: offline sim `~/fm-scratch/turnplan/` (sim.py, slow_sim.py, e2e.py), mapd tiles `~/fm-scratch/mapd-tiles`,
  mapd source `~/fm-scratch/mapd-src`, Valhalla study `~/fm-valhalla/`.

## Dec 12: CAN decode sweep over all 1040 local segments (13 new decodes, 12 partial)

- **Method (`~/fm-scratch/dec11-decode/`, PC only):** `extract.py` caches every ID not already decoded (any bus) at 10 Hz
  plus 157 references (Rivian DBC signals from buses 0/1, carState, comma IMU/GPS/camera exposure, panda voltage) per
  segment; `pack.py` packs them; `search.py` tries every bit field (Intel/Motorola, 1-16 bits, signed/unsigned) vs every
  reference on 12-14 V rows only (parked-asleep vs driving made everything correlate otherwise); `verify.py` checks a
  field on the full data; `mono.py` looks for odometer/clock counters; `daynight.py` lists light-level transitions.
- **Decoded (bit numbers DBC-style):** bus 0 `0x220` Motorola u12@23 = friction brake torque (= `ESP_BrkTrq`, r 1.000);
  bus 5 `0x245` door states 2 bits each (16 rear passenger, 18 rear driver, 20 front passenger, 22 driver; 1 open,
  2 closed); bus 5 `0x246` bit 12 brake lights, bits 16-17 / 28-29 left / right turn lamps; bus 5 `0x247` Motorola
  s10@15 x 0.1 + 10 C = outside temperature (r 0.9996); buses 4/5 `0x340` Motorola s11@21 = yaw rate (~0.00082 rad/s per
  step, positive right); buses 4/5 `0x341` Motorola s12@20 = longitudinal accel incl. grade, s12@36 = lateral accel
  (~0.004 m/s2 per step); bus 1 `0x4e0` Motorola u10@49 x 0.0625 m/s = speed; bus 0 `0x554` Motorola u24@47 = distance
  in m (r 1.000 vs odometer while driving); bus 0 `0x3f0` bit 18 / `0x555` bit 5 = passenger airbag / belt lamp copies;
  bus 0 `0x600` bits 12-16 = driver present / door open.
- **Partial:** bus 5 `0x345`/`0x34c` bytes 0-3 = Rivian's GPS latitude, `0x344`/`0x34b` = longitude (20 / 75 m p90 vs
  the comma GPS; scale not pinned, logs span too small an area); bus 1 `0x201` bit 3 on after dusk and in the dark garage
  (headlights?), `0x214` bits 7-8 (2 at night); bus 4 `0x2d0` Motorola 2 bits @56 = camera light level (1 day, 2 dusk,
  3 night); bus 1 `0x217` bit 43 = stopped; `0x5f0` (buses 0/2) and `0x5c2`/`0x5c3` = clocks; bus 1 `0x1a1`/`0x203`
  follow ADAS fault (19 samples). No match for the rest (106 bus/ID pairs). Video was not needed for these (DBC
  signals and comma sensors are the references); headlight bits still need a manual on/off test in the truck.
- The Claude Doc's "Every ID at a glance" tab carries the full list.

## Dec 11 (late night): Rivian speed-limit display = `0x370` byte 3; camera-read, changes at the sign

- **Decode:** `0x370` `ACM_tsrCmd` on bus 1 (HS), byte 3 `ACM_tsrSpdDisClsMain` = the limit the truck shows, in the
  dash's units (mph here); 0 = none shown. Bytes 4-7 (`...CluCon1/2/M`, add-info, overlap, status) stayed 0. Already
  in opendbc's `rivian_primary_actuator.dbc`; EVPilot reads it since Dec 10 (`evp/dev` `5df23c083`, holds the last
  limit across the 0s, 253 = unlimited, clears in park), so `fm-evp-sync` carries it. AdventurePilot `dev-a` doesn't.
- **Behaviour (route `0000015a`, Dec 10):** values 20/25/35/40; drops to 0 for 4-6 s mid-road (`--8 +494.8s`,
  `--6 +365s`); 0 for all of route `00000136`.
- **Camera, timing (video vs CAN, `fcamera` frames, sheets in `~/fm-scratch/tsr/` on the PC):** every change lines up
  with a physical sign, incl. a school-zone "20 when children present" (`--4` frame 95; shown regardless of time,
  unknown whether school hours). In 4 of 5 checked it changed as the sign left the frame (sign readable 2-3 s
  earlier): `--9` f849 40, `--11` f583 25, `--6` f1082 40, `--4` f511 35. The school 20 changed with the sign ~50 m
  ahead.
- **No early copy on our buses:** all logged CAN (buses 0-2, 4-6) scanned over 9 changes for (a) a byte holding the
  new limit (mph, km/h, /5, x2, nibbles) >= 0.3 s before 0x370 and steady until it, (b) a rarely changing byte that
  flips 0.2-4 s before each change. Nothing beyond chance (best 3/9 vs ~1.4 expected). The read-ahead, if any, stays
  inside the camera/ACM or on a network we don't log. Scripts: `~/fm-scratch/tsr/{match2,trig}.py`.
- **All local routes (1040 segments, 107 routes; `~/fm-scratch/tsr/fullscan.py`, `agg.py`, `sign2e.py`):** values 20,
  25, 30, 35, 40, 45, 55 (and 255 twice); bytes 4-7 = 0 except `00000004` 167 frames. 29 routes never showed a limit.
  537 changes to a limit, 332 to a new value. Blanks (0) mid-road: n 294, median 8.6 s, p90 25.4 s; the dash goes
  blank too (Frankie), so 0 is real, not a CAN gap.
- **Camera sign reports = bus 4 `0x2e2` (64 B, 3 slots x 21 B; empty slot `00 0a 01 40 00 0f ff ...`), count in `0x2e0`
  byte 0.** A slot fills for one frame **0.39-0.50 s (median 0.45 s) before** 0x370 changes (367 of 403 changes with a
  report before them): a "sign passed" report, not an early read. Slot byte 0 = sign type (0x08 for speed-limit signs,
  333 of 367; others 0x04/0x18/0x6c...), bytes 2-4 vary (likely position), **sign class = byte 5 low nibble + byte 6
  high nibble: 20->0x01, 30->0x02, 40->0x03, 25->0x66, 35->0x67, 45->0x68, 55->0x69** (from 4 samples each, all agree).
  Reports also come for signs that don't change 0x370 (e.g. 2 slots at `0000015a--11 +47.8s`).
- **Early-copy search on all 252 eligible new-value changes: nothing.** Best "holds the new value" hit was the blind-spot
  message `0x350`/`0x1350` byte 2 (45/252, can't know limits: chance); `0x2e0`/`0x2e2` were the only real trigger hit
  (z 11-12), and they lead by only ~0.45 s.
- **OSM vs 0x370 at each new value (330):** OSM had no limit for 269 (82 %). Of the 61 with one: 46 OSM already showed the
  new limit (OSM led), 6 had it as "ahead", 9 disagreed (e.g. car 30 vs OSM 45 x5, car 20 school zone vs OSM 35).
- **Context:** AdventurePilot issue #23 (Speed Limit Assist on Rivian, OSM only, no 0x370). 0x370 = a second,
  non-OSM source that reacts at the sign; OSM gives the lead. Discussed only; nothing posted, nothing built.

## Dec 11 (late night): consistent-turns proposal (Turn Tracker); nothing built, awaiting Frankie's OK

Proposal: `~/rivian-community-logs/turn_study/SOLUTIONS.md` (on the PC, outside the repo). New numbers come from the
existing community replay files; no new replay was run.
- **Chronos's plan is consistent where its action isn't** (280 community turns, open loop):
  - Mid-turn size: plan / human 1.01 (p25-p75 0.93-1.09) vs action / human 0.72 (0.59-0.88).
  - Timing: the plan at 1 s leads the human by 0.70 s (0.60-0.80); the action leads by 0.30 s (0.05-0.75).
  - So both turn followers read the plan at the wrong time. FM's 1 s read is ~0.4 s early, so its ceiling can pull the
    exit in early. EVPilot's 0.3 s read is ~0.3 s late. The expected best read is ~0.6 s ahead (extrapolated, unverified).
- **Frankie:** "desire drops mid-turn" was a general way of saying turns are bad. The focus is overall turn quality
  (the plan vs action gap). Chase the drop-outs below only if they show up in his turns (E4).
- **Turn features drop out during the exit** (code paths, secondary):
  - The Rivian blinker cancels itself mid-unwind in 141 of 282 human turns, at a median 50 % of peak wheel. All turn
    features key off laneTurnDirection and fade within 0.5 s.
  - FM Follow the Plan fades from 15 to 20 mph and EVPilot's follower from 12 to 18 mph, while humans are at 14-16 mph
    by heading 80 deg.
  - EVPilot's follower latches "exit" on the first 20 % dip of the action.
  - sunnypilot Repeat re-pulses every ~6.5 s on Chronos (130 frames from the desire queue; Dec 12 fork note) even mid-turn (EVPilot calls a post-turn pulse a phantom turn). This is
    input for the session that owns Repeat.
  - Blind spot mid-turn: 0 of 282 community turns.
- **Proposed:**
  - **Turn Tracker** (third Turn Follow option, off by default; replaces both followers and covers No Swing-Out): a turn
    state that survives blinker cancel, speed fades and action dips; a multi-frame fused plan read ~0.6 s ahead; the
    request held within +/-10 % of the plan; FM's queued-car gate kept.
  - **Optional MLP:** a learned plan-to-steering map, trained leave-one-truck-out on the community turns, shipped only if
    it beats the rule.
  - **Later:** turn-shape fit; a probe of a longer action_t in turns.
- **Later phase (Frankie asked):** make it adapt to whichever model drives. Groundwork is a per-model settings table;
  then bench calibration on the community turns; then on-truck learning from where the truck went vs the model's
  earlier plan (SOLUTIONS.md 5b).
- **E1 done** (existing rows, open loop, SOLUTIONS.md 6b): a Tracker proxy (action held within +/-10 % of the
  averaged plan, read ~0.6 s ahead) halves the error vs today's action (0.17 to 0.08 of human peak).
  - Mid-turn: 0.95 [0.87-1.03] vs 0.72 [0.60-0.88]. Timing spread: 0.25 s vs 0.75 s.
  - FM Follow the Plan as built (emulated): 0.80 mid-turn.
  - Every plan variant still unwinds ~0.3 s early (partly open-loop).
  - Pursuit needs E2's full plan.
  - E2 is not approved yet.
- **Plan E1-E5** (each step needs his OK): E1 score the rules on existing files; E2 Chronos 1.1 replay of the 280
  turns saving the full plan (~1-1.5 h); E3 MLP vs rules; E4 tuner chain regression on his Dec 8-11 turns vs
  `3232264f`; E5 build `fm-sync/evp-turn-tracker`.

## Dec 15 (late): Large Kronos (LK, HF -937) = MMMK on a foveated, taller camera view (files only)

Built on MMMK (ref 8d93b52; Actions run 49709931306, sha be51b03a). **Camera input changed:** `new_img` / `state_img_q`
are 6x176x256 (a 512x352 YUV canvas instead of 512x256), and the model's metadata says `view = "foveated"`. That is the
radial warp from sunnypilot PR #2144 (`foveation.py`, commit "512x352 canvas"): full resolution in the middle, squeezed
toward the edges, covering about 93 % of the road camera (29 deg side, 16 up, 16 down) and 85 % of the wide (54 / 36 /
34). Vision was fine-tuned for it (~3 % overall, the stage 2-3 downsample convs 26-36 %), so LK's vision is no longer
pure frozen CHD. Policy, adapters, light module and the speed_limit + radar input are identical to MMMK. **Needs PR
#2144, which the installed `fm-sync/evp-turn-tracker` `1c110d9ae` already has** (its foveation.py, frame_fusion.py and
foveated-warp pkls are identical to the PR head `64ad29ff7`; frame_fusion picks the foveated warp when the model says
`view = "foveated"`), so LK should run on the comma as installed. Branches without the PR would feed a 128-row warp. Not added
to the tuner (model_replay can't build the foveated warp yet). Relevant to the full-frame project (`~/fm-train`):
this is sunnypilot's own wider-view approach. Impala Model v1.1 (-936) is a big model: skipped.

## Dec 15: Chronos/Kronos weight dissection (files only)

Script + full output: `~/fm-scratch/kronos-tools/dissect.py`, `dissection.txt` (ONNX in `~/fm-scratch/dec11/kronos/onnx`).
- Size: all ~22.9 M params (vision 7.0 M, off-policy 7.4 M, point policy 3.6 M, residual hydra 3.2 M). Each Kronos adapter
  is ~66 k (0.3 %); the removed curve-slowdown head was 391 k, more than all four adapters together.
- Chronos 1.0 -> 1.1 accel: residual long head's final layer changed 57 %, its MLP ~8 %, light encoder 2nd layer 15 %,
  plus new `long_extra` = 1.5*tanh(w.x) added to accel (can move it up to +-1.5 m/s^2) reading scene + previous action +
  **light encoding**. So 1.1's accel change is light-aware: fits its earlier red-light stops.
- Adapters: independent random inits (curve_lat vs lowspeed_lat cos 0.03). Gates biased shut: need +5.5 to +6 from the
  hidden layer before opening at all; curve_lat has the strongest output (|w| 0.85), lowspeed_lat the weakest (0.14).
  Effective rank 40-57 of 64 (capacity used). They read the 512-d scene summary (98-100 % of first-layer weight);
  action_t ~1 %.
- pace_long lineage (cosine): PE -> BK 0.18 (mostly retrained), BK -> MK 0.42, MK -> MKM 0.61, MKM = MLK (1.00), MMMK
  0.03-0.05 = re-initialised. MMMK's pace input (586) = scene + prev action + light encoding (new) + action_t + 5 plan
  speeds (plan v_x at ~0.16/0.6/1.4/2.5/3.9 s, /10) + limit, valid + radar masked max (32) + mean (32) + count. Weight
  share: radar 15 %, plan speeds 1.5 %, limit 0.2 % (input scales differ: share != importance).
- Wide light branch (MLK) was initialised as a copy of the narrow one (cos 0.99 early layers, 0.89 last) and fine-tuned;
  the light head puts 80 % of its input weight on narrow, 20 % on wide. Narrow light drift vs 1.1: MKM 10 %, MLK 15 %,
  MMMK 16 %.

## Dec 15: MMMK's speed_limit input decoded from sunnypilot PR #2144 (CORRECTS Dec 14)

discountchubbs: none of the Kronos builds are full checkpoints, and MMMK needs sunnypilot PR #2144 (`full-frame-modeld`,
open, not merged; also carries full_img / foveated warps / `fidx` for full-frame models). Its
`modeld_v2/speed_limit_input.py`: the 162 values = [speed limit / 30, limit valid] + up to 32 **radar tracks** (not a road
track): `radarTracks` dRel/100, yRel/10, vRel/30, aRel, valid flag; kept if 0 < d < 150 m and |y| < 15 m, nearest first.
Limit = `longitudinalPlanSP.speedLimit.resolver`. Our branches (incl. installed bb4f3d01f) don't have the PR, so MMMK would
get all zeros. Both sources exist on the truck: `00000166 --6` has radarTracks with up to 27 points (radarUnavailable
False) and the resolver valid all segment (20/35 mph). Port = speed_limit_input.py + modeld subscribing
longitudinalPlanSP and radarTracks; the full-frame parts aren't needed for MMMK. Not ported (needs Frankie's go-ahead).

## Dec 14: medium medium medium kronos (MMMK, HF -935): NEW speed_limit input (files only, not replayed)

Built on MLK (ref 96664db; Actions run 49367887261, sha 76d48870; tuner `--model mmmk-onnx`, which now zero-fills
inputs the replay doesn't build). **New model input `speed_limit` [1,162]:** [0] speed limit (scaled, x30), [1] valid
flag (>0.5), then 32 rows x 5 features of a road "track" ahead (feature 4 = row valid mask; features 0-3 not decoded).
It feeds only `pace_long`, through a new `road_encoder` (5->32->32 per row, masked mean + max pooled; pace_long input
514 -> 586). pace_long retrained (output bias 0.054 -> 0.006); both light branches fine-tuned again (wide branch most).
Steering add-ons, stop_long, policy, vision identical to MLK. **Runs on our branch unmodified:** modeld_v2 (sunnypilot's
and ours, bb4f3d01f modeld.py:506) already sends `speed_limit = zeros(1)`, which broadcasts to all zeros = "no limit, no
track" (valid flags 0). So it would drive blind to limits until someone fills the 162 values (sunnypilot hasn't either).
Possible FM tie-in: our route / map data (Turn Slow, Valhalla) could fill it, once features 0-3 are known.

## Dec 13: Medium large Kronos (MLK, HF -934): from the files only, not replayed

Built on Milkshake (ref 92b3be8, parent = MKM's commit; Actions run 49151924748, sha 9b8188c8, tuner `--model mlk-onnx`).
New: a second traffic-light branch `light.wide_f` (5 conv layers, same shape as `light.f`) that reads the **wide**
camera frame the model already gets (`new_img[1]`, top 112 of 128 rows), next to the narrow zoomed light crop;
the light output layer takes both (input 194 -> 386). The narrow light branch and light heads were fine-tuned again
(corr 0.97-1.0). Inputs and outputs unchanged; pace_long, stop_long, steering adapters, policy and vision identical to
MKM. Steering should match MKM / Chronos 1.1. Hypothesis (unverified): the wide view keeps the light in sight close to
the stop line, where it can leave the narrow crop: relevant to Chronos 1.1's early red-light stops, needs a replay.

## Dec 12: Medium Kronos Milkshake (MKM, HF -933): from the files only, not replayed

Built on Medium Kronos (sunnypilot ref 65d836c, parent = MK's commit; ONNX = Actions artifact of run 49006152687, sha
7fe5a510, tuner `--model mkm-onnx`). Vs MK: the traffic-light module (`light.f/o/d/tb`, light_img path) fine-tuned
(weights corr 0.97-1.0, 1-19 % change, largest in its last conv layer) and `pace_long` retrained (corr 0.25-0.8, output
bias 0.133 -> 0.054). The pace_long gating was rewritten (Where/Or -> arithmetic mask) but is mathematically the same.
Every threshold constant, the steering adapters, `stop_long`, policy and vision are identical to MK, so steering
should match MK (= Chronos 1.1 on our turns). Changes are longitudinal only: red lights and pace.

**Pace experiment (PE, HF -930, Dec 10; ref 2e69500, parent = Chronos 1.1's commit; sha f6de1a2b, `--model pe-onnx`)**
is the first step of the same line: Chronos 1.1 minus the curve head, plus `lowspeed_lat` (identical to BK's) and its own
`pace_long` (output bias 0.64, ~5x BK's 0.13; weights corr 0.19 with BK's); no `curve_lat`, no `stop_long`. Line:
C1.1 -> PE -> BK (+curve_lat, pace retrained) -> MK (+stop_long) -> MKM (light + pace retuned). Impala (-928) is a big
model: skipped.

## Dec 11 (night): Baby Kronos / Medium Kronos (sunnypilot dev builds) examined + replayed

**What they are:** sunnypilot HF `sunnypilot_models_v1` recompiled1 -931 (BK, Dec 10) and -932 (MK, Dec 11), by
discountchubbs, "development", not in our Sunnylink list. Same 128x256 crop inputs as Chronos (not full frame). Weights:
Chronos 1.1 byte-identical (vision = CHD frozen, policy, accel head) **minus** Chronos's curve-slowdown head
(`curve_speed`, recurrent `state_curve`: subtracts a non-negative brake from desired accel, last value fed back for
smoothness) **plus** gated adapters on the action: `curve_lat` + `lowspeed_lat` (desired lateral accel, action[0]; BOTH off while a turn /
lane-change desire is in the last ~6.6 s), `pace_long` (accel: can only add braking while the model is braking or lateral accel > 1 m/s^2, either direction otherwise), MK adds `stop_long`. ONNX aren't on LFS (404); they
are GitHub Actions artifacts of sunnypilot's "Build Single Tinygrad Model" runs (copies: `~/fm-scratch/dec11/kronos/onnx`,
tuner `models/`). **Replay** (Frankie asked; tuner `model_replay.py --model c11-onnx|bk-onnx|mk-onnx`, baseline only) on
7 of today's problem turns (0000015f --5, --7; 00000160 --1, --3 x2, --8, --9): steering same as Chronos 1.1 on every
turn (turn-in, peak curvature, heading; max |dk| 0.0045 1/m), so neither would have fixed today's turns; accel differs
(BK up to 0.4 m/s^2 more braking after turns, MK within 0.2). 160 --1 baseline doesn't match the log (corr 0.18).
Not verified: behavior on curves without a turn desire (where curve_lat can act) and stops (stop_long).

## Dec 11: OSM (Valhalla) turn-vs-lane-change test on the PC

Valhalla (pyvalhalla, offline, Illinois OSM tiles) in `~/fm-valhalla/` (REPORT.md, build.sh, extract_gps.py, eval.py).
Map-matched the 20 s of GPS before each of Frankie's 538 blinker events (MLP session auto-labels; no future GPS used,
the trace is extended straight ahead). At >= 20 mph (240 turns, 40 lane changes): "turn if OSM says 1 lane in our
direction" catches 90 % of turns and calls 12 % of lane changes turns; "side road ahead AND 1 lane" catches 67 % with
2.5 % false. Compare the MLP session's vision rule (road edge < 2.5 m). Caveats: untagged OSM roads default to 1
lane; only 40 lane changes; PC only (running Valhalla on the comma is unproven). Candidate input for the decider.
**All speeds (v2, `eval2.py`, `REPORT2.md`):** scored against where each turn really happened, OSM has a blinker-side
road at the turn spot for 81 % of 453 located turns (0-10 mph 87 %, 10-20 75 %, 20-35 82 %, 35+ 88 %). Blinker-to-turn
distance median 19 / 32 / 54 / 132 m by those bands, so OSM can also time the desire. Misses: 78 of 87 residential,
46 of 87 in 5 repeat spots (driveways / lot entrances / OSM gaps, not inspected). Below 20 mph there's 1 lane change in
257 events, so there OSM's value is the turn's location and timing, not turn vs lane change.
**v3 (`eval3.py`, `REPORT3.md`): graph walk instead of a straight line**, counting your own road bending at a junction,
T branches, and parking-lot/service roads (driveways excluded; turns with no OSM junction within 25 m, i.e. into
driveways, dropped per Frankie). OSM has the road at the turn spot for 98 % of 432 scored turns (0-10 mph 100 %,
10-20 97 %, 20-35 100 %, 35+ 88 %; v2 84 % on the same turns). Lane changes still see a side road within 150 m 46 % of
the time, so at speed the lane count (1 lane: 88 % of turns vs 8 % of lane changes) does the separating.

## Dec 11: Chronos DOES respond to turn desires, left and right (replay); lukasloetkolben rivian-nav-intent reviewed

- **Replay** (tuner `model_replay.py`, c10-onnx = Chronos 1.1 steering; baselines match logged request corr 0.992-0.999):
  6 of Frankie's Chronos turns (5 left, 1 right), desire as logged vs none vs single pulse vs 1.5 s early. On all 5
  lefts the turn desire raises the model's requested curvature: peak +15-60 %, heading over the window +0.3-0.7 rad
  (147--0 +49: 0.110 vs 0.069 1/m, 1.97 vs 1.27 rad). The one right (155--0 +36) barely changes. Single pulse vs
  repulse: same on these short turns. 1.5 s earlier desire: more turn on 3 of 6, slightly less on 2. So turn desires
  are not ignored by Chronos; a turn-vs-lane-change decider would change the path. Only 6 turns / 1 right: rights
  and 25-40 mph turns are unverified.
  **Rights (8 more, same day):** the desire also works on rights: 6 of 7 trusted turns get +15-80 % peak curvature and
  +0.4-0.6 rad heading (15d--16 +43: 0.73 vs 0.10 rad); 15f--7 +58 (turn crosses the segment end, a feature changed the
  request) slightly reversed; 15e--55 +31 baseline corr 0.67 (not trusted). With 155--0, 7 of 9 rights respond.
  Repulse vs single pulse identical except 15e--55. `results_right.md` in the same folder (memory-lean run.py).
  **4-model comparison, same 14 turns** (`models.py`, `results_models.md`; 13 trusted): Baby and Medium Kronos steer
  like Chronos 1.1 with and without the desire (max |dk| 0.006 1/m; matches the Kronos session's 7 windows); only
  braking differs a little (MK up to 0.4 m/s^2 more on 147--1). Their curve_lat adapter (on when no desire) made no
  difference on these intersection turns; highway curves untested. Crumbly Cheddar barely uses the turn desire
  (heading +0.06 rad with it vs Chronos +0.36), turns more than Chronos without one (1.30 vs 1.10 rad) and less than
  Chronos with one (1.36 vs 1.46; peak k 0.072 vs 0.083). Open loop: what each model requests, not how it drives. Data: `~/fm-scratch/dec11/desire-test/` (run.py, results.json, results.md).
- **rivian-nav-intent** (github lukasloetkolben/openpilot, `4330c0c6`): fine-tuned comma big model (run17, needs the
  Chestnut) with turn intent through desire turnLeft/turnRight, from the blinker under 8.5 m/s or Mapbox nav maneuvers
  within 60 m, repulsed every 5 s. His code says stock models never saw turn desires; the replay above says Chronos
  reacts anyway. Above 19 mph without a route the blinker still means a lane change (the gap FM's decider targets).
  Borrowable: maneuver -> turn mapping (map project), lane guard, angle + torque fallback (rx-master port). Notes:
  `~/fm-scratch/nav-intent/NOTES.md`. Not a model to drive (model swap + Chestnut).

## Dec 11 (evening): turns run wide because Chronos's request is softer than its own plan (community + own logs)

- Community replay (280 human turns, Chronos 1.0 ONNX, independently reviewed; `~/rivian-community-logs/turn_study/`
  REPORT.md + review/REVIEW.md): mid-turn, the model's request is about 0.75x the human curvature (robust per truck,
  speed and tightness), and about 0.73x the model's own plan; the plan matches the humans. Timing is fine. Desire
  expiry (6.6 s) costs a further 15-25 % on long waits.
- Frankie's own Dec 8-11 turns (`~/fm-scratch/dec11-turns/FINDINGS.md`): he grabbed the wheel in 65 of 92 Chronos
  turns. Before the grab, request/plan was 0.74x (n=19); hands-off turns were 0.88x and went fine. Command and EPS
  follow the request hands-off, and desire age is about 2 s (not expiry).
- FM Follow the Plan (FM_TurnFollowPlan) mostly shows "no effect": its band (20 % + 0.01 1/m) still allows about 0.75x.
  Candidate: a stronger Follow the Plan (narrower band / strength slider), tested offline with the tuner chain replay
  on these turns before any drive. Needs Frankie's go-ahead.

## Dec 11: community Rivian logs, blinker turn/lane-change decider, turn study steps 1-2

- Idea from comma's ML lead (Discord): forks can pick the desire outside the model with a small MLP. Above 20 mph
  the blinker always means a lane change (`lane_turn_desire.py` caps LaneTurnValue at 20 mph), so on a one-lane
  road the model leans toward a lane that isn't there. Plan: a turn / lane change / none decider (rule baseline
  first, then MLP), off by default. Chronos's response to a turn desire at 25-40 mph needs an offline replay first,
  which needs Frankie's go-ahead.
- Data: 42 public routes from other owners (6 Gen 1 trucks: 4 R1T, 2 R1S, about 15 h) are kept OUTSIDE the repo in
  `~/rivian-community-logs/`. Never mix them with Frankie's logs or commit them. `blinker_events_v2.csv` holds the
  labels from the labeling session. 83 manual turns started with the blinker above 20 mph, the case of interest.
  On the blinker side the outer-line prob is about 0, and the near-line prob is 0.45 before turns vs 0.94 before
  lane changes. These logs have no bus 4, carState.yawRate is always 0 (use cameraOdometry rot.z), and the model
  is unknown.
- Step 1 (`turn_study/REPORT.md`): at turn angles, measured curvature matches the VM (sR 15.2, wheelbase 3.45 /
  3.08) within 1-5 % on all 6 trucks, left and right alike. The angle mapping is not a cause of wide or late turns.
  On the highway the trucks understeer 1-8 % more than the VM (paramsd absorbs most of it).
- Step 2: 282 manual turns. About 9-13 mph at turn-in and 11-12 mph at peak steering, 255-295 deg peak angle,
  165-195 deg/s wind-up, about 3 s from heading 10 to 80 deg, about 2.8 m/s^2 peak lateral accel. openpilot's Rivian
  angle limits (250 deg/s, 3.6 m/s^2, 3.6 m/s^3; also in panda safety) clip only the brisker 20-30 % of human
  turns, at the start of wind-up. Changing them is a panda safety change: discuss with Frankie first.
- Next (on hold for his go-ahead): step 3, Chronos replay on these turns vs the humans (needs fcamera downloads for
  the turn segments). Later steps: landing lanes vs map rules, and stock openpilot's engaged turns as a baseline.
  Separate sessions are checking lukasloetkolben's `rivian-nav-intent` branch and fixing the lane-change labeler.

## Dec 11: red-light stop point, Chronos 1.1 vs 1.0 (CORRECTED same day) + tuner turn reports

**Stops.** The two hands-free red-light stops without a car ahead, `0000015d` --5 +9.3 s (41 mph, 3232264f) and
`0000015e` --50 +51.4 s (44 mph, a4b1f043): the planner sent the model's own accel the whole stop (source e2e, no lead,
Camera Curve off, boosts 0, Soft Final Stop only under 0.5 m/s), and the truck stopped within ~2 m of the plan's stop
point. No FM setting moves it. The first version of this note said Chronos 1.0 would stop at the same spot: that compared
the PLAN, and the plan is the same in both models. **Chronos 1.1 = Chronos 1.0 + a new acceleration head**: run in
tinygrad's emulated comma GPU, 1.1's steering, plan, lane, lead and state outputs were bit-identical to 1.0's on 5 test
frames; only `action[1]` (desired accel) differs; the pkl differs only from kernel 358 of 422
(`~/fm-scratch/dec11/replay/pkl_runner.py`, parity in `.../parity/`). Replayed on the same video, 1.0's accel braked
0.1-0.3 m/s^2 softer with a ~0.5 s softer onset; integrated open-loop from the same speed it would roll 7.1 m (9:33) and
13.6 m (10:50) further than 1.1's. Closed loop the model corrects near the end, so the real gap is smaller, but Frankie's
"1.0 stopped closer to the line" fits. Not settled without driving; never suggest swapping models (an FM-side "stop
closer" would be a new, off-by-default feature, not proposed). Both times he crept 2-4 m with gas after the stop.

**FMPilot Tuner: why a turn went bad** (DECISIONS #27-#30 in `~/fmpilot_tuner`; README "Why did a turn go bad?").
`tools/fm/connect.py fetch` now starts `~/fmpilot_tuner/fmtuner/on_fetch.py` (detached; `--no-tuner` skips): ingest +
`reports/<route>_turns.md` per drive, summary `reports/LATEST.md`. Per turn: the request chain replayed with the real
EVPilot code (raw model, Blendful, smoothing, FM/EVPilot follower, Lane Guard, off-tracking, Queue Straight, No
Swing-Out, rate limit, angle, car-side limits, EPS, path), matching the logged command within 1.6 % on 66 turns; turn
settings confirmed by replay; landing vs the agreed rules; a headline. **The offline model replay
(`model_replay.py`) is never automatic: when a report suggests one, ask Frankie first** (~74 MB video per segment via
`--fetch-video`). Chronos 1.0 ONNX stands in for 1.1 on turns (same steering outputs); 1.1 itself runs at ~7 s/frame.

## Dec 11: Soft Final Stop feedback shadow data (today's drives; nothing built, candidate stays off)

Drives 0000015c, 0000015d (3232264f) and 0000015e --49..--62 (a4b1f043): both contain 046bbc1b, longcontrol and
`fm_soft_stop_fb.py` unchanged; Chronos 1.1, openpilot long on, `FM_SoftFinalStop` 1, `FM_SoftFinalStopFeedback` 0.
fmCarState @45-@54 match raw 0x152/0x208; the on-device shadow matches the offline sim. 11 long-active stops:
- 4 gentle stops (soft acted; 15d --5 +48.6, --8 +36.7, --10 +27.1, --14 +5.8): jerk 0.8/2.3/2.4/2.4, gap 5.0-9.0 m,
  type 2 +1.67/+0.90/+0.75/+0.66 s. On device the candidate eased at -0.05 to standstill in all 4, no fallback (stock
  would have sent -0.21; soft sent 0.00).
- 7 stops entered the stopping state with the request already <= stopAccel (stock = soft = candidate): jerk 3.3-8.7
  (15e --50 +58.0: 8.7, VDM -1808 Nm). Today's harsh stops are all here; neither feature touches them.
- The VDM's request type doesn't follow small requests: type 1 (~-200 Nm) with 0..+0.13, type 0 with -0.04..0. Hold
  timing follows that type (type 1 -> type 2 at +0.66-0.90 s, type 0 -> +1.67 s). The candidate's premise (stay at
  -0.05 to keep the VDM's brake request) isn't supported. Soft doesn't always keep friction until after standstill
  (15d --8: 0.46 s before).
- One 10 ms aEgo frame decides the stall test (soft and candidate); device holdTime/frictionTime read ~20 % short.
Verdict: don't enable `FM_SoftFinalStopFeedback` as a default; not tuned. The VDM's answer to -0.05 stays unknown
until the candidate commands. Evidence: `~/fm-evp-replay/dec11/softstop/notes.md`.

## Dec 11: `fm-sync/evp-sensor-ui` (off `fm-evp-sync` `a4b1f043`, pushed, NOT installed)

Three commits, worktree `~/fm-evp` (switched to this branch). The comma runs `fm-evp-sync` `a4b1f043` (checked over
athena Dec 11 ~10:30 CST, not the `3232264f` below), so this branch = installed + these 3. Frankie's asks after his 09:29 curb test (route
`0000015d` --1 +17.5 s: front passenger side read 1.62 -> 0.86 -> 0.40 m in 0.5 s at 5-6 mph, hands on; the corner
sensor never saw the curb).
- `d6b31ff2` **Curb Guard sliders** `FM_CurbGuardSlowDist` (Slow From, 1.6 m, 0.8-3.0) / `FM_CurbGuardHoldDist` (Hold
  At, 0.9 m, 0.3-1.5, >= 0.2 m inside Slow From); one pair for front, rear, both turn directions; release at Hold +
  0.2. Was 1.0 R / 1.5 L / 1.0 rear, hold 0.5, release 0.7. **Changes driving when installed** (Curb Guard + rear are on
  on the truck). The Park Sensors icon's zones follow the sliders (amber Slow From, orange halfway, red Hold At).
- `76fb0be2` **Park Sensors dropdown** Off / On / Test Mode (`FM_ParkSensorsUI` now INT; a stored 1 = On). Test Mode:
  12 raw readings (new `fmCarState.parkSensorsRaw`, raw 0 kept as "0!") in two 3x2 blocks, speed + wheel angle;
  hides the HUD, lead marks, confidence ball, Blendful line + readout and normal-status alerts (incl. "Turning
  Left/Right"); DM alerts and anything above normal status still show; sounds and side panel untouched.
- `70778be0` **Lane Lines (Rivian Camera)** `FM_LaneLinesUI` Stock / Rivian When Used (Borrow's stand-in line yellow;
  Camera Curve Speed capping: Rivian's near lines thicker + target speed) / Both Always (Rivian near lines always).
  Rivian offset + 0.25 m frame shift only (no width scale); yellow lines, dark orange edges (type 2/3 color 0); double =
  two thin lines, dashed = dashes; 1 s style hold; coasting at half strength. Display only.
Checks: targeted pytest (rivian car tests, `selfdrive/ui/sunnypilot`, `test_fm_car_state`) 155 passed; ruff clean;
Sunnylink PASS; scons OK; Test Mode panel rendered headless at 536x240 (fits). Curb Guard guard-only open-loop replay,
185 Dec 9-11 segments (9745 slow hands-off turn frames), old vs new distances: old acted 0 frames, new 311 frames (~3 s)
in 21 episodes over 9 segments, held back at most 5.0 deg (mostly 1-4): `~/fm-scratch/dec11/cg/`. Not checked whether
those were real curbs (no video). Unverified: everything on the comma; the Rivian lines' on-screen projection (unit
tests stub it); full suite not run.

## Dec 11: fm-evp-sync INSTALLED on the comma (`3232264f`, AGNOS 20.8); fallback fm-sync/evp-rivian-sensors

`fm-evp-sync` (worktree `~/fm-evp`) = `fm-evp-dev` + EVPilot `dev` `bff1afbd` (sunnypilot master `291ec773`, AGNOS
20.8) + `fm-sync/evp-rivian-sensors` `046bbc1b`. `fm-sync/evp-rivian-sensors` and `fm-evp-dev` are unchanged: Frankie
keeps them as the fallback. Future EVPilot syncs go into `fm-evp-sync`. Merge choices, details: `FM_EVP_DEV.md` on the
branch. His Dec 11 choices: keep Lead Sensitivity (EVPilot removed it); take upstream's panda safety cleanup (no
limit changes); EVPilot's torque yield behind `FM_TorqueAssistYield` (off); the Accel picker left as built (EP: Set
Speed = comma's personality boost + Set Speed Assist, since upstream dropped EVPilot's gas-override boost; OP: Boost =
personality boost alone). New pickers: Turn Follow `FM_TurnFollowPlan` (0 Off / 1 FM Pilot / 2 EVPilot) and Repeat the
Turn Desire `FM_TurnDesireRepeat` (0 Off / 1 sunnypilot / 2 EVPilot); a stored "1" from the old toggles keeps its meaning.

- Independent review (subagent): no safety findings. Fixed: five stray build outputs swept into the merge (bridge,
  sunnypilot locationd binary + generated sources, ~25 MB; stripped from the branch's own commits, force-pushed
  before anything tracked it); Turn Follow could stack both followers for ~1 s on a mid-turn picker switch (controlsd now
  gates both); plannerd checks vehicleParameters again (CurveSpeed reads roll in every mode); steer_report knows the
  pickers. Also fixed: a duplicate Blendful entry on the Sunnylink Models page (the sync added sunnypilot's).
- Checks (WSL): full scons clean; CLAUDE.md suite 1598 passed, 169 skipped, 1 failed (the Blendful duplicate, fixed
  after, `sunnylink/tests` 76 passed); `tools/fm` 49 passed; pandad C++ `test_external_panda`, `test_pandad_canprotocol`,
  `test_rivian_keepalive` pass; harness replay of `0000010f--0..1`: harness detected, configs rivian 1 + 2, not
  dashcam-only, every copy identical, 24,240 copies pass the red panda's safety (same as Dec 6). Upstream dropped pytest
  from pyproject: `uv pip install pytest pytest-timeout pytest-subtests pytest-mock` in the venv.
- Install (Dec 11 ~04:10 CST, comma in the house on wall power): the first two updater runs failed on an untracked
  build file `rednose_repo/rednose/helpers/ekf_sym_pyx.pyi` (the new rednose tracks it); moved to
  `/data/fm-bak/ekf_sym_pyx.pyi.20261211`, then it finalized. After reboot: AGNOS 20.8, `3232264fd`, model Chronos 1.1
  (`C1.1`), every setting identical to the pre-install backup (new keys at defaults). libusb in the device venv and
  pandad built with the external panda. #39534 on the device with the new tinygrad: 0 bad shifts in 3,000 frames,
  34.0 ms (same as Dec 9). No new errors in the logs (side-port host retries every ~30 s with no red panda, same as the
  old branch in the house).
- Settings backups (PC, private): `~/fm-backups/params-20261211-0158-evp-rivian-sensors-046bbc1b/` and
  `~/fm-backups/params-20261211-0342-pre-install/` (README with restore steps).
- **Still unverified:** the red panda on AGNOS 20.8 (not plugged in the house): in the truck check `pandaStates` has 2
  entries and the harness is detected (not dashcam-only); any drive; model replay of the longitudinal changes against
  rivian-sensors. Fallback: `UpdaterTargetBranch` = `fm-sync/evp-rivian-sensors` (it pins AGNOS 20.6, so the comma
  reflashes back).

## Dec 11: Lead Sensitivity PR opened on AdventurePilot (#36)

**Custom Lead Sensitivity (an FM Pilot original) is already in Frankie's driving branches** (`fm-evp-dev`, `fm-sync/evp-rivian-sensors`) through EVPilot's port of it (`a66de9e9`, from FMPilot PR #4 before the Dec 10-11 defaults-on and docs changes). PR #36 is the upstream submission to AdventurePilot, not a new feature.

AdventurePilotDev/AdventurePilot#36: `pmalekian:lead-sensitivity-ap` -> `upcoming/dev` (Geomglot asked for PRs against
`upcoming/dev` in their format; they bench-test before merging). 5 signed commits on `upcoming/dev` `6501a34`: the
three features, defaults on, one docs commit (user guide `docs/lead-sensitivity-guide.md` with 3 example images, and
`docs/concepts/lead-sensitivity.md`). Full build + suites vs plain `upcoming/dev`: no new failures; merges cleanly into
`upcoming/dev-a`. Draft preview in the fork: pmalekian/FMPilot#39. Known-limitation line left out by Frankie: an
in-lane scan of ~75 drives found one real car briefly dropped as a ghost (Dec 8 00000153--0 +33.5 s, ~1.5 s, followed
on camera throughout). In-path scan data: `~/fm-scratch/dec11/inpath_ghosts/`.

## Dec 10: Lead Sensitivity slider replay + Frankie's video review (feature already in the driving branches; follow-up ideas parked)

PR #4 (`fm-lead-sensitivity-v2`, now `cd7a9182`): Smooth Lead Handoffs and Ignore Stationary Radar Ghosts default on
once the master toggle is on (`dd6e9f02`); docs say ghosts happen in any slow traffic (11-22 mph camera-car speed, stock
pairing has no sideways check), not just ramps (`cd7a9182`). Recommended loadout stays 45/35. EVPilot's copy (Gerry's
direct commit `a66de9e9`, no PR) still defaults the two toggles off. Instructions-style user doc: Claude Doc "Custom
Lead Sensitivity".

Offline replay (PR #4 radard + real planner, open loop) of stock vs 45/35, 45/30, 40/35, 40/30 (toggles on) on 24 local
drives (10 Crumbly Cheddar Nov 29-Dec 7, 14 Chronos Dec 2-9). Replay matches recorded radard 99.99-100 %. Frankie then
labeled all 53 flagged moments from video (review page with Actual / Test / Stock frame rows). Findings:
- **Extra leads from lower cutoffs (15):** 11 real cars, 3 adjacent lane, 1 crossing. Earlier pickup is real (e.g. a
  car 155 m ahead in lane); the script's "suspect" heuristics were too pessimistic.
- **Hard braking only with a custom setting (16, none while long-engaged):** 11 stationary objects (curbs, poles,
  mailboxes, stop-sign pole), 2 nothing, 2 crossing, 1 real. All at turns / T-junctions under ~20 mph, where the ghost
  guard doesn't act. This is the main cost of lower cutoffs.
- **Ghost guard (22):** 16 correct blocks (adjacent-lane / parked cars, signs, stop sign), 3 wrong, 2 can't tell. Wrong
  blocks share one pattern: a slow car **in his lane 70-100 m ahead** pulling away from a light or creeping, camera
  speed 12-19 mph vs radar ~0.
- Ideas, untested and not approved: (1) never ghost-block a stationary point inside the model path; (2) a similar
  in-path check before lower cutoffs may pair a stationary radar point at low speed. Test both on these 53 labeled
  moments before proposing a build.
Files (local, not in repo): `~/fm-scratch/dec10/` — `lead_review_labels_done.csv` (his labels + notes),
`slider-replay/` (replay.py, analyze.py, results.md, CSVs), `watchlist/v3/` (review page + builders),
`lead_params_scan.csv` (start-of-drive lead settings for all 439 routes Oct 16-Dec 9; no drive started at 30 %).

## Dec 10 overnight: four features + #39534 on `fm-sync/evp-rivian-sensors` `046bbc1b` (pushed, not installed; all off)

Frankie's overnight ask: Queue Guard for crawling traffic (#1), a steering report (#3), Soft Final Stop feedback (#4),
Blendful borrowing one missing lane line (#7), each reviewed by an independent subagent (Opus, high effort), then
openpilot #39534. Base `84147fef` (the Dec 9 remote head). Every new feature is off by default (new params
`FM_TurnQueueGuardRivian`, `FM_SoftFinalStopFeedback` (hidden, no Sunnylink entry), `FM_BlendfulBorrowLine`); #39534
is always on. Details, replay numbers and what each review fixed: `FM_EVP_DEV.md` on the branch. Evidence and replay
scripts: `~/fm-evp-replay/dec10/{queue,steer,softstop,borrow}` (notes.md each) and `review-*`.
- **#1 Catch a Crawling Queue (Rivian's camera)** (Sunnylink Steering > Queue Guard; lefts only; needs the red panda):
  new `fmCarState.rivianObjects` (0x225-0x22b object list, E2E-checked whole cycles). A left holds while rolling 1 m/s-
  15 mph behind a radar+model car under 3 m/s once Rivian's camera shows that car in the path for 0.5 s; weak or
  ambiguous matches fall back to today's guard in the same frame. Replay (147-15b): adds only 00000149 --1 +50.0-52.7 s
  vs today's 12 holds; a plain 3 m/s threshold also held a right mid-corner (0000015a --2 +23.5 s). **00000156 --5
  +40.7-44.5 s was not a queue** (corrects the Dec 9 note): unprotected left at a light, the car ahead had turned out of
  the path before the truck fell under 15 mph; then an oncoming car came through. No Queue Guard version should hold
  there; it needs a yield-to-oncoming check. 00000155 --0 +36.6 s untouched. Pre-existing, not changed: creep/approach
  accept negative lead speeds (00000156 --6 +18.0 s creep hold for a crossing car at -4.9 m/s).
- **#3 Steering report** (`tools/fm/steer_report.py` on this branch; offline): bookmark or route time -> stage-by-stage
  explanation + 0.1 s trace (model, FM steps replayed, binding car-code limit, sendcan vs echo, both 0x390 racks, wheel
  and yaw, driver input, handovers). Verified on 00000156 --1 +43.0 s (model path) and 0000014d --3 +12.4 s (EPAS angle
  envelope). Found: pandad's keepalive shifts card's CAN counters after filling a gap; the last ~40 ms of sendcan land
  in the next segment's rlog; no angle -> torque handover without driver input in any EVPilot segment.
- **#4 Soft Final Stop feedback** (shadow): `fmCarState` @45-@54 log 0x152 (VDM friction request type/Nm/hold) and
  0x208 (applied friction); `carControlSP.fmSoftStopFb` logs the candidate every stop. Sent only with the hidden param.
  Stock ramp: friction lands 0.17-0.59 s before standstill, jerk 3.0-5.0 m/s^3; today's Soft Final Stop: regen only
  on the approach, friction after standstill, jerk 1.5/0.9. controlsd's carControl ran ~83 Hz in 0000014b --2
  (frame-counted timers up to ~17 % short). Needs longitudinal-active logs with the candidate logged before enabling.
- **#7 Borrow a Missing Lane Line** (Sunnylink Models, under Blendful): with the toggle off it still runs a second
  Blendful and logs both. Replay 8.4 h: 78 of 524 dropouts qualify; entry/exit lateral accel vs Blendful alone p90
  ~0.06 m/s^2; off at 202 intersections, splits, lane changes, signaled turns incl. Queue Guard holds. 00000114 --3
  doesn't qualify by design (comma sees neither line).
- **#39534** (modeld next-state buffers swapped, not aliased): Dec 9 comma test showed 0 lost rows before and after,
  outputs bit-identical, ~34 ms.
Checks: full scons; the CLAUDE.md suite 1471 passed, 155 skipped, 0 failed (known hang after the summary);
`tools/fm` tests 49 passed; ruff clean; Sunnylink compile + validate PASS.
**Not verified:** any of it on the truck. The comma still runs `90a8aa5f` (Repeat the Turn Desire on) unless it
updated itself from this push.
Next drive (if installed): turn on `FM_TurnQueueGuardRivian` and `FM_BlendfulBorrowLine` per Frankie, drive with long
on through stops (logs the stop feedback and the shadow candidate), and run `steer_report.py` on any bookmarks.

## Dec 9: Park Sensors icon on `fm-sync/evp-rivian-sensors` `7122b530` (pushed, not installed, off)

`FM_ParkSensorsUI` (Sunnylink Visuals > Park Sensors (Rivian Ultrasonics)): a top-down truck in the comma 4 HUD's
top-right corner, one arc per ultrasonic (new `fmCarState.parkSensors`, all 12 in FDS..RPS order): amber <= 1.5 m,
orange < 0.9, red < 0.4; no number (Frankie's choice). Below 15 km/h (off above 18) or in reverse; 0.2 s closer /
0.5 s farther; fades. Display only. Checked: unit tests (zones, delays, gate, parkSensors fill), raylib render at
536x240 (arcs on the right sides). Unverified: on the comma, with live sensors; whether cars beside you at a light
(side sensors ~1-1.5 m) make it show too often.

## Dec 9 afternoon: upstream fixes on `fm-sync/evp-rivian-sensors` `90a8aa5f` (installed, Repeat the Turn Desire on)

Installed ~11:35 CST over comma prime (`ssh comma-prime`: the comma was on LTE only, no Wi-Fi, after the Wi-Fi
tests), rebooted, then `FM_TurnDesireRepeat` = 1 at Frankie's request. Commits on top of `af42decf`:
sunnypilot #2168 lead parsing (`leadsV3` stds were garbage: 00000157 --8 xStd max 59874 m, median ~319 m; radard
matches radar tracks with them); openpilot #39525 (hasLead counts leadTwo; UI only); openpilot #39549 (a wheel press
held through engage isn't a lane-change nudge); sunnypilot #2097's turn-desire repeat as `FM_TurnDesireRepeat`
(Sunnylink Steering, after No Swing-Out; turn desire drops one model frame every 98, ~4.9 s, so modeld re-pulses it;
laneTurnDirection unchanged). Lean checks: 151 targeted tests, ruff, settings validate, full scons. Next drive: check
the lead xStd/vStd are a few m (not 1e4), and compare long blinker turns with the repeat on against Dec 7-9 turns.
Unverified: closed-loop effect of the repeat on Chronos turns. Comma Wi-Fi: `Winnie Winnie` is pinned to 2.4 GHz
(band bg + BSSID D8:B3:70:CD:7B:A2, nmcli); `Winnie Winnie 5G` untouched; the comma was on neither at install.

## Dec 9 morning drive: first on the sensor build (00000156--85aa196382, 09:01-09:09 CST, 8 segs)

`fm-sync/evp-rivian-sensors` `241ccce4`, Chronos, toggles as installed (initData). Pulled via comma connect (comma on
LTE, Tailscale node offline 2 d). Read with `~/fm-evp-rs`'s schema; scripts in `/tmp/fm156/` (the replay ones copied to `~/fm-evp-replay/`).
Lateral (MADS) on almost throughout; openpilot long only --3 +5.6 s to --5 +31.4 s (he braked at 43 mph before a left).
- **Swing-out after a Queue Guard release (--1 +43.0 s):** hold on --1 +25.8-43.0 s (stopped, left blinker), released
  rolling at 3 mph behind a car pulling away. Turn desire went 0 -> 1 in one frame; with no lane lines Chronos's path ran
  ~0.6 m right over the first 5 m then hard left, and its request went right (0.024 1/m, wheel -65 deg) for ~1.4 s.
  Frankie steered left at +44.4 s. Follow the Plan didn't cause it (sent = model request until his override).
  Blendful 0 throughout (no lines): it is Chronos's own output, jumping right within 0.1 s of the desire while its
  plan's heading was still ~0 deg (the plan turned right only after the truck did). Not Queue Guard-specific: of 9
  slow left-turn starts in the local Dec 7-9 logs, 4 of the 6 begun rolling swung right first (00000147 --1 +49.5 s
  23 deg, 00000148 --0 +40.3 s 44 deg, 00000149 --2 +5.7 s 17 deg, this one 67 deg; 00000156 --1 +54.0 s at 1.3 mph and
  --6 +32.4 s at 6.2 mph didn't); begun stopped, at most 7 deg; none of the 7 rights. Scan: `~/fm-evp-replay/onset.py`.
  **Built (Frankie asked): No Swing-Out at the Start of a Turn** (`FM_TurnNoSwingOut`, off by default, Sunnylink Steering
  after Follow the Plan), `fm-sync/evp-rivian-sensors` `af42decf`, installed (the comma updated itself; running ~11:01 CST Dec 9, toggle 0). From the turn desire until
  10 m or the wheel 30 deg into the turn, the request away from the turn is held to the approach's own steering
  (low-passed before the desire) + 0.003 1/m (~8 deg); into the turn never limited. Open-loop replay vs the logged
  request on all 75 blinker turns in the local Dec 7-9 rlogs (`~/fm-evp-replay/swing_replay.py`): this turn 65 -> ~8 deg,
  00000148 --0 43 -> ~20 deg, 00000149 --2 17 -> ~9 deg, 5 others under 5 deg; none of the 19 hands-off turns changed;
  when the request first reaches 0.01 1/m into the turn unchanged in all 75. Unit tests 10 (+ Follow the Plan and
  Queue Straight: 32 passed), ruff, scons, Sunnylink PASS; full suite not run. Not verified: closed loop (a later or
  tighter turn-in once the truck isn't swung out). Details in `FM_EVP_DEV.md` on the branch.
- **Rolling up to a crawling queue (--5 +40.7-44.5 s):** left blinker at 19 mph, car ahead 10-27 m at 1.5-2.9 m/s;
  Chronos turned the wheel to 85 deg left by 1 mph; Frankie held it straight/right. Catch Rolling Up to a Queue didn't
  hold because `APPROACH_LEAD_STOPPED` is 0.5 m/s (by design). Hypothesis, not tested: ~2 m/s (Follow the Plan's
  gate) would have caught it; replay on Dec 1-9 logs before changing.
- Rights still wide: --0 +36-40 s (his wheel -270 vs request -108 deg) and --6 +19-22 s (-224 vs -118); --2 +41-50 s
  right was near hands-off. Destination maneuvers --6 +30-60 s were his.
- New features: Soft Final Stop never exercised (all 9 stops with long off). Yellow Line block on once (--2 +33 s,
  41 mph, ~3 s, no left blinker: no effect); the "Road Edge" alert at --2 +36.6 s was a right lane change (the model's
  right edge), nudged through. Low-Speed Blind Spot: 2 right onsets at 0-1 mph (--1 +7.6, +24.2 s), no blinker, held
  nothing. Lane Guard side sensors: never. Rear Curb Guard: inside rear never under 2.0 m in tight turns.
Next: same drive again with long on through stops to see Soft Final Stop; decide on the queue-approach threshold.

## Dec 9: Rivian sensor features on `fm-sync/evp-rivian-sensors` (installed, all on except Camera Curve Speed)

**Installed Dec 9 ~13:55** (`241ccce4`, parked at home) at Frankie's request; on the comma `FM_YellowLineLaneChangeBlock`,
`FM_AngleCurbGuardRear`, `FM_SoftFinalStop`, `FM_ParkBlindspot`, `FM_LaneGuardUltrasonics` = 1, `FM_CameraCurveSpeed` = 0
(parents already on: `FM_AngleCurbGuard`, `LaneTurnDesire`, `LaneGuardEnabled`). The first build after the update
takes a few minutes; on this line `IsOnroad` is not a Params key. Next drive: check each feature in the logs.
The research doc has the curvature correction, the E2E check and the side-sensor-at-speed numbers.

Frankie's overnight go-ahead (build and test while he slept). Branch `fm-sync/evp-rivian-sensors` (`241ccce4`) = `fm-evp-dev`
`09557586` + 8 commits, every feature off by default; details and numbers in `FM_EVP_DEV.md` on the branch:
groundwork (E2E-checked `rivian_front_object.dbc` from bus 4 -> `fmCarState` @142), Yellow Line Lane Change Block
(`FM_YellowLineLaneChangeBlock`), Curb Guard rear wheels (`FM_AngleCurbGuardRear`), Soft Final Stop
(`FM_SoftFinalStop`), Low-Speed Blind Spot from the side ultrasonics (`FM_ParkBlindspot`), Camera Curve Speed
(`FM_CameraCurveSpeed`), and his late add: Lane Guard: Watch the Side Sensors (`FM_LaneGuardUltrasonics`, under
EVPilot's Lane Guard: something within 0.7 m beside the body for 0.3 s is guarded like a road edge, the push capped
by the room on the other side). Not built (his call): smoother angle handover (EVPilot has one), phantom-braking veto (Ignore
Stationary Radar Ghosts covers it). Baseline for every replay: `fm-evp-dev` `09557586` (the branch with toggles off).
Findings that matter next session:
- 0x2a3 curvature tracks curves to about an 80 m radius and reads ~0 below 50 m (the earlier "220 m" came from reading
  12 of its 15 bits); an undetected line keeps its old values. In 45 mph curves the two lines disagree ~10%, so ~13%
  of frames fail Camera Curve Speed's 4e-4 agreement check (the filter rides through it).
- The curve study's "main gain" (00000123 --20 +55-59 s, accelerating in the curve) was Frankie's gas pedal
  (longActive 0), not openpilot. With openpilot in control the cap changes the plan in one curve of 68 min
  (00000123 --20 +47 s, +0.2-0.3 -> 0 m/s^2 for ~7 s).
- fm-evp-dev has no Experimental Mode switch (the model is always a planner candidate).
- Side ultrasonics above 18 mph: of 374 Dec 1-9 segments only 3 read under 0.75 m; Watch the Side Sensors acts once
  in replay (00000112 --1 +3.4 s, 0.3 s, 0.01 m/s^2). It is a backstop, not a bias.
- Checks: full CLAUDE.md suite 1288 passed, 155 skipped, 0 failed (it hangs after the summary on hardware-test threads, as
  before); after the last Lane Guard review fixes, sunnypilot + controls 891 passed. ruff clean; Sunnylink PASS. No
  tools/fm on this line.
- A review pass fixed three things before push: Soft Final Stop only holds while the truck is still slowing (aEgo
  under -0.1), Curb Guard's outside rear only counts in a turn (it could release the front guard early), and a car
  alongside no longer cancels a Queue Guard hold (Low-Speed Blind Spot read a turn direction Queue Guard blanks).
- Yellow Line block holds only automatic lane changes; a nudge still goes (sunnypilot's road-edge semantics). He uses
  Nudge, so in practice it is an alert.
Not verified on the truck: everything; Soft Final Stop's effect depends on how the VDM answers a ~0 request at crawl.
Next: check the first drive on it (Soft Final Stop at each stop, Yellow Line alerts, Side Sensors and rear Curb
Guard events, Low-Speed Blind Spot holds).

## Dec 9: `fm-evp-dev` `c39e1d9c` installed (Follow the Plan gate, Queue Guard rolling approach)

From the Dec 8 drives (00000154/155; bookmark 2 = 00000154 --11 +42.4 s: Follow the Plan pulled the wheel to 102 deg
toward a car stopped 19-25 m ahead on a left-blinker approach at 9 mph). Follow the Plan now skips the boost while a
stopped/crawling car is within 30 m in the path (seen 0.3 s, wheel under 30 deg into the turn; 1.5 s hold) and does
nothing when the plan's speed 1 s ahead nears zero (stopped mid-turn it unwound the wheel: 00000148 --1). New Queue
Guard option Catch Rolling Up to a Queue (`FM_TurnQueueGuardApproach`, default off): 2-15 mph, stopped car seen by radar
and model within 30 m. Replay details in `FM_EVP_DEV.md` on fm-evp-dev; open-loop only. Installed Dec 9 06:40 UTC (parked)
with `FM_TurnFollowPlan`, `FM_TurnQueueGuard`, `...Approach`, `...PullAway` on; `...Creep` and `FM_TurnQueueStraight`
off (Frankie's settings, left as they were). Next: check his next drive's turns behind stopped cars, and whether any
approach hold fired where it shouldn't.

## Dec 7: first `fm-evp-dev` drive (00000147, 00000148) and FM additions (`0784ce74`, installed)

Frankie: smoother than his FM drives; turns not perfect, one curb, a few interventions. Logs (Chronos, lateral only in
turns, EVP hybrid angle/torque): hands-off lefts clean (wheel within 12-29 deg of request, lag 0.05-0.10 s, no
oscillation); rights too wide (Chronos radius 18-22 m where 8-11 m needed), he steered in (147 --1 +33, --2 +41, --5 +39,
148 --1 +14, --5 +3). Curb candidates: 147 --2 +40.8 (hands-off right, wide) or 148 --5 +3.7 (his hand cutting the
inside). One openpilot over-tighten: 148 --4 +23 (radius 11 -> 8 m in 0.4 s). Wobble in turns 0.64-0.72 deg RMS vs FM
angle-turn-fixes 0.82-1.50. Scripts: /tmp/evpturns/ (not in repo).
Added on fm-evp-dev: Blendful 0.3 m/s + Sunnylink toggle (Blendful on via SSH); Sunnylink Cruise MPC (EP / OP MPC,
`FM_LongMpcMode`) and Accel (EP: Set Speed / OP: Boost, `FM_AccelBoostMode` 3/5), defaults EVPilot's. Planner replay of
148 (`~/fm-evp-replay/plan_replay.py`): EP reproduces logged aTarget (mean |d| 0.012); OP Boost much smaller boost than
Set Speed Assist. On the comma both pickers are at EP; FM's stored 5/1 were cleared by the EVP build (restore from the
Dec 6 params backup when going back to FM).
Later Dec 7 (Frankie's picks, set on the comma by SSH): OP MPC (`FM_LongMpcMode` 1) + OP Boost (`FM_AccelBoostMode` 5);
openpilot #39445's maneuver/adversarial tests on fm-evp-dev pass for all three combos (closest gap 1.61 m with OP MPC).
Pushed, **not yet installed** (he was driving; install when he says he's parked, then turn on Curb Guard):
Curb Guard (`e28a199e`), quiet gray road-edge block (`f527f60c`), Queue Guard with all four options (`a33a0e35`, FM
defaults; replay of 147/148: no hold), left-turn off-tracking gain (`1b842f88`, `FM_OfftrackSplit` / `FM_OfftrackLeftGain`).
Note: 147/148 were driven with off-tracking on at gain 1.0 on both sides and rights were still too wide, so a lower left
gain is the safer first step; leave the right gain alone until a drive shows rights tight.
Head: `34df3ed4`.

## Dec 6: `fm-evp-dev`, EVPilot `dev` (v27 models) on the harness, AGNOS 20.6 (built, not driven)

`fm-evp-dev` (`49cbacf7`) = EVPilot `dev` `5dd526ea` (lead merged in, v27 model list, ACC-off alert, OSM Around Me, navd
lanes, models/tinygrad bump) + the same harness commits as `fm-evp-lead` + openpilot's AGNOS 20.1-20.6 and 20.4 CPU-UI
commits + `FM Pilot: port sunnypilot/EVPilot UI to raylib_nb`. AGNOS manifest identical to this branch's: no flash.
Checks: scons clean; Rivian safety/car/MADS/USB/UI tests 413 passed 110 skipped; pandad C++ OK; `0000010f` harness
replay OK; headless mici UI renders engaged from `00000110--3`. Pushed with `--no-verify` (LFS hook has no HF
credentials; all 12 new LFS objects confirmed present on sunnypilot's HF LFS). Notes: `FM_EVP_DEV.md` on that branch.
Unverified: a drive, the UI on the device, v27 models on the device.

## Dec 5: `fm-evp-lead`, EVPilot `lead` on the dual-intercept harness (built, not driven)

Frankie asked to try EVPilot's `lead` (evpilotgo/openpilot `dbb6979e`) exactly as its users drive it, on his harness.
EVPilot needs xnor's angle box (0x1310) and is dashcam-only without it. `fm-evp-lead` (`1eca1327`) = EVPilot `lead`
plus only the red-panda plumbing from this branch (pandad USB/external panda, the `SECONDARY_TX` mirror mode in
`rivian.h`, harness detection, the same 0x110/0x100 copied to bus 4, the mirror-panda controls-allowed fix). EVPilot's
internal-panda safety and all its driving code are unchanged. Details, checks and install notes: `FM_EVP_LEAD.md` on that
branch. Built in a separate worktree `~/fm-evp` with its own `.venv` (EVPilot's lockfile); local remote `evp` is a
promisor remote (blob:none). Replay of `0000010f` --0..1: detection OK, copies identical, all pass the red panda's
safety. EVPilot pins **AGNOS 19.9**: installing from FM flashes 19.9 (and back to 20.6 on return). Unverified: a drive,
libusb in AGNOS 19.9's venv, EVPilot's own angle checks (3.45 m wheelbase) on this truck.

## Dec 4 morning: turns "better paths but jittery, not confident" (route `0000013d`, --0..--2, 09:03-09:05)

Comma on `fm-sync/angle-turn-fixes` `638d3143`, Chronos, angle. Live params: Smooth Angle Steps on, Turn Lead on Angle 2,
Follows the Path on, Pull-Away Hold on, Smooth Return / Push Into Turn / Curb Guard on, Smooth Turn-In off. Three
openpilot turns; wheel wobble 4.0-5.6 deg (Dec 2 hands-off 1.6-2.6). Scripts (not in repo): `/tmp/fmwork/jitter2.py`,
`turnseries.py`, `tasign.py`, `rates2.py`, `rates4.py`.
- **Controls loop runs ~60 Hz while steering, not 100.** carControl with lateral on: Nov 28 `cd582ff0` 99 Hz, Dec 1
  `6c5d2c94` 93, Dec 1 eve `5df64a18` 80, Dec 2 75-78, `00000123` 67, Dec 3 `00000139` 63, `0000013b/c` 55-58, today
  60-62 (lateral off: 72-90). card, selfdrived and controlsd are all pinned to core 4 (card one priority higher); per
  procLog they sum to 95% on Nov 28 (card 44, controlsd 27, selfdrived 24) and 100% today (card 57, controlsd 18,
  selfdrived 25). controlsd's own CPU per loop barely changed (~2.7 -> 3.0 ms): card's growth (FM angle + sensor
  parsing) starves it. Effects: the angle command gets new requests in uneven 10/20/30 ms steps (buzz; Smooth Angle Steps
  only partly hides it), and every Turn Assist fade/rate written per DT_CTRL frame runs ~40% slow in real time.
  **Built Dec 4 (`fm-sync/angle-turn-fixes` `9e7d6211`):** on a Rivian controlsd moves to core 6, same FIFO 53 (from
  DeliciousDairy's `4ccd0867`, DD-Angle-Fix). Core 5 is the UI's (67%); cores 6-7 are isolcpus; core 6 = plannerd 11 +
  camerad 5 + radard 2-3% (Dec 3 17:00-17:24 rush hour, 10 s windows max 19%). Tests: new test + ruff only. Unverified
  on the truck: check carControl ~100 Hz with lateral on (`/tmp/fmwork/corecpu.py`). Still open: trim card (core 4 is
  card + selfdrived ~80%), and Turn Lead's one-frame drop when the blinker cancels (below).
- **Turn Lead drops in one frame when the blinker cancels mid-turn.** 09:05:15 R (--2 +18.0 s): blinker off at
  +17.98 s with the wheel at 268 deg; Turn Assist sign -> 0, `if self.amount <= 0.0 or sign == 0: return` skips any fade,
  so Turn Lead's 0.040 1/m (~107 deg of wheel) vanished at once; wheel unwound 268 -> 182 deg in 0.4 s, then back to 204.
  Turn Lead had been adding about as much as the model (0.099 vs 0.060). Finish Turn (carry) was off.
  **Built Dec 4 (`fm-sync/angle-turn-fixes` `7e12f44e`, built into Turn Lead, no setting):** the applied request comes
  down to the model's over 1 s (0.4 s with a press against; at once on lateral off / lane change / new desire / model
  away). Replay: 0.099 -> 0.072 over 1 s, no dip; on 7 other Dec 3-4 segments acts only at `00000139` --14 +39.5 s.
  Tests: Turn Assist 299, ruff. `9e7d6211` is installed (controlsd confirmed on core 6, card/selfdrived on 4);
  `7e12f44e` was pushed while he was driving, not yet installed. Unverified on the truck.
- **09:03:39 R (--0 +35 s):** at turn-in Chronos's request dipped (0.016 -> 0.005 -> 0.010) while Turn Lead's add pulsed
  0.011 -> 0.034 -> 0.019 -> 0.038: the wheel went in steps (37 -> 44 -> 57 -> 69 -> 67 -> 70 -> 86 deg); then the model
  surged 0.016 -> 0.163 in 0.9 s, wheel to 385 deg, and eased back ~90 deg (to 293). 09:04:24 L: Frankie pushed into the
  turn, handed to torque at +4.5 s (Push Into the Turn's 3.5 Nm escape, still open).

## Dec 4 late morning: drive `0000013e` (09:33-09:39) and Queue Guard options (`fm-sync/angle-turn-fixes` `12a5e0c7`)

- Core 6 confirmed: carControl 102-103 Hz with lateral on. Settings changed mid-drive (checked per segment by replay,
  now a standing rule): Turn Lead on through --1, off from --4; Settle After Turn off -> on (never acted).
- Bookmarks: --4 +1..+8 s queue creep (model turned the wheel to 312 deg behind a stopped car; Queue Guard needs a full
  stop); --4 +15..+22 s left after the green: openpilot accelerated 6 -> 24 mph (to 2.1 m/s^2) through it while Chronos
  asked r 16.6 m (3.9 m/s^2 lateral); left wheels ~0.2-0.3 m over the double yellow for ~1.5 s on exit (camera +
  lane lines; model saw no lines in the turn); --5 +2 s right: Chronos asked r 7.2 m at 10 mph, Frankie held 10.9 m.
  Turn Lead was off for all three. Not built yet (offered): cap acceleration during a blinker turn; a lateral-accel cap
  on the model's turn request.
- Built: **Catch Creeping Into a Queue** (`FM_TurnQueueGuardCreep`, ON by default, Frankie's call) and **Keep Steering
  Straight During a Hold** (`FM_TurnQueueStraight`, off). Details/replay in FM_PILOT.md and the commit.
  **Follow-up (Frankie, Dec 4):** if Catch Creeping alone stops Chronos turning in queues, remove Keep Steering Straight
  from later builds; if Chronos still turns during a hold, he switches it on from Sunnylink himself (no build needed),
  then check `fmControls.queueStraightCut` in his logs. Unverified on the truck: both.
- Also on the branch: `7e12f44e` Turn Lead signal-cancel fade (moot while Turn Lead is off).

## Dec 4 11:06-11:12 drive `00000140` (still on `9e7d6211`: the `12a5e0c7` Queue Guard build was staged, not installed)

Settings (initData + live, unchanged in the drive): Turn Lead off, Settle After Turn on (never acted), Queue Guard + pull-away on,
Turn Pulse on Pull-Away on, aggressive personality, OP MPC, Accel Boost 5 (long settings the same since Dec 2).
- **Wrong-way pull-away (--1 +5.0..+10 s, 11:07:27):** left blinker, Queue Guard held behind a car (correct); as it released
  at 1-4 mph, Chronos's raw curvature (modelDataV2SP.modelCurvature) swung RIGHT to +0.097 (wheel ~180 deg right) while its
  own plan (position.y) turned hard LEFT (-8 m at 10 m, -32 m at 20 m) and desireState left = 1.0; again at +8.4 s right after
  he re-signalled (wheel 250 deg right). Both flips came ~0.3-0.5 s after the left desire reached the model. Nothing in FM
  added to it. He took over and did the left by hand (--1 +10.9 s). Idea (not built): at crawl speed with a turn desire, drop
  the part of the request that steers against both the desire and the model's own planned path.
- **Bookmark --3 +6.7 s (11:09:30), harsh slowdown:** at 49 mph a car appeared ~90 m ahead doing ~19 mph (camera and radar
  agreed; it was accelerating, 30 mph 4 s later). The model's own (e2e) accel wanted only -0.2..-0.74 m/s^2; the lead MPC
  (OP MPC, aggressive) planned -1.8 m/s^2 within 0.5 s of first seeing it (src lead1/lead0, min of sources), easing after
  ~1.5 s. Not from today's changes (planner side; settings unchanged). Ideas (not built): soften the onset for a new far
  lead with a long time-to-collision; compare with Default MPC by replay (`lead.py --replay`).

## Dec 4 11:26 drive `00000141` (first on `12a5e0c7`: Catch Creeping on, Keep Straight off, Turn Lead off, Settle on)

- **11:27:34 right (--1 +17..+35 s), 'started way early, went up the curb':** right blinker at 21 mph behind a slowing car;
  at 5.5 -> 1.6 mph (+20.5..+21.5 s, car 9.5-11.5 m ahead still moving 2-3 m/s) Chronos asked 0.04 -> 0.46 1/m and the wheel
  wound to full right lock (-490 deg) while the truck stopped ~9 m behind the car; Frankie pushed it back left (2-6 Nm), cancelled
  and re-signalled; the turn then went in on the model's request (r 1.9 m asked at a crawl). Queue Guard couldn't hold: the
  car ahead was moving until the wheel was already 400+ deg in, then stopped 9-9.6 m away (stopped rule needs < 8 m).
- **11:27:05 left (--1 +1..+6 s), 'too wide at first, corrected last second':** model wound in to 0.086 (wheel 230 deg), eased
  to 0.073 (196 deg) mid-turn, then tightened to 0.130 (334 deg). Chronos's own dip-and-tighten; nothing FM added.
- Pattern today: 3 of the bad moments are Chronos at a crawl (< ~5 mph): 09:37 queue creep (hard left), 11:07:27
  wrong-way right at a pull-away, 11:27:34 full lock while stopping. Proposed (not built): a crawl-speed steering limit, the
  request may only wind in at so much curvature per metre travelled (no winding to full lock while stopped), off by default.

## Dec 4 midday: `00000142` bookmarks and Follow the Plan in Turns (`fm-sync/angle-turn-fixes` `58daffc9`)

- Calmer Crawl-Speed Steering (`FM_LowSpeedCurvatureFloor`) was off all of Dec 4 until Frankie switched it on mid-drive in
  `00000142` (route start 0, live 1). It only acts under 5.6 mph. Estimate (logged requests x max(v,1)^2/max(v,2.5)^2):
  crawl wind-ups ~490 -> ~220-260 deg.
- `00000142` --4 +21.5 s (11:43:24 R, 'didn't want to start'): Chronos asked ~r 47 m behind a turning car; he pushed it in.
  --4 +51.0 s (11:43:54 R, 'cut in too tight'): the turn desire came at 18 mph (Lane Turn Desire < 20 mph) and the request
  went 0 -> 0.10 1/m in 2 s, ~1 s before the plan curved.
- Plan vs request, 19 openpilot turns Dec 4 (`/tmp/fmwork/plan_vs_action.py`): in the 12 he corrected the plan's own curve
  0.3 s ahead tracked what he drove 3x better (0.011 vs 0.034 1/m); caveat: the plan partly follows the truck.
- Built **Follow the Plan in Turns** (`FM_TurnFollowPlan`, off): request kept within 20% + 0.01 of the plan's curve in blinker
  turns under 15-20 mph. Replay (`/tmp/fmwork/fp_replay.py`): corrected turns' error 0.029 -> 0.020, none worse. Unverified
  on the truck. Install needs a reboot while parked (a staged update is dropped after a drive: re-SIGHUP updated first).

## Map project (started Dec 3, offline only, `tools/fm/map_research/`)

- **Scope (Frankie, Dec 3):** map data for intersection turns and suburban streets; highway curves are fine. Rules he
  set (with two diagrams): left turn onto a multi-lane road -> the nearest lane *going the new direction* (just past
  the median / yellow line), never oncoming, never wide into the middle/right lanes; right turn -> the right lane;
  unmarked two-way road -> the map's two-way flag + visible road edges, aim within the right half of the usable road
  with clearance from parked cars and curbs, **all the time on those roads, not only after turns**.
- **Paid maps: set aside.** Lane-level HD maps (HERE HD Live, TomTom Orbis Lane Model, Mobileye, Ushr) are carmaker
  contracts. HERE Map Attributes API (ADAS curvature/slope, lane counts) is self-serve, but HERE's platform terms (2020
  text; current wording unconfirmed) bar use with systems that control steering/speed, and caching past 30 days: offline
  research only. Its curvature mostly helps highway curves (out of scope). Google's terms bar vehicle control.
- **OSM data:** Geofabrik Illinois extract `~/fm-maps/osm/illinois-latest.osm.pbf` (Dec 3), roads in the Dec 1-3
  drives' box `~/fm-maps/roads_dec.pkl` (95k ways). pip install was blocked by the permission check, so `osm_roads.py`
  reads the .pbf with protobuf (17 s). The old Nav Assist map (Protomaps, `fm-dev-nav-settle`) kept only names/types.
- **Coverage on the roads driven Dec 1-3 (89.5 km GPS-matched, 0.6 km unmatched; u-blox 10 Hz, ~1.9 m):** secondary
  31.5 km: lanes 71%, lanes:forward/backward 54%, turn:lanes 41%; tertiary 17.0 km: 76% / 72% / 30%; residential
  18.4 km: two-way 98%, lanes 16% (one lane each way is the default anyway); primary is mapped as one-way pairs (divided),
  lanes 99%. **No parking, width or lane_markings tags anywhere**: clearance from parked cars must come from sensors.
- **Unmarked two-way roads (no near line at 30%, both road edges sure, 3.2 km, almost all residential):** with
  openpilot steering the truck already sits right of the middle: position across the edge-to-edge width p10/50/90
  0.54/0.65/0.71 (0.5 = middle), in the right half 95%, median width 6.1 m (truck center ~0.9 m right of the middle;
  the middle of the right half is 0.75, which leaves ~0.5 m to the right edge on a 6.1 m road).
- **Landing after turns onto multi-lane roads (`landing.py`; lane from openpilot's right road edge and Rivian's near
  lines 45-75 m past the turn; Rivian double yellow on the left = leftmost lane, dashed white on the left = a lane to
  the left):** openpilot steering, OSM 2+ lanes our way. Right turns 5 of 7 into the right lane; **both right turns
  onto County Farm Road landed in the left lane** (12-01 18:23:57, 12-02 10:25:11 CST: Rivian left line double yellow,
  right edge 4.2-4.3 m); North County Farm Road 12-02 12:44:05 was right. Both are the right from East Schick Road onto
  County Farm Road southbound. Left turns 3 of 4 into the left lane (Army Trail 12-01 18:26:19, Geneva 12-02 10:34:56,
  North Gary 12-02 12:15:50); **the left from North County Farm Road onto Army Trail westbound landed in the right
  lane** (12-02 12:45:29: Rivian and openpilot both show a lane to the left, right edge 1.5 m; Rivian's right line
  reads solid with yellow/no color flickering, i.e. the curb line, not a center line). None looked oncoming.
  (A first pass also flagged 12-02 09:33:26; that was Leeward Lane -> Bayside Drive, then a right onto Army Trail into
  the right lane: `landing.py` now skips a turn with another inside its landing window.) **Frankie confirmed (Dec 3): all three
  are wrong** (County Farm southbound after the right from Schick should be the right lane; Army Trail westbound after
  the left from North County Farm should be the left lane). So 8 of 11 openpilot landings on 2+ lane roads were right,
  3 wrong, and OSM had both roads' lane counts (2 each way).
- **Next:** Frankie confirms those four turns; then design (not built): Nav Assist's road matching back from
  `fm-dev-nav-settle` with a full-tag OSM file, a landing target from the turned-onto road's lanes (Settle After Turn's
  aim, closed-loop on Rivian's line colors), and a keep-right offset on unmarked two-way roads. Everything off by default.

## Rivian data on the red panda's buses (Dec 2-3, `tools/fm/canmap.py`, scripts in `tools/fm/rivian_research/`)

From Dec 2's 102 segments (routes `00000114`-`0000011d`, red panda on USB; `~/fm-logs/dec2-notes.md` has Frankie's
moments; comma clock UTC, CST = -6 h). Frankie wants these for steering (Dec 2): camera data, the ACM's lane request,
park-assist ultrasonics. Found so far (correlation, not yet scaled):
- **Sensor suite (Gen 1 R1S, Frankie Dec 3):** 12 ultrasonics, 5 radars (front-center Mando long range on HS
  `0x500`-`0x51f`; 4 corner radars, raw data not found, blind-spot result in `0x350`), 10 exterior cameras (2 in the
  windshield Mobileye EyeQ4 housing, whose output is what front-object carries; front bumper, rear bumper, 2 front
  wheel wells facing back, 2 per mirror facing forward and side/back; video only, not on CAN; an 11th, interior DMS
  camera is disabled). The radars leave a wedge straight out each side of the cabin unseen (fixed on Gen 2); Frankie
  thinks blind-spot monitoring fuses the mirror cameras. Test: a car alongside for several seconds, does `0x350` hold?
- **Ultrasonics (all 12 mapped, Dec 3):** park-assist `0x636`-`0x639`, 50 Hz, bytes 2/4/6 each a distance, **2 cm
  per step, 255 = nothing** (~5 m). Frankie's codes: F/R + D (driver, left)/P (passenger, right) + S side/C corner/M
  middle; his diagram is `~/fm-logs/diagrams/ultrasonic_codes_frankie.jpg`. Each message walks along one half bumper:
  | | byte 2 | byte 4 | byte 6 |
  |---|---|---|---|
  | `0x639` front driver | FDS | FDC | FDM |
  | `0x638` front passenger | FPM | FPC | FPS |
  | `0x636` rear driver | RDM | RDC | RDS |
  | `0x637` rear passenger | RPS | RPC | RPM |
  From 29 laser readings to the garage walls (routes `0000012e`-`00000133`, 09:56-10:10 CST; the comma went offroad
  between batches, so each batch uses its parked stretch; `rivian_research/us_dec3.py`), confirmed by Frankie's body
  blanking each sensor (255) as he held the laser to it. Middles agree within 2 cm (8 readings), rear corners within
  2 cm; front corners read 0.15-0.36 m short of the laser (their cone finds the wall at a shorter slant), sides
  -0.21 to +0.45 m (nearest thing in a wide cone). **Correction:** Dec 2 had `638[2]`/`639[6]` as the front corners
  and `638[4]`/`639[4]` as the inner pair; it is the other way round (the "inner pair reads 0.1 m more" was the
  corners). Bytes 0/1 = checksum/counter; bytes 3/5/7 bit 7 = a per-sensor flag (on 55-80%): set on every no-return
  (255) reading and on ~half the readings with a distance (47.4% per an outside reviewer's check, ~45-60% here), so it
  doesn't mark a usable return; `0x639`'s low bits hold constants 18/12/6.
- **Front-object camera:** `0x240` **yaw rate = s12 Motorola from bit 145** (bits 145-156), **~1.06e-3 rad/s per step
  (~0.061 deg/s, likely 1/16 deg/s), positive right** (r -0.990 vs the comma's gyro, route `00000123`). **Vehicle speed
  = u11 from bit 157** (bits 157-167), **0.0625 m/s per step** (p95 error 0.19 m/s vs vEgo, Dec 3). Corrected Dec 3
  after an outside reviewer's note: the earlier "s16 from bit 146, ~3.2e-5 rad/s" read included the speed field's top
  bits (157-161; 157-158 are zero, so it still correlated).
  **Integrity check on the 64-byte front-object frames (`0x2a3`, `0x225`, `0x210` checked, 900/900):** AUTOSAR E2E
  Profile 4 header: bytes 0-1 length (64), bytes 2-3 16-bit counter, bytes 4-7 data ID = the CAN ID, bytes 8-11
  CRC-32/AUTOSAR (poly 0xF4ACFB13, reflected) over bytes 0-7 + 12-63. A live reader should drop frames that fail it
  or repeat/skip the counter. (Original 0x240 note follows.) It was first read as yaw r 0.90 vs v x curvature from the
  steering angle. It first looked like lane offset (r -0.79) only
  because offset and yaw move together in lane changes; a right turn into the far lane (10:24:55, route `00000116`)
  showed it. Rivian's lane geometry itself is not found yet. **`0x2a3` is a lane-line slot:** Motorola bits 191-194 =
  line detected (0 none, 8-9 a line; matches Frankie's marked/unmarked stretches on route `00000114` exactly), bits
  107-117 steady per line (an ID or the line type); with the flag set, s8 Motorola from bit 298 follows both lines' bend
  37 m ahead (r 0.70: heading/curvature?) and u7 from bit 122 the near left line (r 0.60: offset?). `0x2a4` looks like a
  second slot (weaker), `0x2a2` never flagged on Dec 2. Next: references as per-line offset/heading/curvature from
  openpilot's lane-line points, slots masked by their flag. Float32 decoding tested and ruled out.
- **Dec 3 stock Highway Assist (openpilot off):** route `00000125` 08:19-08:21 (4 episodes, ~90 s) and route
  `00000128` 08:41-08:47 (5 episodes, ~5 min, requests up to +-11 deg; ended by switching the comma offroad). No
  EPAS_EacErrorCode; wheel follows the ACM's 0x110 request (median 0.1 deg, p95 0.2-0.4); primary rack 0x390
  EacStatus 2 (active) while the **front-object rack reports 3 (standby)** throughout, the same pattern FM's own angle
  steering produced on route `00000123`. The red panda passed front-object through in both routes (bus 4 = bus 6
  counts): Highway Assist with the red panda intercepting is untested. Analysis script: `tools/fm/rivian_research/hwa.py`.
- **Lane curvature found (route `00000128`):** `0x2a3` s12 Motorola from bit 300 tracks the ACM's 0x110 request at
  r -0.96 (s12 from bit 148: r 0.86 vs openpilot's lane center 37 m ahead; `0x225` s8 Intel from bit 200 r -0.83). On a
  highway curvature, yaw and steering move together, so separate line curvature from ego turning next (lane changes on
  curves, curve onsets).
- **Lane curvature decoded:** `0x2a3` s12 Motorola from bit 300 = the lane's curvature, ~2.3e-6 1/m per step,
  positive right (raw 1000 ~ 440 m radius). On highway routes `00000125`/`00000128` r -0.97 vs openpilot's lane-center
  curvature (quadratic through its lane points at 0/7/19/37 m), and in `00000125` it beats ego curvature (0.97 vs 0.80),
  so it is road, not ego. City routes: r 0.0-0.67, with values near +-1600 (3.7% of flagged samples): the field's range
  ends around a 220 m radius, so tight town curves saturate or read invalid. Scale rests on openpilot's lane fit (~10%).
  **Correction (Dec 9):** read as the full s15 from bit 145/297 (table below), the field tracks curves to about an 80 m
  radius and reads ~0 below 50 m; the 220 m limit was an artifact of reading 12 of the 15 bits. An undetected line
  keeps its old values.
- **Lane lines decoded (Dec 3 afternoon, Dec 2-3 drives, `rivian_research/lanes.py`):** front-object `0x2a3` (33 Hz,
  64 bytes) carries the **left line** (record A) and the **right line** (record B) from the windshield camera. Motorola
  bit numbers in the 64-byte frame; checked against openpilot's near lines (cubic through its points at 0/7/19/37 m,
  y positive right) where the model is confident (prob > 0.5) and above 5 m/s, ~48k samples:
  | Field | Left | Right | Scale | r vs openpilot |
  |---|---|---|---|---|
  | detected | bits 190-191 | bits 390-391 | 1 = line seen | 0.78 / 0.80 vs line prob |
  | offset (c0) | s10 from 121 | s10 from 273 | ~0.01 m, positive right | 0.76 / 0.87 |
  | heading (c1) | s7 from 137 | s7 from 289 | ~1e-3 rad | 0.62 / 0.71 |
  | curvature | s15 from 145 | s15 from 297 | ~2.1-2.3e-6 1/m, positive right | 0.94 / 0.94 |
  | view range? | u7 from 217 | u7 from 409 | m? (median 48, p10-p90 27-76) | 0.72 vs speed |
  | quality? | u6 from 194 | u5 from 403 | | 0.59 / 0.46 vs line prob |
  Bits 144/296 are a separate flag (not the curvature's sign); bits 168-183/344-359 unknown (r 0.3 vs openpilot's
  c3, which is noisy). Offset scale: **0.01 m** best fits (highway route `00000128` above 20 m/s: Rivian lane 3.57 m
  median, p90 3.70, i.e. standard 12 ft lanes; openpilot says 3.20 m). In 4 lane changes (route `00000128` 08:43:42,
  08:44:20, 08:45:52; route `00000123` 08:15:12, Frankie's times) the crossed line moves ~11% more in Rivian's
  units than in openpilot's (e.g. 08:15: +1.45 -> -2.11 vs +1.55 -> -1.66), so either Rivian's scale is ~0.009 or
  openpilot's lines sit ~10% too close together; the lane widths favor the latter. A gyro-integration check of the
  truck's own sideways travel was too bias-sensitive to decide (dropped). Rivian's lane
  center sits ~0.25 m left of openpilot's, **a fixed offset of Rivian's frame, not a real position**: the gap is the
  same while stock Highway Assist steers on Rivian's own lines (routes `00000125`/`00000128`: Rivian -0.19/-0.23 m,
  openpilot +0.05/+0.03) as while openpilot drives (Blendful, camera offset 0.02 m, which shifts the model's lines
  only 2 cm); after removing that, the two
  centers agree within 0.03 m median (p90 0.08) and Rivian's **lags openpilot's by ~0.25 s** (r 0.85 -> 0.945).
  *Corrected Dec 9 (FMPilot Tuner `lanes.py`, 96 min of Dec 1-9 drives, Rivian lanes decoded from bus-4 CAN):* with
  slow wander filtered out, Rivian is only ~0.05 s behind openpilot (match flat 0-0.1 s), and both trail the truck's
  gyro-measured motion by ~0.15 s; the 0.25 s above was likely the unfiltered comparison.
  **`0x2a4` (partial):** same layout without the quality field, flags set ~59%; the next boundaries out, matched
  against openpilot's outer lines and road edges (`rivian_research/outer.py` caches them) on the Dec 3 drives. The
  side is fixed per slot, so read the offset as unsigned u10 (s10 wraps past +-5.12 m): **slot A = next line out on
  the left**, (u10 from 121 - 1024) x 0.01 m, median -5.41 m, r 0.59 vs openpilot's far-left line (-4.49); **slot B =
  next boundary on the right**, u10 from 273 x 0.01 m, median +4.8 m, r 0.68 vs the right road edge and 0.43 vs the
  far-right line (bit 270 set: a close right edge, median +2.6 m, r 0.78 vs the edge). Bits 104-119 / 256-271 look
  like track IDs. Curvature fields follow the road (r 0.63 / 0.46). Too loose to rely on yet; `0x2a2` never flags. This supersedes the "`0x2a3` lane-line slot" bullet above (its "u7 from
  bit 122" is the left offset; "s8 from bit 298" the right curvature).
- **Line type, color and road edges (Dec 3, `rivian_research/linetype.py`):** each line record in `0x2a3`/`0x2a4`
  has a **type u3 from bit 117 / 269** and a **color u2 from bit 166 / 342** (slot A / B). Labels inferred, not yet
  checked on video: near lines with another lane beyond them (openpilot's outer line > 0.6, edge > 2.5 m out) are
  type 0 (75-79%); lines with the road edge right behind them are type 1 (95-98%). Left near line: type 0 color 1
  (dashed white) 35%, **type 4 color 2 (double yellow) 35% at town speeds**, type 1 color 2 (solid yellow, highway
  left edge) 4%; right near line: dashed white 59%, solid white 19%. So: type 0 dashed, 1 solid, 4 double, 5 rare
  (Botts' dots or dashed-solid?), 7 undecided?; color 1 white, 2 yellow, 0 none. **Road edges:** `0x2a4` entries with
  color 0 are edges; slot B type 2 color 0 = the right road edge/curb, offset median +2.95 m, **r 0.91 vs openpilot's
  right road edge** (median +3.03); slot B type 3 color 0 also follows the edge (r 0.78) but with a different offset
  (+0.47 m median; barrier? other encoding?); the left edge is weaker (slot A type 2 color 0, r 0.53). Type 3 never
  appears in `0x2a3`.
  **Checked on video by Frankie (Dec 3):** 08:07:13 (route `00000123`) left double yellow, right dashed white: both
  match. 08:13:52-57, middle lane: near lines dashed white both sides (match); far left solid yellow at the road edge
  (match), then a new turn lane opens by 08:13:54 and Rivian's far left goes undecided at :55 and dashed white at :57
  (match). 08:18:01: left solid yellow (match), then a narrow shoulder and grass median: Rivian's far left is type 3,
  color none, -3.24 m (the edge). 08:42:43 (route `00000128`): right solid white (match), shoulder, then a barrier
  wall: Rivian's far right is type 3, color none, +3.23 m; near left dashed white (match); the next line left is
  solid yellow with a barrier, Rivian says yellow but dashed (one miss): over 08:42:30-49 that far line
  stays yellow but flips between dashed and solid every few seconds, so far-line type is unreliable (near lines held). So **type 3 color 0 = road edge (barrier,
  grass)**; type 2 color 0 is also an edge (curb?); type 5 seen on a right line at 08:18:01 (not described).
- **Highway Assist geofence: not found on the logged buses (Dec 3).** Frankie's clip `1000088021.mp4` (his
  `20261203_082038`) shows the gray "available" icon blink off ~0.2 s at ~08:20:39.7 (comma clock) and turn blue at
  ~08:20:41.5. No bit on buses 0/1/2/4/5/6 blinks with it (only single-frame radar noise), and no byte takes a new
  value then that isn't speed/odometry. Town-vs-expressway search on route `00000123`: ACM `0x120` changes
  (`ACM_lkaSymbolState` 1 -> 2, `ACM_lkaLaneRecogState` 0 -> 3) but that's lane recognition, i.e. vision; ACM `0x100`
  feature state reads 0 (standby) both in town and with the icon showing, so the ACM doesn't broadcast availability on
  primary. A front-object ACM-side bit (`0x5c3` byte 6 bit 4, also `0x5c2` byte 38 bit 4) switched on at 08:17:17 just
  after the highway ramp, but it was off for most of route `00000128` while Highway Assist was engaged and on during
  some town drives: not the geofence (meaning unknown). Likely the map/geofence reaches the ACM and the cluster over a
  network we don't log (Ethernet from the infotainment). Frankie's theory (Mobileye-side lane-level maps unused) is
  untested; the only map-derived signal found on CAN is the "curve ahead" notice (`0x26d`).
- **Map-data search on HS (Dec 3, `rivian_research/mapref.py`, `mapsearch.py`): nothing map-fed found.** References:
  sunnypilot's OpenStreetMap data (`liveMapDataSP`: speed limit, road name, cached as `map.npz`) and the road's
  curvature 3/6/10 s ahead (0x2a3 curvature at t + T). `0x266`-`0x26f` (16.6 Hz) are the ACM's screen graphics:
  `0x266`/`0x268` carry the lane curvature now (r 0.93-0.95; ahead only 0.53-0.73, so camera, not map). Every HS
  message bit-searched: no field follows the curvature ahead better than the curvature now; `0x235`/`0x204` touched
  the OSM limit (r 0.66-0.76) but OSM only had limits on I-290 (55, a short 60 stretch), so that's one stretch, not a
  limit field; `0x131a` "road class" r 0.58 is speed. **The `0x26d` byte 3 bits 6-7 "curve ahead" reading is
  doubtful:** value 2 occurs 8261 times on Dec 3, in town and even stopped (route `00000127` at 0 mph), so it is a
  general notice state; 08:43:43 matched one notice. The rest of `0x26d` is notice flags (byte 2 bits 0-1 counter).
- **Speed-limit display (Dec 11): `0x370` `ACM_tsrCmd` byte 3 = shown limit in dash units (0 = none).** Camera sign
  recognition: changes as the truck passes the sign (video-checked), drops to 0 for seconds mid-road; no earlier copy
  found on any logged bus. Details in the Dec 11 (late night) section above.
- **Same road, day vs night (Dec 3, `rivian_research/night_vs_day.py`):** I-290 this morning (routes `00000124`-
  `00000126`, `00000128`, 8.8 min calm, Highway Assist steering much of it) vs tonight 17:07-17:24 after sunset (route
  `00000138`--41..57, 16.7 min, openpilot steering). Lines seen ~100% by both systems day and night; flicker <= ~3/min
  either way. Lane-width jitter (the truck's own motion cancels, so measurement noise), 0.5 s change std: above 56 mph
  openpilot 5.9 cm day vs 5.8 night, Rivian 6.9 vs 5.4; 45-56 mph equal (6.6-6.9 vs 6.7). Per-line jitter above
  56 mph dropped more (Rivian 7.4-7.7 -> 4.7-4.8 cm, openpilot 6.7 -> 4.5-4.9) but that includes the truck's motion
  (different steering, traffic). So the camera's lines are about the same at night, Rivian's slightly steadier at
  highway speed; Frankie's steadier screen is not explained by line detection alone (objects untested).
- **Line labels and cars, same road day vs night (Dec 3, `rivian_research/night_types.py`, same sets as above):**
  near lines' type flips per minute about halve at night (left 5.1 -> 2.3, right 4.7 -> 2.8), right line "undecided"
  2.8% -> 1.4%, and the **right line misread as yellow (seams, crack sealer) 4.9% -> 0.7%** (next-out right 16.4% ->
  3.6%). But the **solid left edge line flips yellow <-> white at night** (6.7 color flips/min vs 0.6; 95 of 112 on
  the solid line; tonight the left line was solid yellow 27% of the time, solid white 7%): headlight color. Next-out
  lines stay noisy day and night (9-19 flips/min). Cars: held tracks last longer (median 4.5 vs 3.8 s), lateral jitter
  2.6 vs 3.5 cm, distance jitter 0.59 vs 0.66% of range. Matches Frankie's "steadier screen at night"; caveats:
  opposite directions, evening traffic, 9 vs 17 min. For the parked left-yellow idea: smooth color over seconds.
- **Phantom lane on the Rivian screen (Dec 3 17:15:43 bookmark, route `00000138`--48, Eisenhower Expressway):**
  Frankie saw the screen draw a lane right of his solid right line where a construction barrier sits. From ~16 s
  before the bookmark the camera reported the solid white right line at ~+1.2 m and a no-color edge (the barrier) at
  ~+1.8 m in `0x2a4`, no line beyond; openpilot agreed (far-right line prob ~0.01, edge +1.7-1.9 m). A real lane
  (solid white ~+4.6 m) ended ~19 s before. So the drawn lane didn't come from the camera's lane data: map/nav data
  or screen memory. The ACM's screen messages `0x268` (byte 1 bits 5-6, byte 2 bits 1-3), `0x26e`, `0x26f` changed
  when the barrier began; their meaning needs a screen video at a similar spot.
- **Dark vs day (Dec 3, `rivian_research/dark.py`; dark = Dec 1 17:41-18:55, routes `0000010e`-`00000113`, 16 min calm;
  day = Dec 2 before 16:00 + Dec 3 morning, 67 min):** the gap between the two cameras does not grow in the dark:
  "only Rivian sees the line" 11-22% in both, "only openpilot" 0-3% in both. Left line about the same day and night
  for both (27-45 mph: openpilot > 0.7 69% dark vs 71% day; Rivian 88% vs 87%). **Right line drops for both at night**
  (27-45 mph: openpilot 27% vs 56%, Rivian 39% vs 71%), likely the roads (town streets with curbs) as much as the dark.
  Where both see both lines, the centers sit 0.09 m further apart at night (-0.36 vs -0.27 m) and wander more (p90
  0.11-0.14 vs 0.06-0.08 m). Different roads day vs night and only 1.9 min dark above 45 mph: a same-road night drive
  (e.g. the Dec 3 commute) would separate darkness from road type.
- **Yellow line as a road edge (Dec 3, `rivian_research/yellow_edge.py`, Dec 2-3, 67 min above 20 mph):** replayed
  sunnypilot's Road Edge Lane Change detector (`relc.py`) on the logged model vs Rivian's line color. Left near line
  yellow 25 min (37%): **double yellow 20.8 min, relc blocks a left lane change only 3% of it** (two-way town roads at
  ~38 mph: the model sees the oncoming lane as road), solid yellow 1.9 min (relc 58%), dashed yellow 0.4 min. Right:
  solid white with a Rivian road edge 1.5-4.5 m beyond: 4.5 min, relc already blocks 90%, so little to add. relc's
  possible false blocks (Rivian: dashed white with a lane beyond): 0.0 min left, 0.4 of 30.6 min right. **Right near
  line read yellow 4 min (6%)**, unexplained (expected ~never in the US): longest Dec 3 08:18:19 (route
  `00000123`--21, 13 s, 46 mph): Frankie on video: a dashed white line with a dark crack-sealer strip along it, read
  as solid yellow; so right-side color is unreliable. **Parked (Frankie, Dec 3)** candidate feature (not built, off by
  default; use only a left double yellow or one held a few seconds, never right-side color): block a left lane change (and guard like an edge in Lane Guard) at a
  left solid/double yellow; needs FM Pilot to read front-object `0x2a3` on the comma.
- **Which camera places the truck in its lane better (Dec 9, FMPilot Tuner `~/fmpilot_tuner/fmtuner/lanes.py`,
  DECISIONS #25-26 there):** the Dec 3 work checked Rivian against openpilot, so openpilot was the reference by
  construction; it never measured accuracy. The tuner now does, without ground truth: over each 2 s the truck's
  sideways motion follows from the gyro (start position, heading and road curve refitted per window, which removes
  the bias that sank the Dec 3 gyro attempt), and a better source follows it more closely. 96 min with both valid
  (Dec 1-9; Chronos, CCM, SCM, OPM16D): Rivian follows the motion better in 78 % of 3764 paired windows (residual 0.9 vs
  1.2 cm, lane-width wobble 2.8 vs 3.5 cm), sees both lines more often while openpilot steers (53 % vs 41 %), and reads
  lanes 12.5 % wider (3.42 vs 3.05 m; the Dec 3 highway check already put Rivian at a standard 12 ft lane). Real
  disagreements (> 0.3 m for 0.5 s, not near a blinker): 2 per 10 min, mostly Rivian taking a far line (its lane 4.4-5 m
  wide) or stopped in a queue. The motion check scores short-term noise, not slow bias; the width question needs a
  tape-measured lane. Frankie's call (Dec 9): the comma stays the primary lane source in the tuner, Rivian the backup,
  every result tagged by the model driving.
- **Rivian's lanes as a fallback (Dec 3, `rivian_research/fallback.py`, Dec 2-3 drives, 70 min of calm driving: > 5 m/s,
  no blinker, |steer| < 30 deg):** where openpilot is confident in a line, Rivian flags it 97-99% of the time (the
  reverse, Rivian missing a line openpilot is sure of: 1-3%). Where openpilot **lost** a line (prob < 0.3: left 10.8
  min, right 23.5 min, mostly town), Rivian saw it only **26-28%** of the time, so mostly neither sees one (unmarked
  road, curbs). When Rivian alone sees it, the line looks real: lane width plausible 96-98%, offsets in the normal
  place (left -1.94 m, right +1.53 m vs -1.97/+1.44 when both agree), few jumps (0.4% of samples), and the other line
  agrees with openpilot to 0.04-0.05 m. Gain: ~9 min of 70 (left 171 s, right 391 s), mostly right lines in town at
  19-31 mph; on the highway openpilot rarely loses a line (left 53 s, Rivian had 93%; right 64 s, 41%). Not checked
  against ground truth; Rivian runs ~0.25 s behind (Dec 9: ~0.05 s, see above). Longest examples: Dec 2 09:23:55 (route `00000114`--3, right,
  15 s), 16:10:48 (`0000011d`--6), 15:47:17 (`0000011b`--8). Verdict: a modest town-only gain; not worth a feature
  unless Frankie sees Lane Guard/Blendful drop out there.
- **Object list decoded (Dec 3 afternoon, all Dec 3 drives `00000123`-`00000129`, `rivian_research/objrec.py`):**
  the Mando radar's 32 tracks are on HS `0x500`-`0x51f` (opendbc `rivian_mando_front_radar_generated.dbc`; liveTracks
  isn't logged, so decode bus 1). Front-object **`0x225`-`0x22b` carry 14 object records** of 26 bytes, 2 per message
  (bytes 12-37, 38-63), from the windshield camera (Mobileye). Motorola bit numbers within the record:
  | Field | Bits | Scale | Check |
  |---|---|---|---|
  | distance | u11 from bit 7 | 0.0519 m - 0.29 m | slot 0 vs openpilot's radar lead: 88% of 32k samples within 10%, residual 1.2 m |
  | lateral | s9 from bit 25 | 0.05 m, **positive right** | r -0.96 vs radar yRel on 17.6k clean pairs; bins match to ~0.1-0.2 m out to +-4.5 m |
  | speed over ground | **s10** from bit 48 | 0.05 m/s + 2.55 m/s | r 0.999 vs radar vRel + vEgo; signed: stopped leads read raw -48 (0.15 m/s), oncoming negative; read unsigned it is ~51 m/s below 3 m/s (corrected Dec 3 from the Angle Turn Features session, checked vs `radarState.leadOne` on Dec 2-3) |
  Relative speed = record speed - vEgo. **Lateral velocity = s9 from bit 59, ~0.05 m/s per step, zero at raw ~-12,
  positive right** (r 0.80 vs the record's own lateral motion over 735 tracked runs, peak at zero lag). **No heading /
  yaw field (Dec 3, `rivian_research/objheading.py`, asked for via Angle Turn Features for the 09:28:24 SUV pull-out,
  route `00000129`--40):** nothing in the record leads lateral motion (best for lateral velocity 1 s ahead is the
  same s9@59, r 0.50, falling with lag); s12 from 88 / 102 are bearing (r 0.90 vs atan2(y, d), 80-83% explained
  with 1/d: left/right edge angles), s12 from 166 bearing-like (r 0.82), u11 from 136 counts up ~36/s for every object
  (track age). For the SUV (slot 4, +26 to +30 s): y 3.4 -> 3.2 m, lateral velocity raw -15 to -18 (about -0.2 m/s),
  steady, no warning before Frankie braked at +30.5. Fields are separated by
  always-zero bits; byte 25 is a counter shared by all records. **Correction:** the Dec 3 morning scale (0.045 m) was
  wrong; its r 1.0 came from pairing by distance itself (a time-shifted radar control matched as often). Slot 0 is
  usually the in-path lead.
- **`0x210`-`0x217` = the 32 Mando radar tracks relayed** onto front-object, 4 x 12-byte records per message (bytes
  12-59), record k = track `0x500`+k: record bytes 2-5 = radar bytes 2-5, record bytes 8-9 = radar bytes 6-7 (so
  distance, azimuth, state, mode and rel. speed decode as in the DBC, shifted). Added: record byte 0 high nibble
  (0-15, mostly 0, decays like an age or count), byte 6-7 a signed ~10-bit value, bytes 10-11 unknown; none matched
  lateral velocity, acceleration or the camera slots. The radar's own checksum/counter (bytes 0-1) are dropped.
- Frankie's driver-screen videos (Dec 3, 08:04-08:21, cars by lane) are in `~/fm-logs/video-dec3/`; comma clock =
  video clock - 1.0 s (+-0.5), pinned by the hands-on notice.
- **Object records vs the driver screen (Dec 3, route `00000125`):** cluster annotations for 91 frames (1/s, videos
  `1000088019-21`, Highway Assist) in `~/fm-logs/video-dec3/cluster_annotations.csv` (per car: lane E/L1/R1, order,
  blue/gray, pixel x,y). Screen draws at most 8 cars, only lanes E, L1, R1; blue = closest in ego lane. Records hold an
  object in 4-7 of 14 slots (more than drawn; some 50-85 m out). Record distance: 11 bits from record bit 7 (scale corrected above). Slot 0 is not always the lead (it held a car being passed at 5 -> 2.7 m). Lateral is now decoded from
  radar pairs (above); the screen lanes have not been checked against it yet.
  `tools/fm/rivian_research/slots_at_video.py` prints screen cars next to records per second.
- **HS object lists / corner radars (Dec 3):** survey of every logged bus for track-like blocks. HS `0x238`-`0x255` is
  the ACM's screen object list: 10 objects x 3 messages, filled in order (object 1 96% of the time, object 10 5.5%).
  Object 1 = the lead: distance u11 Motorola from bit 23 of the first message, ~0.1 m/step + ~1.7 m (r 0.95 vs
  openpilot's radar lead, 0.96 vs the model lead), lateral s10 from bit 37, ~-0.015 m/step (positive right, r -0.72).
  Distance is unsigned and never below ~2 m, and blind-spot moments don't add objects beside the truck on the left
  (7% vs 7%; right 19% vs 9%, cars just ahead in the next lane): front objects only, no corner-radar tracks. HS
  `0x280`-`0x29d` (also 10 x 3) fills only below ~6 mph (1% of the time; parking objects?). Note `0x23c`/`0x23d`
  (notices, below) sit inside this block. The four corner radars' tracks are not on buses 0/1/2/4/5/6; only Rivian's
  blind-spot flags (`BSM_BlindSpotIndicator_Fwd`, park-assist) reach openpilot.
- **Car alongside, then cut in (Dec 3 17:01:04, route `00000138`--33/34, 9-16 mph, Frankie):** Rivian's blind-spot
  flag stayed off the whole 30 s. **The flag is never on below 15 mph** on Dec 2-3 + tonight (0% at 0-15 mph over
  ~60 min; 9% at 15-20, 14-26% above), so in slow traffic openpilot gets no blind-spot information. The front radar
  and camera lost the car from -9 to -1 s (beside the truck); the left side ultrasonics caught it passing forward
  (rear-left side `636[6]` 2.3 m at -3.0..-2.5 s, front-left side `639[2]` 2.1-2.2 m at -2.0..-1.0 s); the camera
  picked it up at -0 s, 2.6 m ahead, 3.6 m left. No corner-radar track data on any logged bus; park-assist `0x346`
  reacted from -4.5 s but is active mostly when stopped (19% of all time, 2.4% while moving) and doesn't follow the
  blind-spot flags: park-assist processing, not radar.
- **Driver notices on HS (comma bus 1), Dec 3:** "Keep hands on the wheel" = `0x23c` byte 6 bits 1-2 (on once for
  1.0 s at 08:19:58.8 during a Highway Assist lane change, route `00000125`; Frankie's phone clock ~1.07 s ahead; never
  set in `00000128`). The ACM's documented 0x120 hands-off fields stayed 0, as on Nov 17. **"Curve ahead" = `0x26d`
  byte 3 bits 6-7 (2 shown, 1 normal):** on 08:43:43, 7 s before the big curve began and before it was visible (Frankie),
  off 08:44:06 exactly when a lane merged from the left (openpilot's left road edge -3.9 -> -6.1 m), route `00000128`.
  So Rivian warns ahead from map data; the camera curvature in `0x2a3` leads the ACM's request by only ~0.2 s (r 0.96).
  `0x23d` byte 7 bit 4 also dropped during both notices (a general attention flag?).
- **Lead / objects:** front-object `0x225` u7 Motorola from bit 102 = lead distance (rank r 0.93 vs radar and model
  lead; likely the top of a wider field); `0x220`-`0x22f` look like the object list, `0x2d0`-`0x2d7` an object list
  that fills in order. Road edges and lane width: nothing above r 0.56 yet.
- Also: park-assist `0x246` byte 2 = left blinker; `0x350` byte 3 = right blind spot; front-object carries copies of
  `0x390` (angle), `0x208`/`0x150` (speed). xnor's extreme-box marker `0x1310` = park-assist `0x310` relayed to HS.
- Side ultrasonics (Dec 1-2 curb turns, `~/fm-logs/dec2-notes.md`): FPS `638[6]`, FDS `639[2]`. Taller curbs/medians
  show intermittently at ~1-3 m at low speed; a low curb (09:21 narrow left) didn't.
- **Plan for Dec 3 (done, see above for Highway Assist):** openpilot disengaged during stock Highway Assist; 3-5 engagements with rough
  times; 5+ min steady stretches with curves; a couple of blinker lane changes (Highway Assist pauses for the change and
  re-engages itself once centered in the new lane); note any refusal/fault. The ultrasonic map, object records, `0x210`-`0x217` and the
  `0x2a3` lane lines are done (above). Parked (low priority, Frankie Dec 3): blind-spot flag through the side radar gap (needs a drive with a
  car alongside 5+ s), object bearing fields, screen lanes vs record lateral, `0x2a4` beyond the partial read; 0x110 and the front-object handshake in Highway Assist.
- Object list / cross traffic (Dec 1 18:20, route `00000110`, stopped at a stop sign with crossing cars): not separable
  with a crude filled-slot count; decode the object list against openpilot's radar tracks (`liveTracks`) next.
- Frankie's Nov 17 stock Highway Assist research (old harness, primary bus only; decodes 0x110/0x100/0x390/0x321 and
  their CRCs) and its rlogs `00000099--2cf568eb98--0..4` are in `~/fm-logs/research/highway-assist-nov17/` and
  `~/fm-logs/`.
- Dec 2 bus 6 has about 1/8 of bus 4's frames: the red panda's front-object relay was closed (intercepting), so bus 6
  is the ACM side only. The ACM's lane request (`0x110`) needs a stock Highway+ drive (Frankie, Dec 3 commute).

## v26 small models / Chronos (Dec 2, 2026, `fm-dev-sync-a`)

**Why:** sunnyhaibin (Discord, Dec 1): big model "probably FT1" (= Fairy Tale Model v1.1, chestnut v28 list); small,
"our small model ... excellent stop lights ... not on sunnylink yet". Best match: **Chronos (December 02, 2026)**, the only
model in sunnypilot's new "Custom sunnypilot Models" folder, published to the v26 list Dec 2 16:22 UTC (sunnypilot PR
#2138, Discountchubbs, ref `89881bd`; only the ONNX changes). Runner-up: speedy lights (Nov 25). Not confirmed with sunny.
**Built:** the qcom list also merges v26's extra models (`fetcher.py`, see FM_PILOT.md). sunnypilot master/dev still read v25.
**Findings:** v26 = same selector 21, tinygrad ref `5d186bd` and plain `SPTGPLN1` format as v25. Chronos parses with FM's
`read_parts`; same 2580 outputs and slices as Crumbly Cheddar, but **extra inputs**: `light_img` (1,6,128,256, the light
warp FM already builds), recurrent `state_light` (1,8), `state_curve` (1,1), `state_calm` (1,17), `state_turn` (1,64);
FM's modeld_v2 (#2097 custom model handling, `frame_fusion.py`, `light_frame.py`) feeds these generically. sunnypilot
master's modeld_v2 differs from FM's runtime only in typing. Four v26 extras say generation 5 (No Dynamo, no floor, fix
stuff..., fast greens): modeld_v2 runs those on the pre-action (non-mlsim) path, as sunnypilot would.
**Tested:** `TestModelFetcher` (11 passed, incl. 4 new merge tests), ruff. **Not run (Frankie asked for lean tests):**
the QCOM mock check (`DEV=MOCKQCOM mock_parity.py check`, needs `tinymesa`, now in the venv), any on-device load, and
any offline comparison of Chronos against his current model on his logs. Unverified: Chronos loading/running on the comma,
its stop-light behavior, its steering vs his current model, comma 4 timing (115 MB, 420 kernels vs CCM's 84 MB, 257).

## Angle Pull-Away (Dec 2, 2026, `fm-dev-sync-a`)

**Why:** angle-steering users still see the pull-away wheel turn with the 2.5 m/s floor (EVPilot runs 2.5 always). Cheddar's
standstill bias (-0.014 to -0.026 m/s^2) at 2.5 m/s still asks for 5-11 deg of wheel (R1S 3.08 m, 15.2); angle steering
turns the wheel to it, while torque mostly doesn't get there at a crawl. Frankie: torque stays at 2.5, angle gets its own
choice, Calmer Crawl-Speed Steering stays off. **Built:** card publishes `fmCarState.angleActive` (= the Rivian controller's
`erc.angle_active`, angle harness only); both modelds subscribe (not polled) and pick the calm floor per frame: angle ->
`FM_AnglePullAwayFloor` (INT 0 Off, 1 2.5, 2 3.5, 3 4.5 m/s; Sunnylink "Angle Pull-Away", shown with RivianEnableAngleSteering),
torque or no/stale fmCarState -> 2.5 if `FM_StraightPullAwayFloor`. Mid-pull-away mode switch moves the floor's gain (1/f^2)
over 0.5 s; to a mode set Off blends to the usual floor for the rest of the pull-away; handover at the floor in use. Replaces
the earlier same-day `FM_StraightPullAwayStrength` (`c8f65ad46`, never released; key removed, no migration).
**Offline (open loop, torque logs, `00000110` --0..--12, 5 calm pull-aways at 4.5; others 0):** below 5.6 mph the wheel asked
drops to about a third of 2.5's (7.0 -> 2.2, 19.8 -> 6.1, 5.6 -> 1.7 deg). Cost: 5.6-10 mph during a straight pull-away the
model's real request is cut too (`--7 +55.4s`: 13.4 -> 10.3 deg). **Tested:** `test_fm_pull_away.py` 34, `test_fm_car_state.py` 7,
modeld_v2 wiring + FM Smoothing order tests, ruff, Sunnylink compiled + validated 10/10, schema load, `params.cc` syntax.
**Not run:** scons, `test_action_curvature_floor.py` (needs a build with the new key), the full suites.
**Dec 2 angle logs (`00000114`-`0000011b`, 96 segments; Crawl-Speed + Straight Pull-Away on, so 2.5 m/s throughout; mode read
from carOutput torqueOutputCan == 0 for 0.1 s, the UI's rule, as `angleActive` wasn't logged yet):** 19 engaged pull-aways, 16 in
angle at the stop. 9 straight with no blinker or press (`00000116` --7 +18.0, --10 +7.9; `00000117` --2 +56.6, --4 +22.9, --4 +39.7,
--6 +50.0, --9 +30.3; `00000118` --4 +44.0, --6 +15.7): the wheel moved 4-21 deg below 5.6 mph (median 12). Peak wheel asked
below 5.6 mph, open loop: 2.5 m/s 8.5-21.4 deg (median 15.3), 3.5 4.3-10.9 (7.8), 4.5 2.6-6.6 (4.7). Asks above the 5-11 deg the
standstill bias alone explains, so part may be real lane following. **Unverified:** an angle drive on this build; closed-loop wheel response at 3.5/4.5; a no-blinker turn pulled out
from a straight stop is softened up to 10 mph until steered 0.3 s.

## Angle branch `fm-dev-sync-a` (started Dec 1, 2026)

**Goal:** an angle-steering sibling of `fm-dev-sync` for Frankie's dual-intercept harness, like AP's `dev-a` next to `dev`.
Angle is on whenever the angle hardware is there (no default-off, as on `dev-a`); torque driving = switch to
`fm-dev-sync`. A single branch for both may come later. Created from `origin/fm-dev-sync` `d61fc0a5`.

**Hardware (Frankie's handout, Dec 1):** custom ACM tee (Uncle-Tony's open design; schematic image + a doc from the
author of "DD-Angle", whose code is not available). M1 -> box #1 -> comma 4 cuatro: primary intercept (buses 0/2) + HS
tap (1). M2 -> box #2 -> red panda (OBD-C), USB to the comma through a Janka hub's "Long" port: front-object intercept
(4/6) + park-assist tap (5). Boxes powered from cabin fuse F33. **Correction (Frankie, Dec 1): xnor's longitudinal box stays**:
its own car-side adapter on M3 (in place of the comma adapter), its USB-C on the same USB hub as the red panda (behind
the Janka "Long" port; if the hub doesn't work, the red panda goes on the comma's side port for now). So OP long
(0x131a on bus 1) must keep working with angle steering. Unverified: that the long box's adapter doesn't use M3 pins
4/3 or 10/15 (front-object, park-assist). pandad.py flashes the long box (xnor firmware) and has pandad ignore it;
pandad never writes to an external panda that isn't a red panda; a panda on USB no longer counts as a chestnut cable
in modeld/ui (matters on the side port with a chestnut model selected). **Open:** the doc puts front-object on M2 16/18 (cut) and park-assist on 9/11 (tap); the schematic image has them
swapped. If front-object is on the tap the comma can't replace its frames: two M2 pairs must move. The step 1 drive
answers it (`tools/fm/harness.py`).

**Stock Highway+ reference (handout, old harness, primary bus only):** 0x110 tracks the measured angle (0x390) even
disengaged; engage = FeatureStatus 1 -> 2 with EacEnabled -> 1 in the same frame; disengage = EacEnabled -> 0 about 30 ms
before FeatureStatus leaves 2; engaged request - measured p95 0.3 deg, max step 0.2 deg/frame; 0x120 torque 0.

**AP history (Frankie, Dec 1): take it as experimental.** Uncle-Tony started AP and designed this harness; he sold his
Rivian and the new maintainer and most users run xnor's extreme kit, so the dual-panda work was dropped. AP's dual
version is archived as `archive/unified-4h` (Jul 2: multi-panda pandad `8fd7d0ddf`, `ANGLE_TX_BUSES = (0, 4)`,
`SECONDARY_TX` mirror-only safety for the red panda, detection `bool(fingerprint.get(4))`) and `archive/dnu-a-dualtest`;
the next day AP went xnor-only (`670f76fe9`) and nothing shows the dual version was driven. AP's current angle code is
`dev-a-src` (`3a3e151f`, Nov 29; same base `cf3ad0ec` as FM): `ext_controller.py`, `angle_toggle.py`, 0x110/0x100 TX on
bus 0 only, `rivian.h` angle checks (VM limits), xnor detection 0x1310 on bus 1.

**Step 1 (built Dec 1): multi-panda pandad, red panda listen-only.** openpilot removed multi-panda + USB in #37217;
restored as: `panda_comms.cc` (USB, finite timeouts, bounded retries), per-panda bus offset in `Panda`, and
`external_panda.{h,cc}`: the red panda on its own thread (connects whenever it enumerates, SILENT unless the car
declares a second safety config, follows the internal panda's ignition/onroad/heartbeat, frames merged into the same
`can`, its state as `pandaStates[1]`; sends for buses 4-6 go out at once, not on the next tick). The internal panda's
path is unchanged and never waits on USB; pandad never restarts onroad for the red panda (an outdated one triggers a
restart only offroad, once, then pandad.py flashes it). `pandad.py` flashes red pandas, passes other USB pandas in
`PANDAD_IGNORE_SERIALS`. libusb from comma-deps-libusb (in AGNOS since Aug 2026); without it pandad builds internal-only.
Checks (WSL): scons OK; `test_pandad_canprotocol` (+ bus offset test), new `test_external_panda` (fake panda: connect,
listen-only, routing both ways, second config onroad only, disconnect/reconnect, non-red left alone, outdated firmware
without a restart loop), `test_rivian_keepalive`; `tools/fm` 109; ruff clean. **Not verified:** any hardware: that the
red panda enumerates through the Janka hub (deviceState usbState shows it), CAN FD on front-object (data rate unknown;
panda default 2 Mbps), the comma's build with libusb on the device.

**Install findings and decisions (Dec 1, checked live over SSH):** the first `fm-dev-sync` start on the new harness
didn't go onroad because harness box #1 (the comma's) was on M2: the comma saw front-object (CAN FD) on bus 0 and
park-assist on bus 1, no 0x152 ignition. Swapping the boxes' OBD-C cables fixed it: bus 0 primary (0x152, 0x162, 0x321,
0x38f), bus 1 HS with the long box's 0x131a and radar tracks, bus 2 the ACM side (0x100/0x101/0x110/0x120/0x160), zero
new CAN errors, onroad and engageable. That wrong-box state also showed: M2 is pinned as the DD-Angle doc (front-object
on the cut pair, park-assist on the tap), front-object CAN FD reads with no errors at the panda's default 500k/2M, and the
ACM's front-object 0x100/0x110 exist as 8-byte frames at 100 Hz. **USB:** the Janka hub's "Long" port has no USB data
path to the comma (forcing the external controller a600000.ssusb to host mode brought up its one port, the side USB-C,
and nothing connected; restored to "none"). **Caveat (Frankie, Dec 2): the long box's USB cable has a USB data blocker
at the long box's end.** So that test can't tell whether the Long port carries data: the long box could never enumerate
behind it, and the comma has never seen the long box over USB here (pandad.py's long-box flashing doesn't reach it; its
firmware version is unknown, it runs standalone as gateway mode allows). Re-test with an unblocked USB device on the Long
port before calling it data-less. Never plug USB devices into the Janka OBD-C port (12 V). **Decision
(Frankie):** the red panda (through a hub, optionally with the long box) goes on the comma 4's side USB-C port; Jetlink is
on hold (its USB modes make the comma a USB gadget on that same port, and Wi-Fi mode was too slow and unstable). Later
options: Jetlink over wired Ethernet through the hub (the comma has r8152/ax88179/cdc drivers; Jetlink's network mode
only dials the iPhone hotspot 172.20.10.1:5599 today), and custom red panda firmware that bridges over CAN like
Lukas's box, so it needs no USB (needs a network shared with the comma and its own safety). The long box works over CAN
off USB (its firmware is only checked/flashed when it's on USB). **Side port (Dec 1, live):** with the red panda plugged straight into
the side port the port stayed in "none" (and in device mode while Jetlink's USB link held it as a gadget); forced to host
it enumerated: red panda (type 7), old firmware (USB id bbaa:ddcc, health packet v0). Now: pandad.py forces the side
port to host at start and every 2 s unless Jetlink's usb/ios mode holds it (`ensure_usb_host`), and pandad also
recognizes the old bbaa id; pandad.py flashes the red panda on the first start with the truck parked.
**Step 1 drive (Frankie):** install `pmalekian/fm-dev-sync-a`, drive normally (torque steering as `fm-dev-sync`),
ideally engage stock Highway+ a few times with openpilot off; then `python tools/fm/harness.py ~/fm-logs/<route>--*`.

**Step 2 (built Dec 1, PR `fm-sync/angle-steering` into `fm-dev-sync-a`; Frankie approved the panda safety changes
Dec 1 "as long as it can be reverted").** What's in it: see FM_PILOT.md, Branch `fm-dev-sync-a`. Design choices:
angle only when bus 4 has traffic and no park-assist signature (a swapped M2 or no red panda = torque, red panda listens);
"Enable angle steering" off strips the harness flag, ANGLE_CONTROL and the second safety config in sunnypilot's
`setup_interfaces` (before the car code is built), so off really is `fm-dev-sync` torque; FM's torque path in
`carcontroller.py` is unchanged (only re-indented under `else`); ACM_Status keeps the stock ACM's fault fields (AP sends
zeros) and holds FeatureStatus 2 for 3 frames after EacEnabled drops (stock Highway+ order); internal panda caps the angle
at +-500 deg (AP's VM check alone has no absolute cap); red panda config has one RX check, the ACM's own 0x100 on its
bus 2 (front-object module side), **unverified: if the ACM doesn't send 0x100 on front-object, selfdrived raises
controlsMismatch and angle won't engage; pick the RX message from the step 1 drive**. Not taken from AP: lateralSmoothSeconds
(FM's crawl steering covers it; revisit if the angle plant limit-cycles at crawl), the big-screen settings panel
(comma 4 uses Sunnylink). Found and fixed in AP's UI code for FM's newer UI: `ui_state.started_frame` (the Nov 28 crash
class) and MousePos passed to `check_collision_point_rec` (crash on the first wheel tap), now tested.
Checks (WSL, Dec 1): scons OK; Rivian safety 968 passed (angle, secondary and torque-only-blocks-angle classes added);
`test_fm_angle.py` 11 (detection, switch, identical copies, handshake, Drive-only, and the real controller through the
real panda checks 1-35 m/s, sweeps/steps/tight/re-engage: no 0x110 refused; copies all pass the red panda config);
AP's toggle and car_specific tests; comma 4 wheel tap test renders for real; keepalive test; ruff clean.
**First drive with the red panda (Dec 1, route `0000010e--df3403a37f`, fm-dev-sync-a `6c5d2c94c`, no Highway+):**
`tools/fm/harness.py`: both pandas the whole drive (red panda on the side port, never dropped); M2 as the DD-Angle doc
(front-object on 4/6, park-assist on 5); zero CAN errors on every bus; front-object 500k/2M with BRS. The stock ACM's
front-object 0x100/0x110 are CAN FD (8 bytes, 100 Hz), same checksums (0x100 xor 0x5F, 0x110 xor 0x41) and counters as
primary, but not byte copies: 0x110 differs only in the angle LSBs (sampled ~1 frame apart while disengaged); 0x100's
ACM_Unkown1 (byte 2 bit 2) is always 0 on primary and 1 in 81% of front-object frames, in stretches with no visible
pattern. So step 2 now sends the identical angle command on both, and each network's 0x100 from its own stock copy
(front-object read from bus 6, never counted toward CAN validity, primary copy as fallback). Detection on the real
fingerprint: ANGLE_HARNESS, configs rivian 5 (ANGLE|LONG, the long box's 0x131a is there) + rivian 2 (SECONDARY_TX);
front-object ACM_Status fresh 100%. The red panda's RX check (ACM 0x100 on its bus 2) is present at 100 Hz.
**Not verified (Frankie can't do a Highway+ drive for a while, chose to go ahead without it):** the stock
FeatureStatus/EacEnabled handshake on the front-object network, and whether the rack tolerates the two pandas' timing.
**First angle drive (Dec 1-2, route `0000010f--485e6740c6`, `4692d2632`): the rack takes angle from the two pandas.**
Each engage: EacEnabled 1 on bus 0 and bus 4 in the same frame, EPAS_EacStatus 1 -> 2 within ~20 ms, wheel follows,
no EacError while steering; no 0x110/0x100 refused while driving (12 per message at startup, 12.20-12.34 s, before the
pandas left ELM327/SILENT: normal, relays still off). But every engagement ended ~2 s in with controlsMismatchLateral:
MADS (and selfdrived for full engagement) require every non-silent panda to report controls allowed, and the red panda's
SECONDARY_TX config never does (by design). Fixed in `f405e9e1b`: `is_mirror_panda()` skips it in those two checks only.
**Independent review (Dec 1, fresh agent) and fixes:** no path lets an unchecked command through, torque-only safety
unchanged, bus 0/4 bytes identical, keepalive in step. Fixed: the two new safety flags moved into `safety_setup` (the
redundant copies; they were file statics); angle mode no longer counts EPAS_HandsOnLevel != 1 as a steering fault (AP
leaves it out: it's the driver's hand, which hands over to torque; FM had it dropping lateral on every firm override);
the angle channel drops on the brake frame whenever the panda would (also without MADS, not only with MADS brake modes);
the comma 4 wheel tap now reaches the toggle (the wheel is drawn in the road view's side panel, outside the HUD's rect:
the road view hands touches to it); the closed-loop and copies tests now really steer on angle (an EPAS model reporting
EacStatus 2 only after EacEnabled; before, the controller stayed in torque at engage and the "never refused" result only
covered torque). Open (AP has it too): the panda can see a brake press a frame before card, so one 0x110 can be refused
on bus 0 while its bus-4 copy goes out; `harness.py` now counts refused frames (src + 192) so a drive shows it.
**Before Frankie drives step 2:** the step 1 drive must show front-object on buses 4/6, a clean CAN FD data rate (no
errors on the red panda), the ACM's front-object 0x110/0x100 format (CAN FD or classic: our copies go out as whatever
the panda's fd-auto picks for that bus, which is FD once it has seen FD there; if the ACM sends them classic, set
`set_can_fd_auto(0, false)` for the red panda's bus 0) and identical payloads to the primary copies; then an independent
review; first drive somewhere quiet. Later: DD-Angle-style handback with a relaxed hand.
**Watch:** `modeld` treats a USB-C cable as a chestnut on its way (`cable_connected()`); harmless unless a chestnut model
is selected and the hub shares that port.

## Nov 28 sunnypilot sync (PR #35, merged `5332fc67`)

PR #34 merged at `4ea3a1c23`. The sync branch `fm-sync/sunnypilot-nov28` merges sunnypilot `6b3ac1276`, including
openpilot `c65119ce1`, modeld_v2 #2096/#2097 and CI #2116. The next opendbc vendor baseline is `6ae14e59`. The
previous vendor delta was derived from `3db0b060` and applied to that new baseline. Frankie approved #4102. Rivian still
enters main controls on PCM cruise's rising edge, resets heartbeat mismatches on that edge and retains the separate
MADS lateral controls and heartbeat logic. Hyundai's set/resume reset now runs through enter_controls(). The PR records
the conflict decisions, validation results and merge status. The full off-device build passed. Ruff passes on FM’s tracked Python files, including vendored opendbc. With submodules populated, Ruff also reports 41 findings in the upstream tinygrad pin. Install and driving changes are in FM_PILOT.md. AGNOS 19.9 devices need the
20.6 slot update and reboot on first installation. Validate the local and Jetlink paths on hardware separately.

**Independent review before merge (Nov 28, fresh Claude session; full text in the PR #35 comment).** Rivian panda
behavior is unchanged by the sync:
- before/after replay of `fm-dev-sync` `4ea3a1c` vs the PR (same 5.4M frames, 264 scenarios: stock/long x 11 safety
  params x 4 MADS modes, counters, checksums, quality flags, cruise/brake edges, stalk, TOI blips and zero cuts,
  real-time rollovers, heartbeats, ticks, relay), default and firmware single-precision builds: every decision and
  state matches once the one upstream tick change below is emulated; no redundancy fault;
- exhaustive envelope (20 params x 0-40 m/s in 0.05 steps: ceiling both signs, rise / fast-ramp boundary, zero cut):
  0 differences; panda H7 firmware compiles with `-Werror` against the vendored safety.
Findings: (1) upstream sunnypilot `tick_copy()` now also drops MADS lateral when a monitored message is invalid at the
1 Hz tick (wrong-counter streak, bad checksum/quality), not only when it lags: stricter, Enhanced MADS lateral-only can
now end on a corrupted frame just before a tick; (2) #4102 clears the main heartbeat count inside `enter_controls()`,
unobservable for Rivian; (3) fixed in `da0ba8a`: the upstream `*.npz` LFS rule made the five qrcode fixtures show
modified and the install dirty; (4) nit: FM's `hyundai_common.h` drops sunnypilot's now-redundant set/res reset (one
more vendored delta on the next sync); (5) the `lateral.h` zero cut covers every `has_steer_req_tolerance` car (Toyota,
Hyundai, CAN-FD, Subaru, Rivian), their tests pass. Gap tests added in `71aff5c` (zero cut keeps the last request
and the real-time reference; every Max Torque level across 0-40 m/s). Replay scripts: project doc
`claude/pr35_safety_equivalence_scripts.md`. Results on `da0ba8a`: Rivian + globals + defaults safety 906 passed;
lateral users 8,351 passed; handoff suites 1,989 passed, 47 skipped, only the known `test_compare_onnx_hashes` (LFS);
`tools/fm` 89; Sunnylink byte-identical, 10/10; ruff clean on FM paths. Not verified: truck, Jetlink Mac, model
compiles.

**First install of `fm-dev-sync` from here (what to expect):** switch in Software settings as usual (keeps settings).
On AGNOS 19.9 the first start runs the AGNOS 20.6 update before FM starts: it checks the alternate OS slot, downloads
and verifies the missing partitions, switches slots and reboots, then the build runs. Expect several minutes and at
least one reboot; keep the truck parked with the comma powered and online (not on metered-only or weak Wi-Fi) until
FM's home screen is back. Settings and the FM migration flag carry over. Then check: the bundled default model is now
Crumbly Cheddar if he uses the default; driver monitoring uses Super Leicht 2 (sleep threshold 0.5, critical
attention alerts take priority over FM readouts); Max Torque, Enhanced MADS and the Accel Boost picker show his stored
values. Falling back to an older FM branch (e.g. `fm-dev-nav-settle`, which pins AGNOS 19.9) works the same way in reverse:
`launch_chffrplus.sh` flashes whatever AGNOS the branch pins when `/VERSION` differs, so its first start goes back to 19.9.

**First install on the truck (Nov 28 afternoon):** the 20.6 update went through, but the Wi-Fi screen then kept
"searching" with no networks until a reboot. Cause (from the code; no device log checked): the UI's WifiManager
connects to the system D-Bus once at start and, if that fails, never tries again (same in openpilot master
`acedc29`). Fixed in `080aca6`: on a device it retries in the background and initializes once D-Bus answers. Workaround
on older builds: reboot. The device's "Update available" alert always says "sunnypilot <version>": that word is
hardcoded upstream (`mici/layouts/offroad_alerts.py`); the update is the installed branch's newer commit.

**First drive attempt (Nov 28 evening): onroad UI crash, fixed in `38bf74b`.** Going onroad left the screen on the
comma splash, with no camera and no engagement. rlog `000000f6--871a86fce8--0` at 6.3 s:
`AttributeError: 'UIState' object has no attribute 'started_frame'` in FM's top readout
(`mici/onroad/hud_renderer.py`). openpilot #39385 (in the sync) made it `_started_frame`, and AP's
`lane_centering_indicator.py` read it too. With ui dead, selfdrived raised `processNotRunning`, so engagement was
blocked. Everything else ran: cameras, both models, card fingerprinted RIVIAN_R1, radard. Both callers now use
`received_since_started()` and `started_time`. The new `selfdrive/ui/tests/test_ui_state_attrs.py` fails on any
`ui_state.<name>` that UIState doesn't define, and it would have caught this one. Not verified: onroad rendering on
the device. The headless suites don't draw the onroad view, so the first onroad start after any sync is the real test.

**Second onroad crash (Nov 28 evening), fixed in `ed8096d`.** `38bf74b` worked: the UI ran onroad,
then died at `000000f8--7b86732b55--3` with `AttributeError: module 'raylib_nb' has no attribute 'draw_triangle'` once
the Top Readout drew its direction arrow. The sync moved the UI to the nanobind binding (openpilot #39193), and that
binding has no `draw_triangle`. FM's readout and AP's lane centering arrows now use `draw_triangle_fan(points, 3,
color)`, as upstream does. `selfdrive/ui/tests/test_raylib_api.py` checks every `rl.<name>` in the UI against the
installed `raylib_nb`. Against the pinned `comma-deps-raylib` 6.0.0.1.post111, that was the only missing name, and
every `rl` call's argument count matches the binding. Still unverified on the device: arrow appearance.

## MPC picker (PR #36, merged `4f1d891`)

Cruise setting **MPC** `FM_LongMpcMode` (Sunnylink): 0 **Default MPC** (FM's MPC as before, 10 QP iterations, the
default), 1 **OP MPC** (openpilot #39445 `7837414`: the model's lead acceleration fused with the radar's, fall-back to the
radar-only trajectory when that needs 2.5-3.5 m/s², model only above modelProb 0.5, 20 QP iterations). FM changes: the
fall-back uses the effective stop distance; a lead in Smooth Lead Handoffs' hold phase uses radar only (the blend after
it uses the fused trajectory). Onroad switch, read every 0.5 s. Solver generated at 20, `qp_iter_max` set per mode at runtime through a
build-time patched copy of acados' Cython template (`longitudinal_mpc_lib/SConscript`). Logged in `fmPlan.longMpcMode`.
Results: Default MPC bit-identical to `aec44ea` on openpilot's existing maneuvers and following-distance runs; 552
maneuver tests pass in both modes (adversarial ×3 personalities, OP with 4.5 m linked / Aggressive / −20 %); steady gaps
identical across modes (max 1.7e-9 m). **OP MPC worse than Default only in adversarial cases (model wrongly predicts the
lead speeding up):** stock closest 1.6 m (Default 4.1-6.0), including creeping from a stop to 1.6 m behind a lead that
doesn't go; with the aggressive gap settings at 10 m/s with a hard-braking lead, 0.58 m (Default 2.6; upstream's 6 m
fall-back gives the same 0.57 m). Not verified: real drives, comma 4 runtime at 20 iterations. `test_leads.py` hangs in
the cloud environment on the base too. Full numbers in the PR #36 description.

**Per-MPC gap settings (Nov 28 evening, added to PR #36, Frankie's decision).** Isolating his settings on comma's
wrong-prediction maneuvers (PR #36 comment): with OP MPC, Minimum Stop Distance 4.5 m is the big factor at cruise ≤ 50 kph
(0.9 m worst alone), the −20 % offset costs ~0.5 m everywhere, and both together hit the lead on Standard (0.32 m). OP MPC
stop distance sweep, offset 0, low-cruise stops added: 6.0 m 1.61 m worst / stops 4.2-4.3 m; 5.5 m 1.10 / 3.7-3.8; 5.0 m
0.58 / 3.2-3.3; 4.5 m 0.06 with 18 collisions. Frankie chose 5.5 m as OP MPC's floor. Built: each MPC has its own set
(`fm_long_mpc_mode.py`): Default MPC keeps `SPStopDistance` / `SPStopDistancePersonality` / `SPFollowingTimeOffset`
(4.5-6.0 m, −20..+20 %); OP MPC uses `FM_OpMpcStopDistance` (55-60, default 60) / `FM_OpMpcStopDistancePersonality` /
`FM_OpMpcFollowingTimeOffset` (0..+20). Floors are clamped in the planner. Sunnylink titles "Default MPC: ..." / "OP MPC: ...",
and only the selected MPC's set is enabled. Onroad: switching to OP applies its set at once, switching back keeps OP's
set until the next drive (`op_used`). Logged in `fmPlan.gap*`. Checks: Default MPC byte-identical to PR head `595d497` on
639 maneuvers (71 adversarial × 3 personalities × 3 Default gap sets incl. 4.5 m linked / −20 %); 748 maneuver tests
pass, incl. OP MPC ignoring the Default set (outputs equal to stock) and OP MPC at the 5.5 m floor, every personality,
with low-cruise stops; 81 personality/picker tests; Sunnylink compile + validator 10/10; ruff clean; `tools/fm` 89. Also
fixed `test_curve_speed_swap.py` (the picker PR's `Maneuver` change made `_make_messages` need `track` before `evaluate()`). The 48
NNLC-data failures in `sunnypilot/selfdrive/controls` come from the `neural_network_data` submodule not being checked out
here. The comma 3/3X `cruise.py` device layout keeps its old titles (the comma 4 has these settings only in Sunnylink).

## Jetlink v0.10.3 (branch `fm-sync/jetlink-0.10.3`, Nov 30)

Upstream check Nov 30: AdventurePilot's torque branches (`dev-src` `d06198b`, `upcoming/dev` `6d1fe36`) have no
Jetlink change since FM's base `cf3ad0ec`; the one Jetlink edit is on AP's angle line (`dev-a-src` `dbd5c34`, crawl
curvature smoothing via `CP.lateralSmoothSeconds` for the xnor angle harness), not taken (torque harness; FM's
Calmer Crawl-Speed Steering covers that range). AP `upcoming/dev` carries sunnypilot #2124 (removes sunnypilot's Accel
Boost, FM's "Sunny Boost"): decide at the next sync. zoompilot develop `f3351fc0` pins Jetlink v0.10.3 (`35877eb`);
taken here: the submodule bump, adapter Wi-Fi mode (`JetlinkLink` 3, SSH only) with `PORT_MODES`/`link_holds_port()`
(modeld_v2's chestnut guess uses it), `camera_clients()` for the early warp (on whenever Jetlink is, as upstream;
`JETLINK_AHEAD=0` turns it off), the Models button's Wi-Fi handling, and the camera offset start/settle fix.
Then bumped to v0.10.4 (`214c31c`, Nov 30: Mac/iPad Neural Engine fixes only; the comma side changed
only its version string). API stays 4, runtime records unchanged (Jetlink Status, `tools/fm/jetlink.py` and `maclog.py` unaffected).
Frankie's `CameraOffset` is 0.0 (`000000fb--e2e4174c0d`), where the fix leaves every transform bit-identical (test).
Checks (WSL, Nov 30): scons OK; pytest 2907 passed, 244 skipped, 0 failed (`fm-dev-sync` baseline 2898; +9 new
tests); on this PC both runs hang at interpreter exit after the summary (CUDA/ZMQ threads, pre-existing: kill it);
`tools/fm` 102 passed; Sunnylink byte-identical, 10/10; ruff clean; Jetlink's own suite 1328 passed (one tinygrad CPU
warp test fails here on v0.9.0 too). Not verified: a drive with the Mac/iPad on v0.10.4, the early warp's hit rate on the comma 4 (look for "frames warped
ahead of the publish" in modeld's logMessage at the end of a Jetlink drive).

## Setup

- **Truck:** 2022 Rivian R1S Launch Edition (Gen 1), comma 4, torque harness.
- **Remote SSH (Dec 2, 2026, `fm-dev-sync-a`):** Tailscale Remote SSH (`FM_Tailscale`, off by default): the comma installs
  and runs Tailscale itself, its login link shows in Sunnylink (Developer > Tailscale Status) and over athena (`tools/fm/tailscale.sh comma`), the PC runs
  Tailscale as the user (`tools/fm/tailscale.sh pc`). **Working Dec 2:** set up remotely, `ssh comma-ts` and `scp -O comma-ts:`
  tested from the PC (comma 100.94.86.89, Tailscale 1.104.7, build `4b5f477`). `ssh comma-prime` (comma's relay) also
  works while Frankie's prime trial lasts; used it to force the update (SIGHUP to updated, then reboot while offroad).
- **Repo:** `pmalekian/FMPilot`. **Active branch `fm-dev-sync`**, install string `pmalekian/fm-dev-sync`. Original integration base: AP
  `dev-next-src` `cf3ad0ec` + sunnypilot master `c410198c` (merge commit `4efb05a`). Code is ported from
  `fm-dev-nav-settle` `ca08aac9` (his last everyday build line); that branch and the older ones stay as fallbacks.
  Switch from the device's Software settings (uninstalling wipes settings).
- **How PRs land:** each PR is its own branch `fm-sync/prNN-<name>` and GitHub PR into `fm-dev-sync`, merged once its
  checks pass, in the plan's order (Step 0, PRs 1-3 groundwork, M1 = 4-9, M2 = 10-13, M3 = 14-18). No drive-log replays:
  builds, unit tests, ruff, Sunnylink compile + validator, Rivian panda safety tests where touched, and synthetic
  same-input checks against the `fm-dev-nav-settle` modules. Each PR description lists what couldn't be checked.
  **PR 4 (torque) gets an independent fresh-Opus code review before merge.**
- **Opening and merging PRs:** the GitHub connector's `create_pull_request` returns 403 for this repo; use the shell:
  `gh api repos/pmalekian/FMPilot/pulls -f title=... -f head=<branch> -f base=fm-dev-sync -F body=@<file>`, merge with
  `gh api -X PUT repos/pmalekian/FMPilot/pulls/<n>/merge -f merge_method=merge -f sha=<head sha>`. The session's permission
  check may refuse a merge without Frankie's explicit permission in chat; ask him (Nov 27 he gave it for #29-#33).
- **Commits:** author `Frankie Malekian <107580415+pmalekian@users.noreply.github.com>`, message starts "FM Pilot", one
  logical change each, borrowed code credited in the message, the source file and `FM_PILOT.md`. Push with
  `--no-verify` and `-c push.negotiate=true`.
- **Migration:** a feature PR that reshapes a setting declares the old keys it reads (never written) and its new
  keys (stock/off defaults) in `params_keys.h`, adds an `@migration("name")` function to `fm_migration.py` using
  `put_if_unset`, its mapping row in `FM_PILOT.md`, and tests on real `Params` (old values -> new; fresh install ->
  nothing written). Unchanged-meaning settings keep their keys and get stock/off defaults (his stored values stay:
  manager only writes defaults for unset keys).
- **opendbc:** copied in-repo as AP does (`opendbc_repo/`, a normal folder, no submodule). On a sunnypilot sync, re-sync
  the copy to sunnypilot's new opendbc pin and re-apply AP's and FM's changes: diff AP's copy against the pin it was
  vendored from, cherry-pick that onto the new pin (done for Step 0: `48611ae9` -> `3db0b06`).
- **Keeping this file current:** whenever this handoff changes, also write it into the Project as
  `FM_PILOT_HANDOFF (3).md` (replacing the old one) in the same turn. Keep `FM_FOLDED_DEFAULTS.md` (repo) and
  `claude/FM_FOLDED_DEFAULTS.md` (project) identical.

## Checks off-device (cloud chat, Nov 25 on the base)

```
git submodule update --init --depth 1   # then fetch each submodule's pinned commit if it checked out the default branch
uv sync --frozen --all-extras && source .venv/bin/activate && uv pip install pytest pytest-timeout
scons -j2 -k        # ~5 min on 2 cores; only the two LFS model compiles fail (onnx files are LFS pointers)
export PYTHONPATH=$PWD:$PWD/opendbc_repo:$PWD/msgq_repo:$PWD/rednose_repo:$PWD/tinygrad_repo:$PWD/teleoprtc_repo:$PWD/panda
python -m pytest -q --timeout=120 --continue-on-collection-errors openpilot/sunnypilot openpilot/selfdrive/controls \
  openpilot/selfdrive/ui/sunnypilot openpilot/system/hardware/tests openpilot/system/manager \
  opendbc_repo/opendbc/car/rivian opendbc_repo/opendbc/sunnypilot/car/rivian opendbc_repo/opendbc/safety/tests/test_rivian.py
(cd tools/fm && python -m pytest tests)
python openpilot/sunnypilot/sunnylink/tools/compile_settings_ui.py && python openpilot/sunnypilot/sunnylink/tools/validate_settings_ui.py
ruff check openpilot opendbc_repo tools   # what FM owns; `ruff check .` also lints tinygrad_repo's own tests (41 upstream findings)
```
Headless: `export SCALE=1` and run the pytest line under `xvfb-run -a` (raylib's window probe segfaults without a
display); use `-p no:xdist`.

- **Base results (Step 0, `4efb05a`):** 1162 passed, 167 skipped, 2 failed, both pre-existing and not FM's:
  `test_default_model::test_compare_onnx_hashes` (LFS not pulled) and `test_manager::test_set_params_with_default_value`
  (AP's `ScreenSaverCustomText`). sunnypilot's new GPS fuser tests pass. Sunnylink compile unchanged, validator 10/10.
  ruff: 10 findings, all in AP files unchanged by the merge (Rivian `carcontroller.py`, `test_route_replay.py`,
  `layouts/settings/cruise.py`, `jetlink_adapter`, `system/manager/process.py`). Running every opendbc safety test
  (all cars) takes well over an hour on 2 cores; `test_rivian.py` covers the Rivian and MADS changes.
- **Not checkable here:** truck response, on-device CPU, UI look, the model compiles (LFS).

## Progress on `fm-dev-sync`

| Step | State |
|---|---|
| Step 0 base | done, `4efb05a`, pushed |
| PR 1 docs and tools | merged, PR #5 (`fba53fc`) |
| PR 2 log schema | merged, PR #6 (`f887f49`): FM's own messages `fmControls` @145, `fmModel` @144, `fmPlan` @143, `fmCarState` @142, `fmRadarLead` @141, `fmJetlinkStatus` @140 (free slots from the top: sunnypilot master took slot 10 for `gpsLocationSP`), event `fmLaneChangeRoadEdgeQuiet` @38; `tools/fm` picks the old or new schema per file |
| PR 3 settings framework | merged, PR #7 (`aa95387`): quiet road-edge block (folded), Blendful hidden from the Models page, FM sections on the Sunnylink Steering page, one-time migration runner (`sunnypilot/system/fm_migration.py`, flag `FM_SyncMigration`) |
| PR 4 torque | merged, PR #8 (`44d8a07`) after the fresh-Opus review (findings and fixes in the PR's comment: Headroom kept Lateral Jerk / NNLC's PID limits, reads vEgoRaw, tighter safety tests, override force documented): Max Torque `FM_CustomMaxTorque` 385-580 step 15 (panda follows it; above 385 faster ramp, full cap past 90°, Headroom), steerLimitTimer 0.8, off-tracking near-zero fix; migration `max_torque` |
| PR 5 Release Guard | merged, PR #9 (`1653723`): `FM_ReleaseGuardLimit` Stock / 75 / 150, v0 + v1, migration `release_guard`; controlsd publishes `fmControls` |
| PR 6 feedforward + correction strength | merged, PR #10 (`60c057b`): `FM_LowSpeedFFLeft/Right` (Off default), `FM_LowSpeedCorrectionStrength` (100 default), v0 + v1, migrations `low_speed_feedforward`, `low_speed_correction` |
| PR 7 Lane Keeping | merged, PR #11 (`99a2b44`): `FM_LaneKeepMode` Off / Lane Centering / Lane Guard / Blendful (Off default), Lane Guard (gerrylum rx-wb `17ea338`) via `fm_lateral.py`, Blendful at 0.3 m/s with the blue line only; migration `lane_keep_mode` |
| PR 8 Model Lateral Smoothing | merged, PR #12 (`31be347ac`): Small and Big Model Default / 0.00 s / 0.10 s choices, both modelds; migration `model_lateral_smoothing` |
| PR 9 Calmer Crawl-Speed Steering and Calmer Straight Pull-Away | merged, PR #13 (`ce45f40de`): two Off-by-default toggles for the action-head curvature floor in both modelds and Jetlink. Existing settings retain their keys. |
| PR 10 Turn Hold, Smooth Turn Start, Turn Assist logging | merged, PR #16 (`19574d7`): `fm_turn_assist.py` via `fm_lateral.py` (controlsd passes its SubMaster with `modelDataV2SP` and its curvature), logged in `fmControls.turnAssist`; six Turn Hold options folded, old keys declared, not read; keys unchanged, no migration. Turn Path Tightest Radius (`FM_TurnPathMinRadius`) is read but has no Sunnylink entry until PR 11's Turn Lead Settings. Turn Lead and the carry plug into `update()` where its comments say |
| PR 11 Turn Lead | merged, PR #17 (`b1b1800`): Turn Lead in `fm_turn_assist.py` before Turn Hold, Turn Lead Settings sub-page (Min Speed, Adaptive Look-Ahead, Wait for the Corner + Start Distance, Yields to Your Hands, Turn Path Tightest Radius); keys unchanged, no migration; Adaptive Look-Ahead and Wait for the Corner now default off (on in `ca08aac9`), stored values carry; `lead`/`leadYield` logged; Smooth Turn Start works with Turn Lead alone |
| PR 12 Finish Turn After Signal Cancels | merged, PR #18 (`48c343f`): the carry in `fm_turn_assist.py` supplies the turn's sign once the desire ends (`source` = carry), Turn Lead and Turn Hold follow it; toggle on Steering > Turns, enabled by Turn Hold or Turn Lead; Carry Only at Turn-In folded (`FM_TurnCarryTurnInOnly` declared, not read); key unchanged, no migration; now defaults off (on in `ca08aac9`), a stored value carries |
| PR 13 Pre/Post Turn Behavior | merged, PR #19 (`d3406ff`): Queue Guard (`fm_queue_guard.py` in `desire_helper.py`, both modelds, `fmModel.queueGuard`; Turn Assist reads the hold so it never starts a carry), Turn Pulse on Pull-Away (`fm_turn_pulse.py`, the model's desire `DH.model_desire` in both modelds), Settle After Turn + Early Right Push (`modeld_v2/fm_turn_settle.py` in the Blendful hook, `fmModel.turnSettle*`; a Finish Turn carry, read from `fmControls`, counts as the turn still on, so the window opens when the carry ends). New sub-page Steering > Turns > Pre/Post Turn Behavior; keys unchanged, all off (as on `ca08aac9`), no migration. PR 17 restores the Blendful hook for the Jetlink large model |
| PR 14 Accel Boost picker + Boost bar | merged, PR #20 (`e9ba455`): `FM_AccelBoostMode` 0 Off / 1 Gas / 2 Sunny Boost / 3 EVP Set Speed / 4 AP Accel Control / 5 OP Personality (Off default; same key, 0-3 carry) in `fm_accel_boost_mode.py`, one boost at a time; `AccelBoostSP` and `AccelerationControl` hidden and not read (LongitudinalPlannerSP no longer swaps boosts); AP Accel Control runs without Gas Override Boost on top (the base stacked them); `longitudinalPlan.accelBoost` = what the mode added (Gas: scaled, was upstream's unscaled total), `fmPlan.accelBoostMode` published; Boost bar `FM_AccelBoostIndicator` for all five; migration `accel_boost_mode` (stored mode kept; unset + `AccelBoostSP` on alone -> 2) |
| PR 15 Lead | merged, PR #21 (`998d062`): Ignore Stationary Radar Ghosts, Radar-matched / Camera-only Lead Confidence (25-50 %, 50 = stock), Smooth Lead Handoffs in radard (`fm_radar.py`, `fm_lead_handoff.py`), Cruise > Smart Cruise Control (Sunnylink); keys unchanged, defaults off / 50 / 50 / off (as on `ca08aac9`), no migration; old `FM_LeadDetectionThreshold` not read. radard publishes `fmRadarLead` with each radarState (for PR 16's Lead readout and `tools/fm/lead.py`, which reads both layouts and replays on either). Lead Shadow Log and Radar Badge dropped. All defaults: radarState byte-identical to the base on constructed drives |
| PR 16 Top Readout | merged, PR #24 (`97121bc`): Sunnylink `FM_TopReadout` selects Off, Torque, CPU (Avg), CPU (Busiest) or Lead on comma 4. Fresh installs default to Off and stored settings carry forward. Card publishes `fmCarState` and the Lead mode reads `fmRadarLead` |
| PR 17 Jetlink extras | merged, PR #22 (`8e737bb`): zoompilot API 4 / v0.9.0 adapter delta on AP JetPilot, Blendful and Settle After Turn restored on the Jetlink big model, `fmJetlinkStatus` published onroad with Jetlink on, comma 4 model icon states. Existing settings carry forward |
| PR 18 hardwared stall diagnostics | merged, PR #23 (`3674674`): `hardwared_slow_loop` reports untimed work, thermal reads and watchdog data. Keeps sunnypilot #2109's params-lock fix |
| Audit fixes | merged, PR #25 (`4324841`): H-1 (`UIStateSP` Accel Boost defaults), M-1 (Headroom torque-unit PID limits with Lateral Jerk / NNLC), L-1 (`max_torque_grid` non-finite fallback to 385), L-2 (`FmTorqueMode.update` returns 1.0 on non-finite `v_ego`), L-3 (grey out `FM_ReleaseGuardLimit` with Lateral Jerk / NNLC), L-4 (`fmRadarLead`/`fmJetlinkStatus` in `fmlog.NEW_FM_MSGS`), L-5 (`FM_LaneKeepMode` titled "Lane Keeping", `BUILD_PLAN.md` feedforward note), L-6 (`OpenpilotPrefix` isolation in controller tests). No change to driving behavior |
| Turn exit fixes | merged, PR #26 (`2aa8757`): Hold Adds Your Steering stops latching new driver input at 45° turned (pre-45° additions stay frozen in peak until normal exit) and driver pressure into the turn no longer blocks model-exit fade or release past 45°; Turn Hold ends its floor with a 0.5 s fade (and does not restart for the turn) once `fmModel` shows Settle After Turn / Early Right Push active for the current turn (audit M-3) |
| Lane keeping waits for the turn carry | merged, PR #27 (`8eb0613`): while Finish Turn After Signal Cancels carries a turn (`fmControls.turnAssist.source == carry`), Blendful (small and Jetlink big models, `modeld_v2/modeld.py`), AP Lane Centering (`controlsd.py`) and Lane Guard (`fm_lateral.py`) add no steering and resume normally as after a blinker turn once the carry ends; Settle After Turn carry handling unchanged (audit M-2) |
| Turn exit and carry follow-ups | merged, PR #28 (`a438c61`): 45° crossing stays remembered for the rest of a turn (`fm_turn_assist.py`, M-4); leftover Blendful / AP Lane Centering / Lane Guard correction fades to zero over ~0.2 s on carry start and stays zero for the rest of the carry while keeping Lane Guard's 1 s cooldown armed (M-2); Blendful waits for a fresh post-clear `fmControls` status and resumes on the first fresh not-carrying status (`BlendfulCarryGate`, M-3); disabling the last Turn Assist feature clears published carry/turn state (M-3); `FmLateral` shares one settings snapshot between carry prediction and Turn Assist (L-1); Sunnylink 45° Turn Hold descriptions updated + recompiled (L-2); Headroom override limit test polls after headroom settles (L-3). NNLC M-1 skipped by choice |
| Remove Gas Accel Boost | merged, PR #29 (`fa404c9`): mode 1 and `selfdrive/controls/lib/accel_boost.py` (Gas Override Boost) removed; numbers kept (0, 2-5), a stored 1 reads and shows as Off; comma 4 button `FmAccelBoostPicker` stores mode numbers |
| Driving Personality Retune from openpilot | merged, PR #30 (`d04d4b1`): mode 5 runs openpilot's `AccelBoost` (#39248) unchanged at `selfdrive/controls/lib/accel_boost.py` (+0.3 / 0.15 / 0 bias plus 20 / 10 / 0 % gain, only while the plan runs ahead), reset with the planner as openpilot; Relaxed follows at 1.45 s like Standard (#39440); Hold Boost in Curves `FM_OpBoostCurveHold` (on by default) gates it with openpilot's CurveSpeed (`curve_speed.py`, read only, never added to the target; plannerd reads `vehicleParameters`, ignored for validity); `test_fm_personality_settings.py` covers follow time, Following Time Offset, stop distance + personality link and following distance for every mode |
| Rivian counters 0-14 | merged, PR #31 (`c0e665b`): commaai/opendbc #4077 in `opendbc_repo/` (packer and parser; openpilot now checks Rivian counters like the panda) |
| hardwared NetworkMetered on change | merged, PR #32 (`fd96b7b`): openpilot #39481's hardwared lines |
| Nov 28 sunnypilot sync | merged, PR #35 (`5332fc67`): sunnypilot `6b3ac1276` (openpilot `c65119ce1`, AGNOS 20.6, tinygrad `3589d75`, modeld_v2 #2096/#2097), opendbc re-vendored on `6ae14e59` with AP/FM's delta, #4102; independent review found no Rivian panda change (see the section above); + Rivian zero-cut / envelope tests `71aff5c`, qrcode LFS fix `da0ba8a` |
| MPC picker | merged, PR #36 (`4f1d891`): `FM_LongMpcMode` Default MPC / OP MPC (openpilot #39445), each with its own gap settings (OP MPC floored at 5.5 m / 0 %), see the section above |

## Reference (unchanged from before)

- **Frankie's side:** Windows PowerShell. Comma at `192.168.1.246`, user `comma`. Always `scp -O`. Say which prompt each
  command runs at (`PS C:\...>` or after `ssh comma@192.168.1.246`). He mostly talks from the Claude app on his phone.
- **Local workspace (Nov 28):** WSL2 Ubuntu 24.04 on his desktop PC (RTX 3080 Ti), set up by `tools/fm/wsl_setup.sh`
  (clone at `~/fmpilot`, `ssh comma` alias, Claude Code). Local Claude Code sessions follow the repo's `CLAUDE.md`
  (mirrors the Project rules; keep the two in step) and can be driven from his phone with `claude --remote-control`.
  Use it for builds, full test runs, pulling rlogs straight from the comma and GPU model comparisons.
- **Logs on command (Nov 28):** `tools/fm/connect.py` + the `comma-logs` Claude Code skill (`.claude/skills/`): local
  sessions fetch a drive he names by time, date or route through comma connect (cloud list, athena upload request,
  download to `~/fm-logs/<route>--<n>/`), also while he drives on his phone hotspot. Signed in on the PC (token in
  `~/.comma/auth.json`); his account has three devices, the truck's comma 4 is `ca7c5c9bf40939cc` (saved in
  `~/.comma/fm_connect.json`). Live test Nov 28: listing, an rlog already in the cloud and a fresh upload all worked;
  the parked truck's Wi-Fi upload needed 10 tries (~7 min) for one 13 MB segment. Cloud chats can't use it.
- **His settings and usage:** never inferred from this file; he has driven all FM features. The migration copies what
  is set on the device.
- **Logs:** one-minute segments, `<route>--<n>/rlog.zst`. Model name only logged in `--0`. `tools/fm` joins segments.
- **Signs:** curvature and lateral accel positive **right**; angle, hand torque and torque commands (incl.
  `carOutput.actuatorsOutput.torqueOutputCan`, same sign as `actuators.torque`) positive **left**. Hand torque reads
  *against* openpilot from wheel reaction when loose.
- **Torque controller:** with `EnforceTorqueControl` on and `TorqueControlTune` 0, or Enforce off, sunnypilot runs
  **v0** (`latcontrol_torque_v0.py`), not v1. `torqueState.version` says which.
- **Safety:** never weaken driver monitoring; discuss panda safety limit or steering torque cap changes with him first
  (the Max Torque slider following the panda limit is agreed, 385 = stock).
