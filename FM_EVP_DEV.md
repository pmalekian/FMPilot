# fm-evp-dev: EVPilot `dev` on FM's dual-intercept angle harness, AGNOS 20.6

EVPilot's `dev` branch (evpilotgo/openpilot, base `5dd526ea`, Dec 2026: the v27 model list, ACC-off alert, OSM
"Around Me", navd lanes, models/tinygrad bump, and `lead` merged in) with only the plumbing that FM Pilot's
dual-intercept angle harness needs, moved from EVPilot's AGNOS 19.9 to 20.6. The aim is to drive EVPilot exactly as its
`dev` users do (models, planner, Set
Speed Assist, lead sensitivity, angle and torque steering, settings, UI), on Frankie's 2022 R1S with the comma 4 on the
primary intercept and a red panda on the front-object network, instead of xnor's angle box.

## fm-sync/evp-turn-plan (Dec 12, 2026): FM Turn Plan (blinker + navigation + OSM), all off by default

Off `fm-evp-sync` `a4b1f043`. What the blinker means, where the turn is, and how fast to take it. The driver still
signals every turn; nothing steers or brakes without the blinker.
- **Turn Plan** (`FM_TurnPlan`): new process `fm_turnd` (5 Hz) publishes `fmTurnPlan` (custom.capnp `FmTurnPlan`, the
  CustomReserved11 slot, Event @137; @138 is map-lanes' fmMap and @143 the FM line's fmPlan). Map: the offline OSM tiles sunnypilot's mapd already downloads (Settings > OSM,
  `/data/media/0/osm/offline`), read with mapd's own schema (`fm_osm_offline.capnp`) into a small road graph
  (`fm_osm_map.py`; areas load on a thread and are cached as .npz in `osm/fm_turnplan_cache`). Route: `navInstruction`
  (comma's navd, `NavigationEnabled`) when a route is active. With the blinker on (`fm_turn_plan.decide`): a turn when
  the route's next turn is that way within 200 m, or (no route, or the blinker disagrees: the blinker wins) when OSM has a
  road leaving that way within 150 m and the road under the truck has 1 lane our way (or isn't tagged); otherwise a lane
  change (2+ lanes our way, or nothing leaves that way). Logged with the desire/slowdown "shadow" values, so a drive with
  only this on shows what the two options would do.
- **Turn Desire Above 20 mph** (`FM_TurnPlanDesire`): in `DesireHelper`, above the turn-desire speed (LaneTurnValue,
  20 mph max) a planned turn blocks the lane change and starts the turn desire at max(35 m, 5.5 s) before the turn. Per
  blinker (`DesireGate`): the block is latched; it is released only once and for good by a nudge toward the blinker
  before the turn desire starts, a lane change already under way (never aborted, e.g. Nudgeless ALC), going more than
  5 mph over the trusted speed (map alone 35 mph, with the route 45 mph), or passing the turn point by 15 m. A started
  turn desire is held through the turn (also as speed drops below the turn-desire speed) until the blinker goes off,
  the turn point is 15 m behind without the truck turning, or 25 s. A car in the blind spot never starts it.
- **Slow Down for the Turn** (`FM_TurnPlanSlow`): in the longitudinal planner, a planned turn adds an acceleration cap
  (`TurnSlowPlanner`, like Camera Curve Speed) that brings the truck to 12.5 mph (right) / 13.7 mph (left) / 18 mph
  (30-60 deg) at the junction and holds it through the junction (max 10 s), at most -1.5 m/s^2, rate-limited in
  (1 m/s^3) and out (1.5 m/s^3); same speed limits as the desire. The turn is the blinker's planned turn, or (Dec 14)
  with a route the route's next turn within 300 m, before any blinker (`slow_turn`; starts once -0.5 m/s^2 is needed,
  ~155 m out at 30 mph, 300 m at 45 mph). Gas cancels it for that turn; a lane change (`laneChangeState` or a nudge
  toward the blinker) cancels blinker slowing and pauses route slowing; a blinker the other way pauses route slowing.
  `fmTurnPlan.navAngle` / `navSlight` carry the route turn's OSM angle. Needs openpilot longitudinal.
- **Robustness:** `fm_turnd` is in selfdrived's ignored processes (a crash or restart never disengages; consumers see a
  stale plan and ignore it); runs at nice 10; keeps at most 6 map areas; a missing/unreadable area is retried after
  2 min; .npz cache compressed, at most 40 files. PC: 4-area build 0.5 s from cache (2.7 s cold), ~110 MB RSS.
- **Offline checks (Dec 12, Frankie's 537 blinker events, mapd tiles, scripts `~/fm-scratch/turnplan/`):** at >= 20 mph
  the turn desire would start on 75 % of turns (181/240, median 4.5 s ahead; 35+ mph turns mostly left to the lane
  change by the speed limit) and on 0 of 40 lane changes; 0 of 40 lane changes blocked. Slowdown, closed loop: starts a
  median 47 m before the turn, peak -1.0 m/s^2 (late blinkers); his own turn speeds were 12.5 mph right / 13.7 mph
  left. Chronos replays (Dec 11): the turn desire raises the turn on 5/5 lefts and 7/9 rights at low speed; at 20-50 mph
  (MLP session, 12 turns) it adds ~10 % turn curvature and ~0.15 m earlier lean vs a lane change. `fm_turnd` run on the
  PC on a replayed drive: map in ~1-2 s, the left turn planned 45 m ahead with the shadow turn desire on.
- **Independent review (Dec 12)** found 2 blockers (selfdrived process check; Event slot clash) and 8 should-fixes
  (lane change abort/flicker, block speed limit, latch outliving the junction, slowdown ignoring lane changes and
  stepping, map build cost, failed-area retry); all fixed in the follow-up commits, with tests.
- **Not verified:** on-device CPU, memory and map load time; closed-loop driving; nav (off on Frankie's comma); OSM lane
  tags are missing on many roads (untagged = 1 lane our way); mapd's oneWay is a bool (oneway=-1 ways and untagged
  roundabouts read as two-way); at 35-45 mph (route only) the turn desire comes up to ~110 m early.
- Credits: mapd offline schema (pfeiferj/openpilot-mapd, MIT); the nav maneuver -> turn mapping follows
  lukasloetkolben's rivian-nav-intent `nav_intent.py` (MIT).

## fm-evp-sync (Dec 11, 2026): EVPilot dev bff1afbd + everything on fm-sync/evp-rivian-sensors

`fm-evp-dev` + EVPilot `dev` `bff1afbd` (sunnypilot master `291ec773`, **AGNOS 20.8**: the first boot reflashes) +
`fm-sync/evp-rivian-sensors` `046bbc1b`. `fm-evp-dev` and `fm-sync/evp-rivian-sensors` are left as they were, as the
fallback. Merge choices (details in the two merge commits):
- **Turn Follow** (`FM_TurnFollowPlan`, now a picker, default Off): Off / FM Pilot (the old toggle's "on") / EVPilot
  (`lane_turn_gain.py`: plan 0.3 s ahead, only tighter, rights capped at 1.3x, fades as the turn unwinds). One at a time.
- **Repeat the Turn Desire** (`FM_TurnDesireRepeat`, now a picker, default Off): Off / sunnypilot #2097 (the old "on") /
  EVPilot (re-send every 3 s until the truck has turned, 5 s cooldown after a turn) / FM Pilot (Dec 14: EVPilot's, but
  no repeats while stopped (< 0.25 m/s, until > 0.6 m/s), one right away on moving off unless one went out < 1.5 s ago).
- **Smooth the Turn Request** (`FM_TurnDesireSmooth`, off; Dec 14): during a blinker turn a 0.1 s low-pass on the
  model's curvature request in controlsd (`fm_turn_smooth.py`), before Turn Follow / No Swing-Out; any repeat choice.
- **Let Me Tighten Slow Turns** (`FM_TorqueAssistYield`, off): EVPilot's torque yield `85ed55f6`, which EVPilot runs always.
- **Lead Sensitivity kept** (EVPilot removed it in `eb67e495`).
- **Accel picker**: upstream replaced EVPilot's gas-override boost with comma's personality boost (#39248). EP: Set
  Speed = what EVPilot runs now (comma's boost + Set Speed Assist); OP: Boost = comma's boost alone; Off = none.
  openpilot's CurveSpeed slowdown now applies in every mode. FM's `op_accel_boost.py` copy is gone.
- **MPC picker**: EP MPC (default) stays radar-only; OP MPC gets upstream's newer distance-based radar fallback. Note
  EVPilot itself now always runs the model-lead MPC (= OP MPC).
- Panda: upstream's `rivian.h` cleanup (no limit changes) + the red panda's `SECONDARY_TX` mode; panda submodule bumped.
- pandad: upstream dropped `comms_healthy` (#39374); the USB red panda keeps its own `connected_`.
- Checks (WSL): full `scons` clean; ruff clean except upstream's own `tools/scripts` PLR1722; Sunnylink compile +
  validate pass; targeted tests pass (FM turn/long/curve/soft-stop/queue tests, EVPilot lane turn tests, Rivian car +
  safety tests). Upstream dropped pytest from `pyproject.toml`: `uv pip install pytest pytest-timeout` in the venv.
  Not run: the full CLAUDE.md suite, model replays, on-device.

## What's added (nothing else changes)

- **pandad: the red panda over USB** (cherry-picked from FM `fm-dev-sync-a`: `495243d5`, `ea0fdd86`, `89bb7d5d`,
  `4bb7611e`, `6c5d2c94`, `e3b3d8de`): USB comms, the external panda on its own thread (buses 4-6, SILENT until the
  car declares a second safety config), side USB-C port forced to host mode (skipped while EVPilot's Jetlink link is
  on), red panda flashing in `pandad.py`, a panda on USB isn't taken for a chestnut. EVPilot's pandad base and its
  sendcan keepalive stay; the keepalive's fills also reach the red panda and cover the bus-4 copies.
- **Panda safety** (`rivian.h`): one new mode for the red panda, `SECONDARY_TX` (param 2): it may send only
  0x110/0x100 on its bus 0, angle within +-500 deg, no state-dependent checks. The internal panda's rules are
  EVPilot's, unchanged.
- **Car code**: detection of the harness (front-object traffic on bus 4, no park-assist signature) sets
  `ANGLE_HARNESS`, adds the red panda's config and lifts EVPilot's dashcam-only (it otherwise needs xnor's 0x1310).
  The same 0x110 and 0x100 EVPilot sends on bus 0 also go out on bus 4; the bus-4 0x100 keeps the stock front-object
  `ACM_Unkown1` (read from bus 6).
- **selfdrived/MADS**: the red panda's mirror config doesn't count in the controls-allowed checks (FM `f405e9e1`).

- **AGNOS 20.6** (so the comma, already on 20.6, doesn't reflash): openpilot's AGNOS 20.1-20.6 commits and the UI
  changes 20.4 needs (CPU rendering, nanobind `raylib_nb`, shared CameraView, polygon instead of the shader polygon)
  cherry-picked from upstream, plus `FM Pilot: port sunnypilot/EVPilot UI to raylib_nb` for the sunnypilot and
  EVPilot screens. The AGNOS manifest is identical to `fm-dev-sync-a`'s. Not taken: upstream's msgq and op.sh changes.

- **FM additions Frankie asked for (Dec 7; all default off / EVPilot's):**
  - Blendful down to 0.3 m/s (FM `a5a28b3b`) and a Blendful Lane Centering toggle in Sunnylink Models (sunnypilot's
    `Blendful` param; EVPilot has no toggle for it).
  - Sunnylink Cruise > **MPC** (`FM_LongMpcMode`): EP MPC (EVPilot's, default) or OP MPC (openpilot #39445).
  - Sunnylink Cruise > **Accel** (`FM_AccelBoostMode`): Off (stored 0, no boost), EP: Set Speed (EVPilot's gas boost +
    Set Speed Assist, default, stored 3) or OP: Boost (openpilot #39248, stored 5). Dec 9: EVPilot's Set Speed Assist
    toggle is removed (Sunnylink and the comma's Cruise menu); EP: Set Speed always includes it. Same keys and values as FM Pilot, so a choice
    carries across branches. Code: `sunnypilot/selfdrive/controls/lib/fm_evp_long_modes.py`.
  - Checks: planner replay of `00000148` (`~/fm-evp-replay/plan_replay.py`, open loop, the drive's own params): EP/EP
    reproduces the logged aTarget (mean |d| 0.012 m/s^2); OP MPC within +-0.46 of EP; OP Boost gives 0.1-1.0 m/s^2 less
    accel than Set Speed Assist in 25% of frames (smaller boost), same minimum.

- **Curb Guard** (Dec 7; `FM_AngleCurbGuard`, Sunnylink Vehicle > Rivian, default off): FM's front-ultrasonic guard
  ported as `opendbc/car/rivian/fm_curb_guard.py`, ahead of EVPilot's angle limits; acts hands-off only. Park-assist
  messages from FM's DBC (red panda bus 5, 50 Hz on 00000148). Tests `test_fm_curb_guard.py` (14). Open-loop replay
  of 00000147/00000148 (`~/fm-evp-replay/curb_replay.py`): it would act on 27 frames, at most 2.3 deg; the 147 --2
  +41 curb was at 12.5 mph, above its 10 mph limit.
- **openpilot's OP MPC tests** (`test_op_mpc_maneuvers.py`, `maneuver_model.py`): openpilot #39445's maneuvers and
  adversarial maneuvers for OP MPC + OP Boost, OP MPC + EP Set Speed, EP MPC + EP Set Speed: 708 passed. Closest gap
  with OP MPC 1.61 m (either accel mode); `~/fm-evp-replay/adv_gap_report.py`.
- **Quiet road-edge block** (Dec 7): `laneChangeRoadEdge` is a gray message with no sound.
- **Queue Guard** (Dec 7; Sunnylink Steering > Queue Guard; `FM_TurnQueueGuard`, `...PullAway`, `FM_TurnQueueStraight`
  off, `...Creep` on): FM's `fm_queue_guard.py` / `fm_queue_straight.py` unchanged. The hold withholds the lane turn
  desire in `desire_helper.py` (both modelds now subscribe to radarState); `modelDataV2SP.fmQueueHold` /
  `fmQueueStraight` (new fields @10, @11); controlsd caps steering toward the held side after off-tracking. Replayed on
  00000147/00000148 with every option on (`~/fm-evp-replay/queue_replay.py`): no hold (no queue matched).
  Dec 9: **Catch Rolling Up to a Queue** (`FM_TurnQueueGuardApproach` off): also holds while rolling at 2-15 mph once a
  stopped car (under 0.5 m/s) that the radar tracks and the model sees (lead probability 0.3+) has been within 30 m for
  0.5 s, wheel under 30 deg into the turn; rides out 1.5 s radar dropouts, ends at 32 m (or pull-away), hands over to the
  creep hold once creeping within 10 m. From 00000154 --11 +42.4 s. Replayed on every local EVPilot rlog (147-155,
  `~/fm-scratch/dec9/both_replay.py`): holds there from +41.0 s (13 mph, car at 24 m) and at 00000148 --0 +43.5 s (a
  queue); without the radar+model and 0.5 m/s rules it also held falsely at 00000155 --0 +36.6 s (Dec 8's clean right
  turn) and 00000147 --1 +111.5 s.
  Dec 10: **Catch a Crawling Queue (Rivian's Camera)** (`FM_TurnQueueGuardRivian` off, under Catch Rolling Up to a
  Queue; needs the red panda; lefts only): the approach hold's 0.5 m/s rule misses a queue that crawls. With this on, a
  left also holds while rolling 1 m/s-15 mph behind a radar+model car within 30 m that is under 3 m/s (and above
  -0.5) once Rivian's windshield camera shows exactly that car in the truck's path for 0.5 s (object list
  0x225-0x22b, `fmCarState.rivianObjects` @39/@40, `opendbc/car/rivian/fm_front_objects.py`: whole E2E-checked cycles
  only, decoded once per cycle; `fm_queue_rivian.match_lead`: by distance, speed and side, never by slot). Two
  candidates, no fresh list, or out of the path: no confirmation, and today's rules decide in the same frame (no
  one-frame gap: modeld pulses a desire on its rising edge). A lead moving aside or a radar jump opens a 1 s window to
  take a stopped/crawling car behind it. Ends on a real pull-away (lead >= 4 m/s, or >= 2 m/s and pulling away from the
  truck by >= 0.5 m/s, for 0.5 s); the same car isn't taken again until it is under 1 m/s, so stop-and-go stays held.
  Keep Steering Straight only applies to it under 6 mph. Errors in the reader (card) or the matcher (modeld) fall back
  to today's guard. Logged: `modelDataV2SP.fmQueueRule` @14, `fmQueueRivianMatch` @15, `fmQueueRivianDist/Lat` @16/@17.
  Replay of every local EVPilot rlog (147-15b, settings per segment from initData; `~/fm-evp-replay/dec10/queue/`):
  key off 0 of 278,494 frames differ; today's guard = the logged holds in 134,542 of 134,554 frames. Today's guard:
  12 holds; a plain 3 m/s threshold adds 00000149 --1 +50.0 s (a left, 2.2 s earlier) and 0000015a --2 +23.5 s (a right
  mid-corner behind a turning car: unwanted); the camera-confirmed version adds only 00000149 --1 (+50.0-52.7 s). No
  version holds at 00000155 --0 +36.6 s (clean right) or 00000156 --5 +40.7-44.5 s: that was not a queue but an
  unprotected left at a light, the car ahead had turned out of the path (camera lateral -2 to -4 m by +41.0 s) before
  the truck fell under 15 mph at +41.67 s, the lead after that was a model-only phantom, then an oncoming car came
  through (qcamera, radar and camera agree). That needs a yield-to-oncoming check, not Queue Guard. Release from the
  lead's first acceleration: today's holds 0.05-3.65 s; no crawling-left release is in the logs, a mirrored 0000015a --2
  releases 2.36 s after the lead starts (0.45 s after it starts pulling away from the truck, which was still closing).
  Card CPU +1.6-2.0 ms/s on the PC with the key off. An independent review found a one-frame desire gap, a release
  when a lead moved aside, the right-turn hold and the speed-up release tuned on that right; all fixed as above.
  Pre-existing, not changed: the creep/approach rules accept negative lead speeds (00000156 --6 +18.0 s: a creep hold
  for a car crossing at -4.9 m/s).
- **Follow the Plan in Turns** (Dec 8; Sunnylink Steering; `FM_TurnFollowPlan` off): FM's 58daffc9 standalone in
  `fm_follow_plan.py` (EVPilot has no Turn Assist), plan read 1 s ahead instead of 0.3 s. In controlsd the model's request
  is kept within 20 % + 0.01 1/m of the plan's curve during a blinker turn (laneTurnDirection), full under 15 mph, gone by
  20, before Lane Guard and off-tracking. Replayed on every EVPilot blinker turn with rlogs (147-14f): hands-off turns
  change by at most 0.011 1/m; in the 12 turns it changes by more than 0.03 (all ones Frankie took over) the guarded peak
  is at or below the curve he then drove. At 0.3 s it changed nothing (plan as late as the request).
  Dec 9: **queued car gate**: no change while a car under 2 m/s is within 30 m in the path (seen 0.3 s with the wheel
  under 30 deg into the turn), and for 1.5 s after (00000154 --11 +42.4 s: it pulled the wheel to 102 deg toward a car
  stopped 19-25 m ahead). **Stopped mid-turn**: it scales out as the plan's speed 1 s ahead drops from 2 to 1 m/s (the
  plan's curve reads straight at a stop; 00000148 --1 +69-73 s it would have unwound 0.068 to 0.011 at 0 mph). Replayed
  vs the installed version on every local EVPilot rlog: changes only at 00000154 --11 (0.041), the two stopped-mid-turn
  spots (00000148 --0, --1) and 0000014e --6 +408 s (0.016 at 7 mph).
- **Left-turn off-tracking gain** (Dec 7; `FM_OfftrackSplit` off, `FM_OfftrackLeftGain` 0.5; sub-items of Rear-Axle
  Off-Tracking Compensation): with the split on, the stock gain applies to rights, the left gain to lefts.
- **No Swing-Out at the Start of a Turn** (Dec 9; Sunnylink Steering, after Follow the Plan; `FM_TurnNoSwingOut`, off;
  `fm_turn_start.py`, logged in `carControlSP.fmTurnStartCut`): Chronos sometimes steers the other way at the start of a
  slow blinker turn (00000156 --1 +43 s: right to 0.025 1/m, 65 deg, within 0.1 s of a left desire, its plan still
  straight; 4 of 6 rolling left starts Dec 7-9). From the turn desire until 10 m or the wheel 30 deg into the turn, the
  request away from the turn is held to the approach's own steering (low-passed 0.3 s before the desire) + 0.003 1/m
  (~8 deg); into the turn never limited; eases in from where it is, lifts over 0.5 s; full under 15 mph, gone by 20.
  Open-loop replay on all 75 blinker turns in the local Dec 7-9 rlogs vs the logged request (the build with it off):
  00000156 --1 +43 s cut to 0.003 for 2.0 s (max 0.025, ~65 deg; est. 0.5 m / 5.5 deg less swing-out by the end),
  00000148 --0 +40.3 s 0.016 -> ~0.007 (23 deg off), 00000149 --2 +5.7 s 8 deg off; 5 others under 5 deg for under 0.5 s;
  no change in any of the 19 hands-off turns (15 lefts, 4 of them begun stopped, and 4 rights; incl. 00000147 --1
  +49.5 s, whose right lean began before the desire); the time the request first reaches 0.01 1/m into the turn
  unchanged in all 75. Script
  `~/fm-evp-replay/swing_replay.py` (outside the repo). Not verified: closed loop (how Chronos steers once the truck isn't
  swung out: whether the turn then starts later or cuts tighter); turns not in the local logs.

- **Upstream fixes** (Dec 9; branch `fm-sync/evp-rivian-sensors`):
  - **Lead parsing** (sunnypilot #2168): modeld_v2 read the 144-element lead output with the wrong layout, so
    `leadsV3` stds were garbage (00000157 --8, Smoked Cheddar: xStd max 59874 m, median ~319 m); radard matches radar
    tracks to the model's lead with them. Unit tests only; not yet checked on a new drive's logs.
  - **hasLead counts leadTwo** (openpilot #39525): feeds `leadVisible` and the comma four's lead indicator only.
  - **No lane-change nudge from a press held through engage** (openpilot #39549), FM test `test_fm_lane_change_nudge.py`.
  - **Repeat the Turn Desire** (sunnypilot #2097's desire part; Sunnylink Steering, after No Swing-Out;
    `FM_TurnDesireRepeat`, off): modeld only pulses a desire when it turns on; with this on the turn desire drops for
    one model frame every 98 (~4.9 s) so Chronos gets it again in a long turn. `laneTurnDirection` is unchanged.
    Not verified: any effect on Chronos turns (needs a drive; can't be replayed from rlogs).
  - **Model state buffers** (Dec 10; openpilot #39534; stock modeld and modeld_v2's native adapter, always on): the
    model's next-state outputs were views of its state inputs, so it could overwrite queue rows it was still reading
    (comma saw lost `state_desire_q` rows on a comma four). They now get their own buffers and swap after each run.
    Dec 9 offroad test on the comma with Chronos (`~/fm-scratch/dec9/state_q_test.py`): 0 lost rows in 32k frames before
    and after, outputs bit-identical, run time unchanged (~34 ms). Test `test_state_swap.py` (fails on the old code).
    Not verified: a drive; stock modeld (unused with a ModelManager bundle) on the device.

- **Rivian sensors** (Dec 9; branch `fm-sync/evp-rivian-sensors`, every feature off by default):
  - **Groundwork:** `rivian_front_object.dbc` (from FM's `fm-sync/rivian-sensors`) with the near lines' offset,
    heading, curvature (~2.2e-6 1/m per bit, to about an 80 m radius, ~0 below 50 m) and range, and the AUTOSAR E2E P4
    header on every message: opendbc checks the CRC-32/AUTOSAR, the data ID and the counter, so a bad frame is dropped
    (every 0x210-0x2a4 frame of 0000014e --2 passes). carstate parses 0x2a3/0x2a4 from bus 4 (harness only, never
    makes CAN invalid); card publishes `fmCarState` (log @142, FM's struct id and fields 0-27, plus offsets,
    curvatures, ranges @28-33 and the side ultrasonics' closest reading in the last 60 ms @34-37).
  - **Yellow Line Lane Change Block** (Sunnylink Steering > lane change, `FM_YellowLineLaneChangeBlock`): FM's
    `fm_yellow_line.py` (ada6602e) in both modelds. From 20 mph, a solid/double yellow left line makes a left lane
    change act like one toward a road edge: alert, an automatic one waits, a nudge still goes; not while slowing
    0.5 m/s^2. Dec 7-9: 24 left-blinker episodes above 20 mph, on at the start of 4 (left-turn lanes begun by nudge).
  - **Curb Guard: Watch the Rear Wheels** (sub-item of Curb Guard, `FM_AngleCurbGuardRear`): at 60 deg or more into a
    slow turn the inside rear sensors count like the front ones, and the outside rear (which swings toward a curb on
    the far side) is only watched then too, so it can't release the front guard early. Dec 7-9: no frame changed;
    the inside rear never read under 0.74 m in 76 tight turns.
  - **Soft Final Stop** (Sunnylink Vehicle > Rivian, `FM_SoftFinalStop`): in the stopping state, while the wheels
    still turn under 0.5 m/s and the truck is still slowing (aEgo under -0.1, so not on a creep the plan stops, and a
    stalled stop hands back to the ramp), the request is held (at most 1 s, plan above -0.5) instead of ramping to
    stopAccel -0.2; once stopped it ramps as before. Replay of the 3 Dec 7-9 stops: -0.01 instead of -0.21 for the
    last ~0.6-0.7 s, handing back ~0.1 s before standstill.
    Dec 10: **stop feedback + a shadow candidate** (`fm_soft_stop_fb.py`; logged in `carControlSP.fmSoftStopFb` @7;
    sent only with the hidden `FM_SoftFinalStopFeedback`, off, no Sunnylink entry, until longitudinal-active logs show
    how the truck answers it). `fmCarState` @45-@54 log the VDM's 0x152 (`vdmLfcRequestType` 0 regen only / 1 friction
    torque request / 2 standstill hold; type 3 never seen, type 0 is not a release; request Nm, brake light, EPB) and the
    ESP's 0x208 (`espBrakeTorque` = friction applied, Nm; LFC active; HHC never set), primary bus, checksums checked
    (no counter check: the DBC sets none), fresh within 100 ms. What the truck does (8 openpilot-long stops, Dec 7-9,
    Chronos/CCM/SCM; jerk from the IMU -0.8..+0.5 s around standstill): stock ramp (6 stops) -> the VDM asks friction
    -528..-1010 Nm, friction lands 0.17-0.59 s before standstill, jerk 3.0-5.0 m/s^3, 0.12-0.16 m from the stopping
    state, gap 5.4-8.8 m, type 2 hold +0.51-0.66 s; today's Soft Final Stop (0000015a --6, 0000015b --6) -> regen only
    on the approach, friction only after standstill (+0.45/+0.54 s), jerk 1.5/0.9, 0.18-0.20 m, applied friction at
    hold level +0.56/+0.82 s, type 2 +0.56/+2.55 s; every stop reads -0.03 m/s briefly after standstill. The candidate
    eases the last ramp to -0.05 only while the truck slows >= 0.15 m/s^2 (aEgo, so a stall shows as fast as in today's
    soft) and would stop within 1.5 s; the plan under -0.5, the lead's gap at the stop (less any roll-back) under 2.5 m,
    stale feedback or radarState, a stall, or 1.5 s easing take the stock ramp for the rest of the stop. The VDM's own
    -700 Nm pre-hold squeeze is only logged (`vdmStrong`): the review showed it is the truck's normal answer to the stock
    ramp. Open loop on the 8 stops: it eases to standstill in 4 (153 --2/--7/--8, 154 --1) and hands back on a stall
    0.07-0.33 s before standstill in the others, the same frame today's soft lets go; 00000151 --3 (plan -0.58) stock at
    once. An error in it can't touch longcontrol (stock path). Also found: controlsd's carControl ran ~83 Hz in
    0000014b --2, so frame-counted timers read up to ~17 % short. **Not verified:** how the VDM answers -0.05 (stays at
    type 1 with nothing applied, or regen only; whether friction still lands before standstill); a sloped stop.
  - **Low-Speed Blind Spot** (Sunnylink Models, under Lane Turn Desire, `FM_ParkBlindspot`): under 20 mph in drive,
    the side ultrasonics (1.3-3.0 m, inside the model's road edge, rear first then front within 3 s, or both 1 s) hold
    the start of a turn desire toward that side. 5.8 h replay: vs Rivian's flag at 16-30 mph recall 0.68, precision
    0.80; 0 of 208 blinker turns under 20 mph held before starting. No alert when it holds. A car alongside no longer
    cancels a Queue Guard hold (the turn direction is read from the lane turn controller, which Queue Guard blanks).
  - **Park Sensors icon** (Sunnylink Visuals, `FM_ParkSensorsUI`): `sunnypilot/onroad/park_sensors.py` on the comma 4
    HUD. A small top-down truck in the top-right corner (above the right blind-spot icon), one arc per ultrasonic
    (`fmCarState.parkSensors`, all 12 in FDS..RPS order): amber <= 1.5 m, orange < 0.9, red < 0.4, closer arcs drawn
    nearer the truck and thicker; no number. Shown below 15 km/h (off above 18) or in reverse, only while something is
    close; a sensor goes closer after 0.2 s and back out after 0.5 s; fades in/out. Display only.
  - **Camera Curve Speed** (Sunnylink Cruise > Smart Cruise Control, `FM_CameraCurveSpeed`): `fm_camera_curve.py`, a
    planner candidate. From 40 mph with long active and no gas: the lane centre's curvature (both lines, within
    4e-4) stops acceleration at v^2|k| >= 1.5 m/s^2 and eases toward 2.0 past it (no harder than -0.5); releases 1 s
    under 1.2, then +0.5 m/s^2 for 2 s; held through blinkers and lane changes. Logged in
    `longitudinalPlanSP.fmCameraCurve`. 68 min of highway: 4 episodes, all real curves; the one that changes the
    plan is 00000123 --20 +47 s (+0.2-0.3 m/s^2 asked in a 1.3-1.5 m/s^2 curve, capped to 0 for ~7 s). It sees the
    curve the truck is in (~0.1 s preview), so it can't slow before one. No Experimental Mode switch on this branch,
    so no such gate. The study's headline gain (00000123 --20 +54-60 s) was the driver's gas pedal, not openpilot.
    `fmCameraCurve` is `LongitudinalPlanSP` @9 (FM's line has `accelerationControlBoostRequestedDEPRECATED` at @8).
  - **Lane Guard: Watch the Side Sensors** (Sunnylink Steering, under Lane Guard, `FM_LaneGuardUltrasonics`):
    `fm_lane_guard_ultrasonic.py`. Something within 0.7 m of the body on one side for 0.3 s (front or rear side sensor;
    misses up to 0.15 s bridged; about 0.25 s of real echo) is guarded by EVPilot's Lane Guard like a road edge with a
    0.7 m margin, at its near lookahead points, through its own low-pass, jerk limit and 0.4 m/s^2 cap. The object is
    taken to run along that side's line (else edge, else the plan), so the gap ahead grows as the plan moves away and
    shrinks as it drifts in. The push never takes more than the room the model sees on the other side (trusted line
    less 0.25 m, edge less 0.15 m), 0.15 m when it sees neither; the other side's line never pushes the body toward
    the object, its edge only to within 0.15 m of it. Paused with the lines (blinker, lane change); Lane Guard's own
    speed (18 mph) and driver-steering pauses apply. Logged in `carControlSP.laneGuard` (`leftObjectGap`/
    `rightObjectGap`, source `ultrasonic`). Real-path replay (bus 5 -> park DBC -> fmCarState -> Lane Guard, Rivian
    tune, on the logged model): of 374 Dec 1-9 segments only 3 read under 0.75 m above 18 mph; it acts once,
    00000112 --1 +3.4 s (0.66 m on the right for 0.3 s at 20 mph, 0.8e-4 1/m, 0.01 m/s^2). A backstop for a barrier
    or a car drifting in, not a bias. An independent review found no bugs; its three design points (the other line
    could still push toward the object, the filter passed ~0.1 s echoes, the gap ignored the plan) are fixed.
  - **Borrow a Missing Lane Line** (Dec 10; Sunnylink Models, under Blendful Lane Centering, `FM_BlendfulBorrowLine`,
    off; `sunnypilot/modeld_v2/fm_lane_borrow.py`): when the comma loses one near line but is sure of the other, Blendful
    (only Blendful: `modelV2` is untouched) briefly gets a line on the missing side: the comma's sure line shifted by
    Rivian's lane width scaled to the comma's (Rivian reads lanes ~12 % wider; the ratio is learned while both see both
    lines). Rivian confirms and gates it, it doesn't shape it. Gates: Rivian fresh and detecting both lines (detected 3,
    not a coasting 2; new `fmCarState` @41-@44 headings and raw detected) with 15 m range, Rivian's two lines parallel
    (heading difference <= 0.01 rad for 0.5 s: splits, tapers, merges stay off), the scaled width within 0.3 m of the
    comma's recent width and steady, the shared stripe where Rivian had it, a learned width from both comma lines within
    the last 3 s (outliers and the last 0.5 s before a dropout never learned), 4.5 m/s or more; 0.15 s settle, 1 s
    smoothstep fade in/out, 3 s real-time cap per dropout. Cut at once and held off 2 s on a blinker, a lane change, a
    Queue Guard hold or any turn direction (also the one Queue Guard blanks). With the toggle off it still runs on a
    second Blendful and logs (`modelDataV2SP` @18-@24: side, weight, width, shift, reason, the other Blendful's
    curvature, toggle), so every drive shows both. Errors anywhere in it fall back to Blendful on the model's output.
    Open-loop replay (67 routes, 8.4 h; Chronos, CCM, SCM, OPM16D; `~/fm-evp-replay/dec10/borrow/`): of 524 dropouts it
    borrows on 78 (99 borrows reach weight 0.5; 37 hit the cap); not borrowed: Rivian not detecting both 143, no recent
    width 98, no sure comma line 57, suppressed 49, width 34, lines diverge 23, settling 17, too short 12, capped 8,
    other 5. Stays off at 202 intersections, 11 splits/tapers, 8 unsignaled lane changes; 2 of 68 far-stripe grabs hit a
    running borrow, which faded from the first frame; 0 suppressed frames with any weight. Entry: lateral accel vs
    Blendful alone median 0.018, p90 0.061, max 0.145 m/s^2 (correction rate p90 0.17 vs 0.16 m/s^3 alone); exit median
    0.018, p90 0.066, max 0.162 (rate p90 0.25 vs 0.22); the replay's own noise in those frames is p50 0.003 / p90 0.014.
    Where the comma's line came back, the borrowed one sat ~6 cm from it (p90 ~17 cm). 00000114 --3 doesn't qualify by
    design: the comma sees neither line there while Rivian sees one (a Rivian-only mode would be a different feature).
    An independent review found coasting lines counted, unguarded learning, no split/taper check, flicker and
    over-counted results; fixed as above. **Not verified:** closed loop, CPU on the comma (0.16 ms per frame on the PC
    for both Blendfuls), lane widths against a tape measure.
  - Checks: tests `test_fm_front_object.py`, `test_fm_car_state.py`, `test_fm_yellow_line.py`, `test_fm_curb_guard.py`,
    `test_fm_front_objects.py`, `test_fm_queue_rivian.py`, `test_fm_soft_stop_fb.py`, `test_fm_lane_borrow.py` (Dec 10)
    (+7), `test_fm_soft_stop.py`, `test_fm_park_blindspot.py`, `test_fm_camera_curve.py`,
    `test_fm_lane_guard_ultrasonic.py`. Replays (open loop) of each on Dec 1-9 logs, scripts outside the repo.
    **Not verified on the truck:** any of it; the VDM's response to the held stop request; a real rear-wheel curb
    approach; closed-loop curve speed; Lane Guard pushing away from a real object (none in the logs).

- **Steering report** (Dec 10; `tools/fm/steer_report.py`, offline, no driving code; README in `tools/fm/`): for a
  bookmark or a route time it explains what the wheel did, stage by stage, with a 0.1 s trace: the model's request;
  controlsd's FM steps (replayed with initData settings and checked against the log); the car code's angle limits
  (recomputed from ext_controller to name the binding one, plus torque limits in torque mode); sendcan vs the panda's
  echo (0x110/0x100/0x120 on buses 0 and 4, echoes at src 128/132, keepalive repeats); both racks' 0x390 (primary on
  src 0, front-object on src 4; primary active 2 with front-object standby 3 is normal); wheel and yaw; driver torque,
  press, hands-on and angle <-> torque handovers. A cause is named only from a strong finding before the driver's input
  that his input went against; otherwise "uncertain" and why (incl. settings that may have changed mid-drive).
  Verified: 00000156 --1 +43.0 s -> model path (0.027 1/m right in a left turn, right after a modeld input change: the
  Queue Guard release); 0000014d --3 +12.4 s -> car code limit (EPAS angle envelope held the wheel at 11 mph for 1 s;
  the takeover itself uncertain). 13 bookmarks (147-15b): 2 Follow the Plan, 2 model under-asked in a turn, 9
  uncertain. Found: pandad's keepalive shifts card's counters after it fills a gap (echoes differ in the counter, so
  the tool matches without counter/checksum); the last ~40 ms of sendcan before a boundary land in the next segment's
  rlog; no angle -> torque handover without driver input in any EVPilot segment. 49 tests
  (`tools/fm/tests/test_steer_report.py`). An independent review found echo pairing, limit naming, ordering and
  torque-limit gaps; fixed.

Not taken from FM: other things that change driving (tuning, Max Torque, FM's angle controller, settings, other turn features).

## Checks (WSL, Dec 6, 2026)

- Dec 10 (`fm-sync/evp-rivian-sensors`, after #1/#3/#4/#7 and #39534): full `scons` clean; the CLAUDE.md suite
  1471 passed, 155 skipped, 0 failed (it hangs after the summary on hardware-test threads, as before); `tools/fm` 49
  passed; ruff clean; Sunnylink compile + validate PASS.
- Full `scons` build clean (pandad with libusb).
- Rivian panda safety, car, MADS, USB/hardware and UI tests: 413 passed, 110 skipped (7 new
  `TestRivianSecondarySafety`). `test_raylib_api.py` (every `rl.*` name exists in raylib_nb) passes. ruff clean.
- UI renders headless from real rlogs (`~/fm-evp-replay/ui_onroad.py`, comma 4 / mici): offroad, settings, and
  onroad engaged on `00000110--776324fe5b--3` (path, lanes, DM icon, wheel, confidence ball). Disengaged, EVPilot's
  onroad screen hides the DM icon (EVPilot's design, not a port issue).
- `opendbc/car/rivian` + sunnypilot Rivian + MADS + USB/host tests: all pass, including `test_fm_evp_harness.py` (9) and
  `test_fm_mirror_panda.py` (3). pandad C++: `test_external_panda`, `test_pandad_canprotocol`, `test_rivian_keepalive`.
- Replay of the real angle drive `0000010f--485e6740c6--0..1` (12,120 frames): detected as the harness (configs rivian
  1 + rivian 2, long box kept), not dashcam-only; every 0x110 copy byte-identical, every 0x100 copy differs only in
  `ACM_Unkown1`; all 24,240 copies pass the red panda's safety. Script: `~/fm-evp-replay/replay.py` (outside the repo).

**Not verified:** any drive on this branch; the UI on the device itself; EVPilot's v27 models under this tinygrad
on the device; EVPilot's own internal-panda angle checks on this truck (its safety vehicle model uses a 3.45 m
wheelbase, as EVPilot ships it).

## Install notes

- AGNOS 20.6, same as FM: no flash either way. (`fm-evp-lead` still pins EVPilot's 19.9.)
- After install, check the build saw libusb: `ls /usr/local/venv/lib/python3*/site-packages | grep -i libusb`, and
  that onroad `pandaStates` has two entries. Without the red panda EVPilot is dashcam-only on this truck.
- FM settings don't apply here; EVPilot's settings start at their defaults.

## Updating from EVPilot

`git fetch evp dev` (remote `https://github.com/evpilotgo/openpilot.git`), merge into `fm-evp-dev`, re-run the checks
above and the replay. If EVPilot moves to AGNOS 20.x itself, drop the AGNOS commits here in favour of theirs.

## Credits

EVPilot (evpilotgo/openpilot; Gerry / gerrylum, Lukas Lötkolben and contributors, MIT): everything except the list
above. openpilot USB comms before #37217 (comma.ai, MIT). The dual-panda idea and the red panda's mirror config after
AdventurePilot's archived `unified-4h` (Uncle-Tony / AdventurePilotDev, MIT). The rest of the harness plumbing is FM
Pilot's own (Frankie Malekian). AGNOS 20.x and the raylib_nb UI port: openpilot (comma.ai, MIT) and sunnypilot (MIT).
The Rivian sensor features: FM Pilot's own decodes and code (`fm-sync/rivian-sensors`, `fm-dev-sync-a`); the E2E
check follows the AUTOSAR E2E Protocol Specification (Profile 4, CRC-32/AUTOSAR); Camera Curve Speed follows the
state-machine pattern of sunnypilot's Smart Cruise Control Vision (MIT); Watch the Side Sensors feeds EVPilot's Lane
Guard (evpilotgo/openpilot, MIT) and uses its guard, margins and limits.
Upstream ports (Dec 9): sunnypilot #2168 lead parsing and #2097's turn-desire repeat (Discountchubbs, MIT); openpilot
#39525 (Armand du Parc Locmaria) and #39549 (ferb-comma) (comma.ai, MIT).
Dec 10: openpilot #39534's next-state buffer swap (comma.ai, MIT). Rivian's camera object list, stop feedback and
lane geometry: FM Pilot's own decodes.
