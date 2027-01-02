# FM Pilot

Frankie Malekian's personal fork of [AdventurePilot](https://github.com/AdventurePilotDev/AdventurePilot) for a 2022
Rivian R1S Launch Edition (Gen 1) with a comma 4 on the torque harness. Every FM Pilot commit starts with "FM Pilot".

## Branch `fm-ap/dec29-port` (FM Pilot on AdventurePilot `upcoming/dev`, Dec 29-30, 2026)

- **What it is.** A fresh port on AdventurePilot `upcoming/dev` (`7176ee58a`) plus the dual-intercept angle harness and
  the features Frankie picked from StarPilot, EVPilot, DeliciousDairy's fork and FM Pilot. AdventurePilot's behavior is
  the default; each new feature has its own setting.
- **Harness.** The comma 4's panda on the primary network, an external red panda on USB on the front-object network
  (listen + mirror only). The longitudinal kit's black panda is left alone.
- **Panda safety** (approved by Frankie): mirror-only mode; extended torque limits with the angle channel; FM Max
  (580 at low speed, stock highway, down 5); FM Max v2 (580 at low speed, Aggressive's highway values, down 7).

All settings below can be changed while driving, except the torque tune (next drive: the panda has its limits). Handover Mode, Overlap and
Steering Controller apply once openpilot has not steered for half a second.

| Feature | Setting | Default | From |
|---|---|---|---|
| Torque tunes on the angle harness: Stock, Highway, Aggressive, Custom, plus FM Max and FM Max v2 | `RivianSteerTune` 0-5 | Stock | AdventurePilot; FM |
| Steering Controller: StarPilot Tuned | `FM_SteerController` | Stock | StarPilot |
| Saved steering values (30), on either controller | `FM_SteerValuesApply`, `FM_SteerVal_*` | Off | StarPilot |
| Torque smoothing isn't a limit | `FM_TorqueSmoothingNotLimit` | Off | FM |
| Wobble damping (stock torque controllers) | `FM_WobbleDamping` | Off | DeliciousDairy |
| Low-speed smoothing: Off / AdventurePilot / DD Softness (angle only) | `FM_SmoothingMode`, `FM_SoftnessLevel` | AdventurePilot | AdventurePilot; DeliciousDairy |
| Crawl Hold switch | `FM_AngleCrawlHold` | On | AdventurePilot |
| Handover Mode: Stock / DD-Angle / EVPilot | `FM_HandoverMode` | Stock | AdventurePilot; DeliciousDairy; EVPilot |
| Angle-Torque Overlap: earlier release on a push, torque prepared under the angle, soft return | `FM_AngleTorqueOverlap` | Off | FM (hand-torque observer: EVPilot) |
| Assist Yield: torque stops pulling back when the driver steers tighter at low speed | `FM_AssistYield` | Off | EVPilot |
| Turn Desire: Off / Lane Turn Desire / Automatic Turn Initiation | `FM_TurnDesire`, `FM_TurnHintOnSignal` | Off (signal picks the side: On) | AdventurePilot; StarPilot |
| Repeat Desires: Off / Stock / EVPilot | `FM_RepeatDesires` | Stock | AdventurePilot / StarPilot; EVPilot |
| Turn stop check | `FM_TurnStopCheck` | Off | FM (StarPilot's stop latch) |
| Turn Mode: Off / StarPilot Turn Assist / EVP Follow Path | `FM_TurnMode` | Off | StarPilot; EVPilot |
| Smooth End of Follow Path: EVP Follow Path lets go over the rest of the turn, not within 0.25 s | `FM_FollowPathSmoothEnd` | Off | FM (Follow Path: EVPilot) |
| Finish the Turn: with EVP Follow Path, carries on with a signaled right turn the model gives up early on | `FM_FinishTurn` | Off | FM |
| StarPilot low-speed curvature | `FM_StarPilotLowSpeedCurvature` | Off | StarPilot |
| Blendful minimum speed; turn release | `FM_BlendfulMinSpeed`, `FM_BlendfulTurnRelease` | 5.0 m/s; Off | FM; StarPilot's release rules |
| Blendful: Follow the Right Curb (no lines: keep right, a distance from the right road edge) | `FM_BlendfulRightCurb`, `FM_BlendfulRightCurbDistance` | Off; 2.0 m | FM |
| Blendful: Center Line Distance (only a left line: keep away from it, the curb is the limit) | `FM_BlendfulCenterLine`, `FM_BlendfulCenterLineDistance` | Off; 1.8 m | FM; idea from AdventurePilot's One-Line Mode (StarPilot) |
| Smooth Exit After a Correction: torque comes off before the wheel gets back to openpilot's angle | `FM_SmoothExit` | Off | FM (hand-torque observer: EVPilot) |
| Give Way to Your Hand: torque against the driver's push goes down with how hard they push | `FM_GiveWay` | Off | FM (hand-torque observer: EVPilot) |
| Hold the Wheel at a Stop: a wheel the driver moved while stopped stays there | `FM_HoldWheelAtStop` | Off | FM |
| Set Speed Assist; engage grace | `FM_SetSpeedAssist`, `FM_SetSpeedAssistEngageGrace` | Off; On (with the assist) | EVPilot |
| Crawl Guard: below 1 m/s a braking plan never comes out as throttle | `FM_CrawlGuard` | Off | EVPilot |
| Learned torque values saved per torque scale | always | - | FM |
| Lane change nudge needs a press that began after engaging | always | - | openpilot #39549 |
| controlsd on core 7 | always (Rivian) | - | DeliciousDairy's idea; FM's core |
| MADS lateral mismatch count pays back on agreeing steps | always | - | DeliciousDairy's idea, FM's version |

- **Fixes to AdventurePilot's hand-over** (always): an unfinished overlap is cancelled when torque is no longer forced;
  Stock waits for the panda's angle limit before returning to angle.

### Credits for `fm-ap/dec29-port` (add to Credits)

- **AdventurePilot** (AdventurePilotDev): the base, `upcoming/dev` `7176ee58a`, its angle steering, hand-over, torque tunes,
  smoothing and crawl hold.
- **sunnypilot** (SUNNYPILOT LLC and contributors, custom MIT license) and **openpilot** (comma.ai, MIT): underneath;
  openpilot #39549.
- **StarPilot** (MIT; comma.ai 2018, firestar5683 and StarPilot contributors 2026): Tuned controller, surface values,
  Turn Assist, signal turn hint, low-speed curvature, Blendful release rules. Sources `947265cb7` and `546ad3b68`
  (FM Pilot's StarPilot port).
- **EVPilot** (evpilotgo/openpilot, `dev` `69daa3ad12`): hand-over mode, hand-torque observer, Assist Yield
  (`85ed55f62e`), Set Speed Assist, Crawl Guard (`a491948ccf`), Follow Path (`b83f28ec11`, `d155c39bae`, `2648a36e3e`,
  `19f399bcfc`, `4165d81ee9`), repeat rule (`d155c39bae`, `4165d81ee9`).
- **DeliciousDairy** (AdventurePilot-Dev-Tweaking, `DD-Angle-Fix` `7abea60c7c`): hand-over mode, softness, wobble damping
  (`f9d5cc962c`, `da8c76d7ad`), the MADS counter idea (`9501c5acc4`), the controlsd core idea (`4ccd086749`).

## Branch `fm-dev-sync`

- **Base.** AdventurePilot torque branch `dev-next-src` at `cf3ad0ec`, with sunnypilot master through `6b3ac1276`
  (openpilot `c65119ce1`, November 26). FM vendors sunnypilot's opendbc pin `6ae14e59` with AP and FM's Rivian changes.
  The upstream parser and packer handle the 0–14 Rivian counter sequence.
- **Installation.** Switch to `pmalekian/fm-dev-sync` in Software settings to keep stored settings. This revision requires
  AGNOS 20.6. A comma 4 on 19.9 checks the alternate OS slot, downloads and verifies any missing partitions, then
  switches slots and reboots before FM starts. Keep the parked device powered and online through the reboot.
- **Nov 28 driving changes.** Drivers using the bundled default model get Crumbly Cheddar. Super Leicht 2 runs with
  upstream driver-monitoring policy, including its 0.5 sleep threshold. The model gets a periodic turn-desire refresh
  on a sustained signaled turn. FM publishes a continuous turn to carry, Blendful and Settle After Turn. The selected
  Accel Boost mode alone adds acceleration. OP Personality uses the upstream curve offset only to gate boost when
  Hold Boost in Curves is enabled. FM keeps its selectable crawl steering floor, smart cruise curve controls, Rivian
  steering limits and fault handling. Rivian cruise still engages on the rising edge of ACM status and resets the main
  heartbeat mismatch count at engagement. MADS retains its separate lateral permission and heartbeat resets.
- **How it was built:** one GitHub PR per feature into `fm-dev-sync`, in the order of
  `claude/FM_DEV_SYNC_BUILD_PLAN.md` (project doc). Code is ported from `fm-dev-nav-settle` `ca08aac9`.
- **Defaults:** every FM setting starts at stock/off on a fresh install. On the first boot of `fm-dev-sync` a one-time
  migration copies the values of the old FM settings into the new or reshaped ones (see Settings migration). Behavior
  that used to be a toggle and is now fixed is listed in `FM_FOLDED_DEFAULTS.md`.
- **Dropped from earlier FM branches:** all map features (Nav Assist `fm_navassistd`, Download Nav Map, Map Turn Desire,
  Nav Turn Speed, `sunnypilot/fm_nav/`, `fmNavTurn`, `tools/fm/nav.py`); Turn Boost; Road Edge Turn Desire; Lead Shadow
  Log; Radar Badge. FM's own copies of the v25 model list ports, Blendful's base file, Predictive Boost and gerrylum's
  off-tracking are replaced by the upstream ones already in the base.

## Branch `fm-dev-sync-agnos` (Dec 20, 2026)

`fm-dev-sync` `d61fc0a54` unchanged, on AGNOS 20.8-sunnypilot.1 (openpilot's AGNOS 20.7 and 20.8 commits, sunnypilot
#2177 by sunnyhaibin), so it installs on a comma already running that OS without flashing it. Adds
`tools/fm/fmds_settings_restore.py`, which puts back Frankie's Dec 1 fm-dev-sync settings (torque controller v0, no
Jetlink). Install string `pmalekian/fm-dev-sync-agnos`. The angle harness's red panda is left unused (stock signals).

## Branch `fm-sp/dual-angle` (StarPilot stable + the angle harness, Dec 21, 2026)

StarPilot stable `fe2b7d289` adapted only for the dual-intercept angle harness, in its own clone (`~/fm-sp`); base
`fm-sp/starpilot-stable` = the StarPilot tree as one snapshot commit, every change documented in PR #40. Three Vehicle
Settings, read at drive start: Steering Mode (`RivianSteerMode`: Stock torque / Torque + angle / Angle + torque
fallback), Steering Torque Tune (`RivianTorqueTune`: StarPilot / AdventurePilot / AdventurePilot extended / FM Max 580
with Headroom) and Stalk Up Engages Steering (`RivianStalkSteering`, on). The angle modes hand over with overlap (torque
builds under the held angle; torque held until the rack confirms angle on hand-back). Credits: StarPilot (base, MIT);
AdventurePilot (rack facts, angle frames and panda checks, torque curves, pandad keepalive, Enhanced MADS stalk mapping);
FM Pilot's own harness, FM Max and Headroom. No FM Pilot driving features (Junction Turn etc.) are on it.

## Branch `fm-dev-sync-a` (angle harness)

- **What it is.** `fm-dev-sync` for the dual-intercept angle harness, the way AdventurePilot keeps `dev-a` next to `dev`:
  the same FM features plus what the angle harness needs. Install string `pmalekian/fm-dev-sync-a`; driving torque means
  switching back to `fm-dev-sync`. Changes from `fm-dev-sync` are merged in from it.
- **Hardware.** A custom ACM tee (Uncle-Tony's open dual-intercept design) with two comma harness boxes: box #1 to the
  comma 4's internal panda (primary-actuator intercept on buses 0/2, HS tap on bus 1), box #2 to an external red panda on
  USB (front-object intercept on buses 4/6, park-assist tap on bus 5). The EPAS only takes external angle commands when
  it gets matching `ACM_SteeringControl` (0x110) and `ACM_Status` (0x100) on both primary-actuator and front-object.
- **Step 1, now: the red panda listens only.** `pandad` runs the red panda on its own thread (`external_panda.h`) in
  SILENT: its relay stays off, so box #2 passes the truck's wiring straight through, it doesn't even acknowledge frames,
  and its buses 4-6 are logged (with which frames come as CAN FD, once a minute).
  The internal panda keeps its single-panda code path; a missing, slow or unplugged red panda can't affect it or make
  pandad restart while driving. `pandad.py` flashes the red panda before starting `pandad` and leaves other USB pandas
  (e.g. a longitudinal kit's black panda) alone. Steering is FM's torque steering, unchanged.
  `tools/fm/harness.py` reads the first drive: which network is on which bus (and so how connector M2 is pinned), the
  red panda's CAN FD rates and errors, and the stock ACM's copies of 0x100/0x110 on each network.
- **Step 2: angle steering** (merged from `fm-sync/angle-steering` Dec 1, one merge commit; Frankie approved the panda safety changes, reversible).
  - **On when** the red panda shows front-object traffic on bus 4 and no park-assist there (M2 wired as the DD-Angle
    doc), and **Enable angle steering** (Sunnylink, Steering, Angle Steering; on by default) is on. Otherwise, or with it
    off, the drive is `fm-dev-sync`'s torque steering with the red panda only listening.
  - **Controller:** AdventurePilot dev-a's ExternalController (angle from the requested curvature, cooperative torque
    while the driver steers and as fallback, make-before-break handoff, EPAS rate/angle envelopes) with FM's Max Torque
    in its torque channel. 0x110/0x100 go out identical on bus 0 and bus 4 every frame; 0x100 carries the stock ACM's own
    fields with FeatureStatus 2 while steering on angle and 3 frames after EacEnabled drops (as the stock ACM does).
    Lateral only in Drive. pandad's keepalive fills bus 4 in step with bus 0.
  - **Panda safety** (`rivian.h`): internal panda with ANGLE_CONTROL may also send 0x110/0x100, 0x110 checked on a
    vehicle model (lateral accel and jerk, real-time rate, controls allowed, near the measured angle when not steering,
    within +-500 deg); red panda with SECONDARY_TX may send only 0x110/0x100, angle within +-500 deg, no state-dependent
    check. Torque-only configs are unchanged and still block 0x110/0x100.
  - **On screen (comma 4):** the wheel icon is green on angle, blue on torque; tap it to switch (hold the wheel to
    confirm, AP's hold-to-confirm). **Always-Torque Below Speed** (Sunnylink, 0 = off).

## Branch `fm-ap-dev-src` (FM Pilot on AdventurePilot `dev-a-src`, Dec 15, 2026)

- **What it is.** A clean copy of AdventurePilot `dev-a-src` (`a7f1617a7`) plus the dual-intercept (red panda) harness
  and the features Frankie picked from AdventurePilot (AP), EVPilot and FM Pilot. AP's version is the default wherever AP
  has one; every added feature is off by default. Install string `pmalekian/fm-ap-dev-src`. Not installed yet.
- **Harness.** As on `fm-dev-sync-a`: the comma 4's panda on the primary network, an external red panda on USB on the
  front-object network (listen + mirror only: it can send nothing but the matching copies of the angle command and ACM
  status). AP's own angle steering drives it (`RivianFlags.DUAL_INTERCEPT`).

| Feature | Setting (Sunnylink page) | Default | From |
|---|---|---|---|
| Hand-back from torque to angle | `FM_AngleHandBack` (Vehicle > Rivian): AdventurePilot / EVPilot | AdventurePilot | AP; EVPilot (lukasloetkolben) |
| Slow-speed smoothing; crawl hold while the plan is straight | `FM_AngleLowSpeedSmoothing`, `FM_AngleCrawlHold` | On, On | AP (now toggles) |
| Let Me Tighten Slow Turns (torque path) | `FM_TorqueAssistYield` | Off | EVPilot, FM toggle |
| Curb Guard (side ultrasonics) | `FM_AngleCurbGuard`, `FM_AngleCurbGuardRear`, `FM_CurbGuardSlowDist`, `FM_CurbGuardHoldDist` | Off | FM |
| Torque limit (torque path) | `FM_TorqueLimitMode`: AdventurePilot / EVPilot / FM Max Torque; `FM_CustomMaxTorque` 385-580 (the panda follows it) | AdventurePilot, 385 | AP; EVPilot; FM |
| Off-tracking maths cannot raise on near-zero curvature | always on | - | EVPilot |
| Repeat the Turn Desire | `FM_TurnDesireRepeat` (Steering > Turns): Off / sunnypilot / EVPilot / FM Pilot | Off | sunnypilot #2097; EVPilot; FM |
| Turn Follow | `FM_TurnFollowPlan`: Off / FM Pilot / EVPilot / Tracker | Off | FM; EVPilot |
| Accel: Model: Speed Boost (fm-ap-dev-src 3b6fa5aa7) | `FM_AccelBoostMode` = 6: OP: Boost + AdventurePilot's Model Speed Boost (model cruises `ModelSpeedBoost` 5-20 % faster, default 10, between `ModelSpeedBoostMinSpeed` / `MaxSpeed` 20-80 mph; set speed and every cap still win) | Accel default stays OP: Boost | AdventurePilot 762cb1ae3 + c68b53455 (Logan Rossignol) |
| Crawl Hold rework (c295096e2) | `FM_AngleCrawlHold` (live): eases in on the approach, follows the planned path while crawling, crossfades out (2 s, 0.5 s in a bend, 1 s when switched off) | On | AdventurePilot d2bfa70f2 + dbaf54f38 (Logan Rossignol) |
| Blocked ACC press doesn't arm MADS (f675fe10d) | always (Rivian) | - | AdventurePilot 2975e1daf (Logan Rossignol); FM had the same fix from EVPilot |
| SLA onroad speed + badge (38349f53c, f5d6c4010) | comma 3X screen only | - | AdventurePilot 9459eac62, 20bcb52f0 (Geomglot) |
| Bluetooth link for the sunnypilot phone app (fm-ap-dev-src 31ec52cea) | comma 4 Settings > bluetooth > Connect phone (`BluetoothAllowed` on, `BluetoothEnabled` off; `bluetooth_manager` runs only after a phone is paired / the connect window is open; cores 0-3, nice 10; never blocks engagement) | off until paired | sunnypilot #2187 (sunnyhaibin), open PR head b287eacd2 |
| AGNOS 20.8-sunnypilot.1 (6a26bbe27) | comma's AGNOS 20.8 + Bluetooth (kernel + bluetoothd services); flashed on the next update (boot 14 MB + system 482 MB) | - | sunnypilot #2177 (sunnyhaibin) |
| GPS recovers after modem resets (77c88e64b) | qcomgpsd finds the Quectel diag port by USB identity; 10 s read timeout re-initialises | always | sunnypilot #2160 |
| Navigation View "Minimal Cam" (fm-ap-dev-src 65daa316e) | `FM_NavView` 3: full camera with a head-up card (big arrow, distance, road name) and a lane strip when Mapbox sends lanes (active lanes green); Camera view (2) now locked to the narrow camera while navigating, guidance kept through turns | Map (0) | FM |
| Turn Boost (fm-ap-dev-src da6f43910) | `FM_TurnBoostScale` 0-100 %: share of the model's turn head kept (Chronos/Kronos add up to 3 m/s² while a turn desire is in the 6.6 s history); removed after Turn Follow; only models compiled on the comma with the `fm_turn_boost` output (LKTB) | 100 (unchanged) | FM |
| Queue Guard (+ Pull Away, Creep, Approach, Catch a Crawling Queue, Keep Steering Straight) | `FM_TurnQueueGuard` + sub-page (`FM_TurnQueueGuard*`, `FM_TurnQueueStraight`) | Off | FM |
| No Swing-Out at the Start of a Turn | `FM_TurnNoSwingOut` | Off | FM |
| Forget a Cancelled Turn | `FM_TurnDesireClear` | Off | FM |
| Turn Plan; Turn Slow | `FM_TurnPlan`, `FM_TurnPlanDesire`, `FM_TurnPlanSlow` (Steering > Turn Plan) | Off | FM |
| Junction Geometry Log (logging only) | `FM_TurnJunction` (Steering > Turn Plan; `fm-ap/w-junction`) | Off | FM (Mapbox steps via navd; mapd OSM tiles, pfeiferj, MIT) |
| Junction Turn (steer a junction turn to its geometry) | `FM_JunctionTurn` (Steering > Turn Plan; needs Junction Geometry Log) | Off | FM |
| Junction Turn: Settle After the Turn | `FM_JunctionTurnExit` (Steering > Turn Plan) | Off | FM |
| Junction Turn: Strength | `FM_JunctionTurnStrength` (Steering > Turn Plan; 0-100 %) | 100 % | FM |
| Extra Lateral Delay: lead the request by reading the model's plan further ahead in turns (Crumbly ignores action_t) | `FM_LatDelayExtra` (`fm-ap/w-lateral`; 0-300 ms) | 0 | FM |
| Low-Speed Geometry: pure pursuit on the model's plan below 5 m/s (replaces Crawl Hold while on) | `FM_LowSpeedGeometry` (`fm-ap/w-lateral`) | Off | FM (idea: StarPilot creep-turn plan-circle fit) |
| Junction Turn: Cornering Limit | `FM_JunctionTurnAlat` (`fm-ap/w-lateral`; 2.0-3.6 m/s^2) | 2.5 | FM |
| Max Sideways Acceleration (all steering; clip_curvature's cap; panda's 3.59 unchanged) | `FM_MaxLateralAccel` (`fm-ap/w-lateral`; 3.0-3.6 m/s^2) | 3.0 (openpilot's) | FM |
| Junction Turn: Corner Radius (scales the map's corner radius) | `FM_JunctionTurnRadiusScale` (`fm-ap/w-lateral`; 100-160 %) | 100 % | FM |
| Junction Turn: Corner Radius for Lefts (lefts' own radius; 0 = same as Corner Radius) | `FM_JunctionTurnRadiusScaleLeft` (`fm-ap/w-lateral`; 0 or 100-200 %) | 0 | FM |
| Junction Turn: Hand Back to the Model; Hand Back Width (fade the added steering out late in the turn) | `FM_JunctionTurnHandBack`, `FM_JunctionTurnHandBackWidth` (`fm-ap/w-lateral`; 0 off or 20-90 deg; 10-60 deg) | 0 (off); 25 | FM |
| Junction Turn: Start the Turn at the Corner (with the blinker toward a mapped corner, starts the entry at the map's turn-in point when the model hasn't; not service roads) | `FM_JunctionTurnBlinkerStart` (`fm-ap/w-lateral`, Steering) | off | FM |
| Junction Turn: Turn End (where the added steering finishes, share of the corner's angle) | `FM_JunctionTurnEnd` (`fm-ap/w-lateral`; 70-100 %) | 90 % | FM |
| Turn Slow by Corner Shape (slow to the speed Junction Turn can steer the corner at: sqrt(A x R x scale), only lowers) | `FM_TurnPlanSlowGeometry` (`fm-ap/w-lateral`; needs Junction Geometry Log + Turn Slow) | Off | FM |
| Predictive Steering Request: follow the plan's curvature between model frames | `FM_LatPredictive` (`fm-ap/w-lateral`) | Off | FM |
| Keep Right on Unmarked Streets | `FM_KeepRight` (Steering > Turn Plan) | Off | FM |
| Keep Right: Room for Parked Cars | `FM_ParkedCarRoom` (Steering > Turn Plan; needs Keep Right) | Off | FM |
| Blendful minimum speed | `FM_BlendfulMinSpeed` (Models): 0.7-11 mph | 11 mph (AP) | FM |
| Borrow a Missing Lane Line from Rivian (Blendful or AP Lane Centering) | `FM_BlendfulBorrowLine` (Steering > Lane Centering) | Off | FM |
| Lane Guard; Watch the Side Sensors (aware of the centering: larger push, never the sum) | `LaneGuardEnabled`, `FM_LaneGuardUltrasonics` (Steering > Lane Guard) | Off | EVPilot (Gerrylum); FM |
| Yellow Line Lane Change Block; Low-Speed Blind Spot | `FM_YellowLineLaneChangeBlock`, `FM_ParkBlindspot` | Off | FM |
| Road-edge lane change block as a quiet message; a held wheel press at engage is not a nudge (openpilot #39549) | always on | - | FM; openpilot |
| Accel | `FM_AccelBoostMode` (Cruise): OP: Boost / EP: Set Speed / Off | OP: Boost (= AP) | openpilot; EVPilot; FM picker |
| Smoother Aggressive Personality (jerk factor 0.75) | `FM_AggressiveSmooth` | Off | EVPilot |
| Curve Speed (one at a time) | `FM_CurveBoost`: Off / Hold / Light Boost / AP Curve Speed Control | Off | FM; AP |
| Camera Curve Speed (lowest cap wins) | `FM_CameraCurveSpeed` | Off | FM |
| Soft Final Stop; feedback candidate (logs only) | `FM_SoftFinalStop` (Vehicle > Rivian); hidden `FM_SoftFinalStopFeedback` | Off | FM |
| Speed limit: Off / Information / Warning / Assist (AP PR #40) / Follow (EVPilot) | `SpeedLimitMode` | Information | sunnypilot; AP; EVPilot |
| Following Distance Offset stops at -15 % | `SPFollowingTimeOffset` | 0 | AP setting, FM limit |
| Screen Frame Rate (UI redraw rate; the UI is the busiest process on the comma 4) | `FM_UiFps` (`fm-ap/w-lateral`; Visuals: Default / 60 / 30 / 20, applies after reboot) | Default (comma 4: 60) | FM |
| Rivian sensor logging (`fmCarState`); Park Sensors icon / Test Mode; Rivian lane lines on screen | `FM_ParkSensorsUI`, `FM_LaneLinesUI` (Visuals) | logging on; Off | FM |
| Always Show Set Speed (comma 4) | `AlwaysShowSetSpeed` | Off | EVPilot |
| ACC-off-by-the-truck alert; refused ACC press never turns MADS on; resend of blocked frames; screen process priority | always on | - | EVPilot |
| Model list with the Kronos models; an empty or fallback list no longer resets the active model; models compiled on the comma; model state buffers (openpilot #39534) | always on | - | FM; EVPilot; openpilot |
| Speed limit + radar model input, `fidx`, foveated view code (sunnypilot PR #2144; warp files not included) | `ModelFidx` (Developer) | 3 | sunnypilot (discountchubbs) |
| Opview extras (torque bar, GPS, navigation); nav lane guidance | with `OpviewEnabled` | Off | EVPilot |
| navd follows the route sent with the destination; Follow Rivian Navigation on the comma | `FM_RivianNav` (Developer; comma 4 + Rivian), status `FM_RivianNavStatus` | Off | FM |
| Navigation View: Map / Minimal (comma 4) | `FM_NavView` (Developer) | Map | FM |

## Features

Built PR by PR (plan PRs 1-18, all merged); each row names its settings (Sunnylink page), code and default.

| Feature | Settings | Code | Default |
|---|---|---|---|
| Max Torque (Rivian): the most steering torque openpilot may use under about 20 mph, 385-580 in steps of 15, back to AP's curve by about 38 mph (envelope [9,25,27] m/s -> [Max,295,275]; car code the larger of AP's curve and [9,17,25,27] -> [Max,332,295,275]), highway unchanged. The panda enforces exactly this level (safety param bit 1 + level 1-13 in bits 2-5). Above 385 also, folded: torque builds 5 per frame instead of 3 below 25 mph (panda below 12.5 m/s), no 95% cap past 90° of wheel, and both torque controllers (v0 and v1) may request up to the higher curve (Headroom: requests unscaled, so only where they would have saturated; blends in over 1 s; with Lateral Jerk or NNLC the PID's torque-unit limits follow it). Overriding takes a firmer hand as the limit rises, because the panda's and car code's driver-torque rule (unchanged) is built on the limit: below about 10 m/s openpilot's torque is fully cancelled at about 2.9 Nm of your steering at 385, 3.4 Nm at 475, 3.9 Nm at 580 (the same as on `fm-dev-nav-settle`). 385 = stock AP: nothing changes. Off-road only, applies next drive | `FM_CustomMaxTorque` (Steering > FM Custom Torque Settings) | `opendbc/sunnypilot/car/rivian/values.py`, `opendbc/sunnypilot/car/interfaces.py`, `opendbc/car/rivian/carcontroller.py`, `values.py`, `opendbc/safety/modes/rivian.h`, `sunnypilot/selfdrive/controls/lib/fm_torque_mode.py`, `latcontrol_torque.py`, `latcontrol_torque_v0.py` | 385 |
| Release Guard (Rivian): while you steer into a slow turn tighter than openpilot wants, limits the torque controller's P push against your hands to 75 or 150 counts (converted with latAccelFactor), so letting go doesn't swing the wheel past center. Only while you press into a curve the truck is already turning (> 0.003 1/m), under 15 mph, gone by 20; fades over 0.5 s after you let go, ends at once when P flips or your hand reverses. Feedforward, friction, integrator and all limits untouched; off with Lateral Jerk / NNLC. v0 and v1. Logged in `fmControls.releaseGuard` (`turns.py` release line) | `FM_ReleaseGuardLimit` drop-down Stock / 75 / 150 (Steering > FM Custom Torque Settings) | `sunnypilot/selfdrive/controls/lib/fm_release_guard.py`, `latcontrol_torque.py`, `latcontrol_torque_v0.py`, `controlsd_ext.py` | Stock |
| Low-Speed Steering Feedforward (Rivian): adds torque for the wheel angle the asked curve needs (vehicle model; table [0,10,30,65,120,180] deg -> [0,20,70,95,105,110] counts at Full, fitted on the Nov 11 drives, never above the measured gap), full under 10 mph (4.5 m/s), gone by 16 mph (7 m/s); per side, blends over 1 s. Off both sides = off (master toggle folded). Stands down with Lateral Jerk / NNLC. v0 and v1; logged in `fmControls.lowSpeed.feedforward` | `FM_LowSpeedFFLeft`, `FM_LowSpeedFFRight`: Off / Gentle 40 / Medium 60 / Firm 80 / Full 100 (Steering > Feedforward Settings) | `sunnypilot/selfdrive/controls/lib/fm_low_speed_ff.py`, `latcontrol_torque.py`, `latcontrol_torque_v0.py` | Off |
| Low-Speed Correction Strength (Rivian; was Calmer Low-Speed Correction): scales the torque controller's proportional gain (KP_INTERP) below 7 m/s (16 mph), back to normal by 9 m/s (20 mph); highway unchanged; blends over 1 s. The slider alone decides it (toggle folded). v0 and v1, also with Lateral Jerk / NNLC (as before); logged in `fmControls.lowSpeed.gainScale` | `FM_LowSpeedCorrectionStrength` 40-100 % (Steering > FM Smoothing Settings) | `sunnypilot/selfdrive/controls/lib/fm_low_speed_gain.py`, `latcontrol_torque.py`, `latcontrol_torque_v0.py` | 100 % (stock) |
| Top Readout is the line at the top center of the comma 4 road view. **Torque** shows sent CAN torque with its direction, the current speed and angle cap, Max Torque for this drive, and whether the steering rack is taking the overlay. Amber means at least 95% of the cap, red means refused, and gray means lateral control is off. **CPU (Avg)** and **CPU (Busiest)** show core 4, the average or busiest other core, and the hottest CPU temperature. Core 4 turns amber at 95%. **Lead** shows live confidence and source (`R` radar, `C` camera, flashing `X` ghost drop, `–` none), early radar matches (`E`), and ghost drops (`G`). The readout moves below small turn notices and hides during other alerts | `FM_TopReadout` (Sunnylink Visuals > HUD Elements) | `selfdrive/ui/sunnypilot/onroad/fm_torque_readout.py`, `mici/onroad/hud_renderer.py`, `fmCarState`, `fmRadarLead` | Off |
| Lane Keeping selector: one choice of Off, Lane Centering (AP's), Lane Guard or Blendful, so two never run together. The device's Lane Centering toggle still turns Lane Centering on and off. All three modes wait while Finish Turn After Signal Cancels carries a turn: any already-applied correction fades smoothly to zero over ~0.2 s and stays at zero for the rest of the carry, then each resumes normally as after a blinker turn once the carry ends | `FM_LaneKeepMode` drop-down (Steering > Lane Centering) | `sunnypilot/selfdrive/controls/lib/fm_lane_keep_mode.py`, `lane_centering.py`, `modeld_v2/modeld.py`, `fm_lateral.py`, `controlsd.py`, `ui_state.py`, `webrtcd.py` | Off |
| Lane Guard (from gerrylum's rx-wb, Rivian tune): a small correction only when the planned path brings the body too close to a lane line (in curves) or a road edge; fades out while you steer, pauses around lane changes, and stays out during a Finish Turn After Signal Cancels carry (any already-applied push fades to zero over ~0.2 s while keeping its 1 s lane-line cooldown armed so it resumes normally after the carry ends). Added to the request after lane centering, before AP's off-tracking | Lane Keeping = Lane Guard | `selfdrive/controls/lib/lane_guard.py`, `sunnypilot/selfdrive/controls/lib/fm_lateral.py`, `controlsd.py` | Off |
| Blendful (sunnypilot's): works from 0.3 m/s instead of 5 m/s, so it centers in slow traffic, and stays out during a Finish Turn After Signal Cancels carry on both small and Jetlink big models (any already-applied correction fades to zero over ~0.2 s; when a turn desire clears in modeld, Blendful waits for a fresh post-clear `fmControls` carry status before re-entering, resumes on the first fresh not-carrying status when a carry ends, and never stays suppressed if Turn Assist is disabled); the comma 4 draws only its blue center line (no readout), only while it's selected | Lane Keeping = Blendful | `sunnypilot/modeld_v2/blendful.py`, `modeld_v2/modeld.py`, `selfdrive/ui/sunnypilot/onroad/blendful.py`, `mici/onroad/model_renderer.py` | Off |
| Model Lateral Smoothing: the small-model choice sets the curvature filter and the plan look-ahead offset. The big-model choice sets only the curvature filter, including on Chestnut or Jetlink | `FM_SmallModelSmoothingMode`, `FM_BigModelSmoothingMode`: Model Default / 0.00 s / 0.10 s (Steering > Model Lateral Smoothing) | `modeld_v2/fm_lateral_smoothing.py`, both modelds | Model Default |
| Calmer Crawl-Speed Steering raises AP's action-head curvature speed floor from 1.0 to 2.5 m/s. Calmer Straight Pull-Away uses the higher floor only from a straight stop and blends back over 0.5 s on a turn signal, turn desire, or a sustained steering press. That toggle is for torque steering; on the angle harness the pull-away floor follows how openpilot is steering each frame (`fmCarState.angleActive`): angle uses **Angle Pull-Away** (Off / 5.6 / 8 / 10 mph = 2.5 / 3.5 / 4.5 m/s; angle turns the wheel to the request, so Cheddar's standstill bias still turns it 5-11 deg at 2.5, about 2-3 at 4.5), a takeover to torque uses the toggle's 2.5; a switch mid-pull-away moves the floor over 0.5 s, to a mode set off blends back to the usual floor | `FM_LowSpeedCurvatureFloor`, `FM_StraightPullAwayFloor`, `FM_AnglePullAwayFloor` (Steering > FM Smoothing Settings) | `modeld_v2/fm_pull_away.py`, both modelds and the Jetlink action adapter, `card.py` (`angleActive`) | Off |
| Turn Hold: during a blinker turn under 15 mph (gone by 20), keeps a model from letting go of the turn halfway: holds the request at 90% of the turn's peak, the floor dropping 15% of the peak per second after it; releases at 75° turned, after 8 s of turning, when you steer against the turn, when the turn ends (a blinker cancel fades it over 0.5 s), or once `fmModel` shows Settle After Turn / Early Right Push active for the current turn (0.5 s fade, doesn't restart for that turn). Built in (folded, always on with it): Turn Nudge (a 0.8 Nm nudge into the turn for 0.15 s at 2-8 mph adds up to 0.01 1/m for 0.6 s when the path just ahead bends that way), Hold Through Early Correction (straightening at the start of a turn, under 5 mph and 20°, passes through), Ignore Brief Hand Blips (a press against the turn counts after 0.25 s or from 1.5 Nm), Hold Starts at Turn-In (the 8 s count from 5° turned; before 10° a press against the turn passes through unless it lasts 1.5 s), Hold Only Counts While Steering (no learning, clock or degrees while openpilot isn't steering), Hold Ignores Crawl Spikes (below 5 mph the peak only learns a request kept up for 0.3 s). Options: Hold Path Source (from a stop or a crawl under 2 mph, also take the turn from the planned path, never tighter than Turn Path Tightest Radius), Hold Adds Your Steering (before 45° turned, steering into the turn keeps your curve, up to full lock; once 45° is passed—remembered for the rest of the turn even if heading briefly dips below 45°—it stops latching new input, whatever was added before 45° stays frozen in the peak until normal exit, and driver pressure into the turn no longer blocks exit or release), Hold Follows the Model's Exit (once 45° has been passed in the turn, fades out over 0.5 s once the model asks under half the peak), Stop Before Turning Starts Over (a stop before 10° turned starts the turn over). Only changes the requested curvature, before Lane Guard and AP's off-tracking; every limit after it applies | `FM_TurnHoldEnabled`, `FM_TurnHoldPathSource`, `FM_TurnHoldDriverAdds`, `FM_TurnHoldFollowExit`, `FM_TurnRestartAfterStop` (Steering > Turns > Turn Hold Settings); `FM_TurnPathMinRadius` 8-20 m (on Turn Lead Settings, shared with Turn Lead and Turn Nudge) | `sunnypilot/selfdrive/controls/lib/fm_turn_assist.py`, `fm_lateral.py`, `controlsd.py` | Off (12 m) |
| Turn Lead: starts blinker turns on time when the model turns in late. From Turn Lead Min Speed (2-7 mph; full strength about 2.2 mph above it) to about 16 mph it reads the planned path's curve 1.3 s ahead (4-14 m) and, when that bends harder toward the turn than the model's request, asks for 85% of it, handing back as the truck's own curve catches up (gone once the truck turns as tightly as the path asks); stays out when stopping short of that point, when the model steers away from the turn, in a lane change and while openpilot isn't steering; never tighter than Turn Path Tightest Radius. Runs before Turn Hold, so Turn Hold holds what Turn Lead asked for; one at a time makes a turn easier to judge. Options: **Adaptive Look-Ahead** (reads 0.5 s ahead for a gentle curve, 50 m radius or wider, up to 0.9 s for a tight one, 12.5 m or tighter, at least 3 m, judged by the plan's tightest bend in the next 17 m; off is the fixed 1.3 s), **Wait for the Corner** (acts only once the point where the plan has turned 10° toward the turn, 2-3 m into a 12 m corner, is within **Turn Lead Start Distance**, 3-10 m, default 5, fading in over the 2 m before it), **Turn Lead Yields to Your Hands** (a press against the turn while Turn Lead is adding, 0.25 s or 1.5 Nm at once, pauses it before 10° turned, back 0.5 s after you let go, and ends it for the rest of the turn after that; a press before Turn Lead starts changes nothing; `000000af--8` +52.3 s he pushed out at 1.75 Nm and Turn Lead kept adding 0.017-0.040 1/m). Only changes the requested curvature, like Turn Hold | `FM_TurnLeadEnabled` (Steering > Turns); `FM_TurnLeadMinSpeed`, `FM_TurnLeadAdaptive`, `FM_TurnLeadGate`, `FM_TurnLeadGateDist`, `FM_TurnLeadYield`, `FM_TurnPathMinRadius` (Steering > Turns > Turn Lead Settings) | `fm_turn_assist.py` | Off (7 mph, 5 m, 12 m); options off |
| Finish Turn After Signal Cancels: when the turn desire ends (the blinker cancels or self-cancels) while the truck is still turning that way (0.01 1/m, a 100 m radius, or tighter), Turn Lead and Turn Hold keep the turn going until the truck straightens out (under 0.008 1/m), for at most 6 s; it ends at once on a press against the turn (0.25 s, or 0.5 Nm), openpilot not steering, a lane change or 20 mph, and an active hold then fades over 0.5 s as for a cancel. Only Turn Assist's own idea of the turn is kept for turn desires: the model's desire, the Turning alert and lane changes follow the blinker; while a carry is active, Blendful (small and Jetlink big models), AP Lane Centering and Lane Guard fade any already-applied correction to zero over ~0.2 s and stay at zero for the rest of the carry, resuming normally as after a blinker turn once the carry ends (Blendful also waits for a fresh post-clear `fmControls` status when the turn desire clears, re-enters on the first fresh not-carrying status, and disabling the last Turn Assist feature clears published carry/turn state). Built in (folded, always on with it): Carry Only at Turn-In (no carry when the desire ends after 45° turned or once the truck is straightening out, curving under 70% of the turn's tightest; that cancel is the end of the turn). Logged as `fmControls.turnAssist.source` = carry | `FM_TurnCarryThrough` (Steering > Turns, needs Turn Hold or Turn Lead) | `fm_turn_assist.py`, `fm_lateral.py`, `controlsd.py`, `modeld_v2/modeld.py` | Off |
| Queue Guard: waiting in a line of cars with the blinker on (AP's Lane Turn Desire starts the turn at once below 20 mph), the turn waits: it starts holding once the truck is stopped (under 0.3 m/s) during a turn with the lead in its path (`radarState.leadOne`) within 8 m, and keeps holding while that lead stays within 10 m. While it holds, the turn desire is withheld from the model, Turn Assist and the Turning alert; it lets go when the lead is more than 10 m ahead or gone, at 10 mph, or once the truck has turned 10° toward the turn, and the turn comes back fresh. Never starts once the truck has turned 10°. New on `fm-dev-sync`: Turn Assist reads the hold (`fmModel.queueGuard`, sent before `modelDataV2SP`) and never takes it for a blinker cancel, so Finish Turn After Signal Cancels can't carry a turn out of a hold (`ca08aac9` relied on the hold starting with lateral off). Logged in `fmModel.queueGuard` | `FM_TurnQueueGuard` (Steering > Turns > Pre/Post Turn Behavior) | `sunnypilot/selfdrive/controls/lib/fm_queue_guard.py`, `desire_helper.py`, both modelds, `fm_turn_assist.py` / `fm_lateral.py` (the hold) | Off |
| Turn Pulse on Pull-Away: the model only hears a turn desire as a one-frame pulse kept in its 5 s history, so after a long wait at a corner it turns in late. Once the truck has stopped (under 0.1 m/s) during a turn desire, the model's desire input drops to none for one model frame as it pulls away (0.3 m/s), so the next frame is a fresh pulse. Only the model's input changes (`DH.model_desire`); the turn, its alert, Turn Assist, Blendful and Settle After Turn see the desire as before; lane changes untouched. A turn's end (its desire, or a carry after it, which ends when openpilot stops steering) clears the stop | `FM_TurnPulseOnPullAway` (Steering > Turns > Pre/Post Turn Behavior; was Models on `fm-dev-nav-settle`) | `sunnypilot/selfdrive/controls/lib/fm_turn_pulse.py`, `desire_helper.py`, both modelds | Off |
| Settle After Turn: for up to 6 s after a blinker turn of 45° or more ends, 8-30 mph, a small curvature toward the lane center from lane lines the model is 30% sure of (std under 0.9 m; a lane between two lines 2.6-5 m apart, else 1.6 m in from the one seen), measured 6 m ahead, 0.25 m deadband; after a left only ever to the right; a confident road edge (std under 0.5 m) only limits the aim (1.4 m). Strength: the curvature that moves the truck over in 1.5 s of travel (at least 10 m), x 0.6, capped at 0.004 1/m, at Blendful's build and release rates. Ends (fading) when Blendful's trust reaches 0.5, at a lane change or a new desire, above 30 mph, after 6 s, with openpilot not steering, and at once when you steer. New on `fm-dev-sync`: a Finish Turn After Signal Cancels carry (`fmControls.turnAssist`, source carry) counts as the turn still on, so the window opens when the carry ends, as if the desire had stayed on (a carry up to 3 model frames late takes the turn back). Runs in modeld_v2's Blendful hook on local models and the Jetlink big model. Logged in `fmModel.turnSettle`, `turnSettleOffset` | `FM_TurnSettle` (Steering > Turns > Pre/Post Turn Behavior) | `sunnypilot/modeld_v2/fm_turn_settle.py`, `modeld_v2/modeld.py` (subscribes to `fmControls` for the carry) | Off |
| Settle After Turn: Early Right Push (needs Settle After Turn): starts once the truck straightens (wheel curvature under 30% of the turn's tightest and under 0.02 1/m for 0.3 s, plan bending no more than 0.5 m toward the turn 10 m ahead) as well as at the desire's end, from 3 mph; cap 0.1 m/s² lateral (0.004-0.01 1/m). With no lane line at 30%, a blind push right after left and right turns alike, at most 0.4 m from the truck's own motion against the road's direction; a 30% line showing the truck centered or right of it ends the push, then the centering takes over. Curb guard: a sure curb stops the push 1.4 m from it, and Lane Guard's road-edge math steers back left when the bent plan gets within its margin. Yields to the model going around something (Blendful's thresholds). 3 mph, 0.1 m/s² and 0.4 m are provisional. Logged in `fmModel.turnSettlePush`, `turnSettleLimit`, `turnSettlePhase`, `turnSettleGuard` (`tools/fm/settle.py`) | `FM_TurnSettleEarlyPush` (same sub-page) | `sunnypilot/modeld_v2/fm_turn_settle.py` | Off |
| Smooth Turn Start: what Turn Lead, Turn Hold and its nudge add on top of the model's request rises through a 0.12 s low-pass (about 90% in 0.3 s) instead of in one step, and still drops at once; the model's own request is never filtered | `FM_TurnPhaseIn` (Steering > FM Smoothing Settings, first; needs Turn Hold or Turn Lead) | `fm_turn_assist.py` | Off |
| Turn Assist log: every control step `fmControls.turnAssist` records the turn being assisted and where it came from (`source`: the blinker's desire, or `carry` for Finish Turn After Signal Cancels), the request in and out, what Turn Lead, Hold Adds Your Steering, Hold Path Source, Turn Hold's floor, Turn Nudge and a fading hold each added, what Smooth Turn Start held back, Turn Hold's peak, floor, degrees and seconds counted, why it let go, the degrees turned, Turn Lead Yields to Your Hands (`leadYield` 1 paused, 2 off for the turn) and restarts (`turns.py` assist line). Turn Boost's field is gone. Logging only | none | `fm_turn_assist.py`, `controlsd_ext.py` | always |
| Rivian steerLimitTimer 0.8 s (AP 0.4): the steering-required alert and anything reading steerSaturated wait 0.8 s of saturation | none | `opendbc/car/rivian/interface.py` | always |
| Off-tracking near-zero curvature crash fix: AP's rear off-tracking is worked in curvature, so a curvature below ~1e-154 can no longer raise OverflowError in controlsd; same result everywhere else | none | `sunnypilot/selfdrive/controls/lib/rivian_offtrack.py` | always |
| Quiet road-edge block: the road-edge lane change block is a small gray message with no sound instead of the orange alert and beep. Folded (was `FM_QuietRoadEdgeBlock`) | none (always on) | `selfdrived.py`, `sunnypilot/selfdrive/selfdrived/events.py` (`fmLaneChangeRoadEdgeQuiet`) | always |
| hardwared stall diagnostics record `hardwared_slow_loop` in qlogs when deviceState loop work reaches 100 ms, excluding its scheduled poll. The report includes time outside timed phases, individual thermal reads, watchdog wake-up delay and thread locations when work stalls for 0.3 s. Kept while checking whether sunnypilot #2109 resolved Low Communication Rate warnings | none | `system/hardware/loop_timer.py`, `system/hardware/hardwared.py`, `common/hardware/base.py` | always |
| FM log tools: fmlog, timeline, events, turns (with the path-vs-request turn-in timing from `fm-dev-max` `d189ccc`), lead, settle, sway, dm, jetlink, maclog, and their tests. They read `fm-dev-sync` drives with the repo's schema and drives from `fm-dev-nav-settle` and earlier with a copy of that branch's schema, picked per file (`FM_SCHEMA=old|new` forces one) | none | `tools/fm/` (`fmlog.py`, `schema/fm-dev-nav-settle/`) | n/a |
| Accel Boost picker: at most one boost on the model's (e2e) acceleration target, before the planner's min() with the lead MPC and the cruise ramp, so the lead and set speed still limit it. **Off** (nothing added); **Sunny Boost** (sunnypilot's Acceleration Boost: up to +0.4 / 0.25 / 0.1 m/s² aggressive / standard / relaxed when the model predicts no reason to slow; fades in tight curves, on a stop and when the model brakes); **EVP Set Speed** (EVPilot's Set Speed Assist: above 20 mph, or 10 mph for 3 s after a lead it braked for leaves, lifts the model toward the cruise ramp by up to +0.7 / 0.5 / 0.3 m/s², with FM's engage grace and end-of-grace fade); **AP Accel Control** (AP's Acceleration Control: +0.3 / 0.2 / 0.1 m/s² on model requests from 0 to 0.1 m/s² up, 10 → 20 mph ramp, faded by Curve Speed Control's throttle interlock; without Gas Override Boost on top, as AP ran it); **OP Personality** (openpilot #39248, openpilot's `AccelBoost` unchanged: aggressive / standard / relaxed add +0.3 / 0.15 / 0 m/s² plus 20 / 10 / 0 % of the model's acceleration while speeding up, only while the model's 10 s plan runs ahead of the current speed (none at 0.5 m/s behind, full at 1 m/s ahead); the bias drops at once when a slowdown shows up in the plan and comes back over about 1 s; braking is left to the model. With **Hold Boost in Curves** (`FM_OpBoostCurveHold`, on by default, as openpilot) the boost is off while openpilot's CurveSpeed (`selfdrive/controls/lib/curve_speed.py`, unchanged; its offset is only read, never added to the target) sees the plan reach 2.8 m/s² of lateral acceleration within 6 s; off, it also runs in curves. It resets whenever the planner resets, as openpilot. Replaced #39430 + #39440 on Nov 27, 2026). sunnypilot's Acceleration Boost (`AccelBoostSP`) and AP's Acceleration Control (`AccelerationControl`) toggles are hidden and not read: the picker alone decides. Each mode starts clean when picked. What it added goes in `longitudinalPlan.accelBoost` (every mode), the mode in `fmPlan.accelBoostMode`. Mode 1 (Gas, openpilot's Gas Override Boost) was removed Nov 27, 2026, with its code (`selfdrive/controls/lib/accel_boost.py`): a stored 1 reads and shows as Off; the other numbers are unchanged | `FM_AccelBoostMode` 0 Off / 2 Sunny Boost / 3 EVP Set Speed / 4 AP Accel Control / 5 OP Personality (Cruise > Accel Boost; comma 4: toggles > accel boost); `FM_OpBoostCurveHold` Hold Boost in Curves (OP Personality only; on) | `sunnypilot/selfdrive/controls/lib/fm_accel_boost_mode.py`, `set_speed_assist.py`, `selfdrive/controls/lib/accel_boost.py` (OP Personality), `selfdrive/controls/lib/longitudinal_planner.py`, `plannerd.py` | Off |
| Boost bar: green bar in the comma 4 side panel (in place of the confidence ball) while an Accel Boost mode is on and engaged; fills with `longitudinalPlan.accelBoost` up to the picked mode's maximum for the personality, only while the boosted model target sets the speed (EVP Set Speed also when tied with the cruise ramp); OP Personality in Relaxed adds nothing, so it stays empty | `FM_AccelBoostIndicator` (Cruise > Show Accel Boost On Screen, shown when a mode is picked) | `selfdrive/ui/sunnypilot/mici/onroad/accel_boost_indicator.py`, `mici/onroad/augmented_road_view.py` | off |
| Ignore Stationary Radar Ghosts: a standing-still radar point (under 1 m/s) is never paired with a camera lead that is clearly moving (over 5 m/s, 11 mph) and not braking hard (gentler than -1.5 m/s²); that car is then followed from the camera, if the camera clears Camera-only Lead Confidence. Stops guardrail and barrier points on ramps and curves from braking the truck (Nov 5: `00000038--19` on-ramp, -1.8 to -3.5 m/s²). A car the camera sees braking hard still comes from the radar, and the low-speed radar path (radar point straight ahead under 4 m/s) is untouched. Logged in `fmRadarLead` (`ghostDropped`, `ghostDrops`, the dropped point) | `FM_RadarStationaryGuard` (Cruise > Smart Cruise Control) | `selfdrive/controls/radard.py`, `sunnypilot/selfdrive/controls/lib/fm_radar.py` | Off |
| Lead confidence (from FrogPilot's Lead Detection Sensitivity, split in two): **Radar-matched Lead Confidence** and **Camera-only Lead Confidence**, 25-50 % in steps of 5. Radar matching starts above the lower of the two; a radar-matched lead below its own cutoff is admitted only when the camera cutoff is lower and the camera clears it. A camera-only lead needs the camera cutoff, also after a ghost drop. Both lead slots use the same rule; leadOne keeps its low-speed radar override. 50 / 50 = openpilot's fixed 50 % (identical leads) | `FM_RadarLeadConfidence`, `FM_CameraLeadConfidence` (Cruise > Smart Cruise Control) | `selfdrive/controls/radard.py`, `sunnypilot/selfdrive/controls/lib/fm_radar.py` | 50 % each (stock) |
| Smooth Lead Handoffs: prefers the radar point already followed when it still matches the same car (within 1.5 m sideways, 4 m/s and 4-10 m of the camera's car, so a closer cut-in at long range still wins). When radar and camera switch on the same car, closer or slower readings apply at once and farther or faster ones ease in over 0.75 s; a camera-supported in-path lead bridges a radar loss for at most 0.5 s; same-car release cutoffs are 5 points below admission. A new car gets a fresh estimate. Any change of the Lead settings starts it over. Logged in `fmRadarLead.decisions` (`phase` blend / hold, `admission` hold, `hysteresis`) | `FM_SmoothLeadHandoffs` (Cruise > Smart Cruise Control) | `selfdrive/controls/radard.py`, `sunnypilot/selfdrive/controls/lib/fm_lead_handoff.py` | Off |
| MPC picker: how the lead MPC predicts the car ahead. **Default MPC** (as before): the radar lead extrapolated from its current acceleration, 10 QP iterations. **OP MPC**: openpilot #39445, the model's predicted lead acceleration over the next 10 s (clipped at +2 m/s²) with the radar's measured acceleration as a residual fading over ~2 s, smoothly falling back to the radar-only trajectory when that one needs 2.5-3.5 m/s² of braking, 20 QP iterations; the model is used only for a lead the camera is over 50 % sure of (as upstream). FM changes: the fall-back is judged against the stop distance in force (Minimum Stop Distance / Link to Personality) instead of the fixed 6 m, and a lead Smooth Lead Handoffs is holding through a radar dropout (`fmRadarLead` phase hold) uses the radar-only trajectory. Each MPC has its own gap settings (read once per drive): Default MPC uses sunnypilot's Minimum Stop Distance 4.5-6.0 m, Link Stop Distance to Personality and Following Distance Offset -20..+20 % (`SPStopDistance`, `SPStopDistancePersonality`, `SPFollowingTimeOffset`, titled "Default MPC: ..."); OP MPC uses its own "OP MPC: ..." set with floors enforced in the planner, Minimum Stop Distance 5.5-6.0 m and Following Distance Offset 0..+20 % (comma's wrong-prediction maneuvers: 5.0 m left 0.58 m in the worst case, 4.5 m hit the lead, 5.5 m kept 1.10 m; -20 % cost ~0.5 m everywhere). In Sunnylink only the selected MPC's set can be changed. Switching to OP MPC while driving applies its set at once; switching back to Default MPC keeps OP MPC's set until the next drive. Changeable while driving (read every 0.5 s); the solver is generated at 20 iterations and set per mode at runtime (`qp_iter_max`, through a build-time copy of acados' Cython template that accepts it). Logged in `fmPlan.longMpcMode` and the gap set in use in `fmPlan.gapStopDistance` / `gapStopDistanceLinked` / `gapFollowingOffsetPct` / `gapFromOpMpc` | `FM_LongMpcMode` (Cruise): 0 Default MPC, 1 OP MPC; OP MPC's own `FM_OpMpcStopDistance` 55-60 (60), `FM_OpMpcStopDistancePersonality` (off), `FM_OpMpcFollowingTimeOffset` 0-20 (0) | `selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py` (+ `SConscript`), `longitudinal_planner.py`, `plannerd.py`, `sunnypilot/selfdrive/controls/lib/fm_long_mpc_mode.py` | Default MPC |
| Radar Lead Status log: `fmRadarLead`, sent by radard with every radarState that has model leads: leadOne's source (radar / camera / none), the camera's filtered confidence (`leadProb` with a lead, `liveLeadProb` every frame), early lead (a lead under 50 %), the low-speed radar path, early radar matches and ghost drops this drive, the ghost guard and both cutoffs in force, Smooth Lead Handoffs, and a decision for each lead slot (source, confidence, radar track, distance, relative speed, ghost drop, low-speed path, admission, handoff phase, hysteresis). Feeds the Lead readout (plan PR 16) and `tools/fm/lead.py`. Logging only | none | `selfdrive/controls/radard.py`, `sunnypilot/selfdrive/controls/lib/fm_radar.py` | always |
| Jetlink runs comma's large model on a Mac, Jetson, Linux PC or phone over USB-C. It starts with the small model and waits for a full disengagement to switch. FM pins Jetlink v0.10.4 (API 4; AP's JetPilot base had v0.9.0). Since v0.10.3 the comma sends each frame's image to the computer before the rest of its request (the early warp: Jetlink warps a frame as its rows land, before camerad publishes it, and uses it only when it is exactly the frame modeld then brings; otherwise the frame goes the old way). `JETLINK_AHEAD=0` in modeld's environment turns that off. `JetlinkLink` 3 (Wi-Fi to an iPhone or iPad hotspot at 172.20.10.1:5599) is for testing, set over SSH only; the Models button then shows Wi-Fi and goes from it to Off. FM restores modeld_v2's Blendful and Settle After Turn callback on the remote big model, ahead of optional big-model smoothing. The comma 4 model icon pulses while preparing or joining, shows green when ready or active, dimmed green when waiting to switch, and orange on a problem | `JetlinkLink` (Sunnylink Device; device Models > Jetlink: Off / USB / iOS, offroad) | `sunnypilot/jetlink_adapter/`, `modeld_v2/fm_jetlink_action.py`, `selfdrive/ui/sunnypilot/onroad/fm_jetlink_icon.py` | Off |
| Jetlink Status records which model drove and when it changed. `fm_jetlinkstatusd` reads the live records and params at low priority while driving with Jetlink on. `tools/fm/jetlink.py` reads the timeline and can align a host `server.log` with `--mac-log` | none | `sunnypilot/fm_jetlink/`, `system/manager/process_config.py`, `tools/fm/jetlink.py` | while driving with Jetlink enabled |
| Tailscale Remote SSH: keeps the comma on Frankie's tailnet so a PC session can `ssh comma-ts` / `scp -O comma-ts:...` from anywhere (phone hotspot included), without comma prime or comma's servers. `fm_tailscaled` (onroad and offroad, small cores, nice 15) installs Tailscale on first use (official static arm64 build, pinned version and sha256, from pkgs.tailscale.com into `/data/tailscale`, kept across updates), keeps `tailscaled` running in userspace networking (no tun, root, routes or firewall changes; Tailscale SSH off, so the comma's own sshd and keys; Tailscale log upload off), restarts it with backoff, and when not logged in runs `tailscale up` and publishes the login link in `fmTailscaleStatus` (1 Hz, not logged), read from the PC through athena's free `getMessage` (`connect.py tailscale`) and written to `FM_TailscaleStatus` (on a change only; cleared at manager start), which Sunnylink shows as Tailscale Status. The PC side (`tools/fm/tailscale.sh`) runs Tailscale as the user, no sudo, and reaches the comma through an ssh ProxyCommand. selfdrived ignores the process, so it can't raise an alert. Log `/data/tailscale/tailscaled.log` (512 KB, rotated). Needs Enable SSH | `FM_Tailscale` (Developer > Connectivity, Sunnylink only) | `sunnypilot/fm_tailscale/tailscaled.py`, `cereal/custom.capnp` (`FmTailscaleStatus`, was CustomReserved13), `system/manager/process_config.py`, `selfdrive/selfdrived/selfdrived.py`, `tools/fm/tailscale.sh`, `tools/fm/connect.py` | off |
| More small models: the small-model list also reads sunnypilot's v26 list and adds the models v25 lacks (Dec 2, 2026: Chronos, speedy lights, fast greens, Shredded cheddar, sp chd v1/v2, fully e2e, lag derived, No Dynamo, no floor, fix stuff like that instagram video), numbered after v25's so they list as newest, each under its own folder. v25's models (incl. Crumbly/Smoked/Sharp Cheddar, which v26 drops) and the current pick are unchanged; selections are matched by the model's commit ref. v26 has the same selector version (21), tinygrad ref and plain model format as v25. If v26 can't be fetched, v25 is used alone. Nothing changes until a model is picked | none (Models list) | `sunnypilot/models/fetcher.py` (`MODEL_URL_V26`, `merge_manifests`) | on |
| FM Pilot Android app (`apps/fm-pilot-android`, sideloaded APK in `release/`): share a place or route from Google Maps to the comma's navigation; since 0.2 also **Follow Rivian navigation**: signed in to Rivian (password not stored, only the session, app-private), a foreground service keeps Rivian's subscription to the truck's `navigation.navigation_service.trip_info` and sends the next named stop (entrance coordinates when given) to the comma with athena `setNavDestination`, queued 15 min if the comma is offline; re-sends an unchanged stop after 10 min (the comma clears it offroad); clears the comma's destination when Rivian navigation ends, only if it came from Rivian. Keep-alive alarm every 5 min, reconnects on network change, restarts at boot. Charging stops the truck adds are skipped. The comma needs Navigation (`NavigationEnabled`) on. Since 0.3 the app also sends **Rivian's route** to that stop (option, on) and re-sends when Rivian reroutes (over 150 m off the last route); on `fm-sync/evp-rivian-route` athena `setNavDestination` takes it (`route`, encoded polyline, stored in `NavDestination`) and navd asks Mapbox through up to 23 silent vias of it (mid-stretch, with direction and 30 m snapping, on the next 25 km, re-asked every 10 km), so turn-by-turn and Turn Slow's route match Rivian's; off the route, without one or if Mapbox refuses: plain routing. Older comma builds get the destination alone | in the app (Follow Rivian navigation, Send Rivian's route, Clear when it ends) | `apps/fm-pilot-android/app/src/main/java/com/fmpilot/app/` (`RivianService`, `RivianSocket`, `RivianTrip`, `RivianApi`); comma: `system/athena/athenad.py`, `selfdrive/navigation/navd.py`, `route_vias.py` | Follow off |
| Follow Rivian Navigation on the comma: `fm_rivian_navd` keeps Rivian's subscription to the truck's `trip_info` and writes the next named stop with Rivian's route into `NavDestination` (`source: rivian`), which navd follows; clears it when Rivian navigation ends (only its own); writes again on a new stop, a reroute (over 150 m off) or after the offroad clear mid-trip. The FM Pilot app (0.4) sends the Rivian sign-in session once through athena `fmSetRivianSession` (request not logged); kept in `/data/fm/rivian_session.json` (0600), outside Params, so never in logs, Sunnylink reads or backups. selfdrived ignores the process. Needs Navigation (Alpha) and internet in the truck | `FM_RivianNav` (Developer > Follow Rivian Navigation) + `FM_RivianNavStatus` (status). Sign-in without the app (`fm-ap/w-rivian-signin`): Settings > rivian sign-in on the comma, or Sunnylink `FM_RivianSignIn`, shows a QR code; any phone's browser signs in through a page the comma serves on the local network (port 8083, only while the dialog is open, ChaCha20-Poly1305 with the key in the QR fragment); only the session token is kept | `sunnypilot/fm_rivian_nav/` (`rivian_navd.py`, `rivian_trip.py`), `system/athena/athenad.py`, `system/manager/process_config.py`, `selfdrive/selfdrived/selfdrived.py` | off |
| Navigation View picker (comma 4): **Map** (as before: the 261 px route map + turn details) or **Minimal**: a 132 px column with the next maneuver's arrow (straight, left/right, slight, sharp, U-turn, arrive pin) in the middle, the distance to it underneath and the trip's minutes small at the bottom, so the road view stays wide; waiting for a route it shows that and the GPS state | `FM_NavView` (Developer > Navigation View, shown with Navigation on): 0 Map, 1 Minimal | `selfdrive/ui/mici/onroad/navigation.py`, `augmented_road_view.py`, `selfdrive/ui/ui_state.py` | Map |

## Log messages

FM's log data is in FM's own messages (`cereal/custom.capnp`, the free `CustomReserved` slots taken from the top, each
keeping its struct ID), not in fields added to sunnypilot's structs.

| Message (Event field) | From | What |
|---|---|---|
| `fmControls` @145 | controlsd, 100 Hz | Turn Assist, Release Guard, Low-Speed Feedforward / Correction Strength |
| `fmModel` @144 | modeld / modeld_v2, 20 Hz | Queue Guard (`queueGuard`, both), Settle After Turn and Early Right Push (`turnSettle*`, modeld_v2) |
| `fmPlan` @143 | plannerd, 20 Hz | Accel Boost mode (0 Off, 1 unused (was Gas), 2 Sunny Boost, 3 EVP Set Speed, 4 AP Accel Control, 5 OP Personality); the amount is `longitudinalPlan.accelBoost`. `longMpcMode`: the MPC picker in use (Default MPC / OP MPC); `gapStopDistance`, `gapStopDistanceLinked`, `gapFollowingOffsetPct`, `gapFromOpMpc`: the gap settings the MPC is using |
| `fmCarState` @142 | card, 100 Hz | Rivian `epasToiActive`, `steerCap`, `maxTorque` and `angleActive` (steering on the angle channel now; modeld's pull-away floor). The cap is for the actuator output logged in `carOutput` on that cycle |
| `fmRadarLead` @141 | radard, 20 Hz | lead source, confidence, cutoffs, ghost drops, decisions for both lead slots |
| `fmJetlinkStatus` @140 | fm_jetlinkstatusd, 1 Hz and on changes | model driving, host pick, comma slot, built engine, link and progress, handovers, drops and lags |

FM's one event, `fmLaneChangeRoadEdgeQuiet`, is `OnroadEventSP` @38, after AP's Jetlink events (@35-37). Slot 10
(@136) is sunnypilot's `gpsLocationSP`. `tools/fm` reads both this layout and the older one (see its README).

## Settings migration

On the first boot of `fm-dev-sync` (manager start, before unset params get their defaults),
`sunnypilot/system/fm_migration.py` copies the values of the old FM settings into the new or reshaped ones, so the
truck drives as before. The old keys stay declared and are never written, so switching back to `fm-dev-nav-settle`
restores the old setup (switch from the device's Software settings; uninstalling wipes settings). A migration only
writes a new key that is still unset, runs once (`FM_SyncMigration` lists the ones that ran), and is retried on the next
boot if it fails. A fresh install has none of the old keys and starts at stock/off. Settings whose meaning didn't
change keep their keys.

| Setting | From the old settings |
|---|---|
| hardwared stall diagnostics | No settings or migration. Ported from `fm-dev-nav-settle` `eb7550ff` |
| Lane Keeping (`FM_LaneKeepMode`) | kept if set on `fm-dev-nav-settle`; else `LaneCenteringEnabled` -> Lane Centering, then `LaneGuardEnabled` -> Lane Guard, then sunnypilot's `Blendful` -> Blendful; none -> nothing written (Off) |
| Top Readout (`FM_TopReadout`) | Same key and choices 0–4, so stored values carry over and no migration is needed. Fresh installs default to Off |
| Low-Speed Feedforward (`FM_LowSpeedFFLeft`, `FM_LowSpeedFFRight`) | `FM_LowSpeedFFEnabled` off -> both Off; on -> `FM_LowSpeedFFStepLeft` / `FM_LowSpeedFFStepRight` (0-4; unset -> Gentle) |
| Low-Speed Correction Strength (`FM_LowSpeedCorrectionStrength`) | `FM_LowSpeedGainEnabled` off -> 100; on -> `FM_LowSpeedGainPercent` (40-100; unset -> 70) |
| Release Guard (`FM_ReleaseGuardLimit`) | `FM_ReleaseGuard` off -> Stock (0); on -> `FM_ReleaseGuardMax` (75 / 150; unset -> 150) |
| Model Lateral Smoothing (`FM_SmallModelSmoothingMode`, `FM_BigModelSmoothingMode`) | Small: `FM_LateralSmoothingEnabled` off -> Model Default, on -> `FM_LateralSmoothingSeconds` 0.00 -> 0.00 s, 0.10 or 0.20 (or unset) -> 0.10 s. Big: `FM_BigModelSmoothing` off -> Model Default, on -> 0.10 s |
| Calmer Crawl-Speed Steering and Calmer Straight Pull-Away | Keep `FM_LowSpeedCurvatureFloor` and `FM_StraightPullAwayFloor`; existing values carry forward under the same keys |
| Turn Hold Settings, Smooth Turn Start, Turn Path Tightest Radius (`FM_TurnHoldEnabled`, `FM_TurnHoldPathSource`, `FM_TurnHoldDriverAdds`, `FM_TurnHoldFollowExit`, `FM_TurnRestartAfterStop`, `FM_TurnPhaseIn`, `FM_TurnPathMinRadius`) | None needed: same keys and meaning, existing values carry forward (on `fm-dev-nav-settle` Follows the Model's Exit and Smooth Turn Start defaulted on, and that stored value stays). Turn Nudge, Hold Through Early Correction, Ignore Brief Hand Blips, Hold Starts at Turn-In, Hold Only Counts While Steering and Hold Ignores Crawl Spikes are folded, nothing copied |
| Turn Lead Settings (`FM_TurnLeadEnabled`, `FM_TurnLeadMinSpeed`, `FM_TurnLeadAdaptive`, `FM_TurnLeadGate`, `FM_TurnLeadGateDist`, `FM_TurnLeadYield`) | None needed: same keys and meaning, existing values carry forward. On `fm-dev-nav-settle` Adaptive Look-Ahead and Wait for the Corner defaulted on; fresh installs start with them off here, a stored value stays |
| Finish Turn After Signal Cancels (`FM_TurnCarryThrough`) | None needed: same key and meaning, an existing value carries forward. On `fm-dev-nav-settle` it defaulted on; fresh installs start off here. Carry Only at Turn-In (`FM_TurnCarryTurnInOnly`) is folded (always on with it), nothing copied; a stored off no longer turns it off |
| Pre/Post Turn Behavior (`FM_TurnQueueGuard`, `FM_TurnPulseOnPullAway`, `FM_TurnSettle`, `FM_TurnSettleEarlyPush`) | None needed: same keys and meaning, existing values carry forward; all four defaulted off on `fm-dev-nav-settle` too |
| Max Torque (`FM_CustomMaxTorque`) | `FM_PandaHighTorque` off -> 385; on -> `FM_MaxTorque` rounded to the 15 grid (580 -> 580; unset -> the old default 480 -> 475). Faster ramp, full cap past 90° and the Higher Torque mode are folded, nothing copied |
| Lead (`FM_RadarStationaryGuard`, `FM_RadarLeadConfidence`, `FM_CameraLeadConfidence`, `FM_SmoothLeadHandoffs`) | None needed: same keys and meaning, existing values carry forward; `fm-dev-nav-settle`'s defaults were off / 50 % / 50 % / off too. Its old shared `FM_LeadDetectionThreshold` (already copied into both confidence keys by `fm-dev-nav-settle`'s own migration) is not read or copied; the Lead Shadow Log (`FM_LeadShadowLog`) is dropped |
| Accel Boost (`FM_AccelBoostMode`, `FM_AccelBoostIndicator`) | Same keys; `fm-dev-nav-settle`'s values 0-3 mean the same (0 Off, 1 Gas, 2 Predictive = Sunny Boost, 3 Set Speed = EVP Set Speed), so a stored mode is kept (there the default was Gas, written at boot; Gas is removed, so a stored 1 now reads as Off; fresh installs start Off). Unset (a device that never ran `fm-dev-nav-settle`) with sunnypilot's `AccelBoostSP` on and AP's `AccelerationControl` off -> Sunny Boost (2), the one boost the base ran; any other unset case -> nothing written (Off). A stored mode, including 0, is never changed from those toggles. `AccelBoostSP` and `AccelerationControl` are read, never written (migration `accel_boost_mode`). `FM_OpBoostCurveHold` (Hold Boost in Curves) is new and starts on: no migration |
| Jetlink (`JetlinkLink`, `JetlinkChargePhone`) | Same keys, values and defaults. Existing settings carry forward. No migration needed. `JetlinkLink` 3 (Wi-Fi, Jetlink v0.10.3) is new and set over SSH only |
| MPC picker (`FM_LongMpcMode`) and OP MPC's gap settings (`FM_OpMpc*`) | None needed: new keys, Default MPC (0) and stock OP MPC gaps (6.0 m, unlinked, 0 %) on every install; Default MPC keeps the stored sunnypilot gap settings |


## Settings pages

Sunnylink Steering page: sunnypilot's own sections stay where they are; FM's follow in this order: FM Custom Torque
Settings, Feedforward Settings, FM Smoothing Settings, Model Lateral Smoothing, Turns. Lane Keeping is in Steering >
Lane Centering. sunnypilot's Blendful toggle is hidden from the Models page (Sunnylink and the device): Blendful is one
choice of the Lane Keeping selector. FM Smoothing Settings, in order: Smooth Turn Start, Low-Speed Correction Strength,
Calmer Crawl-Speed Steering, Calmer Straight Pull-Away, Angle Pull-Away (Rivian with angle steering on). Turns: the Turn Hold, Turn Lead and Finish Turn After Signal
Cancels toggles (the last enabled by Turn Hold or Turn Lead). Turn Hold Settings
(shown when Turn Hold is on) holds Hold Path Source, Hold Adds Your Steering, Hold Follows the Model's Exit and Stop
Before Turning Starts Over. Turn Lead Settings (shown when Turn Lead is on) holds Turn Lead Min Speed, Adaptive
Look-Ahead, Wait for the Corner, Turn Lead Start Distance, Turn Lead Yields to Your Hands and Turn Path Tightest Radius
(shared with Hold Path Source, so with Turn Lead off it keeps its value but isn't shown). Pre/Post Turn Behavior (a plain
sub-page, always shown: its trigger is its own first toggle, as sunnypilot's Speed Limit Settings) holds Queue Guard, Turn
Pulse on Pull-Away, Settle After Turn and Settle After Turn: Early Right Push (enabled by Settle After Turn).

Sunnylink Cruise page: Accel Boost (the picker) and, when a mode is picked, Show Accel Boost On Screen take the place of
sunnypilot's Acceleration Boost and AP's Acceleration Control toggles (hidden there and on the device's Cruise page). On
the comma 4, toggles > accel boost replaces acceleration control. Smart Cruise Control starts with the Lead settings:
Ignore Stationary Radar Ghosts, Radar-matched Lead Confidence, Camera-only Lead Confidence, Smooth Lead Handoffs
(Sunnylink only, as on `fm-dev-nav-settle`). MPC (Default MPC / OP MPC, Sunnylink only) sits after Show Accel Boost On
Screen, before Minimum Stop Distance; unlike the gap settings it can be changed onroad.

Sunnylink Visuals page: Top Readout (HUD Elements) is the Off / Torque / CPU (Avg) / CPU (Busiest) / Lead picker. Jetlink is
in Sunnylink Device (and on the device under Models): `JetlinkLink`, offroad.

Sunnylink Developer page: Tailscale Remote SSH (`FM_Tailscale`) and, while it's on, Tailscale Status (`FM_TailscaleStatus`, read-only: state or login link) sit under Enable SSH in Connectivity. Not on the device.

## Credits

- **`fm-ap-dev-src`** (Dec 15, 2026): the base is AdventurePilot `dev-a-src` (AdventurePilotDev, incl. its PR #40 Speed
  Limit Assist; the camera speed limit decode it uses is Frankie's). EVPilot (evpilotgo; lukasloetkolben's Rivian angle
  code, Gerrylum's Lane Guard) supplied the EVPilot options listed in that branch's table, each credited in its commit and
  source file. sunnypilot PR #2144 (discountchubbs) supplied the speed limit + radar model input. openpilot #39549 and
  #39534 are ported as on the EVPilot line. The maneuver tests are openpilot's (comma.ai).
- **Low-Speed Geometry** (`fm-ap/w-lateral`, Dec 18, 2026): the idea of fitting a circle to the model's plan at crawl
  speed comes from StarPilot's creep-turn correction (firestar5683/StarPilot `eac2a780b`, kappa = 2y/d^2); FM's form
  adds the camera-to-rear-axle offset (k = 2y / (x^2 + y^2 + 2ax)).
- **Turn Plan** (`fm-sync/evp-turn-plan`, Dec 12, 2026): `fm_osm_offline.capnp` is pfeiferj's mapd offline tile
  schema (openpilot-mapd v1.12.0, MIT, Copyright 2023 Jacob Pfeifer), read from the tiles sunnypilot's mapd downloads.
  The nav maneuver -> turn mapping in `fm_turn_plan.py` follows lukasloetkolben's `rivian-nav-intent` `nav_intent.py`
  (openpilot fork, MIT). The graph walk, desire gate and slowdown are FM Pilot's own.
- **External panda over USB** (`fm-dev-sync-a`): `openpilot/selfdrive/pandad/panda_comms.cc` is openpilot's USB comms as
  it was before "pandad: remove multi-panda + USB support" (#37217, `96d1b876`, Feb 14, 2026, comma.ai, MIT), with
  finite timeouts and bounded retries; the per-panda bus offset comes from the same revision. The separate thread for
  the external panda, its connect/flash handling and `tools/fm/harness.py` are FM Pilot's own. The idea of the
  dual-panda intercept and the second panda's bus layout follow AdventurePilot's archived `unified-4h` (Jul 2, 2026)
  and Uncle-Tony's harness design.
- **Angle steering** (`fm-dev-sync-a`): AdventurePilot `dev-a-src` `3a3e151f` (Nov 29, 2026, AdventurePilotDev, MIT;
  built there on xnor's / Lukas's rx work): `ext_controller.py` and `angle_toggle.py` (FM adds Max Torque to the torque
  channel), the angle parts of `carcontroller.py`, `carstate.py` and `riviancan.py`, the `rivian.h` angle checks and their
  safety tests, the toggle events (`events.py`, `car_specific.py`), the wheel tint/tap, torque bar and big-screen
  steering button UI, and the Sunnylink items. The red panda's mirror-only safety config follows AP's archived
  `unified-4h`. FM Pilot's own: detection by front-object traffic, the on/off switch that sets the harness aside, ACM_Status
  carrying the stock ACM's fields and the FeatureStatus hold, the absolute angle cap on the internal panda, the bus 4
  keepalive, and the closed-loop tests against the panda.
- **Angle handover detection** (`fm-dev-sync-a`, `ext_controller.py`): the torsion-bar observer, the hands presence latch
  and the handback guards (0.75 s hands-off, not above 25 deg, inside the panda's lateral accel limit) are from EVPilot
  `adbd5d2b` "Rivian: angle control" (evpilotgo/openpilot, Lukas Lötkolben, Oct 2026, MIT). The 2 Nm override without
  the touch sensor and the yield after a handover are FM Pilot's own.
- **Tailscale** (Tailscale Inc., BSD-3-Clause): the official static `tailscale`/`tailscaled` builds are downloaded from
  pkgs.tailscale.com (pinned version and sha256) by the comma and `tools/fm/tailscale.sh`, not shipped in the repo. The supervisor and script are FM Pilot's own.
- **openpilot** (comma.ai), **sunnypilot** (sunnypilot contributors) and **AdventurePilot** (AdventurePilotDev,
  Uncle-Tony and contributors), all MIT: the base of everything here.
- **Top Readout and torque logging** were ported from FM Pilot's `fm-dev-nav-settle` `ca08aac9`. The Rivian readout uses the existing AP speed and angle cap and FM Pilot's Max Torque setting from PR 4.
- **Max Torque**: the higher low-speed limit's panda envelope shape and the high curve's shape come from AdventurePilot
  `5270cbba` (Uncle-Tony, May 16, 2026, MIT; 481 there, backed off upstream in `5c5a1c98`), the fixed 481 replaced by the
  setting. Headroom, the slider, the faster ramp and full cap past 90° are FM Pilot's own.
- **Rivian counters 0 to 14** (packer and parser): commaai/opendbc #4077 (`f530a19e`, Nov 22, 2026, Adeeb Shihadeh, MIT),
  applied to the copy in `opendbc_repo/`; the test of FM's own Rivian messages is FM Pilot's.
- **Near-zero curvature crash fix** and **Rivian steerLimitTimer 0.8**: EVPilot `a0500916` (Nov 2, 2026) and the
  `steerLimitTimer` line of `9214103e` (Oct 28, 2026), Gerry / gerrylum (MIT); the fix applied to AP's off-tracking
  here, the tests are FM Pilot's.
- **Lane Guard**: gerrylum's rx-wb fork, commit `17ea338` (Gerry / gerrylum, MIT), with its Rivian tune, used as is
  (`selfdrive/controls/lib/lane_guard.py` and its tests). The selector and its wiring are FM Pilot's.
- **Blendful**: sunnypilot #2073 (Discountchubbs, MIT); FM changes only its minimum speed
  (0.3 m/s, the value its author runs) and what the comma 4 draws.
- **Big-model lateral smoothing**: zoompilot's BigModelSmoothing, Zeph Leggett, `zoompilot/zoompilot` `6cb59d3` (MIT).
- **Crawl-speed curvature floor**: sunnypilot #2091, Discountchubbs (MIT). Straight pull-away comes from `fm-dev-nav-settle` `ca08aac9`.
- **Hold Path Source** and **Hold Adds Your Steering** (Turn Hold): StarPilot's Model Turn Assist curvature hold (plan
  source, driver-confirmed wind), `openpilot/starpilot/lateral/model_turn_assist.py`, Dom branch, Nov 2026, firestar5683
  and StarPilot contributors (MIT); same thresholds, ported from `fm-dev-nav-settle` `ca08aac9`. The rest of Turn Hold
  and Smooth Turn Start are FM Pilot's own.
- **Turn Lead**: StarPilot's Model Turn Assist "turn lead" (`TURN_LEAD_*`, `_plan_circle_curvature`, the dual probe),
  same file, branch and authors (MIT), ported from `fm-dev-nav-settle` `ca08aac9`. FM Pilot changes: a smooth speed fade
  in place of StarPilot's hard cutoff at 7 m/s, the low end as a setting (StarPilot: fixed 3 m/s), and the radius cap as
  a setting (StarPilot: fixed 0.12 1/m) defaulting gentler, to 12 m. Adaptive Look-Ahead, Wait for the Corner and Turn
  Lead Yields to Your Hands are FM Pilot's own.
- **Finish Turn After Signal Cancels** (with Carry Only at Turn-In): FM Pilot's own, ported from `fm-dev-nav-settle`
  `ca08aac9` (`5a5ab9e`, `812b394` there).
- **Accel Boost picker** (FM Pilot's own selector and wiring): **Sunny Boost** is sunnypilot #2089 Acceleration Boost (`AccelBoostSP`,
  Discountchubbs, MIT), upstream's code in the base (FM's old copy dropped); **EVP Set Speed** is
  EVPilot's Set Speed Assist (evpilotgo/openpilot dev `c5943813`, Gerry / gerrylum, MIT) with FM's fixes, ported from
  `fm-dev-nav-settle` `ca08aac9`; **AP Accel Control** is AdventurePilot's Acceleration Control (AdventurePilotDev, MIT),
  AP's code in the base; **OP Personality** is openpilot #39248 (`8ca7fef6`, Nov 26, 2026, Jimmy / Quantizr, MIT),
  `selfdrive/controls/lib/accel_boost.py` copied unchanged (it replaced #39430 + #39440, Harald Schäfer, which FM ported
  earlier).
- **Hold Boost in Curves**: openpilot's CurveSpeed (`curve_speed.py`, comma.ai, MIT, master `e7d349f8`), copied unchanged and
  read only for OP Personality's curve gate; the setting and wiring are FM Pilot's.
- **Relaxed follow time 1.45 s** (Standard's; was 1.75 s): openpilot #39440 (`6daa874b`, Nov 23, 2026, Harald Schäfer, MIT),
  `get_T_FOLLOW` in `long_mpc.py`, and comma's wording for the personality descriptions.
- **OP MPC** (MPC picker): openpilot #39445 (`7837414`, Nov 28, 2026, Armand du Parc Locmaria, MIT): the model/radar lead
  fusion and hard-stop fall-back in `long_mpc.py`, 20 QP iterations, and the maneuver harness changes and adversarial
  maneuvers in `selfdrive/test/longitudinal_maneuvers/`. The picker, the stop-distance fall-back, the Smooth Lead Handoffs
  radar-only bridge and the runtime `qp_iter_max` patch are FM Pilot's.
- **Boost bar**: sunnypilot #2090 (rav4kumar and Jason Wen, MIT; not merged there), ported from `fm-dev-nav-settle`
  `ca08aac9`, now reading `longitudinalPlan.accelBoost` for all five modes.
- **Lead confidence**: FrogPilot's "Lead Detection Sensitivity" (`LeadDetectionThreshold`), FrogAi, FrogPilot branch
  (Oct 31, 2026), `frogpilot/common/frogpilot_variables.py` and `selfdrive/controls/radard.py` (MIT). FM Pilot keeps 50 %
  as the default (FrogPilot: 35 %) and splits it into radar-matched and camera-only cutoffs. **Smooth Lead Handoffs**
  (same-car prediction, asymmetric easing, radar-loss hold), **Ignore Stationary Radar Ghosts** and the **Radar Lead
  Status** log are FM Pilot's own (the handoff design from the ChatGPT and Claude Build B note). All ported from
  `fm-dev-nav-settle` `ca08aac9`.
- **Queue Guard**, **Turn Pulse on Pull-Away** and **Settle After Turn** (with Early Right Push): FM Pilot's own, ported
  from `fm-dev-nav-settle` `ca08aac9` (`5a112cd`, `792475a`, `35908da` and Build C there). Early Right Push's curb guard
  uses Lane Guard's road-edge math (`get_lane_guard_curvature`, gerrylum rx-wb `17ea338`, MIT) and its yield uses
  Blendful's going-around thresholds and hysteresis (sunnypilot #2073, Discountchubbs, MIT);
  Settle uses Blendful's build and release rates.
- **Jetlink**: `zoompilot/jetlink` v0.10.4 (`214c31c`, Zeph Leggett and contributors, MIT; v0.9.0 `9cfde98` before),
  through AdventurePilot PR #12 (Nimijneb, MIT). The API 4 adapter delta, action wrapper and icon mapping come from
  zoompilot develop `92e1ecb` via `fm-dev-nav-settle` `ca08aac9`; the v0.10.3 adapter changes (Wi-Fi mode, port
  modes, `camera_clients()` for the early warp) and the camera offset start/settle fix
  (`modeld_v2/camera_offset_helper.py`) from zoompilot develop `f3351fc0`. Jetlink Status is FM Pilot's own and uses
  Jetlink's runtime records.
- **hardwared stall diagnostics**: FM Pilot's own, ported from `fm-dev-nav-settle` `eb7550ff`; keeps sunnypilot #2109's params-lock fix (sunnypilot contributors, MIT).
- **hardwared writes NetworkMetered only when it changes** (each write is a file write and two fsyncs): openpilot #39481
  (`f37cf702`, Nov 27, 2026, comma.ai, MIT), its hardwared lines only.
- **Rivian Sign-In by QR code** (`fm-ap/w-rivian-signin`): the Rivian login operations (CreateCSRFToken, Login,
  loginWithOTP / V2, ResendOTPCode, getUserInfo) follow rivian-python-client 2.9.1 (bretterer, MIT); the UI-owned
  local server and QR dialog layout follow sunnypilot's screen saver upload (`logo_upload_server.py`, MIT). The page's
  ChaCha20-Poly1305 is written from RFC 8439.
- Everything else here is FM Pilot's own, built on AdventurePilot, sunnypilot and openpilot (MIT).
- **FM Pilot app, Rivian navigation**: login queries, headers and the subscription web socket handshake from
  rivian-python-client (bretterer and contributors, MIT); the `trip_info` topic and its layout from
  walthowd/rivian-gen2-key-poc and zentered-studios/rivian-mcp. The Java code is FM Pilot's.
