# FM Pilot log tools

Offline tools that read rlogs (`~/fm-logs/<route>--<seg>/rlog.zst`). Run them from the repo root with the repo's
`PYTHONPATH` (see `CLAUDE.md` on `fm-dev-sync-a`). They don't change anything in the repo or on the comma.

## steer_report.py: why did the wheel do that?

A short explanation of what happened to the steering at a bookmark or a route time, stage by stage, then a 0.1 s
trace:

```bash
python tools/fm/steer_report.py 00000156--85aa196382--1 +43.0       # one moment (s into the segment)
python tools/fm/steer_report.py 00000156--1 43 --before 6 --after 2  # the hash may be left out
python tools/fm/steer_report.py --bookmarks 00000159 --no-trace      # every bookmark in the route's local segments
```

Times are seconds from the segment's first carState, the same clock as the other FM tools. Each moment is checked
stage by stage:

- **model**: what the model asked (`modelV2.action.desiredCurvature`), with the turn desire and Queue Guard. A jump
  in the request counts only when it goes away from the turn desire (or there is none); a jump into the turn is listed.
  A turn-desire, Queue Guard or Blendful change within 0.5 s before a swing is reported with it (modeld's FM logic is
  part of the model path). On the AP line, modeld's crawl smoothing and crawl hold are already in this request.
- **controls**: what controlsd made of it, replayed step by step with the drive's settings from initData and checked
  against the log (see "Which build" below for the chain).
- **card**: the angle the car code sent, and which limit held it back: Curb Guard (replayed from fmCarState's
  ultrasonics when it was on), the VM max angle (lateral accel), the VM rate (lateral jerk), the EPAS angle envelope,
  the EPAS rate budget or the panda step. The limit named is the last one that moved the angle; a rate limit says which
  angle limit it was moving toward. In torque mode: what openpilot commanded on 0x120 (read as positive left) and which
  limit held it (Let Me Tighten Slow Turns, the driver-torque allowance, the rate limit, and on the AP line the 95 %
  cap past 90 deg and the panda real-time limit).
- **CAN**: sendcan against the panda's echo (an echo pairs with a send at most 50 ms older; the counter, shifted as
  pandad's keepalive shifts it, pairs the constant 0x100/0x120 frames), and the keepalive's repeats when card was late.
- **rack**: 0x390 from both racks.
- **wheel and truck**: the wheel angle, and the yaw rate (deviceMotion, calibrated as controlsd does) / speed against
  what the wheel implies.
- **driver**: torque from EVPilot's torsion observer (ext_controller.py), plus the press flag, wheel touch, hands-on
  level and gas/brake, and every angle <-> torque handover (with the drive's hand-back rule). The press flag counts
  only when held 0.3 s.

### Which build

The report's second line says which build drove and what that means. It is told from the log: a carControlSP with
`laneGuard @8` is the AP line; without it, initData's branch and the params only one line has decide.

| stage | AP line (fm-ap-dev-src, fm-ap/*) | FM's EVPilot line (fm-sync/evp-*, fm-evp-*, c6f282951) | other builds |
|-------|------|------|------|
| model, CAN, rack, wheel, truck, driver | from the log | from the log | from the log |
| controls | this checkout's chain: Follow the Plan / Tracker -> AP Lane Centering (with the borrowed line) -> Lane Guard (logged @8) -> EVPilot follower -> AP off-tracking -> Keep Straight -> No Swing-Out -> clip; Lane Centering also checked against its logged correction | EVPilot's chain from this checkout's unchanged modules: no AP Lane Centering, Lane Guard from the log's @5, off-tracking with FM's left/right split | not replayed |
| card (angle) | AP's ext_controller.py: wanted angle from the curvature through the live vehicle model, Curb Guard, limits on the 3.08 m safety model | EVPilot's: wanted angle = carControl's, Curb Guard, the same limits on its 3.45 m (R1T) safety model | not replayed |
| card (torque) | the Torque Limit picker from carParamsSP (AP / EVPilot / FM Max Torque), Let Me Tighten, 95 % cap, real-time limiter | EVPilot's curve, Let Me Tighten | not replayed |

Every report prints how much of the window each replay reproduced ("controlsd replay matched ... %", "card replay
matched ... %"). A low share means the drive's build or a mid-drive setting change differs from what was replayed.

Two cereal fields moved between the lines: `CarControlSP.laneGuard` is @8 on the AP line and @5 on the EVP line (where
the AP line has `laneCentering`); the tool rereads an EVP-line log's @5 as Lane Guard. `LongitudinalPlanSP.fmCameraCurve`
is @10 on the AP line and @9 on the EVP line; it lands in the same pointer slot, so it reads right either way (its
neighbour `modelSpeedOff` means nothing on an EVP-line log). The tool reads neither of those two.

### Causes

The cause is named only from strong findings that come before you stepped in, are still going within 1 s of your input,
and that your input corrected. Your input has to go against what the finding did to the wheel, except for a car-code
limit that started first: that is the cause and your input is read as a response to it. A controlsd change the replay
doesn't reproduce is "uncertain: ... settings may have changed mid-drive". Otherwise the report says **uncertain** and
why. "When you stepped in the model asked X; you took the truck to Y" compares the model's request with the curvature
you steered to. It counts as a model-path cause only when you steered the way the turn desire pointed.

Bus roles (checked on 00000156--85aa196382--1; the same on both lines):

| src | what |
|-----|------|
| 0 | primary car side: primary rack 0x390 |
| 1 | HS |
| 2 | primary ACM side: the stock ACM's own 0x100/0x110/0x120 |
| 4 | red panda bus 0, front-object car side: front-object rack 0x390 |
| 5 | park assist |
| 6 | front-object ACM side |
| 128 + b | frames the panda put on bus b. Ours are sendcan bus 0 (0x110, 0x100, 0x120) and bus 4 (0x110, 0x100) |

The primary rack reads EacStatus 2 (active) and the front-object rack reads 3 (standby) while openpilot steers on
angle. That is normal, as in the stock captures.

Limits: settings come from initData only (a mid-drive change shows as a replay mismatch; every report says so). The
truck is compared with the wheel only above 3 m/s. Nothing in the signals says where the road went, so a path that was
simply wrong for the road stays "uncertain" unless you corrected it. Tests:
`python -m pytest tools/fm/tests/test_steer_report.py`.

## latency.py: latency card (how late each stage answers)

First-order-plus-dead-time fits of each stage of the angle path, by speed band (0-3, 3-6, 6-10, 10-16, 16-25, 25+ m/s)
and context (turns: blinker or |command| > 0.02 1/m, +-2 s; straight: the rest):

```bash
python tools/fm/latency.py 0000019c 000001a8 000001aa 000001ab --json latency.json   # each route, then all pooled
python tools/fm/latency.py 000001a8 --yaw gyro                                       # raw gyro yaw instead of deviceMotion
```

Stages: model action (`modelV2.action.desiredCurvature`, held) -> command (`carControl.actuators.curvature`) -> applied
angle (`carOutput.actuatorsOutput.steeringAngleDeg`, input through the plain VM `wheel = -15.2 * atan(3.08 k)`) -> wheel
(`carState.steeringAngleDeg`); command -> achieved curvature (deviceMotion yaw / v); model action -> achieved. Samples:
openpilot on angle (latActive, |torqueOutputCan| < 1) for the last 1 s, no driver (steeringPressed false, |torque| < 0.6)
for the last 0.3 s. Dead time by grid (0-600 ms), tau by least squares, gain and bias linear; each fit drops its worst
2 % of samples by residual (rate limits are nonlinear). Each cell: effective delay = dead + tau, then gain, R^2,
seconds and an L1 pure delay as a cross-check (it follows the bulk of the samples; a FOPDT delay far above it means
large transients set it). The header says what lat delay the model was given (LagdToggle / LagdValueCache, lateralDelay)
and the action time modeld derives, the frame age at publish, and how far deviceMotion's yaw lags the raw gyro (~45 ms
on the comma 4; subtract it from the "-> achieved" stages, or use `--yaw gyro`). Tests:
`python -m pytest tools/fm/tests/test_latency.py`.

## turn_score.py: turn scorecard

Every turn of >= 40 deg (integrated deviceMotion yaw), how it was driven and who drove it; with `--ref` each turn is
matched to the same corner of a reference drive (his hand lap) and ratios are printed:

```bash
python tools/fm/turn_score.py 000001a8 --ref 0000019e --json 1a8.json
python tools/fm/turn_score.py 0000019e                    # the reference itself
```

Per turn: segment and time, streets before -> after (FM OSM file, `--osm ~/fm-osm/root`), entry / apex / min speed,
peak lateral accel and the radius there, lateral jerk p95, wheel jitter (1.5-8 Hz band std), peak wheel rate,
curvature at 10/20/30/45/60/75 deg of heading (achieved, model request, command; toward the turn), exit overshoot
(opposite curvature within 30 m after, before the next turn; flagged past 0.01 1/m), who steered (latActive /
steeringPressed shares, max |torque|, torque integral), intervention (press episode from 3 s before to 1 s after) and its
direction (torque toward the turn = tighter), Junction Turn states and radius, Junction Geometry's path radius, inside
front ultrasonics (rights FPS/FPC, lefts FDS/FDC; decoded from bus 5 0x638/0x639 bytes 2/4/6 and checked against
fmCarState in the header), landing 5 m after the exit (comma lane lines, Rivian lanes, comma right road edge). Turns
mostly in reverse are marked and left out of the counts. Per drive: interventions per openpilot turn and per minute of
openpilot steering by speed band. Ref matching: same direction, GPS mid-turn within 35 m. Tests:
`python -m pytest tools/fm/tests/test_turn_score.py`.

## osm_extract.py: the FM OSM file (PC)

Builds the comma's road map from a full OSM extract with the tags mapd's tiles drop (turn:lanes, lanes:forward/backward,
highway class, width, parking, lane_markings, roundabouts; signals / stops / crossings / calming / rail points; turn
restrictions). One .npz per 0.25 deg area; on the comma it goes in `/data/media/0/osm/fm_osm/` and replaces mapd's tile
for that area (fm_osm_map.OsmMap). Needs pyosmium (`~/fm-osm/venv`):

    ~/fm-osm/venv/bin/python tools/fm/osm_extract.py ~/fm-valhalla/illinois-latest.osm.pbf ~/fm-osm/out/fm_osm
    ssh comma 'mkdir -p /data/media/0/osm/fm_osm' && scp -O ~/fm-osm/out/fm_osm/*.npz comma:/data/media/0/osm/fm_osm/

Illinois (Geofabrik, Dec 11): 304 areas, 76 MB, ~3 min, 2 GB RAM. Map data (c) OpenStreetMap contributors, ODbL.

`turn_score.py` also reads the `fm-ap/w-lateral` settings in force at each turn from the log (Corner Radius, Turn End, cornering
limit, Extra Lateral Delay, Predictive, Low-Speed Geometry, Turn Slow by Corner Shape) and ends with a **by settings** table
(turns, interventions per turn, torque integral, model / command vs the reference): use it to compare laps when the
settings were changed in Sunnylink mid-drive.
