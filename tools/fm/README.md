# FM Pilot tools

Log and model analysis scripts used while developing FM Pilot. They run on a PC (not the comma) with Python 3.12.

## Setup

Windows PowerShell (on Linux/macOS: `python3 -m venv venv && . venv/bin/activate`):
```
python -m venv venv
.\venv\Scripts\Activate.ps1
pip install numpy pycapnp zstandard onnx onnxruntime pytest
```
Run from this folder (`cd tools/fm`); the scripts import the fork's own `cereal` from the repo, so no openpilot build is needed.

### Full local workspace (WSL2)

For builds, the full test suite, pulling logs with `ssh comma` and GPU work, set up WSL2 Ubuntu 24.04 once
(`wsl --install -d Ubuntu-24.04` in an admin PowerShell), then at the Ubuntu prompt:
```
curl -fsSL https://raw.githubusercontent.com/pmalekian/fmpilot/fm-dev-sync/tools/fm/wsl_setup.sh | bash
```
It installs the packages, clones to `~/fmpilot` with submodules and LFS files, sets up the uv venv, builds, runs
these tools' tests, adds an `ssh comma` alias using your Windows SSH key, and installs Claude Code (which follows the
repo's `CLAUDE.md`). Safe to re-run. Log in `~/fm_setup.log`.

### Two log layouts

From `fm-dev-sync` on, FM's log data is in FM's own messages (`fmControls`, `fmModel`, `fmPlan`, `fmCarState`,
`fmRadarLead`, `fmJetlinkStatus`) read with the repo's schema. Drives from `fm-dev-nav-settle` and earlier have it as
fields on sunnypilot's structs (`carControlSP.turnAssist`, `carStateSP.fmSteerCap`, `modelDataV2SP.fmTurnSettle*`, ...)
and are read with the copy of that branch's schema in `schema/fm-dev-nav-settle/`. `fmlog` picks per file: the new
schema when the log's branch is `fm-dev-sync` (or an `fm-sync/` PR branch) or it has one of the new FM messages, else
the old one. `FM_SCHEMA=old` or `FM_SCHEMA=new` forces one. Old-only fields (Turn Boost, Lead Shadow Log, Nav Assist)
read as empty on new drives.

### Fetch logs through comma connect (`connect.py`)

From anywhere the comma is online (home Wi-Fi, or the phone hotspot while driving), `connect.py` finds a drive by time
or route, asks the comma to upload any rlog the cloud doesn't have yet (the same calls Connect's upload button makes),
waits and downloads to `~/fm-logs/<route>--<n>/rlog.zst`. It changes nothing on the comma. Needs `requests`
(in the repo venv). In Ubuntu (WSL), from the repo root:
```
python tools/fm/connect.py login                         # once; or: login --jwt <token from https://jwt.comma.ai>
python tools/fm/connect.py drives --since 2d --device    # drives with local start/end times
python tools/fm/connect.py fetch --latest --segs last3
python tools/fm/connect.py fetch --at "10m ago" --around 1
python tools/fm/connect.py fetch --at "2026-11-28 14:05" --around 2
python tools/fm/connect.py fetch --from 13:50 --to 14:02
python tools/fm/connect.py fetch --route 000001a3--c20ba54385 --segs 3-7   # also: all, 2,5, last3, first2
```
`--qlog` fetches qlogs instead (small; good for finding events on a long drive), `--wifi-only` keeps the comma from
uploading on a metered connection, `--no-upload` only takes what the cloud already has. Segments already on the PC are
skipped. A drive still going, or whose last qlogs the cloud hasn't processed, is placed from the comma's own file list;
the segment being recorded is skipped. The sign-in token is in `~/.comma/auth.json` (shared with openpilot's
`tools/lib/auth.py`). Local Claude Code sessions use it through the `comma-logs` skill (`.claude/skills/`).

`python tools/fm/connect.py find` looks for the comma on the home network when `ssh comma` stops answering (its
address changed): it checks the comma is online in connect, scans the `/24` of the current `ssh comma` address (or
`--subnet`) for SSH, confirms the comma by its dongle id over ssh, then points `Host comma` in `~/.ssh/config` at the
new address (old file kept as `config.bak`) and refreshes that address's known_hosts key. `--no-save` only prints it.
Needs SSH on (comma: Settings > Developer > Enable SSH) and the comma on the same network.

### SSH to the comma from anywhere (Tailscale)

`ssh comma-ts` and `scp -O comma-ts:...` reach the comma over your Tailscale network (tailnet) wherever both have
internet, a phone hotspot included. No comma prime and no comma servers in the path (comma's own remote SSH needs
prime); Tailscale's free Personal plan is enough. Setup, all doable from a phone with a PC session doing the PC part:
```
tools/fm/tailscale.sh pc          # Ubuntu (WSL), once: installs Tailscale for your user (no sudo), prints this PC's
                                  # login link, writes `Host comma-ts`
```
1. Open the PC's login link, sign in to Tailscale, approve `fm-pc`.
2. Update the comma to a build with `fm_tailscaled`, then turn on Sunnylink > Developer > Tailscale Remote SSH
   (needs Enable SSH). The comma downloads Tailscale itself (about 38 MB, sha256 checked) into `/data/tailscale`.
3. Sunnylink > Developer > Tailscale Status shows the comma's state and, until it's approved, its login link (also:
   `tools/fm/tailscale.sh comma`, through comma connect's athena). Open it with the same Tailscale account and approve
   `fm-comma`.
4. In the Tailscale admin console choose Disable key expiry on `fm-comma` (and `fm-pc`), or they drop off in 180 days.

`tools/fm/tailscale.sh status` checks both ends. On the PC Tailscale runs as your user in userspace networking
(`~/.local/share/fm-tailscale`, started on demand by `ssh comma-ts`); on the comma also in userspace networking with
Tailscale SSH off, so SSH still goes to the comma's own sshd and your key. `ssh comma` stays the home-network alias.
The comma's Tailscale log is `/data/tailscale/tailscaled.log`; turning the setting off stops it.

Logs can also come from the comma directly. To pull several segments of one drive at your PC's `PS C:\...>` prompt
(keeps the `<route>--<n>` folder names, which the tools read):
```
$r = "000001a3--c20ba54385"
foreach ($n in 3..7) { New-Item -ItemType Directory -Force "$r--$n" | Out-Null; scp -O "comma@192.168.1.246:/data/media/0/realdata/$r--$n/rlog.zst" "$r--$n/" }
```
Each segment is one minute. modeld logs the model file it loaded only in a drive's first segment (`--0`); for later
segments the tools work the model out from the settings saved at the start of the drive and mark it "(from settings)".

### Several segments of one drive

Every log tool takes any number of files, folders or wildcards (wildcards work in PowerShell too):
```
python turns.py 000001a3--c20ba54385--*\rlog.zst
python turns.py .                 # every rlog under this folder
python turns.py a\rlog.zst b\rlog.zst --each   # each file on its own
```
Segments of the same drive (same route name in the path) are put in order and joined on one clock, so a turn or a
straight stretch that crosses a segment boundary is seen whole. Times read `--3 +12.4s`: segment 3, 12.4 s in. A
missing segment is reported (`missing --5`) and never bridged. Different drives are analyzed separately. Files whose
path has no route name (e.g. a bare `rlog.zst`) are taken as one drive.

## Log tools

| Script | What it shows |
|---|---|
| `timeline.py rlog.zst ... [--step 2] [--start s] [--end s]` | Steering over time: model / final / achieved curvature, torque requested and sent, lane lines, hands, blinker, turn desire, faults |
| `events.py rlog.zst ...` | Version, model, FM-related settings, on-screen alerts, onroad events, fault and model-load log messages |
| `turns.py rlog.zst ...` | Every sharp turn: tightest radius asked vs driven, whether the model or the steering was late and how far the model's request lagged its own planned path (see below; median over the drive at the end), where torque was held back (at the limit, still climbing, held, unwinding; see below), hand force: with or against openpilot's torque while it steers, into the turn while you steer; on angle-harness drives an angle line (below) and the local time of each turn |
| `jetlink.py rlog.zst ... [--mac-log server.log] [--mac-tz Zone]` | Which Jetlink big model drove and when it changed (from the logged `fmJetlinkStatus`), pick/slot/engine changes, link info, big-frame timing; optionally the Jetlink Mac app's log lined up by wall clock. Older logs: big-frame counts only |
| `lead.py rlog.zst ... [--csv decisions.csv] [--replay]` | Recorded lead decisions (`fmRadarLead`) for both lead slots (plus the Lead Shadow Log's alternates on old drives), radar/camera switches, dropouts, and planner source/target acceleration. Replay runs all eight lead configurations with the recorded model and radar inputs. |
| `sway.py rlog.zst ...` | Straight-road sway: wheel, model, lane centering's share, dominant period |
| `dm.py rlog.zst ...` | Driver monitoring: % distracted and why (pose / eyes / phone), alert levels |
| `harness.py rlog.zst ...` | `fm-dev-sync-a` dual-intercept harness: pandas reporting (and a panda on USB), traffic per bus 0-6, which network is on which red panda bus (so how connector M2 is pinned), the red panda's CAN FD rates and errors, the stock ACM's 0x100/0x110/0x120 copies on each bus vs the primary bus, Highway+ engagements per bus |

### Lead decisions and replay

```sh
python tools/fm/lead.py --csv lead-decisions.csv path/to/rlog.zst
python tools/fm/lead.py --replay --guard --braking-window 13 15 --csv lead-replay.csv path/to/rlog.zst
```

Run these commands from the repository root. The report uses the recorded planner; the shadow decisions exist only on
`fm-dev-nav-lead`/`fm-dev-nav-settle` drives with the Lead Shadow Log on (dropped on `fm-dev-sync`). Replay needs the native
radard and longitudinal MPC build plus a full rlog. Each segment starts with fresh radar and planner state. Replay
uses the recorded model timestamps and the latest logged radar and car inputs available at each publication. The
recorded vehicle motion is held fixed. The CSV gives per-frame decisions and the replayed and recorded planner
sources and acceleration. Mark real lead and false-lead events against the road video. The braking window reports the
first lead-limited planner target below the selected deceleration threshold, which defaults to −0.5 m/s².

### Sign conventions (Rivian, this fork)

Checked against `controlsd.py`, `latcontrol_torque.py` and the Rivian car code on Nov 3, 2026.

| Signal | Positive means | Why |
|---|---|---|
| `controlsState.curvature`, `controlsState.desiredCurvature`, `modelV2.action.desiredCurvature`, `torqueState.actualLateralAccel` / `desiredLateralAccel` | **right** | Model outputs are in the calibrated frame (forward, right, down), and controlsd / latcontrol_torque compute curvature as `-VM.calc_curvature(steeringAngleDeg)` |
| `modelV2.laneLines[i].y`, `roadEdges[i].y` | right of the camera | Same frame. `laneLines[1]` is the near left line, `[2]` the near right |
| `carState.steeringAngleDeg` | **left** | opendbc convention; raw `EPAS_InternalSas`. The minus above makes curvature right-positive |
| `carState.steeringTorque` (hands / column) | **left** | Raw `EPAS_TorsionBarTorque`. Same sign as the torque command: `apply_driver_steer_torque_limits` relies on that |
| `carControl.actuators.torque`, `carOutput.actuatorsOutput.torque`, `torqueState.output` | **left** | latcontrol_torque works right-positive internally, then returns and logs `-output_torque` ("left is positive") |

The angle and hand-torque signs come straight from the EPAS, so the code can only assume them; lateral control would not
work at all if the angle were flipped. To confirm in a log: with openpilot off, turn the wheel left by hand and both
should read positive.

"Model asked" in `turns.py`, `timeline.py` and `sway.py` comes from `fmlog.model_requests`: `modelV2.action.desiredCurvature`
while openpilot steers, and the raw `modelDataV2SP.modelCurvature` while it doesn't. Since Nov 8, 2026 modeld seeds the
smoothed action from the truck's own curvature whenever lateral is off (openpilot #39091), so on manual stretches the
action value leans toward your steering. Logs from before the Nov 5 Blendful build have no `modelCurvature` and keep the
action value.

Hand torque is the column's torsion bar, so it also reads the reaction of a loosely held wheel to openpilot's own torque.
That reaction always points against openpilot's torque. So `turns.py` splits the hands by what openpilot was sending:
*with* openpilot's torque is certainly you helping, while *against* it (marked `*`) is you resisting **or** just the
wheel's reaction, and this sensor can't tell those apart. While you steer alone, *into the turn* is your own effort.

### Torque line in `turns.py`

Each turn has a second line, `torque: peak sent 506 of 551 limit | at limit … climbing … held … unwinding …`, as shares of
the time openpilot was steering in that turn (counts, left-positive):

| Share | Means |
|---|---|
| at limit | sent torque within 5 counts of the limit in force, and openpilot asked for at least that much |
| climbing | asked for more than was sent (by over 20 counts) and torque still rising: the ramp (3, or 5 per message with Faster Torque Ramp) is the limit, not the cap |
| held | asked for more than was sent and torque not rising: something else holds it back (hands on the wheel, the driver-torque limiter) |
| unwinding | more torque still being sent than asked for, or the opposite way: the same ramp, on the way down |

The limit is `carStateSP.fmSteerCap` frame by frame, so Max Torque, the 95% cap past 90° and the speed curve all count.
"Asked" is `carControl.actuators.torque` times the base speed curve (`STEER_MAX_LOOKUP`), and "sent" is
`carOutput.actuatorsOutput.torqueOutputCan`. Older logs without them fall back to the speed curve and the logged torque, and the
line says so. Before Nov 11, 2026 this column was `controlsState` torque at or above 95% of the base 385 curve (the
request, not what was sent), which read high once Max Torque was on.

### Timing line in `turns.py`

Each turn also has `timing: truck turned in at --1 +24.7s | model asked +1.1 s, openpilot asked -0.5 s | model late`:
when the model's request, openpilot's request (after Turn Lead / Hold / Boost) and the truck's own curve each first
reached 30% of the turn's tightest driven curve, looking back up to 4 s before the turn. Model and openpilot times are
relative to the truck (minus = before it); "never" means that request never got that tight.

| Verdict | Means |
|---|---|
| model late | the model asked less than 0.3 s before the truck turned in, or never: only Turn Lead / Hold (or you) start the turn on time |
| wheel late | the model asked more than 0.8 s before the truck turned in: the request was there and the steering followed slowly |
| on time | in between |

The 0.3 / 0.8 s lines are working guesses for sorting turns. Drive known corners with Turn Lead off to see which kind of
late they are.

### Release line in `turns.py`

Turns where you pressed the wheel into the turn (hand torque toward it, the truck already turning that way) for at least
0.3 s while openpilot steered get a third line, for Release Guard:
```
release: you pressed into the turn 2.0 s, openpilot against you max 472 avg 188 (guard off) | let go at --0 +34.9s:
  433 still pushing out, 396 at center, wheel  39 deg past center, pushed past center 0.78 s
```
Against you is sent torque out of the turn while you press (counts). After you let go: what was still being sent out of
the turn, what was sent when the wheel crossed center, how far past center it went within 2 s, and how long openpilot's
torque kept pushing it that way after it crossed. With Release Guard on, `(guard on 95% of it, cut up to 8.1 m/s^2)`
from `carControlSP.releaseGuard`. The longest press in the turn is the one checked, so catching an overshoot afterwards
doesn't replace it. A turn that started in a segment you didn't load may not be found as a turn.

### Angle line in `turns.py`

On `fm-dev-sync-a` drives where the EPAS steered on angle (the red panda's angle harness), every openpilot-steered turn
also gets (from `anglelog.py`; nothing new is logged, it reads the EPAS status, openpilot's 0x110 and the truck's yaw
rate from the CAN in the rlog):
```
angle: on angle   9%, torque  91% | to torque -0.3 s | you pushed into it from -0.5 s (openpilot asking straight then) |
  follows the request: x1.06 on torque | driven r 11.2 m (yaw) | wobble 5.8 deg | Queue Guard held -4.0 s..-2.1 s
```
Channel shares of the openpilot-steered time and each switch, relative to the truck's turn-in; when you started pushing
the wheel into the turn (over 1 Nm for 0.3 s) and the radius openpilot was asking for then; driven / asked curvature
mid-turn on each channel while you weren't pressing (1.00 exact, under 1 wider, over 1 tighter); the driven radius from
the truck's yaw sensor; how long the wheel took to reach half the angle command (mostly-angle turns); the wheel's
wobble (deg RMS around its 0.5 s average while openpilot steered); and Queue Guard's hold, if any. On these drives the
torque line covers only the torque share. Each turn's first line also shows the local time (from the GPS clock).
At the end, the closest the front parking sensors (red panda's park-assist tap, Frankie's Dec 3 map) read during the
turn: `inside side 0.74 m at +6.7 s, corner 2.26 m at +4.6 s; outside 0.70 m` (sensor to the nearest thing in its
cone, not tire to curb; sides are the least precise, -0.21 to +0.45 m on the laser test; low curbs often don't show).

### Assist line in `turns.py`

Logs from Nov 13, 2026 on carry `carControlSP.turnAssist` (what each Turn Assist part added, every frame), and each
turn gets:
```
assist: from blinker + Carry-Through | Turn Lead --8 +31.8s..+1.2 s max 0.105; Turn Hold floor --8 +32.6s..+4.5 s max 0.080 |
  at turn-in: Turn Lead | carry --8 +35.3s..+2.0 s | hold released --8 +37.1s (75 deg limit, 75 deg turned) | kept past the model 2.3 s
```
From up to 4 s before the turn to 2 s after: where the turn came from (blinker, Carry-Through), every part that added
more than 0.003 1/m (Turn Lead, Hold Adds Your Steering, Hold Path Source, Turn Hold's floor, Turn Boost, Turn Nudge, a
hold fading out) with when it started, how long it acted and the most it added (1/m toward the turn), what started the
turn at the truck's turn-in (the model alone, or the part adding the most), when and why Turn Hold let go, early
corrections, and **kept past the model**: how long after the truck's tightest point the request stayed tighter than the
model wanted. `carControlSP.fmLowSpeed` has Low-Speed Steering Feedforward's added lateral accel and the Calmer gain.

Events are read in the order they were sent (`logMonoTime`): rlogs sometimes store a message after later ones.

Tests: `python -m pytest tests` (small synthetic logs; no device or real logs needed).

### Unknown CAN messages (`canmap.py`)

Maps messages on the red panda's buses (front-object 4/6, park-assist 5) to what the truck was doing. `extract` caches
each segment's frames and reference signals (speed, steering, gear, openpilot's lane lines, road edges and leads, the
radar lead, distance to the next stop) beside the rlog; `survey` lists rates, lengths, changing bytes and counters;
`correlate` ranks byte fields against the references; `bitsearch --only 4:0x240,...` tries every bit field (widths
4-16, Intel and Motorola order, signed and unsigned); `window --at HH:MM:SS --addr 5:0x636` prints a message's changing
bytes around a local time (`--utc-offset`, default -6).

### Road map for Turn Lane Log and Keep Right (`fm_map_build.py`)

Turn Lane Log and Keep Right read an OpenStreetMap road file on the comma, `/data/media/0/fmnav/fm-roads.npz`, built
here (Ubuntu (WSL), about a minute; map data (c) OpenStreetMap contributors, ODbL 1.0):
```
mkdir -p ~/fm-maps/osm && cd ~/fm-maps/osm && curl -L -O https://download.geofabrik.de/north-america/us/illinois-latest.osm.pbf
cd ~/fmpilot/tools/fm && python -I fm_map_build.py ~/fm-maps/osm/illinois-latest.osm.pbf ~/fm-maps/fm-roads.npz --center LAT,LON --radius-km 60
ssh comma mkdir -p /data/media/0/fmnav && scp -O ~/fm-maps/fm-roads.npz comma:/data/media/0/fmnav/
```
`--center` is the middle of where you drive (two decimals is plenty). Rebuild every few months for road changes.
`map_research/` has the checks behind the features (OSM tag coverage, landing lanes, and `replay_landing.py`, which runs
the real Turn Lane Log / Keep Right / map code over logged drives); see its README.
