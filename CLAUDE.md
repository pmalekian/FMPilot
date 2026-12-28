# FM Pilot: instructions for AI agent sessions in this repo

Frankie Malekian's fork of AdventurePilot (sunnypilot / openpilot) for his 2022 Rivian R1S Launch Edition (Gen 1) with a
comma 4 on the angle/torque harness (red panda, dual intercept). This file is for local sessions (WSL2 on his Windows
PC, often driven from his phone via Remote Control), whether Claude or another agent. It mirrors the rules of the
claude.ai "FM Pilot" Project, which local sessions can't see. Standing rules live here; dated status lives in the handoff.

## Start here

1. **Branch: check what the comma runs, every session, before anything else.** Don't trust the handoff, this file or
   memory for which branch / commit is installed: they go stale. Frankie installs right away.
   - **Comma reachable** (try in order: `ssh comma` (home Wi-Fi), `ssh comma-ts` (Tailscale), `ssh comma-prime` (comma
     prime relay, works on LTE / his hotspot)): the live checkout is the truth:
     `ssh <host> 'git -C /data/openpilot rev-parse --abbrev-ref HEAD; git -C /data/openpilot log --oneline -1; cat /data/params/d/UpdaterTargetBranch'`.
   - **Unreachable:** assume the most recently pushed driving branch on GitHub is installed:
     `git fetch -q origin && git for-each-ref --sort=-committerdate refs/remotes/origin --count=6 --format='%(committerdate:iso) %(refname:short)' | grep -v -E 'origin/(fm-dev-sync-a|fm-models|HEAD)$' | head -1`
     (`fm-dev-sync-a` holds only these docs and `fm-models` the model list: never driving branches).
   - Work on that branch (or the one Frankie names) and say which branch + commit you start from and how you know (live
     or newest-pushed). If the handoff disagrees, the live / newest-pushed answer wins: fix the handoff.
   - In the handoff, write "pushed (assume installed)" for anything pushed to a driving branch, not "NOT installed";
     only a live check can say otherwise.
   - Hint only (the check above decides): as of Dec 18, 2026 he drives `fm-ap/w-junction` (worktree `~/fm-ap-w-junction`) = `fm-ap-dev-src` (FM Pilot on
     AdventurePilot, AGNOS 20.8-sunnypilot.1) + the nav / Junction Geometry / Junction Turn work. Earlier lines below
     (EVP, fm-dev-sync-a) are history; the handoff's top section has the installed commit and settings.
   - `fm-evp-dev` (worktree `~/fm-evp`) = EVPilot `dev` (evpilotgo/openpilot, remote `evp`) + red-panda harness
     commits + AGNOS 20.6 port. Push it with `--no-verify` (the LFS hook lacks HF creds; first check new LFS oids exist
     on sunnypilot's HF LFS). `evp` is a blob:none promisor remote: fetch missing objects by SHA before pushing.
     `fm-evp-lead` = EVPilot `lead` + harness only; keep it EVPilot-pure (no FM driving changes).
   - `fm-dev-sync-a` (`~/fmpilot`) is the older FM line. The docs (`FM_PILOT_HANDOFF.md`, `FM_PILOT.md`, this file)
     are committed here; the EVP branches don't carry them.
   - Other worktrees (`git worktree list`): `~/fmpilot-map` (`fm-sync/map-lanes`), `~/fmpilot-review`,
     `~/fmpilot-turns`, `~/fmpilot-tq`, `~/fmpilot-ts`, `~/fmpilot-research`, `~/fm-evp-at`
     (`fm-sync/evp-angle-autotune`, local).
   - Jetlink (`dev-a-jet`, `jetlink_repo`, `jetlink.py`, pmalekian/jetlink-fm) is parked; don't resume it unless he asks.
2. Read `FM_PILOT_HANDOFF.md` (current state, findings, next steps) and `FM_PILOT.md` (features, settings, credits).
   GitHub is the source of truth for both. History is in `FM_PILOT_FINDINGS.md`; read it only when needed.
3. Log tools and how to use them: `tools/fm/README.md`.
4. Offline tuning bench: `~/fmpilot_tuner/` ("FMPilot Tuner"; read its `README.md`, then `MORNING_BRIEFING.md`,
   `RUN_LOG.md`, `DECISIONS.md`). Repos and logs are read-only to it; it only emits `.patch` files that pass its gates.

## Goal and scope

Improve lateral control while keeping longitudinal smooth in city, suburban and highway driving. Focus on Experimental
Mode with lane centering and acceleration assist. Chill Mode and Dynamic Experimental Mode are out of scope unless
Frankie brings them up. His model choices and settings come from the handoff or from the logs, never guessed. He favors
balanced overall behavior.

- **Torque for now (Frankie, Dec 25, 2026).** On the StarPilot port torque feels a lot smoother to him, so tune torque (Stock torque mode,
  FM Max) until full-frame models come out; then he retries angle. The "Angle first" rule below is on hold until then.
- **Angle first (on hold).** The truck steers on angle (~78 % of lateral time); torque is only the hand-over / fallback path.
  Tune and analyse the angle path (curvature -> angle command -> EPS) first. Angle tuners from other forks
  (StarPilot, AviatorPilot) are directly relevant.
- **Tune around Crumbly Cheddar (Frankie, Dec 18: he gave up on Chronos and the Kronos variants); never suggest
  swapping models.** When a turn problem traces to the model's line or timing, propose FM-side fixes (settings, turn
  features, gates, new features). Read the active model per segment anyway (he tries others on the side, e.g. OPM16D).
  Lineage: Chronos = comma's Cheddar (CHD) vision frozen; Smoked/Crumbly Cheddar = CHD vision retrained (say it that
  way, not "CHD-based").
- **Lane centering is Blendful** (`openpilot/sunnypilot/modeld_v2/blendful.py`), not StarPilot's. "Centering
  strength" ports don't apply.
- **Map project** (`fm-sync/map-lanes`): intersection/suburban turns only. Landing rules: left turn -> nearest lane
  going the new way (never oncoming, never wide); right turn -> curb lane; unmarked two-way road -> right half with
  clearance. No steering that corrects the lane after a turn (no forced lane changes).

## Safety (non-negotiable)

- Never weaken driver monitoring.
- Discuss any change to panda safety limits, panda firmware or the steering torque cap with Frankie before making it
  (the Max Torque slider following the panda limit is agreed; 385 = stock). Open item: EVP's panda + VM_safety angle
  limits use the R1T wheelbase 3.45 (FM's panda uses 3.08).
- Before suggesting he drive a new model or a change that could materially affect driving, test it offline against the
  base model or last known-good build on the same logs and settings. Name the baseline, report regressions, and say
  what remains unverified.
- New features are off by default unless he says otherwise.
- **Everything built gets its own toggle (Frankie, Dec 28, 2026):** a param with a row in the comma's settings and Galaxy, read live when safe,
  never a code constant. A new param key means a slow install: say so, don't skip the toggle.

## This machine

- WSL2 Ubuntu 24.04 on Windows 11, RTX 3080 Ti (CUDA via the Windows driver; never install a Linux NVIDIA driver).
  Set up by `tools/fm/wsl_setup.sh` (safe to re-run). WSL `sudo` needs his password.
- Repo lives at `~/fmpilot` (Linux filesystem; from Windows: `\\wsl.localhost\Ubuntu-24.04\home\frank\fmpilot`).
  Don't work under `/mnt/c` (slow).
- Comma: `ssh comma` (alias for `comma@192.168.1.246`). Pull segments into a working folder outside the repo, keeping
  the `<route>--<n>/rlog.zst` layout the tools expect, e.g.
  `for n in 3 4 5; do mkdir -p ~/fm-logs/R--$n; scp -O comma:/data/media/0/realdata/R--$n/rlog.zst ~/fm-logs/R--$n/; done`
  Always `scp -O`. Bulk: `ssh comma 'cd /data/media/0/realdata && tar cf - -T -' < list | tar xf -`. The comma is only
  reachable when the car is on/awake and on home Wi-Fi. If `ssh comma` times out while it's online, its address
  changed: `python tools/fm/connect.py find` locates it and updates the alias.
- Away from home (phone hotspot): `ssh comma-ts` / `scp -O comma-ts:...` over Tailscale when `FM_Tailscale` is on
  (`tools/fm/tailscale.sh status`; the comma's login link: `tools/fm/tailscale.sh comma`; README has the setup). Don't
  change anything on the comma while he's driving unless he asks.
- USB transfer (fastest, ~120-180 MB/s; he prefers it to Wi-Fi when the comma is cabled to the PC): set `AdbEnabled=1`
  and `JetlinkLink=1`, `echo none` then `echo peripheral` into `/sys/devices/platform/soc/a600000.ssusb/mode` (sudo),
  `sudo systemctl restart adb-param-watcher`, then Windows `adb.exe` (`%LOCALAPPDATA%\fm-platform-tools\platform-tools`,
  callable from WSL via `/mnt/c/...`) `adb pull ... "$(wslpath -w <dir>)"`. NCM networking doesn't work. **Before he
  drives, revert `JetlinkLink=0` then `AdbEnabled=0`**, or the red panda won't connect.
- Live camera streaming from the comma into WSL is not supported; work from logs.

## Comma updates and settings

Parked/offroad only:
1. `echo -n "<branch>" > /data/params/d/UpdaterTargetBranch`
2. `pkill -SIGHUP -f system.updated.updated` (don't send SIGUSR1 then SIGHUP; the SIGHUP gets lost).
3. Poll `UpdaterState` / `UpdateAvailable` / `git -C /data/safe_staging/finalized rev-parse --short HEAD` (~2 min),
   then `sudo reboot`. Tell him "reboot now" right after staging: a staged update is dropped after a drive (re-SIGHUP to
   re-finalize). On the phone hotspot "Check for update" only checks, it doesn't fetch.
4. Params writes: `/usr/local/venv/bin/python` with `PYTHONPATH=/data/openpilot:/data/openpilot/openpilot`,
   `Params().put_bool(key, val, block=True)` (default is block=False; a short script exits before the write lands).
5. After any branch switch or install, confirm the active model survived the reboot (see below).

Sunnylink's model list comes from `driving_models_fm.json` on the `fm-models` branch (sunnypilot v25 + v26 extras
incl. Chronos). "Refresh the models" = the `refresh-models` skill (`~/.claude/skills/refresh-models/SKILL.md`).

## Analysis

**Math first (Frankie, Dec 17):** design features from logs, math and plain code; derive in closed form, predict the
numbers and sanity-check them on his real turns, unit-test the math. Log replays only check that code runs, inputs are
valid and outputs stay in bounds: never use replay scores as pass/fail gates (a steering change moves the truck off the
recorded path). Ship off by default with the computed values logged, then he drives it.

Frankie tunes by driving, sharing rlogs and describing events. Use `tools/fm` (`turns.py`, `timeline.py`, `events.py`,
`lead.py`, `sway.py`, `dm.py`, `settle.py`, `jetlink.py`). To get a log he names by time, date or drive, use the
`comma-logs` skill (`tools/fm/connect.py`: comma connect upload + download, works while he's driving). Lead with the
plain-language finding, then the timestamps (`--3 +12.4s` = segment 3, 12.4 s in), signals or code. Separate
observations from hypotheses. If his impression conflicts with your read, re-check the segment and account for model,
build, mode or settings differences.
Sign conventions: curvature and lateral accel positive right; angle, hand torque and torque commands positive left.

Before concluding anything from a drive:
- **Model first.** Read `ModelManager_ActiveBundle` from initData and state model + build up front; tell him at once if
  it isn't what he expects. The comma can silently fall back to the default (Crumbly Cheddar) when a boot can't fetch
  the v26 list (Dec 3). Run time also tells them apart (~28 ms Crumbly vs ~34 ms Chronos).
- **Settings per segment.** initData is only a start snapshot; he changes Sunnylink settings and toggles angle steering
  mid-drive. Per segment: read live params if the drive is current, check selfdriveState alerts, and confirm each
  feature's on/off per turn by replay (or its logged state, e.g. `modelDataV2SP.fmQueueHold`). Never call a feature
  "not involved" from its logged output alone; say when a setting's state can't be determined.
- **Signals.** Before calling a Rivian signal missing, check `opendbc_repo/opendbc/sunnypilot/car/rivian/`
  (`carstate_ext.py` fills blind spot etc.), the `rivian_*.dbc` files and `fmCarState`, and whether it changes in a log.
  Rivian CAN decodes: the handoff's "Rivian data on the red panda's buses" section.
- **Lane position.** Comma lane lines first, Rivian's camera lanes (bus 4 / `fmCarState`) as backup; measure whatever
  model drove and tag results by model. Report comma-vs-Rivian disagreement as a finding.
- **Power.** ~5 V input / harness notConnected = comma on USB power in the house; analyse only 12-14 V stretches for
  in-car behavior.
- **Ultrasonics:** F/R + D/P (driver = left / passenger = right) + S/C/M: FDS FDC FDM FPM FPC FPS, RDS RDC RDM RPM RPC
  RPS. 0x639 = FDS,FDC,FDM; 0x638 = FPM,FPC,FPS; 0x636 = RDM,RDC,RDS; 0x637 = RPS,RPC,RPM (bytes 2,4,6; 2 cm/step).

## Checks before pushing

**Ask Frankie before running test suites** (another session may be running one; two compete for the CPU). Check
`pgrep -af pytest` first and never use a broad `pkill -f pytest`. Builds, ruff and the Sunnylink compile are fine
without asking. Prefer lean checks (unit tests for the changed code + ruff); ask before emulator runs or model replays.

```bash
source .venv/bin/activate
scons -j$(nproc) -k
export PYTHONPATH=$PWD:$PWD/opendbc_repo:$PWD/msgq_repo:$PWD/rednose_repo:$PWD/tinygrad_repo:$PWD/teleoprtc_repo:$PWD/panda
SCALE=1 xvfb-run -a python -m pytest -q -p no:xdist --timeout=120 --continue-on-collection-errors \
  openpilot/sunnypilot openpilot/selfdrive/controls openpilot/selfdrive/ui/sunnypilot \
  openpilot/system/hardware/tests openpilot/system/manager \
  opendbc_repo/opendbc/car/rivian opendbc_repo/opendbc/sunnypilot/car/rivian opendbc_repo/opendbc/safety/tests/test_rivian.py
(cd tools/fm && python -m pytest tests)
python openpilot/sunnypilot/sunnylink/tools/compile_settings_ui.py && python openpilot/sunnypilot/sunnylink/tools/validate_settings_ui.py
ruff check openpilot opendbc_repo tools
```
Known pre-existing failures and expected results are listed in the handoff's "Checks off-device" section. Recompile
Sunnylink settings after any change to its YAML. Add or update tests for behavior changes. Report checks you couldn't run.

## Commits and pushes

- One logical change per commit. Messages start with `FM Pilot`. Author: `Frankie Malekian
  <107580415+pmalekian@users.noreply.github.com>` (set in this clone's git config).
- Credit borrowed code in the commit message and the source file, and record it in `FM_PILOT.md`.
- Fetch and check for intervening remote changes before pushing. Build, test, commit and push requested work so he can
  update from the comma.
- Update `FM_PILOT_HANDOFF.md` when a build, finding or decision changes what the next session needs (including which
  branch is on the comma); update `FM_PILOT.md` when features, settings or credits change. This repo is public: keep
  device IDs, serials and private links out of it.
- **New features and the FM Bench** (`~/fmbench/`, the shared replay / closed-loop bench). When you build a driving
  feature:
  - keep it inside the normal modeld / controlsd / car-controller chain where possible, so the bench can replay it
    from the logged commit and settings;
  - add a one-line entry to `~/fmbench/FEATURES.md`: param name, where it hooks in, inputs it needs (say if they
    aren't in normal rlogs, e.g. bus 4, map, ultrasonics) and default (off).
  - The bench warns about `FM_*` params it doesn't model.

## Decisions on hold (don't re-propose without new evidence or his go-ahead)

- openpilot #39534 (modeld state-queue swap): 0 lost rows in 32k frames with Chronos on his comma; not built. Patch
  at `~/fm-scratch/dec9/op39534-port.patch`.
- Comma staying on overnight: DeliciousDairy's panda fork fixes the stop-mode wake -> bootkick chain (`4b609e04`,
  `689af858`); not ported (panda firmware: needs his go-ahead). Don't recommend `DisablePowerDown`.
- Jetlink: parked (above).

## Talking to Frankie

He's usually on his phone. Keep replies short and plain: lead with the answer, short bullets, no option surveys; long
answers fill the context. Go straight to the one check that answers his question. Detail that must be kept goes in the
handoff, not chat. When he must run something, give exact copy-paste commands and label the shell: Windows PowerShell
(`PS C:\...>`), Ubuntu (WSL), or the comma over SSH. When he's away from home, every step he has to do must work from
his phone (Sunnylink toggle, link, OTA update); do the PC-side work yourself, and ask for permission on blocked steps
rather than dropping them.
