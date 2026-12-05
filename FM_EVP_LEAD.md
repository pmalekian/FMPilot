# fm-evp-lead: EVPilot `lead` on FM's dual-intercept angle harness

EVPilot's `lead` branch (evpilotgo/openpilot, base `dbb6979e`, Nov 24, 2026) with only the plumbing that FM Pilot's
dual-intercept angle harness needs. The aim is to drive EVPilot exactly as its `lead` users do (models, planner, Set
Speed Assist, lead sensitivity, angle and torque steering, settings, UI), on Frankie's 2022 R1S with the comma 4 on the
primary intercept and a red panda on the front-object network, instead of xnor's angle box.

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

Not taken from FM: anything that changes driving (tuning, Max Torque, FM's angle controller, settings, turns).

## Checks (WSL, Dec 5, 2026)

- Full `scons` build clean (pandad with libusb).
- Rivian panda safety: 307 passed, 110 skipped (7 new `TestRivianSecondarySafety`).
- `opendbc/car/rivian` + sunnypilot Rivian + MADS + USB/host tests: all pass, including `test_fm_evp_harness.py` (9) and
  `test_fm_mirror_panda.py` (3). pandad C++: `test_external_panda`, `test_pandad_canprotocol`, `test_rivian_keepalive`.
- Replay of the real angle drive `0000010f--485e6740c6--0..1` (12,120 frames): detected as the harness (configs rivian
  1 + rivian 2, long box kept), not dashcam-only; every 0x110 copy byte-identical, every 0x100 copy differs only in
  `ACM_Unkown1`; all 24,240 copies pass the red panda's safety. Script: `~/fm-evp-replay/replay.py` (outside the repo).

**Not verified:** any drive on this branch; EVPilot's own internal-panda angle checks on this truck (its safety vehicle
model uses a 3.45 m wheelbase, as EVPilot ships it); that AGNOS 19.9 (EVPilot's pin) has comma-deps-libusb for the
pandad build on the device.

## Install notes

- EVPilot pins AGNOS 19.9. Coming from FM (20.6) the first start flashes 19.9 (several minutes, a reboot; keep it
  parked and online). Going back to FM flashes 20.6 again. If Wi-Fi shows no networks afterwards, reboot.
- After install, check the build saw libusb: `ls /usr/local/venv/lib/python3*/site-packages | grep -i libusb`, and
  that onroad `pandaStates` has two entries. Without the red panda EVPilot is dashcam-only on this truck.
- FM settings don't apply here; EVPilot's settings start at their defaults.

## Updating from EVPilot

`git fetch evp lead` (remote `https://github.com/evpilotgo/openpilot.git`), merge into `fm-evp-lead`, re-run the checks
above and the replay.

## Credits

EVPilot (evpilotgo/openpilot; Gerry / gerrylum, Lukas Lötkolben and contributors, MIT): everything except the list
above. openpilot USB comms before #37217 (comma.ai, MIT). The dual-panda idea and the red panda's mirror config after
AdventurePilot's archived `unified-4h` (Uncle-Tony / AdventurePilotDev, MIT). The rest of the harness plumbing is FM
Pilot's own (Frankie Malekian).
