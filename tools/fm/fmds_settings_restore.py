#!/usr/bin/env python3
"""Put back Frankie's fm-dev-sync settings from his last drive on it (route 0000010c, Dec 1, 2026).

Run on the comma, parked (offroad), after installing this branch, then reboot:
  cd /data/openpilot && /usr/local/venv/bin/python tools/fm/fmds_settings_restore.py && sudo reboot

The values come from that drive's initData param snapshot (`fmds_settings_dec1.json`, settings only), with two changes
asked for on Dec 20: TorqueControlTune 0.0 (torque controller v0 instead of v1) and JetlinkLink 0 (no Jetlink). Left as
they are on the comma: identity, pairing, SSH keys, camera calibration and everything learned (steering, torque, lag),
driver-monitoring settings, caches and runtime state. Only keys this branch knows are written. A backup of the whole
params folder goes to /data/params_backup_<time>.tgz first.

Writes the way openpilot's Params does: temp file, fsync, take /data/params/.lock, rename into place, fsync the folder.
--params/--keys/--force let it run on a PC against a copy (tests).
"""
import argparse
import fcntl
import json
import os
import re
import sys
import tarfile
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
SETTINGS = os.path.join(HERE, "fmds_settings_dec1.json")
KEYS_H = os.path.join(HERE, "..", "..", "openpilot", "common", "params_keys.h")


def known_keys(path: str) -> set[str]:
  return set(re.findall(r'\{"([^"]+)",\s*\{', open(path).read()))


def write_param(root: str, key: str, value: str) -> None:
  """root = the params folder holding .lock and the d/ link (/data/params)"""
  fd, tmp = tempfile.mkstemp(prefix=".tmp_value_", dir=root)
  try:
    os.write(fd, value.encode())
    os.fsync(fd)
    with open(os.path.join(root, ".lock"), "a") as lock:
      fcntl.flock(lock, fcntl.LOCK_EX)
      os.rename(tmp, os.path.join(root, "d", key))
  except BaseException:
    if os.path.exists(tmp):
      os.unlink(tmp)
    raise
  finally:
    os.close(fd)


def fsync_dir(path: str) -> None:
  fd = os.open(path, os.O_RDONLY)
  try:
    os.fsync(fd)
  finally:
    os.close(fd)


def main(argv: list[str] | None = None) -> int:
  ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
  ap.add_argument("--params", default="/data/params", help="params folder (holds d/ and .lock)")
  ap.add_argument("--keys", default=KEYS_H, help="params_keys.h of the installed branch")
  ap.add_argument("--backup-dir", default="/data", help="where the backup .tgz goes")
  ap.add_argument("--models", default="/data/media/0/models", help="downloaded driving models")
  ap.add_argument("--force", action="store_true", help="skip the offroad check (PC tests)")
  args = ap.parse_args(argv)

  d = os.path.join(args.params, "d")
  if not args.force:
    offroad = open(os.path.join(d, "IsOffroad")).read().strip() if os.path.exists(os.path.join(d, "IsOffroad")) else ""
    if offroad != "1":
      print("Not offroad: park and turn the truck off first.")
      return 1

  settings = json.load(open(SETTINGS))
  keys = known_keys(args.keys)

  # the Dec 1 model (Crumbly Cheddar, downloaded): only if its file is still on the comma (a wiped /data loses it);
  # otherwise leave the model unset, and this branch's bundled default runs (also Crumbly Cheddar)
  bundle = json.loads(settings["ModelManager_ActiveBundle"])
  model_files = [m["artifact"]["fileName"] for m in bundle["models"]]
  missing = [f for f in model_files if not os.path.exists(os.path.join(args.models, f))]
  if missing:
    del settings["ModelManager_ActiveBundle"]
    print(f"model file not on the comma ({', '.join(missing)}): model left unset, the bundled Crumbly Cheddar runs")

  backup = os.path.join(args.backup_dir, time.strftime("params_backup_%Y%m%d-%H%M%S.tgz"))
  with tarfile.open(backup, "w:gz") as tar:
    tar.add(os.path.realpath(d), arcname="d")
  print(f"backup: {backup}")

  written, unknown, same = [], [], []
  for key, value in sorted(settings.items()):
    if key not in keys:
      unknown.append(key)
      continue
    path = os.path.join(d, key)
    if os.path.exists(path) and open(path, "rb").read() == value.encode():
      same.append(key)
      continue
    write_param(args.params, key, value)
    written.append(key)
  fsync_dir(os.path.realpath(d))

  print(f"written {len(written)}, already equal {len(same)}, not on this branch {len(unknown)}")
  if unknown:
    print("not on this branch:", " ".join(unknown))
  print("TorqueControlTune =", settings["TorqueControlTune"], "(v0), JetlinkLink =", settings["JetlinkLink"])
  print("now: sudo reboot")
  return 0


if __name__ == "__main__":
  sys.exit(main())
