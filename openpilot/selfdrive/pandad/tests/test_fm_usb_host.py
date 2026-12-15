"""FM Pilot (fm-dev-sync-a): pandad.py puts the comma 4's side USB-C port in host mode for the red panda, except while
Jetlink's USB/iOS link needs the port as a gadget. Its external panda handling never keeps pandad from starting for the
internal panda."""
import subprocess

import openpilot.selfdrive.pandad.pandad as pandad


def _run(monkeypatch, tmp_path, mode, wanted):
  path = tmp_path / "mode"
  if mode is not None:
    path.write_text(mode + "\n")
  calls = []

  def fake_run(cmd, **kw):
    calls.append((cmd, kw.get("input")))
    path.write_bytes(kw["input"])
    return subprocess.CompletedProcess(cmd, 0)

  monkeypatch.setattr(pandad.subprocess, "run", fake_run)
  monkeypatch.setattr(pandad, "usb_host_wanted", lambda: wanted)
  changed = pandad.ensure_usb_host(path)
  return changed, calls, (path.read_text().strip() if path.exists() else None)


def test_sets_host(monkeypatch, tmp_path):
  for mode in ("none", "peripheral"):
    changed, calls, now = _run(monkeypatch, tmp_path, mode, True)
    assert changed and now == "host"
    assert calls[0][0] == ["sudo", "tee", str(tmp_path / "mode")]


def test_leaves_host_alone(monkeypatch, tmp_path):
  changed, calls, _ = _run(monkeypatch, tmp_path, "host", True)
  assert not changed and calls == []


def test_jetlink_keeps_the_port(monkeypatch, tmp_path):
  changed, calls, now = _run(monkeypatch, tmp_path, "peripheral", False)
  assert not changed and calls == [] and now == "peripheral"


def test_no_such_port(monkeypatch, tmp_path):
  changed, calls, _ = _run(monkeypatch, tmp_path, None, True)
  assert not changed and calls == []


def test_failure_is_quiet(monkeypatch, tmp_path):
  path = tmp_path / "mode"
  path.write_text("none")
  monkeypatch.setattr(pandad, "usb_host_wanted", lambda: True)

  def boom(*a, **kw):
    raise subprocess.CalledProcessError(1, "sudo")
  monkeypatch.setattr(pandad.subprocess, "run", boom)
  assert not pandad.ensure_usb_host(path)
  assert not pandad.ensure_usb_host(path)


def test_wanted_follows_jetlink(monkeypatch):
  from openpilot.sunnypilot import jetlink_adapter
  monkeypatch.setattr(jetlink_adapter, "link_on", lambda: True)
  assert not pandad.usb_host_wanted()
  monkeypatch.setattr(jetlink_adapter, "link_on", lambda: False)
  assert pandad.usb_host_wanted()


def test_params_it_reads_exist():
  """every param pandad.py reads must be declared: an unknown key raises, and that kept pandad from starting (Dec 1)"""
  import re
  from pathlib import Path
  root = Path(pandad.__file__).resolve().parents[3]
  declared = set(re.findall(r'\{"(\w+)",', (root / "openpilot/common/params_keys.h").read_text()))
  used = set(re.findall(r'(?:get_bool|get|put_bool|put|remove)\("(\w+)"', Path(pandad.__file__).read_text()))
  assert used, "no params found"
  assert used <= declared, used - declared


def test_external_handling_never_raises(monkeypatch):
  def boom(*a, **kw):
    raise RuntimeError("anything")
  monkeypatch.setattr(pandad, "_manage_external_pandas", boom)
  assert pandad.manage_external_pandas(["x"], "y") == ([], [])


def test_reapplies_after_a_replug(monkeypatch, tmp_path):
  """the mode file reads host but nothing enumerates behind a cable (seen after a replug): write the role again,
  after a few checks and at most every USB_ROLE_RETRY_S"""
  import openpilot.common.hardware.usb as usb
  path = tmp_path / "mode"
  path.write_text("host")
  writes = []

  def fake_run(cmd, **kw):
    writes.append(kw["input"])
    path.write_bytes(kw["input"])
    return subprocess.CompletedProcess(cmd, 0)

  present = {"v": False}
  monkeypatch.setattr(pandad.subprocess, "run", fake_run)
  monkeypatch.setattr(pandad.time, "sleep", lambda s: None)
  monkeypatch.setattr(pandad, "usb_host_wanted", lambda: True)
  monkeypatch.setattr(pandad, "side_port_device_present", lambda: present["v"])
  monkeypatch.setattr(usb, "cable_connected", lambda: True)

  keeper = pandad.UsbHostKeeper(path)
  for t in range(pandad.USB_ROLE_STALE_CHECKS - 1):
    keeper.check(float(t))
  assert writes == []
  keeper.check(10.0)
  assert writes == [b"none", b"host"]
  # not again right away
  for t in range(20):
    keeper.check(11.0 + t)
  assert writes == [b"none", b"host"]
  # a device enumerated: nothing to do
  present["v"] = True
  writes.clear()
  for t in range(10):
    keeper.check(100.0 + t)
  assert writes == []


def test_no_reapply_without_a_cable(monkeypatch, tmp_path):
  import openpilot.common.hardware.usb as usb
  path = tmp_path / "mode"
  path.write_text("host")
  monkeypatch.setattr(pandad, "usb_host_wanted", lambda: True)
  monkeypatch.setattr(pandad, "side_port_device_present", lambda: False)
  monkeypatch.setattr(usb, "cable_connected", lambda: False)
  monkeypatch.setattr(pandad.subprocess, "run", lambda *a, **k: (_ for _ in ()).throw(AssertionError("no write")))
  keeper = pandad.UsbHostKeeper(path)
  for t in range(10):
    keeper.check(float(t))
