"""FM Pilot (fm-dev-sync-a): pandad.py puts the comma 4's side USB-C port in host mode for the red panda, except while
Jetlink's USB/iOS link needs the port as a gadget."""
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
  monkeypatch.setattr(jetlink_adapter, "link_holds_port", lambda: True)
  assert not pandad.usb_host_wanted()
  monkeypatch.setattr(jetlink_adapter, "link_holds_port", lambda: False)
  assert pandad.usb_host_wanted()
