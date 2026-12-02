import hashlib
import io
import json
import tarfile

import pytest

from openpilot.common.params import Params
from openpilot.sunnypilot.fm_tailscale import tailscaled as ts


def test_off_by_default():
  params = Params()
  params.remove(ts.PARAM)
  assert not params.get_bool(ts.PARAM)
  assert not ts.should_run(False, params, None)
  assert not ts.should_run(True, params, None)
  params.put_bool(ts.PARAM, True, block=True)
  assert ts.should_run(False, params, None) and ts.should_run(True, params, None)
  params.remove(ts.PARAM)


def _tarball(path, files=("tailscale", "tailscaled")):
  with tarfile.open(path, "w:gz") as tf:
    for name in files:
      data = f"#!/bin/sh\necho {name}\n".encode()
      info = tarfile.TarInfo(f"tailscale_9.9.9_arm64/{name}")
      info.size = len(data)
      tf.addfile(info, io.BytesIO(data))
  return hashlib.sha256(path.read_bytes()).hexdigest()


def test_install_checks_sha_and_places_binaries(tmp_path):
  tgz = tmp_path / "t.tgz"
  sha = _tarball(tgz)
  p = ts.TsPaths(str(tmp_path / "ts"))
  with pytest.raises(ValueError):
    ts.install(p, str(tgz), sha256="0" * 64, version="9.9.9")
  assert ts.installed_version(p) == ""
  ts.install(p, str(tgz), sha256=sha, version="9.9.9")
  assert ts.installed_version(p) == "9.9.9"
  assert (tmp_path / "ts" / "tailscaled").read_text().endswith("echo tailscaled\n")


def test_install_rejects_incomplete_tarball(tmp_path):
  tgz = tmp_path / "t.tgz"
  sha = _tarball(tgz, files=("tailscale",))
  with pytest.raises(ValueError):
    ts.install(ts.TsPaths(str(tmp_path / "ts")), str(tgz), sha256=sha)


def test_commands_userspace_without_tailscale_ssh():
  p = ts.TsPaths("/x")
  cmd = ts.daemon_command(p)
  assert cmd[0] == "/x/tailscaled"
  assert "--tun=userspace-networking" in cmd and "--no-logs-no-support" in cmd
  assert "--ssh=false" in ts.up_command(p)
  assert not any(a.startswith("--ssh") for a in cmd)


def test_parse_status():
  need = ts.parse_status(json.dumps({"BackendState": "NeedsLogin", "AuthURL": "https://login.tailscale.com/a/x", "Self": {}}))
  assert need == {"state": "NeedsLogin", "authUrl": "https://login.tailscale.com/a/x", "ip": "", "hostname": ""}
  run = ts.parse_status(json.dumps({"BackendState": "Running", "AuthURL": "",
                                    "Self": {"TailscaleIPs": ["fd7a::1", "100.101.102.103"], "DNSName": "fm-comma.tail.ts.net."}}))
  assert run["ip"] == "100.101.102.103" and run["hostname"] == "fm-comma" and run["state"] == "Running"


def test_restart_backoff():
  d = ts.next_delay(0.0, 1.0)
  assert d == ts.RESTART_MIN_S
  for _ in range(10):
    d = ts.next_delay(d, 1.0)
  assert d == ts.RESTART_MAX_S
  assert ts.next_delay(d, ts.RESTART_MAX_S + 1) == ts.RESTART_MIN_S


def test_failed_install_retries_later(tmp_path, monkeypatch):
  def fail(url, dest):
    raise OSError("no network")
  monkeypatch.setattr(ts, "download", fail)
  sup = ts.Supervisor(ts.TsPaths(str(tmp_path / "ts")))
  assert not sup.ensure_installed(100.0)
  assert sup.status["state"] == "install failed" and "no network" in sup.status["error"]
  calls = []
  monkeypatch.setattr(ts, "download", lambda url, dest: calls.append(url))
  assert not sup.ensure_installed(101.0)  # waits before trying again
  assert calls == []


def test_message_fields_match_schema():
  import openpilot.cereal.messaging as messaging
  msg = messaging.new_message(ts.SERVICE, valid=True)
  s = getattr(msg, ts.SERVICE)
  for k in ts.Supervisor(ts.TsPaths("/x")).status:
    setattr(s, k, "x")


def test_selfdrived_ignores_it():
  import inspect
  from openpilot.selfdrive.selfdrived import selfdrived
  assert "fm_tailscaled.OWNER" in inspect.getsource(selfdrived.SelfdriveD.__init__)


def test_status_text():
  url = "https://login.tailscale.com/a/abc"
  assert ts.status_text({"state": "NeedsLogin", "authUrl": url}) == f"Approve this comma: {url}"
  assert "100.1.2.3" in ts.status_text({"state": "Running", "authUrl": "", "ip": "100.1.2.3", "hostname": "fm-comma"})
  assert ts.status_text({"state": "installing"}) == "Downloading Tailscale..."
  assert "no network" in ts.status_text({"state": "install failed", "error": "install: no network"})


def test_status_param_written_on_change_and_cleared(tmp_path):
  params = Params()
  sup = ts.Supervisor(ts.TsPaths(str(tmp_path / "ts")), params=params)
  sup.status.update(state="NeedsLogin", authUrl="https://login.tailscale.com/a/abc")
  sup.publish()
  params.put(ts.STATUS_PARAM, "changed elsewhere", block=True)
  sup.publish()  # unchanged text: not written again
  assert params.get(ts.STATUS_PARAM, block=False) == "changed elsewhere"
  sup.stop()
  assert params.get(ts.STATUS_PARAM) is None
