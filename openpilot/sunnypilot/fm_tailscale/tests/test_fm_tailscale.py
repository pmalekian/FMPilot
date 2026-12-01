import os

import pytest

from openpilot.sunnypilot import fm_tailscale
from openpilot.sunnypilot.fm_tailscale import ALWAYS, OFF, PARKED, argv, installed, mode, should_run
from openpilot.system.manager.process_config import managed_processes


class Params:
  def __init__(self, value=None):
    self.value = value

  def get(self, key):
    assert key == "FM_Tailscale"
    if isinstance(self.value, Exception):
      raise self.value
    return self.value


@pytest.fixture
def root(tmp_path):
  daemon = tmp_path / "tailscaled"
  daemon.write_text("#!/bin/sh\n")
  daemon.chmod(0o755)
  return str(tmp_path)


@pytest.mark.parametrize("value, expected", [(None, OFF), (0, OFF), (1, PARKED), (2, ALWAYS), (3, OFF), (-1, OFF)])
def test_mode(value, expected):
  assert mode(Params(value)) == expected


def test_mode_is_off_when_the_param_cannot_be_read():
  assert mode(Params(RuntimeError("no params"))) == OFF


def test_off_by_default(root):
  assert not should_run(False, Params(), root=root)
  assert not should_run(True, Params(), root=root)


def test_while_parked_runs_only_offroad(root):
  assert should_run(False, Params(PARKED), root=root)
  assert not should_run(True, Params(PARKED), root=root)


def test_always_runs_onroad_and_offroad(root):
  assert should_run(False, Params(ALWAYS), root=root)
  assert should_run(True, Params(ALWAYS), root=root)


def test_never_starts_without_tailscaled(tmp_path):
  assert not installed(str(tmp_path))
  assert not should_run(False, Params(ALWAYS), root=str(tmp_path))


def test_never_starts_when_tailscaled_is_not_executable(root):
  os.chmod(os.path.join(root, "tailscaled"), 0o644)
  assert not should_run(False, Params(ALWAYS), root=root)


def test_userspace_networking_and_state_under_root(root):
  args = argv(root)
  assert args[0] == os.path.join(root, "tailscaled")
  assert "--tun=userspace-networking" in args
  assert f"--statedir={root}/state" in args
  assert f"--socket={root}/tailscaled.sock" in args
  assert "--no-logs-no-support" in args


def test_the_manager_runs_it_by_the_setting():
  proc = managed_processes["fm_tailscaled"]
  assert proc.should_run is fm_tailscale.should_run
  assert proc.module == "openpilot.sunnypilot.fm_tailscale.tailscaled"
