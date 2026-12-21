import ast
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.common.hardware import usb


@pytest.mark.parametrize('states,expected', (
  ([], False), (['not attached'], False), (['configured'], True),
  (['suspended'], True), (['not attached', 'addressed'], True),
))
def test_usb_host_detection_uses_actual_controller_state(tmp_path, monkeypatch, states, expected):
  for number, state in enumerate(states):
    controller = tmp_path / str(number)
    controller.mkdir()
    (controller / 'state').write_text(state + '\n')
  monkeypatch.setattr(usb, 'UDC_PATH', tmp_path)
  assert usb.usb_host_connected() is expected


def test_missing_controller_state_is_not_a_host(tmp_path, monkeypatch):
  monkeypatch.setattr(usb, 'UDC_PATH', tmp_path / 'absent')
  assert not usb.usb_host_connected()


@pytest.mark.parametrize('present,cable,link,host,available,panda', (
  (False, False, False, False, False, False),
  (False, True, False, False, True, False),
  (False, True, False, True, False, False),
  (False, True, True, False, False, False),
  (False, True, True, True, False, False),
  (True, True, False, True, True, False),
  (True, False, True, False, True, False),
  # FM Pilot: the cable is a panda on USB (the Rivian dual-intercept harness's red panda), not a chestnut
  (False, True, False, False, False, True),
  (True, True, False, False, True, True),
))
def test_actual_modeld_startup_rejects_host_cable(monkeypatch, present, cable, link, host, available, panda):
  from openpilot.starpilot.models import manager

  class SelectionReached(Exception):
    pass

  selection = Mock(side_effect=SelectionReached)
  monkeypatch.setattr(manager, 'resolve_runtime', selection)
  monkeypatch.delenv('STARPILOT_MODELD_RECOVERY_SMALL_ONLY', raising=False)
  source = Path(__file__).resolve().parents[2] / 'selfdrive/modeld/modeld.py'
  main = next(n for n in ast.parse(source.read_text()).body if isinstance(n, ast.FunctionDef) and n.name == 'main')
  prefix = []
  for node in main.body:
    prefix.append(node)
    if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'selection' for t in node.targets):
      break
  namespace = {'cloudlog': Mock(), 'ModelReceiptOwner': Mock(), 'chestnut_present': lambda: present,
               'cable_connected': lambda: cable, 'usb_host_connected': lambda: host, 'panda_on_usb': lambda: panda,
               'jetlink_adapter': SimpleNamespace(link_on=lambda: link), 'os': __import__('os')}
  with pytest.raises(SelectionReached):
    exec(compile(ast.Module(body=prefix, type_ignores=[]), str(source), 'exec'), namespace)
  selection.assert_called_once_with(chestnut_available=available, randomize=True)


def _usb_device(root, name, vid, pid):
  d = root / name
  d.mkdir()
  (d / "idVendor").write_text(f"{vid:04x}\n")
  (d / "idProduct").write_text(f"{pid:04x}\n")


def test_panda_on_usb(tmp_path, monkeypatch):
  """FM Pilot (7e2b7c9e0): a panda on USB (the Rivian dual-intercept harness's red panda) isn't a chestnut"""
  monkeypatch.setattr(usb, "USB_DEVICES_PATH", tmp_path)
  assert not usb.panda_on_usb()
  _usb_device(tmp_path, "1-1", 0x0bda, 0x5411)  # a hub
  _usb_device(tmp_path, "1-1.2", 0x3801, 0x0001)  # a chestnut
  assert not usb.panda_on_usb()
  _usb_device(tmp_path, "1-1.1", 0xbbaa, 0xddcc)  # an outdated panda
  assert usb.panda_on_usb()


def test_panda_on_usb_missing_dir(tmp_path, monkeypatch):
  monkeypatch.setattr(usb, "USB_DEVICES_PATH", tmp_path / "none")
  assert not usb.panda_on_usb()
