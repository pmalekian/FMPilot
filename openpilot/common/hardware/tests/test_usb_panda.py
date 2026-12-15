"""FM Pilot (fm-dev-sync-a): a panda on USB (the dual-intercept red panda, a longitudinal kit's black panda) means a
cable on the USB-C port isn't a chestnut on its way, so modeld doesn't wait for one."""
from openpilot.common.hardware import usb


def _device(root, name, vid, pid):
  d = root / name
  d.mkdir()
  (d / "idVendor").write_text(f"{vid:04x}\n")
  (d / "idProduct").write_text(f"{pid:04x}\n")


def test_panda_on_usb(tmp_path, monkeypatch):
  monkeypatch.setattr(usb, "USB_DEVICES_PATH", tmp_path)
  assert not usb.panda_on_usb()
  _device(tmp_path, "1-1", 0x0bda, 0x5411)  # a hub
  _device(tmp_path, "1-1.2", 0x3801, 0x0001)  # a chestnut
  assert not usb.panda_on_usb()
  _device(tmp_path, "1-1.1", 0x3801, 0xddcc)  # a panda
  assert usb.panda_on_usb()


def test_missing_dir(tmp_path, monkeypatch):
  monkeypatch.setattr(usb, "USB_DEVICES_PATH", tmp_path / "none")
  assert not usb.panda_on_usb()
