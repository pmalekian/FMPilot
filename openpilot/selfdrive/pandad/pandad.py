#!/usr/bin/env python3
# simple pandad wrapper that updates the panda first
import os
import usb1
import time
import signal
import subprocess
import threading
from pathlib import Path

from panda import Panda, PandaDFU, PandaProtocolMismatch, McuType, FW_PATH
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.hardware import HARDWARE
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.pandad.rivian_long_flasher import flash_rivian_long


def get_expected_signature() -> bytes:
  fn = os.path.join(FW_PATH, McuType.H7.config.app_fn)
  return Panda.get_signature_from_firmware(fn)

def flash_panda(panda_serial: str):
  panda = Panda(panda_serial)

  # skip flashing if the detected panda is not supported
  if panda.get_type() not in Panda.SUPPORTED_DEVICES:
    cloudlog.warning(f"Panda {panda_serial} is not supported (hw_type: {panda.get_type()}), skipping flash...")
    panda.close()
    return

  fw_signature = get_expected_signature()
  internal_panda = panda.is_internal()

  panda_version = "bootstub" if panda.bootstub else panda.get_version()
  panda_signature = b"" if panda.bootstub else panda.get_signature()
  cloudlog.warning(f"Panda {panda_serial} connected, version: {panda_version}, signature {panda_signature.hex()[:16]}, expected {fw_signature.hex()[:16]}")

  if panda.bootstub or panda_signature != fw_signature:
    cloudlog.info("Panda firmware out of date, update required")
    panda.flash()
    cloudlog.info("Done flashing")

  if panda.bootstub:
    bootstub_version = panda.get_version()
    cloudlog.info(f"Flashed firmware not booting, flashing development bootloader. {bootstub_version=}, {internal_panda=}")
    if internal_panda:
      HARDWARE.recover_internal_panda()
    panda.recover(reset=(not internal_panda))
    cloudlog.info("Done flashing bootstub")

  if panda.bootstub:
    cloudlog.info("Panda still not booting, exiting")
    raise AssertionError

  panda_signature = panda.get_signature()
  if panda_signature != fw_signature:
    cloudlog.info("Version mismatch after flashing, exiting")
    raise AssertionError

  panda.close()


def check_panda_support(panda_serials: list[str]) -> list[str]:
  spi_serials = set(Panda.spi_list())
  for serial in panda_serials:
    if serial in spi_serials:
      return [serial]

  for serial in panda_serials:
    panda = Panda(serial)
    is_internal = panda.is_internal()
    panda.close()
    if is_internal:
      return [serial]

  return []


def manage_external_pandas(panda_serials: list[str], internal_serial: str) -> tuple[list[str], list[str]]:
  """Never raises: nothing about an external panda may keep pandad from starting for the internal one."""
  try:
    return _manage_external_pandas(panda_serials, internal_serial)
  except Exception:
    cloudlog.exception("pandad: external panda handling failed, starting with the internal panda only")
    return [], []


def _manage_external_pandas(panda_serials: list[str], internal_serial: str) -> tuple[list[str], list[str]]:
  """FM Pilot: flash the external red panda of the dual-intercept angle harness. Returns (ignored, known):
  the USB pandas pandad must leave alone, and every external panda handled here. pandad connects to the
  red panda itself, on its own thread (external_panda.h), so a red panda that is missing, slow to enumerate
  or fails to flash never holds up the internal panda. pandad only restarts to get a panda flashed if it
  wasn't known here, so a red panda whose flash keeps failing can't cause a restart loop."""
  ignored: list[str] = []
  known: list[str] = []
  # never hold up the internal panda while driving (pandad restarting onroad): an outdated red panda is left for
  # pandad, which restarts once the truck is off so it gets flashed then
  # manager keeps IsOffroad (True at its start); unset reads as onroad, so nothing is flashed when unsure
  onroad = not Params().get_bool("IsOffroad")
  usb_serials = set(Panda.usb_list())
  for serial in panda_serials:
    if serial == internal_serial or serial not in usb_serials:
      continue
    try:
      with Panda(serial) as p:
        hw_type = p.get_type()
      if hw_type == Panda.HW_TYPE_RED_PANDA:
        if onroad:
          cloudlog.warning(f"external panda {serial}: onroad, not flashing now")
          continue
        known.append(serial)
        flash_panda(serial)
      else:
        # e.g. the black panda bridge of a longitudinal kit, which owns its own firmware
        known.append(serial)
        cloudlog.warning(f"external panda {serial} is not a red panda (hw_type: {hw_type}), pandad leaves it alone")
        ignored.append(serial)
    except Exception:
      if serial not in known:
        known.append(serial)  # tried and failed: pandad won't ask again, so no restart loop
      cloudlog.exception(f"external panda {serial}: failed to check or flash, continuing without it")
  return ignored, known


# FM Pilot (fm-dev-sync-a): the comma 4's side USB-C port is the only way an external panda (the dual-intercept
# harness's red panda) reaches the comma, and it doesn't take the host role on its own for it: it stays in "none" (or
# goes to device mode while Jetlink holds the port). Force host mode, except while the Jetlink setting is on (jetlinkd
# may hold the port as a USB gadget, and the ADB-over-USB procedure turns it on for the same reason). Checked again
# every couple of seconds, so a replug or Jetlink being turned off is picked up.
USB_ROLE_PATH = Path("/sys/devices/platform/soc/a600000.ssusb/mode")
USB_ROLE_CHECK_S = 2.0
_usb_host_failed = False


def usb_host_wanted() -> bool:
  from openpilot.sunnypilot import jetlink_adapter
  return not jetlink_adapter.link_on()


def ensure_usb_host(path: Path = USB_ROLE_PATH) -> bool:
  """Put the side port in host mode if it should be; True if it was changed."""
  try:
    if not path.exists() or not usb_host_wanted() or path.read_text().strip() == "host":
      return False
    subprocess.run(["sudo", "tee", str(path)], input=b"host", stdout=subprocess.DEVNULL, check=True, timeout=5)
    cloudlog.warning("pandad: side USB-C port set to host mode for an external panda")
    return True
  except Exception:
    global _usb_host_failed
    if not _usb_host_failed:  # once, not every check
      cloudlog.exception("pandad: couldn't set the side USB-C port to host mode")
      _usb_host_failed = True
    return False


# After a replug the port can drop its host role while the mode file still reads "host" (seen on the truck, Dec 1:
# the red panda came back only once host was written again). So with a cable in and nothing enumerated behind it for
# a few checks, write the role again (none, then host). At most every USB_ROLE_RETRY_S, e.g. for a plain charger.
USB_ROLE_STALE_CHECKS = 3
USB_ROLE_RETRY_S = 30.0


def side_port_device_present() -> bool:
  from openpilot.common.hardware.usb import PRIMARY_USB_CONTROLLER, controller, usb_devices
  for d in usb_devices():
    ctrl = controller(d)
    if ctrl is not None and ctrl.name == PRIMARY_USB_CONTROLLER and not d.name.startswith("usb"):  # usbN: root hubs
      return True
  return False


def reapply_usb_host(path: Path = USB_ROLE_PATH) -> bool:
  try:
    for role in (b"none", b"host"):
      subprocess.run(["sudo", "tee", str(path)], input=role, stdout=subprocess.DEVNULL, check=True, timeout=5)
      time.sleep(0.5)
    cloudlog.warning("pandad: side USB-C port: cable in but nothing enumerated, host mode applied again")
    return True
  except Exception:
    cloudlog.exception("pandad: couldn't apply host mode again")
    return False


class UsbHostKeeper:
  def __init__(self, path: Path = USB_ROLE_PATH):
    self.path = path
    self.stale = 0
    self.last_retry = -USB_ROLE_RETRY_S

  def check(self, now: float) -> None:
    from openpilot.common.hardware.usb import cable_connected
    if ensure_usb_host(self.path):
      self.stale = 0
      return
    try:
      is_host = self.path.exists() and self.path.read_text().strip() == "host"
    except OSError:
      is_host = False
    if is_host and usb_host_wanted() and cable_connected() and not side_port_device_present():
      self.stale += 1
    else:
      self.stale = 0
    if self.stale >= USB_ROLE_STALE_CHECKS and now - self.last_retry >= USB_ROLE_RETRY_S:
      self.last_retry = now
      self.stale = 0
      reapply_usb_host(self.path)


def keep_usb_host(stop: threading.Event) -> None:
  keeper = UsbHostKeeper()
  while not stop.wait(USB_ROLE_CHECK_S):
    try:
      keeper.check(time.monotonic())
    except Exception:
      pass


def main() -> None:
  # signal pandad to close the relay and exit
  def signal_handler(signum, frame):
    cloudlog.info(f"Caught signal {signum}, exiting")
    nonlocal do_exit
    do_exit = True
    if process is not None:
      process.send_signal(signal.SIGINT)

  process = None
  do_exit = False
  signal.signal(signal.SIGINT, signal_handler)

  # check health for lost heartbeat
  try:
    for s in Panda.list():
      with Panda(s) as p:
        health = p.health()
        if p.is_internal() and health["heartbeat_lost"]:
          Params().put_bool("PandaHeartbeatLost", True, block=True)
          cloudlog.event("heartbeat lost", deviceState=health)
  except Exception:
    cloudlog.exception("pandad.uncaught_exception")

  # an external panda needs a moment to enumerate once the port is host
  if ensure_usb_host():
    time.sleep(2.0)
  usb_host_stop = threading.Event()
  threading.Thread(target=keep_usb_host, args=(usb_host_stop,), daemon=True, name="pandad_usb_host").start()

  count = 0
  while not do_exit:
    try:
      cloudlog.event("pandad.flash_and_connect", count=count)
      if (count % 2) == 0:
        HARDWARE.reset_internal_panda()
      else:
        HARDWARE.recover_internal_panda()
      count += 1

      # Flash all Pandas in DFU mode
      for serial in PandaDFU.list():
        cloudlog.info(f"Panda in DFU mode found, flashing recovery {serial}")
        PandaDFU(serial).recover()
        time.sleep(1)

      panda_serials = Panda.list()
      if len(panda_serials):
        # custom flasher for xnor's Rivian Longitudinal Upgrade Kit
        flash_rivian_long(panda_serials)
        # find the internal supported panda (e.g. skip external Black Panda)
        all_serials = Panda.list()
        panda_serials = check_panda_support(all_serials)

        assert len(panda_serials) == 1
        cloudlog.info(f"{len(panda_serials)} panda found, connecting - {panda_serials}")
        flash_panda(panda_serials[0])
        ignored_serials, known_serials = manage_external_pandas(all_serials, panda_serials[0])

        # run real pandad
        os.environ['MANAGER_DAEMON'] = 'pandad'
        os.environ['PANDAD_IGNORE_SERIALS'] = ','.join(ignored_serials)
        os.environ['PANDAD_KNOWN_SERIALS'] = ','.join(known_serials)
        process = subprocess.Popen(["./pandad"], cwd=os.path.join(BASEDIR, "openpilot/selfdrive/pandad"))
        process.wait()
    # TODO: wrap all panda exceptions in a base panda exception
    except usb1.USBError:
      # a panda was disconnected while setting everything up. let's try again
      cloudlog.exception("Panda USB exception while setting up")
    except PandaProtocolMismatch:
      cloudlog.exception("pandad.protocol_mismatch")
    except Exception:
      cloudlog.exception("pandad.uncaught_exception")


if __name__ == "__main__":
  main()
