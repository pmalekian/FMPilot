#!/usr/bin/env python3
# simple pandad wrapper that updates the panda first
import os
import usb1
import time
import signal
import subprocess
import threading
from dataclasses import replace
from pathlib import Path

from panda import Panda, PandaDFU, PandaProtocolMismatch, McuType, FW_PATH
from panda.python.legacy_spi import migrate_legacy_tres_firmware
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.hardware import HARDWARE
from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.panda_wake import FirmwareChoice, firmware_path, startup_choice


DEFAULT_FIRMWARE_CHOICE = FirmwareChoice()
PACKET_VERSIONS = (Panda.HEALTH_PACKET_VERSION, Panda.CAN_PACKET_VERSION)
REGISTER_DIVERGENT = 1 << 18


def get_expected_signature(mcu_type: McuType, choice: FirmwareChoice = DEFAULT_FIRMWARE_CHOICE) -> bytes:
  fn = firmware_path(FW_PATH, mcu_type.config.app_fn, choice)
  return Panda.get_signature_from_firmware(fn)

def recover_internal_bootstub(panda: Panda, panda_serial: str, fw_path: str) -> None:
  dfu_serial = panda.get_dfu_serial()
  if dfu_serial is None:
    raise PandaProtocolMismatch("Internal Panda recovery identity unavailable")
  panda.close()
  HARDWARE.recover_internal_panda()
  if not Panda.wait_for_dfu(dfu_serial, timeout=5):
    raise PandaProtocolMismatch("Internal Panda did not enter recovery mode")
  with PandaDFU(dfu_serial) as dfu:
    dfu.recover()
  if not Panda.wait_for_panda(panda_serial, timeout=5):
    raise PandaProtocolMismatch("Internal Panda did not return after bootstub recovery")
  panda.reconnect()
  if not panda.bootstub:
    raise PandaProtocolMismatch("Recovered internal Panda did not enter bootstub")
  panda.flash(fn=fw_path)


def needs_cuatro_bootstub_repair(health, incompatible_app: bool) -> bool:
  # An older bootstub can start the signed app with incompatible register state.
  if health["ignition_line"] or health["ignition_can"] or health["controls_allowed"]:
    return False
  faults = health["faults"]
  return faults == REGISTER_DIVERGENT or (incompatible_app and faults == 0)


def flash_panda(panda_serial: str, choice: FirmwareChoice = DEFAULT_FIRMWARE_CHOICE, *,
                bootstub_repairs: set[str] | None = None):
  panda = Panda(panda_serial)
  if choice.alternate and panda.get_type() not in (Panda.HW_TYPE_DOS, Panda.HW_TYPE_TRES, Panda.HW_TYPE_RED_PANDA, Panda.HW_TYPE_CUATRO):
    choice = FirmwareChoice()
  fw_path = firmware_path(FW_PATH, panda.get_mcu_type().config.app_fn, choice)
  fw_signature = get_expected_signature(panda.get_mcu_type(), choice)
  internal_panda = panda.is_internal()
  internal_cuatro = HARDWARE.get_device_type() == "mici" and panda.is_connected_spi() and panda.get_type() == Panda.HW_TYPE_CUATRO
  if bootstub_repairs is None:
    bootstub_repairs = set()
  incompatible_app = False

  panda_version = "bootstub" if panda.bootstub else panda.get_version()
  panda_signature = b"" if panda.bootstub else panda.get_signature()
  cloudlog.warning(f"Panda {panda_serial} connected, version: {panda_version}, signature {panda_signature.hex()[:16]}, expected {fw_signature.hex()[:16]}")

  if panda.bootstub or panda_signature != fw_signature:
    cloudlog.info("Panda firmware out of date, update required")
    if internal_cuatro and not panda.bootstub:
      incompatible_app = panda.get_packets_versions() != PACKET_VERSIONS
    if not panda.bootstub and panda.get_type() == Panda.HW_TYPE_TRES and panda.is_connected_spi() and HARDWARE.get_device_type() == "tizi":
      panda.reset(enter_bootstub=True, reconnect=False)
      if Panda.wait_for_panda(panda_serial, timeout=1):
        panda.reconnect()
        if not panda.bootstub:
          raise PandaProtocolMismatch("TRES did not enter bootstub for firmware update")
        panda.flash(fn=fw_path)
      elif migrate_legacy_tres_firmware(fw_path, expected_serial=panda_serial):
        panda.reconnect()
      else:
        raise PandaProtocolMismatch("TRES bootstub could not be reached")
    else:
      panda.flash(fn=fw_path)
    cloudlog.info("Done flashing")

  if panda.bootstub:
    bootstub_version = panda.get_version()
    cloudlog.info(f"Flashed firmware not booting, flashing development bootloader. {bootstub_version=}, {internal_panda=}")
    if internal_panda:
      recover_internal_bootstub(panda, panda_serial, fw_path)
      incompatible_app = False
      bootstub_repairs.add(panda_serial)
    elif not panda.recover():
      raise PandaProtocolMismatch("External Panda recovery did not complete")
    cloudlog.info("Done flashing bootstub")

  if (internal_cuatro and panda_serial not in bootstub_repairs and not panda.bootstub
      and panda.get_signature() == fw_signature and panda.get_packets_versions() == PACKET_VERSIONS
      and needs_cuatro_bootstub_repair(panda.health(), incompatible_app)):
    bootstub_repairs.add(panda_serial)
    cloudlog.warning("Recovering internal CUATRO bootstub after incompatible firmware")
    recover_internal_bootstub(panda, panda_serial, fw_path)

  if panda.bootstub:
    cloudlog.info("Panda still not booting, exiting")
    raise AssertionError

  panda_signature = panda.get_signature()
  if panda_signature != fw_signature:
    cloudlog.info("Version mismatch after flashing, exiting")
    raise AssertionError

  if panda.get_packets_versions() != PACKET_VERSIONS:
    panda.close()
    raise PandaProtocolMismatch("Panda CAN or health protocol hash mismatch after firmware validation")

  panda.close()
  return os.path.basename(fw_path)


def firmware_environment(selected_firmware: dict[str, str]) -> dict[str, str]:
  # Bind each flashed board's exact image to its hardware serial, including stock images.
  environment = {key: value for key, value in os.environ.items() if not key.startswith('STARPILOT_PANDA_FIRMWARE')}
  if not selected_firmware:
    raise ValueError('Missing Panda firmware selection')
  for serial, filename in selected_firmware.items():
    if len(serial) != 24 or any(char not in '0123456789abcdefABCDEF' for char in serial):
      raise ValueError('Invalid Panda hardware serial')
    environment['STARPILOT_PANDA_FIRMWARE_' + serial] = filename
  environment['STARPILOT_PANDA_FIRMWARE_MAP'] = '1'
  return environment


def wait_for_internal_panda(timeout: int = 15) -> bool:
  if HARDWARE.get_device_type() != "tici":
    return True
  deadline = time.monotonic() + timeout
  usb = Path("/sys/bus/usb/devices/1-1.2")
  while True:
    try:
      vendor = int((usb / "idVendor").read_text().strip(), 16)
      product = int((usb / "idProduct").read_text().strip(), 16)
      supported = (vendor in Panda.USB_VIDS and product in Panda.USB_PIDS) or (vendor, product) == (0x0483, 0xdf11)
      bus = int((usb / "busnum").read_text())
      device = int((usb / "devnum").read_text())
      if supported and bus > 0 and device > 0 and os.access(f"/dev/bus/usb/{bus:03d}/{device:03d}", os.R_OK | os.W_OK):
        return True
    except (OSError, ValueError):
      pass
    if time.monotonic() >= deadline:
      return False
    time.sleep(0.01)


# FM Pilot: external (USB) pandas on a comma 3X/4, whose internal panda is on SPI. The Rivian dual-intercept harness's
# red panda is used (pandas[1], buses 4-6). A USB panda StarPilot can't flash or use, e.g. the black panda bridge of
# xnor's Rivian longitudinal kit (it runs its own firmware and can share the USB hub with the red panda), gets no write
# at all and isn't handed to pandad. Before, its flash attempt raised and pandad never started. And nothing about an
# external panda may keep pandad from starting for the internal one: one that fails to flash is left out as well.
# pandad doesn't reconnect for the pandas left out (PANDAD_IGNORE_SERIALS), so there's no restart loop; they're tried
# again the next time pandad.py starts pandad. From FM Pilot / AdventurePilot b2dc62ddc and 7e2b7c9e0.
def split_external_pandas(serials: list[str]) -> tuple[list[str], list[str], list[str]]:
  """(internal, external, ignored). On a comma 3, whose internal panda is on USB, everything stays internal."""
  if HARDWARE.get_device_type() == "tici":
    return list(serials), [], []
  usb_serials = set(Panda.usb_list())
  internal: list[str] = []
  external: list[str] = []
  ignored: list[str] = []
  for serial in serials:
    if serial not in usb_serials:
      internal.append(serial)
      continue
    try:
      with Panda(serial, disable_checks=False) as p:  # reads only
        hw_type = p.get_type()
    except Exception:
      cloudlog.exception(f"pandad: external panda {serial}: couldn't read its type, leaving it alone")
      ignored.append(serial)
      continue
    if hw_type in Panda.SUPPORTED_DEVICES and hw_type not in Panda.INTERNAL_DEVICES:
      external.append(serial)
    else:
      cloudlog.warning(f"pandad: external panda {serial} (hw_type {hw_type!r}) isn't one pandad uses, leaving it alone")
      ignored.append(serial)
  return internal, external, ignored


def flash_external_pandas(serials: list[str], ignored: list[str], choice: FirmwareChoice,
                          bootstub_repairs: set[str]) -> dict[str, str]:
  """Flash each external panda; one that fails is appended to ignored instead of raising."""
  selected: dict[str, str] = {}
  for serial in serials:
    try:
      selected[serial] = flash_panda(serial, choice, bootstub_repairs=bootstub_repairs)
    except Exception:
      cloudlog.exception(f"pandad: external panda {serial} failed to flash, starting without it")
      ignored.append(serial)
  return selected


# FM Pilot: the comma 4's side USB-C port is the only way an external panda (the Rivian dual-intercept harness's red
# panda) reaches the comma, and it doesn't take the host role on its own for it: it stays in "none" (or goes to device
# mode while Jetlink holds the port). Force host mode, except while the Jetlink setting is on (jetlinkd may hold the
# port as a USB gadget). Checked again every couple of seconds, so a replug or Jetlink being turned off is picked up.
# Ported from FM Pilot / AdventurePilot c1f6f2f1b; comma 4 only (StarPilot also runs on the comma 3/3X).
USB_ROLE_PATH = Path("/sys/devices/platform/soc/a600000.ssusb/mode")
USB_ROLE_CHECK_S = 2.0
_usb_host_failed = False


def usb_host_wanted() -> bool:
  # StarPilot's Jetlink setting (JetlinkMode), read as a file so it works without jetlink
  from openpilot.starpilot.models.jetlink_adapter import link_on
  return HARDWARE.get_device_type() == "mici" and not link_on()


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


# After a replug the port can drop its host role while the mode file still reads "host" (seen on the truck: the red
# panda came back only once host was written again). So with a cable in and nothing enumerated behind it for a few
# checks, write the role again (none, then host). At most every USB_ROLE_RETRY_S, e.g. for a plain charger.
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
    if wait_for_internal_panda(timeout=0):
      for s in Panda.list():
        # FM Pilot: reads only (no heartbeat/power-save writes) and only the internal panda's health, so an external
        # panda that runs its own firmware (a longitudinal kit's black panda) is left alone
        with Panda(s, disable_checks=False) as p:
          if p.is_internal() and (health := p.health())["heartbeat_lost"]:
            Params().put_bool("PandaHeartbeatLost", True, block=True)
            cloudlog.event("heartbeat lost", deviceState=health)
  except Exception:
    cloudlog.exception("pandad.uncaught_exception")

  # FM Pilot: an external panda on the side port needs host mode, and a moment to enumerate once the port is host
  if ensure_usb_host():
    time.sleep(2.0)
  threading.Thread(target=keep_usb_host, args=(threading.Event(),), daemon=True, name="pandad_usb_host").start()

  count = 0
  legacy_migration_attempted = False
  bootstub_repairs: set[str] = set()
  while not do_exit:
    try:
      cloudlog.event("pandad.flash_and_connect", count=count)
      if (count % 2) == 0:
        HARDWARE.reset_internal_panda()
      else:
        HARDWARE.recover_internal_panda()
      count += 1
      wait_for_internal_panda()

      # Flash all Pandas in DFU mode
      for serial in PandaDFU.list():
        cloudlog.info(f"Panda in DFU mode found, flashing recovery {serial}")
        PandaDFU(serial).recover()
        time.sleep(1)
        wait_for_internal_panda()

      panda_serials = Panda.list()
      choice = None
      if not panda_serials and not legacy_migration_attempted and HARDWARE.get_device_type() == "tizi":
        legacy_migration_attempted = True
        HARDWARE.reset_internal_panda()
        time.sleep(0.5)
        choice = startup_choice(Params())
        filename = firmware_path(FW_PATH, McuType.H7.config.app_fn, choice)
        if (serial := migrate_legacy_tres_firmware(filename)) is not None:
          if not Panda.wait_for_panda(serial, timeout=5):
            raise PandaProtocolMismatch("Legacy Panda migration did not start current firmware")
          panda_serials = Panda.list()
      if len(panda_serials):
        cloudlog.info(f"{len(panda_serials)} panda found, connecting - {panda_serials}")
        if choice is None:
          choice = startup_choice(Params())
        if HARDWARE.get_device_type() == "tici" and Path("/data/starpilot-c3-paired").is_file():
          choice = replace(choice, paired_f4=True)
        if len(set(panda_serials)) != len(panda_serials):
          raise ValueError('Duplicate Panda hardware serial')
        internal_serials, external_serials, ignored_serials = split_external_pandas(panda_serials)
        selected_firmware = {serial: flash_panda(serial, choice, bootstub_repairs=bootstub_repairs) for serial in internal_serials}
        selected_firmware |= flash_external_pandas(external_serials, ignored_serials, choice, bootstub_repairs)
        panda_serials = [serial for serial in panda_serials if serial in selected_firmware]
        ordering = []
        for serial in panda_serials:
          with Panda(serial) as panda:
            ordering.append((not panda.is_internal(), panda.get_type(), panda.get_usb_serial()))
        panda_serials = [serial for _, _, serial in sorted(ordering)]
        if set(panda_serials) != set(selected_firmware):
          raise ValueError('Panda hardware identity changed after flashing')

        # run real pandad
        os.environ['MANAGER_DAEMON'] = 'pandad'
        pandad_env = firmware_environment(selected_firmware)
        pandad_env['PANDAD_IGNORE_SERIALS'] = ','.join(ignored_serials)
        process = subprocess.Popen(["./pandad", *panda_serials], cwd=os.path.join(BASEDIR, "openpilot/selfdrive/pandad"),
                                   env=pandad_env)
        process.wait()
    # TODO: wrap all panda exceptions in a base panda exception
    except (usb1.USBErrorNoDevice, usb1.USBErrorPipe):
      # a panda was disconnected while setting everything up. let's try again
      cloudlog.exception("Panda USB exception while setting up")
    except PandaProtocolMismatch:
      cloudlog.exception("pandad.protocol_mismatch")
    except Exception:
      cloudlog.exception("pandad.uncaught_exception")


if __name__ == "__main__":
  main()
