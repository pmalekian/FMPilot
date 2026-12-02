"""
FM Pilot: Jetlink over Ethernet.

Jetlink's own cable modes (USB for a Mac, iOS for an iPad, the Android app's USB) all make the comma the USB device,
so its side port can't also host the dual-intercept harness's red panda. Over Ethernet the port stays host: a USB 3 hub
on the side port carries the red panda and a gigabit USB Ethernet adapter, and a cable runs to the Mac, iPad or phone
(on its own USB Ethernet dock). The comma is COMMA_ADDR on that cable and hands the far end HOST_ADDR by DHCP; modeld
dials HOST_ADDR:PORT, which the Mac app serves in its TCP transport (`defaults write io.zoompilot.jetlink
developerTransport tcp`).

On this fork Jetlink's Wi-Fi setting (3) is this: jetlink's Wi-Fi mode already leaves the port alone, has modeld dial
the far end each drive and the far end build its own engine; only the address it dials changes (DIAL, see
jetlink_adapter._route_wifi_over_ethernet). Keeper, in jetlinkd, brings the comma's end of the cable up whenever an
adapter is on the side port with the setting on Ethernet, through fm_jetlink_eth.sh as root.

Standard library only: jetlinkd stays small (see jetlink_adapter).
"""
from __future__ import annotations

import re
import subprocess
import threading
import time
from collections.abc import Callable
from pathlib import Path

COMMA_ADDR = '192.168.61.1'
HOST_ADDR = '192.168.61.2'
PORT = 5599
DIAL = (HOST_ADDR, PORT)

# the setting, as jetlink names it: Wi-Fi on jetlink, Ethernet on this fork
MODE = 'wifi'

SCRIPT = Path(__file__).with_name('fm_jetlink_eth.sh')
# what fm_jetlink_eth.sh last did: 'ok <addr> <dev>', 'unplugged <dev>' or 'error: <why>'; gone once taken down
STATUS_FILE = Path('/dev/shm/fm-jetlink-eth')
SYS_NET = Path('/sys/class/net')
# the side USB-C port's controller (openpilot.common.hardware.usb.PRIMARY_USB_CONTROLLER)
SIDE_PORT_CONTROLLER = 'a600000.ssusb'
# a USB interface in sysfs, e.g. 1-1.2:1.0: a host-side adapter has one above its netdev, a gadget's netdev does not
_USB_INTERFACE = re.compile(r'^\d+-[\d.]+:\d+\.\d+$')

STEP_S = 2.0
RETRY_S = 10.0


def side_port_netdevs(sys_net: Path = SYS_NET) -> list[str]:
  """USB network adapters on the side port (behind its hub or not), by name. Not Wi-Fi, not the modem, and not
  jetlink's own gadget netdev, which has no USB interface above it."""
  found = []
  try:
    entries = sorted(sys_net.iterdir(), key=lambda p: p.name)
  except OSError:
    return found
  for entry in entries:
    try:
      device = (entry / 'device').resolve(strict=True)
    except (OSError, RuntimeError):
      continue
    parents = [device, *device.parents]
    if any(p.name == SIDE_PORT_CONTROLLER for p in parents) and any(_USB_INTERFACE.match(p.name) for p in parents):
      found.append(entry.name)
  return found


def _read(path: Path) -> str | None:
  try:
    return path.read_text().strip()
  except OSError:
    return None


def carrier(dev: str, sys_net: Path = SYS_NET) -> bool:
  """Is something on the far end of the adapter's cable? Reading carrier fails while the netdev is down."""
  return _read(sys_net / dev / 'carrier') == '1'


def cable_state(path: Path = STATUS_FILE) -> str | None:
  """The comma's end of the cable as fm_jetlink_eth.sh left it, for the panels; None when it is not up."""
  return _read(path) or None


def run_root(*args: str) -> bool:
  """fm_jetlink_eth.sh as root; True when it worked."""
  try:
    return subprocess.run(['sudo', '-n', str(SCRIPT), *args], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                          timeout=15).returncode == 0
  except (OSError, subprocess.SubprocessError):
    return False


class Keeper:
  """The comma's end of the cable, kept up while the setting is Ethernet: `up` when an adapter appears or its cable
  comes in (and again at the onroad edge, to steer the receive work onto a big core that is online now), `reset`
  when the cable comes out (the far end's lease is forgotten), `down` when the setting moves off Ethernet or the
  adapter goes away. A failed command is tried again after RETRY_S."""

  def __init__(self, mode: Callable[[], str], offroad: Callable[[], bool], run: Callable[..., bool] = run_root,
               sys_net: Path = SYS_NET, clock: Callable[[], float] = time.monotonic, log: Callable[[str], None] | None = None):
    self.mode = mode
    self.offroad = offroad
    self.run = run
    self.sys_net = sys_net
    self.clock = clock
    self.log = log or (lambda msg: None)
    # (dev, carrier, offroad) as last applied, None for nothing applied; the netdev 'up' last configured
    self.applied: tuple[str, bool, bool] | None = None
    self.configured: str | None = None
    self.retry_at = 0.0
    self._stop = threading.Event()
    self._thread: threading.Thread | None = None

  def wanted(self) -> tuple[str, bool, bool] | None:
    if self.mode() != MODE:
      return None
    devs = side_port_netdevs(self.sys_net)
    if not devs:
      return None
    dev = devs[0]
    return dev, carrier(dev, self.sys_net), self.offroad()

  def step(self) -> None:
    want = self.wanted()
    if want == self.applied and self.retry_at == 0.0:
      return
    if self.retry_at and self.clock() < self.retry_at and want == self.applied:
      return
    if want is None:
      ok = self.run('down', self.configured) if self.configured else self.run('down')
      if ok:
        self.configured = None
    else:
      dev, cable_in, _ = want
      if self.configured and self.configured != dev:
        self.run('down', self.configured)
        self.configured = None
      ok = self.run('up', dev)
      if ok:
        self.configured = dev
        if not cable_in:
          ok = self.run('reset', dev)
    if ok:
      if want != self.applied:
        self.log(f"jetlink ethernet: {self._describe(want)}")
      self.applied = want
      self.retry_at = 0.0
    else:
      self.log(f"jetlink ethernet: could not apply {self._describe(want)}, trying again in {RETRY_S:.0f} s")
      self.applied = want
      self.retry_at = self.clock() + RETRY_S

  @staticmethod
  def _describe(want: tuple[str, bool, bool] | None) -> str:
    if want is None:
      return "off"
    dev, cable_in, offroad = want
    return f"{dev} at {COMMA_ADDR}, " + (f"dialing {HOST_ADDR}" if cable_in else "no cable") + \
      (" (offroad)" if offroad else " (onroad)")

  def start(self) -> None:
    def loop():
      while not self._stop.is_set():
        try:
          self.step()
        except Exception as e:  # never take jetlinkd down
          self.log(f"jetlink ethernet: step failed: {type(e).__name__}: {e}")
        self._stop.wait(STEP_S)
    self._thread = threading.Thread(target=loop, name='fm-jetlink-eth', daemon=True)
    self._thread.start()

  def stop(self) -> None:
    """At jetlinkd's stop: the cable is taken down unless the setting is still Ethernet (a restart keeps it)."""
    self._stop.set()
    if self._thread is not None:
      self._thread.join(timeout=STEP_S + 1.0)
    try:
      if self.mode() != MODE and self.configured is not None:
        self.run('down', self.configured)
        self.configured = None
    except Exception:
      pass
