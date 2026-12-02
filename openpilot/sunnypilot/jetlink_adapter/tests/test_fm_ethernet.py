"""FM Pilot: Jetlink over Ethernet (jetlink_adapter.ethernet): which netdev is the side port's adapter, what jetlinkd's
keeper runs as root and when, the dial jetlink's Wi-Fi mode is pointed at, and the root script's own bookkeeping.
"""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter import ethernet
from openpilot.sunnypilot.jetlink_adapter.tests.support import GuardedTest

SIDE = 'platform/soc/a600000.ssusb/a600000.dwc3/xhci-hcd.0.auto/usb1'


class FakeSysfs:
  """/sys/class/net with each netdev's device link into a fake /sys/devices."""

  def __init__(self, root: Path):
    self.devices = root / 'devices'
    self.net = root / 'class' / 'net'
    self.net.mkdir(parents=True)

  def add(self, name: str, device: str | None, carrier: str | None = None) -> None:
    entry = self.net / name
    entry.mkdir()
    if device is not None:
      target = self.devices / device
      target.mkdir(parents=True, exist_ok=True)
      (entry / 'device').symlink_to(target)
    if carrier is not None:
      (entry / 'carrier').write_text(carrier + '\n')

  def set_carrier(self, name: str, carrier: str) -> None:
    (self.net / name / 'carrier').write_text(carrier + '\n')


class TestSidePortNetdevs(GuardedTest, OpenpilotTestCase):
  def test_only_usb_adapters_on_the_side_port(self):
    with tempfile.TemporaryDirectory() as tmp:
      fs = FakeSysfs(Path(tmp))
      fs.add('eth0', f'{SIDE}/1-1/1-1.2/1-1.2:1.0')                       # an adapter behind the hub
      fs.add('eth1', f'{SIDE}/1-1/1-1:1.0')                               # one straight on the port
      fs.add('usb1', 'platform/soc/a600000.ssusb/a600000.dwc3/gadget')    # jetlink's own gadget netdev
      fs.add('wlan0', 'platform/soc/18800000.wifi')
      fs.add('rmnet0', 'platform/soc/a800000.ssusb/xhci-hcd.1.auto/usb2/2-1/2-1:1.4')   # the modem's controller
      fs.add('lo', None)
      assert ethernet.side_port_netdevs(fs.net) == ['eth0', 'eth1']

  def test_no_sysfs_is_none(self):
    assert ethernet.side_port_netdevs(Path('/nonexistent/fm-jetlink-eth')) == []


class TestKeeper(GuardedTest, OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self._tmp = tempfile.TemporaryDirectory()
    self.fs = FakeSysfs(Path(self._tmp.name))
    self.mode = 'wifi'
    self.offroad = True
    self.now = 100.0
    self.ok = True
    self.calls: list[tuple[str, ...]] = []

    def run(*args):
      self.calls.append(args)
      return self.ok
    self.keeper = ethernet.Keeper(lambda: self.mode, lambda: self.offroad, run=run, sys_net=self.fs.net,
                                  clock=lambda: self.now)

  def tearDown(self):
    self._tmp.cleanup()
    super().tearDown()

  def step(self):
    self.calls.clear()
    self.keeper.step()
    return self.calls

  def test_nothing_without_the_setting(self):
    self.mode = 'usb'
    self.fs.add('eth0', f'{SIDE}/1-1/1-1:1.0', carrier='1')
    assert self.step() == []

  def test_nothing_without_an_adapter(self):
    assert self.step() == []

  def test_the_cable_through_its_life(self):
    self.fs.add('eth0', f'{SIDE}/1-1/1-1:1.0')       # down at first: no carrier to read
    assert self.step() == [('up', 'eth0'), ('reset', 'eth0')]
    assert self.step() == []                          # nothing changed
    self.fs.set_carrier('eth0', '1')                  # the Mac plugged in
    assert self.step() == [('up', 'eth0')]
    self.offroad = False                              # onroad: steered again onto a big core
    assert self.step() == [('up', 'eth0')]
    self.fs.set_carrier('eth0', '0')                  # unplugged: its lease forgotten
    assert self.step() == [('up', 'eth0'), ('reset', 'eth0')]
    self.mode = 'off'
    assert self.step() == [('down', 'eth0')]
    assert self.step() == []

  def test_a_replug_under_another_name(self):
    self.fs.add('eth0', f'{SIDE}/1-1/1-1:1.0', carrier='1')
    assert self.step() == [('up', 'eth0')]
    (self.fs.net / 'eth0' / 'device').unlink()
    self.fs.add('eth1', f'{SIDE}/1-1/1-1:1.0', carrier='1')
    assert self.step() == [('down', 'eth0'), ('up', 'eth1')]

  def test_the_adapter_pulled(self):
    self.fs.add('eth0', f'{SIDE}/1-1/1-1:1.0', carrier='1')
    self.step()
    (self.fs.net / 'eth0' / 'device').unlink()
    assert self.step() == [('down', 'eth0')]

  def test_a_failure_is_tried_again_later(self):
    self.fs.add('eth0', f'{SIDE}/1-1/1-1:1.0', carrier='1')
    self.ok = False
    assert self.step() == [('up', 'eth0')]
    self.now += ethernet.RETRY_S / 2
    assert self.step() == []
    self.now += ethernet.RETRY_S
    self.ok = True
    assert self.step() == [('up', 'eth0')]
    assert self.step() == []

  def test_stop_takes_the_cable_down_only_off_ethernet(self):
    self.fs.add('eth0', f'{SIDE}/1-1/1-1:1.0', carrier='1')
    self.step()
    self.calls.clear()
    self.keeper.stop()                                # a restart: still Ethernet
    assert self.calls == []
    self.mode = 'off'
    self.keeper.stop()
    assert self.calls == [('down', 'eth0')]


class TestDial(GuardedTest, OpenpilotTestCase):
  def test_wifi_mode_dials_the_cable(self):
    import jetlink.openpilot.interface as interface
    import jetlink.openpilot.joining as joining
    import jetlink.openpilot.status as status
    saved = {m: m.WIFI_DIAL for m in (interface, joining, status)}
    try:
      jetlink_adapter._route_wifi_over_ethernet()
      for module in saved:
        assert module.WIFI_DIAL == ethernet.DIAL == ('192.168.61.2', 5599), module.__name__
      assert status.link_transport('wifi') == "Wi-Fi (192.168.61.2:5599)"
    finally:
      for module, dial in saved.items():
        module.WIFI_DIAL = dial

  def test_every_module_with_a_dial_is_named(self):
    """A jetlink bump that adds a WIFI_DIAL elsewhere would dial the hotspot from it: name it in the adapter."""
    root = Path(sys.modules['jetlink'].__file__).parent
    holders = set()
    for path in root.rglob('*.py'):
      if 'tests' in path.parts:
        continue
      if 'WIFI_DIAL' in path.read_text():
        holders.add('.'.join(path.relative_to(root.parent).with_suffix('').parts))
    assert holders == set(jetlink_adapter.ETHERNET_DIAL_MODULES)

  def test_the_modes_on_the_side_port(self):
    assert jetlink_adapter.SIDE_PORT_MODES == ('usb', 'ios', ethernet.MODE)


class TestRootScript(GuardedTest, OpenpilotTestCase):
  """The script's own bookkeeping, without root: reset and down in a scratch state directory."""

  def run_script(self, state: Path, *args: str) -> subprocess.CompletedProcess:
    env = dict(os.environ, FM_JETLINK_ETH_STATE=str(state), FM_JETLINK_ETH_SYS_NET=str(state / 'net'),
               FM_JETLINK_ETH_IPTABLES='/nonexistent/iptables')
    return subprocess.run(['bash', str(ethernet.SCRIPT), *args], env=env, capture_output=True, text=True, timeout=10)

  def test_reset_forgets_the_lease(self):
    with tempfile.TemporaryDirectory() as tmp:
      state = Path(tmp)
      (state / 'fm-jetlink-eth.leases').write_text('lease\n')
      assert self.run_script(state, 'reset', 'eth0').returncode == 0
      assert not (state / 'fm-jetlink-eth.leases').exists()
      assert ethernet.cable_state(state / 'fm-jetlink-eth') == 'unplugged eth0'
      assert self.run_script(state, 'down').returncode == 0
      assert ethernet.cable_state(state / 'fm-jetlink-eth') is None

  def test_up_refuses_a_netdev_that_is_not_there(self):
    with tempfile.TemporaryDirectory() as tmp:
      state = Path(tmp)
      result = self.run_script(state, 'up', 'eth0')
      assert result.returncode == 1
      assert ethernet.cable_state(state / 'fm-jetlink-eth') == 'error: no netdev eth0'
      assert self.run_script(state, 'up', '../../etc').returncode == 1

  def test_usage(self):
    with tempfile.TemporaryDirectory() as tmp:
      assert self.run_script(Path(tmp)).returncode == 2

  def test_the_script_is_executable(self):
    assert os.access(ethernet.SCRIPT, os.X_OK)
