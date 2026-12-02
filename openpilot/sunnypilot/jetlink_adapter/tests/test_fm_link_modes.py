"""FM Pilot: Jetlink v0.10.3's link modes on this fork (from zoompilot develop f3351fc0, Zeph Leggett, MIT).

Wi-Fi (3) is Ethernet on this fork (jetlink_adapter.ethernet): on, leaves the comma's USB port host (for the red
panda), but its adapter is on the port's hub, so a cable there is not a chestnut. On dev-a-jet the panels' button
toggles Off and Ethernet, and a stored USB or iOS is turned off at start (drop_port_modes).
"""
from unittest import mock

from jetlink.openpilot import interface

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter import KEYS
from openpilot.sunnypilot.jetlink_adapter.tests.support import GuardedTest


class TestLinkModes(GuardedTest, OpenpilotTestCase):
  def test_the_modes_are_jetlinks(self):
    assert jetlink_adapter.MODES == interface.MODES
    assert jetlink_adapter.PORT_MODES == interface.PORT_MODES
    assert jetlink_adapter.PANEL_MODES == ('off', 'wifi')

  def test_only_usb_and_ios_hold_the_port(self):
    params = Params()
    for i, mode in enumerate(jetlink_adapter.MODES):
      params.put(KEYS.link, i, block=True)
      assert jetlink_adapter.link_on() == (mode != 'off'), mode
      assert jetlink_adapter.link_holds_port() == (mode in interface.PORT_MODES), mode
      assert jetlink_adapter.link_on_side_port() == (mode != 'off'), mode

  def test_usb_and_ios_are_dropped_at_start(self):
    params = Params()
    for i, mode in enumerate(jetlink_adapter.MODES):
      params.put(KEYS.link, i, block=True)
      dropped = jetlink_adapter.drop_port_modes(params)
      assert dropped == (mode if mode in ('usb', 'ios') else None), mode
      assert params.get(KEYS.link) == (0 if mode in ('usb', 'ios') else i), mode
    params.remove(KEYS.link)
    assert jetlink_adapter.drop_port_modes(params) is None and params.get(KEYS.link) is None

  def test_unset_or_out_of_range_is_off(self):
    assert not jetlink_adapter.link_on() and not jetlink_adapter.link_holds_port()
    Params().put(KEYS.link, len(jetlink_adapter.MODES), block=True)
    assert not jetlink_adapter.link_on() and not jetlink_adapter.link_holds_port()

  def test_the_adapter_offers_camera_clients(self):
    # optional in jetlink: without it no frame is warped ahead
    assert callable(getattr(jetlink_adapter.adapter(), 'camera_clients', None))

  def test_no_cameras_is_none(self):
    from msgq.visionipc import VisionIpcClient
    with mock.patch.object(VisionIpcClient, 'available_streams', return_value=set()):
      assert jetlink_adapter.adapter().camera_clients() is None


class TestPanelButton(GuardedTest, OpenpilotTestCase):
  def _cycle_from(self, start):
    from openpilot.selfdrive.ui.sunnypilot import jetlink_link
    params = Params()
    params.put(KEYS.link, start, block=True)
    # jetlink checked out (a status snapshot), so the button is offered even with the link off
    fake_ui = mock.Mock(params=params, chestnut_present=False, jetlink=mock.Mock(transport='Wi-Fi (172.20.10.1:5599)'))
    with mock.patch.object(jetlink_link, 'ui_state', fake_ui):
      jetlink_link.cycle_link_mode()
      return jetlink_link.MODES[params.get(KEYS.link)]

  def test_the_button_toggles_off_and_ethernet(self):
    assert self._cycle_from(0) == 'wifi'
    assert self._cycle_from(3) == 'off'
    assert self._cycle_from(1) == 'off'   # USB, set over SSH
    assert self._cycle_from(2) == 'off'   # iOS

  def test_ethernet_says_where_the_cable_stands(self):
    from openpilot.selfdrive.ui.sunnypilot import jetlink_link
    params = Params()
    params.put(KEYS.link, 3, block=True)
    fake_ui = mock.Mock(params=params, chestnut_present=False, jetlink=None)
    assert jetlink_link.LINK_MODE_TITLES['wifi'] == 'Ethernet'
    cases = {None: "Ethernet: no USB Ethernet adapter on the side port.",
             "unplugged eth0": "Ethernet adapter found, no cable to the Mac/iPad.",
             "ok 192.168.61.1 eth0": "Ethernet ready: the comma dials 192.168.61.2 each drive.",
             "error: dnsmasq would not start on eth0": "Ethernet adapter: error: dnsmasq would not start on eth0"}
    with mock.patch.object(jetlink_link, 'ui_state', fake_ui):
      assert jetlink_link.link_mode() == 'wifi'
      for cable, said in cases.items():
        with mock.patch.object(jetlink_link, 'cable_state', return_value=cable):
          assert jetlink_link.link_status() == said, cable
      fake_ui.jetlink = mock.Mock(active=True)
      assert jetlink_link.link_status() == "Jetlink connected over Ethernet (192.168.61.2)."
