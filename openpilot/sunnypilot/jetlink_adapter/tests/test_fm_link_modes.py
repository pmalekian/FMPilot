"""FM Pilot: Jetlink v0.10.3's link modes on this fork (from zoompilot develop f3351fc0, Zeph Leggett, MIT).

Wi-Fi (3) is set over SSH only: it is on, but leaves the comma's USB port alone, so a cable still counts toward the
chestnut guess. The panels' button cycles Off, USB and iOS and goes from Wi-Fi to Off.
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
    assert jetlink_adapter.PANEL_MODES == ('off', 'usb', 'ios')

  def test_only_usb_and_ios_hold_the_port(self):
    params = Params()
    for i, mode in enumerate(jetlink_adapter.MODES):
      params.put(KEYS.link, i, block=True)
      assert jetlink_adapter.link_on() == (mode != 'off'), mode
      assert jetlink_adapter.link_holds_port() == (mode in interface.PORT_MODES), mode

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

  def test_the_button_cycles_the_panel_modes(self):
    assert self._cycle_from(0) == 'usb'
    assert self._cycle_from(1) == 'ios'
    assert self._cycle_from(2) == 'off'

  def test_wifi_goes_to_off_and_says_so(self):
    from openpilot.selfdrive.ui.sunnypilot import jetlink_link
    params = Params()
    params.put(KEYS.link, 3, block=True)
    fake_ui = mock.Mock(params=params, chestnut_present=False, jetlink=None)
    with mock.patch.object(jetlink_link, 'ui_state', fake_ui):
      assert jetlink_link.link_mode() == 'wifi'
      assert jetlink_link.LINK_MODE_TITLES['wifi'] == 'Wi-Fi'
      assert jetlink_link.link_status() == "Jetlink over Wi-Fi, set over SSH."   # no status snapshot yet
      fake_ui.jetlink = mock.Mock(transport='Wi-Fi (172.20.10.1:5599)')
      assert jetlink_link.link_status() == "Jetlink over Wi-Fi (172.20.10.1:5599), set over SSH."
    assert self._cycle_from(3) == 'off'
