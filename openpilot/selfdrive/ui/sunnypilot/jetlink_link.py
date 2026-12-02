"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of AdventurePilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The user's say over the Jetlink setting, shared by the mici and tici models
panels: Off, USB (a Jetson, a Linux PC or a Mac) or iOS (an iPhone), stored as
an index into the adapter's MODES. The small model is picked as ever: manager
runs whichever modeld that bundle needs and the link joins it, so the setting
never changes which modeld runs. Everything else here reads ui_state.jetlink,
the snapshot the params pass takes.

FM Pilot: Jetlink v0.10.3's Wi-Fi mode (3) from zoompilot develop f3351fc0
(Zeph Leggett, MIT) is Ethernet on this fork (jetlink_adapter.ethernet): a USB
Ethernet adapter on the side port's hub, beside the red panda. On dev-a-jet the
button toggles Off and Ethernet only: USB and iOS would take the port from the red
panda (a stored one is turned off at start, jetlink_adapter.drop_port_modes).
"""
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.jetlink_adapter import KEYS, MODES, PANEL_MODES
from openpilot.sunnypilot.jetlink_adapter.ethernet import HOST_ADDR, cable_state
from openpilot.system.ui.lib.multilang import tr

LINK_MODE_TITLES = {"off": "Off", "usb": "USB", "ios": "iOS", "wifi": "Ethernet"}


def link_mode() -> str:
  """The setting as stored, one of MODES: the panel shows it even when
  jetlink cannot run, so a link that will not start can be turned off."""
  index = ui_state.params.get(KEYS.link, return_default=True)
  return MODES[index] if isinstance(index, int) and 0 <= index < len(MODES) else "off"


def link_toggle_meaningful() -> bool:
  """Offered wherever jetlink is checked out, as the chestnut slot is offered
  whether or not a board is fitted, except beside a chestnut, which runs the
  big model itself; and while the setting is on, whatever else. Presence
  cannot be the gate: with the link off there is no gadget for a Jetson to
  enumerate, so the toggle that turns it on would wait for the thing it enables."""
  if ui_state.chestnut_present:
    return False
  return ui_state.jetlink is not None or link_mode() != "off"


def link_status() -> str:
  """One line under the toggle: what is on the comma's USB-C port right now."""
  jetlink = ui_state.jetlink
  if link_mode() == "wifi":
    # FM Pilot: Ethernet. The owner records no port state for it; the dial is modeld's, each drive
    if jetlink is not None and getattr(jetlink, "active", False):
      return tr("Jetlink connected over Ethernet ({}).").format(HOST_ADDR)
    cable = cable_state()
    if cable is None:
      return tr("Ethernet: no USB Ethernet adapter on the side port.")
    if cable.startswith("error"):
      return tr("Ethernet adapter: {}").format(cable)
    if cable.startswith("unplugged"):
      return tr("Ethernet adapter found, no cable to the Mac/iPad.")
    return tr("Ethernet ready: the comma dials {} each drive.").format(HOST_ADDR)
  port = jetlink.port_state if jetlink is not None else None
  if port == "connected":
    return f"{tr('Jetlink connected:')} {jetlink.transport}."
  return {"empty": tr("Nothing on the USB port."), "device": tr("A device is on the USB port.")}.get(port, "")


def big_model_progress() -> tuple[str, float, str] | None:
  """(stage, 0..1, message) while jetlink is working, else None."""
  jetlink = ui_state.jetlink
  progress = jetlink.progress if jetlink is not None else None
  if not progress:
    return None
  stage = str(progress.get('stage', ''))
  if stage in ('', 'ready'):
    return None
  msg = tr(str(progress.get('msg', '')))
  if drops := progress.get('drops'):
    hint = tr("check cable or app") if jetlink.mode == 'ios' else tr("check cable")
    msg = tr("{}, {} ({} drops)").format(msg, hint, drops)
  return stage, float(progress.get('frac', 0.0)), msg


def jetlink_note() -> str:
  """What the models panel says under the Jetlink row."""
  if not link_toggle_meaningful():
    return ""
  if (progress := big_model_progress()) is not None:
    return progress[2]
  return link_status()


def cycle_link_mode() -> None:
  """Off <-> Ethernet, stored as the index jetlink reads. USB or iOS (set over SSH) goes to Off."""
  if not link_toggle_meaningful():
    return
  mode = link_mode()
  index = (PANEL_MODES.index(mode) + 1) % len(PANEL_MODES) if mode in PANEL_MODES else 0
  ui_state.params.put(KEYS.link, MODES.index(PANEL_MODES[index]), block=True)
