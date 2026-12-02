"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of AdventurePilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

FM Pilot: Jetlink v0.9.0 support from zoompilot develop 92e1ecb, and v0.10.3's Wi-Fi mode and early-warp
camera clients from zoompilot develop f3351fc0 (Zeph Leggett and contributors, MIT), on top of
AdventurePilot's JetPilot (PR #12, Nimijneb, MIT). On this fork the Wi-Fi setting (3) is Jetlink over Ethernet
(ethernet.py): modeld dials the far end of a USB Ethernet adapter on the side port's hub, which leaves the port host
for the red panda.

jetlink on this fork: the adapter jetlink runs over, and the hooks manager,
modeld, hardwared, selfdrived, the model manager and the UI call.

jetlink (the jetlink_repo submodule) runs the large driving model on an
attached Jetson, Mac or iPhone. Its stock adapter (jetlink.openpilot.stock)
knows stock openpilot's paths; Adapter below is that with this fork's param
names, its modeld_v2 and MADS. The hooks (jetlink.openpilot.hooks) never raise
and answer as if the link were off when jetlink is not checked out, or speaks
another API.

comma's chestnut board is not jetlink's business: modeld, hardwared and the
UI handle it natively, and jetlink keeps the link off while one is fitted.

manager imports this module to build the process list, and runs it as
jetlinkd, the resident gadget owner, which stays at about 10 MB for the whole
drive. So the top level is the standard library only; everything else is
imported where it is used.
"""
from __future__ import annotations

import functools
import os
import threading
from collections import namedtuple
from pathlib import Path

# the version of jetlink.openpilot's API this adapter is written to; any other
# is treated as jetlink being absent, with the reason as the offroad alert
API = 4

# the gadget owner, as manager names the process and selfdrived lists it
OWNER = 'jetlinkd'

# the Jetlink setting, stored as an index: jetlink.openpilot.MODES,
# written out so the panels build the setting without a jetlink checkout.
# FM Pilot: wifi (3) is Ethernet on this fork (ethernet.py). dev-a-jet's red panda is on the side port, which USB and
# iOS would turn into a USB device: the panels offer Off and Ethernet only, and drop_port_modes() turns a stored USB
# or iOS off at every manager start
MODES = ('off', 'usb', 'ios', 'wifi')
PANEL_MODES = ('off', 'wifi')
# the modes that hold the comma's USB port, as jetlink.openpilot.interface.PORT_MODES
PORT_MODES = ('usb', 'ios')
# FM Pilot: the modes whose far end is on the side USB-C port: the two above, and Ethernet through the port's hub,
# which leaves the port host. Something on the port is then not a chestnut on its way (modeld_v2's guess)
SIDE_PORT_MODES = ('usb', 'ios', 'wifi')

# the params jetlink reads and writes, all declared in params_keys.h. big_model
# and catalog are the model manager's big-model slot and catalog
# (models.helpers.ACTIVE_BUNDLE_KEYS['chestnut'] and ModelFetcher's cache), and
# select is where a pick is asked for by its ref, which jetlink writes for a
# newer pick made on the server: the owner cannot import the model manager, so
# they are written out here
_Keys = namedtuple('_Keys', 'link offroad progress spec big_model catalog charge_phone select')
KEYS = _Keys(link='JetlinkLink', offroad='IsOffroad', progress='JetlinkProgress', spec='JetlinkSpec',
             big_model='ModelManager_ActiveBundleChestnut',
             catalog='ModelManager_ModelsCache_Chestnut', charge_phone='JetlinkChargePhone',
             select='ModelManager_DownloadRef')

# This fork does not call the model manager's lists_big_models() or
# big_catalog() hooks: the list the user picks from stays the catalog the model
# manager fetched itself from sunnypilot. jetlink itself still reads its model
# index, which is unpinned and moves on zoompilot's schedule, with the link on:
# the index gives a pick's ONNX hash, and with nothing picked its default chooses
# the model. So the index decides which model drives; the bytes are hash-checked
# against it. tests/test_seam.py keeps the model manager off the hooks.

_AGNOS = os.path.isfile('/AGNOS')


def _params_dir() -> Path:
  """The params store's directory, by params.cc and hw.h's rule: PARAMS_ROOT,
  else /data/params on a device and $HOME/.comma<OPENPILOT_PREFIX>/params
  elsewhere, then /<OPENPILOT_PREFIX, or d>. Stock.params_dir() without
  jetlink. Per call, so it follows a prefix as Params does; the environment
  only, so it never raises."""
  prefix = os.environ.get('OPENPILOT_PREFIX', '')
  root = os.environ.get('PARAMS_ROOT')
  if root is None:
    root = '/data/params' if _AGNOS else os.environ.get('HOME', '') + '/.comma' + prefix + '/params'
  return Path(root) / os.environ.get('OPENPILOT_PREFIX', 'd')


def _link_mode() -> str:
  """The Jetlink setting, one of MODES, as jetlink reads it: a file, so it
  works with no jetlink at all. Unset or unreadable is 'off'."""
  try:
    index = int((_params_dir() / KEYS.link).read_bytes())
  except (OSError, ValueError):
    return 'off'
  return MODES[index] if 0 <= index < len(MODES) else 'off'


def link_on() -> bool:
  """Is the Jetlink setting on? So that a jetlink this build cannot use tells
  only someone who turned the link on."""
  return _link_mode() != 'off'


def link_holds_port() -> bool:
  """Does the Jetlink setting hold the comma's USB port? Over Wi-Fi (FM: Ethernet) it does not."""
  return _link_mode() in PORT_MODES


def link_on_side_port() -> bool:
  """FM Pilot: is the link's far end on the side USB-C port, held (USB, iOS) or through its hub (Ethernet)?"""
  return _link_mode() in SIDE_PORT_MODES


def drop_port_modes(params) -> str | None:
  """FM Pilot (dev-a-jet): a Jetlink setting that would take the side port from the red panda (USB, iOS: chosen on
  another branch, or over SSH) is turned off, at every manager start. Returns what was dropped, for the log."""
  index = params.get(KEYS.link)
  if isinstance(index, int) and 0 <= index < len(MODES) and MODES[index] in PORT_MODES:
    params.put(KEYS.link, MODES.index('off'), block=True)
    return MODES[index]
  return None


def _offroad() -> bool:
  """IsOffroad as a file, as jetlink reads it: missing reads as parked."""
  try:
    return (_params_dir() / KEYS.offroad).read_bytes().strip() != b'0'
  except OSError:
    return True


@functools.cache
def _adapter_class():
  from jetlink.openpilot.interface import Keys
  from jetlink.openpilot.stock import Stock

  class Adapter(Stock):
    """jetlink.openpilot.interface.Openpilot over this fork: stock openpilot
    but for what follows."""
    KEYS = Keys(**KEYS._asdict())
    # MADS's state rides on carControlSP
    IN_CONTROL_SERVICES = ('carState', 'carControl', 'carControlSP')
    # stock modeld's warp pickles. modeld_v2's warps are plain tinygrad
    # artifacts since sunnypilot #2050 (SPTGPLN1), which jetlink's warp loader
    # can't unpickle. The stock 1344x760 warp takes the same M_inv/input_frame
    # pair and makes the (2, 6, 128, 256) new_img the large model takes
    WARP_DIR = 'openpilot/selfdrive/modeld/models'

    def chestnut_present(self) -> bool:
      # modeld's own test, the one it runs the big model on: a chestnut whose
      # firmware names itself. The owner's port walk is wider (CHESTNUT_IDS,
      # running or in its ROM), so it never holds a chestnut as a host
      from openpilot.selfdrive.modeld.helpers import chestnut_present
      return chestnut_present()

    def model_constants(self):
      # modeld_tinygrad reads modeld_v2's off the model
      from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
      return ModelConstants

    def action_function(self):
      from openpilot.selfdrive.modeld.modeld import MIN_LAT_CONTROL_SPEED, get_action_from_model
      from openpilot.sunnypilot.modeld_v2.fm_jetlink_action import with_blendful
      return with_blendful(get_action_from_model, MIN_LAT_CONTROL_SPEED)

    # The large model is comma's, so the stock parser, constants and action path
    # are deliberate. modeld_v2's extra inputs (lateral_control_params,
    # prev_desired_curv, planplus) are local-bundle only; jetlink's wire and the
    # server graph carry the three scalars comma's large model takes.

    def engaged(self, sm) -> bool:
      # selfdrived's enabled or mads.enabled, as controlsd republishes them.
      # MADS counts with its lateral paused (a stop, a blinker, the brake): it
      # steers again on its own
      return bool(sm['carControl'].enabled or sm['carControlSP'].mads.enabled)

    def camera_clients(self):
      # jetlink's own VisionIPC clients for the cameras the model reads, (main, extra)
      # as modeld pairs them: with them it warps a frame as soon as the rows its crop
      # reads are in the buffer, before camerad publishes it (jetlink.openpilot.ahead).
      # A frame warped early is used only when camerad publishes exactly those buffers
      # under the same transforms; anything else goes the old way. JETLINK_AHEAD=0 in
      # modeld's environment turns it off
      import time
      from msgq.visionipc import VisionIpcClient
      from openpilot.cereal.visionipc import VisionStreamType
      available = VisionIpcClient.available_streams('camerad', False)
      if not available:
        return None
      kinds = [VisionStreamType.VISION_STREAM_WIDE_ROAD]
      if VisionStreamType.VISION_STREAM_NARROW_ROAD in available:
        kinds.insert(0, VisionStreamType.VISION_STREAM_NARROW_ROAD)
      clients = [VisionIpcClient('camerad', kind, True) for kind in kinds]
      end = time.monotonic() + 5.0
      for client in clients:
        while not client.connect(False):
          if time.monotonic() > end:
            return None
          time.sleep(0.05)
      return clients[0], clients[-1]

  return Adapter


def adapter():
  """The adapter, for jetlink's entry points that run as their own process:
  the provisioning run."""
  return _adapter_class()()


def owner_config():
  """What jetlinkd needs: data only, so the owner imports nothing heavy."""
  return _adapter_class().owner_config()


def main() -> None:
  """jetlinkd: hold the USB gadget until manager stops this process. FM Pilot: and keep the comma's end of the
  Ethernet cable up while the setting is Ethernet."""
  from openpilot.sunnypilot.jetlink_adapter import ethernet

  def log(msg: str) -> None:
    from jetlink.comma import gadget   # the owner's file logger once its main has set it
    gadget.log.warning(msg)

  keeper = ethernet.Keeper(_link_mode, _offroad, log=log)
  keeper.start()
  try:
    _adapter_class().main()
  finally:
    keeper.stop()


# -- the hooks ----------------------------------------------------------------

# this process's hooks, made on first use and kept, the link off included:
# Python does not cache a failed import. One per process, so that prepare()
# and attach() reach the same jetlink
_hooks = None
_making = threading.Lock()


def hooks():
  """jetlink.openpilot.hooks.Hooks over this adapter, or the link off."""
  global _hooks
  with _making:
    if _hooks is None:
      _hooks = _guard()
    return _hooks


def _guard():
  # inside a function, so a jetlink that fails to import lands here too
  try:
    import jetlink
    if getattr(jetlink, '__file__', None) is None:
      return _Off()   # an empty jetlink_repo, which Python takes for a namespace package
    from jetlink.openpilot.hooks import Hooks
    _route_wifi_over_ethernet()
  except ModuleNotFoundError as e:
    if e.name == 'jetlink':
      return _Off()   # no checkout: the link does not exist on this device
    if (e.name or '').startswith('jetlink.'):
      return _unusable("jetlink package too old for this build", e)
    return _unusable(f"jetlink failed to load: {e}", e)
  except Exception as e:
    return _unusable(f"jetlink failed to load: {type(e).__name__}: {e}", e)
  try:
    return Hooks(API, adapter, link_on=link_on, log=_cloudlog)
  except Exception as e:
    return _unusable(str(e), e)   # another API, which it names


def _route_wifi_over_ethernet() -> None:
  """FM Pilot: jetlink's Wi-Fi mode dials WIFI_DIAL (an iPhone's hotspot), a constant its modules take at import:
  point every loaded copy at the Ethernet cable's far end instead (ethernet.DIAL). interface's copy covers the
  modules that import it later (joining, at modeld's join). test_fm_ethernet pins the names."""
  import sys
  from openpilot.sunnypilot.jetlink_adapter.ethernet import DIAL
  for name in ETHERNET_DIAL_MODULES:
    module = sys.modules.get(name)
    if module is not None and hasattr(module, 'WIFI_DIAL'):
      module.WIFI_DIAL = DIAL


# the jetlink modules that hold a WIFI_DIAL of their own
ETHERNET_DIAL_MODULES = ('jetlink.openpilot.interface', 'jetlink.openpilot.status', 'jetlink.openpilot.joining')


def _cloudlog():
  from openpilot.common.swaglog import cloudlog
  return cloudlog


def _unusable(why: str, error: Exception) -> _Off:
  try:
    _cloudlog().error("jetlink: %s", why, exc_info=error)
  except Exception:
    pass
  return _Off(why)


class _Off:
  """Every hook with the link off; reason() says why, to someone who turned
  the link on. The fork's own: jetlink's Off cannot answer for a jetlink that
  is missing or too old to have it, and one answer for every case keeps them
  alike."""
  # by hook; a callable is handed the hook's arguments. A wanted power-off goes
  # ahead: no jetlink must keep a comma on to drain the car's battery.
  # API 4 still exposes the legacy catalog hooks in v0.9.0.
  ANSWERS = {'should_run': False, 'status': None, 'prepare': False, 'attach': lambda model, *_: model,
             'handed_over': False, 'state': 'none', 'shutdown_step': lambda wanted, reason='': wanted,
             'request_shutdown': False, 'shutdown_pending': False, 'model_state': None,
             'lists_big_models': False, 'big_catalog': None, 'listed_ref': None,
             'swap_events': None, 'runtime': None,
             'should_extend_catalog': False, 'extend_catalog': lambda catalog: catalog}

  def __init__(self, why: str = ''):
    self.why = why

  def reason(self) -> str | None:
    return self.why if self.why and link_on() else None

  def __getattr__(self, name: str):
    if name not in self.ANSWERS:
      raise AttributeError(name)
    answer = self.ANSWERS[name]
    return answer if callable(answer) else lambda *args: answer


def _hook(name: str):
  def call(*args):
    return getattr(hooks(), name)(*args)
  call.__name__ = call.__qualname__ = name
  return call


# the hooks by the names the hook lines call, each this process's hooks() at
# the call: jetlink.openpilot.hooks says what each does and answers
HOOK_NAMES = (*_Off.ANSWERS, 'reason')
(should_run, status, prepare, attach, handed_over, state, shutdown_step, request_shutdown, shutdown_pending,
 model_state, lists_big_models, big_catalog, listed_ref, swap_events, runtime, should_extend_catalog,
 extend_catalog, reason) = map(_hook, HOOK_NAMES)
