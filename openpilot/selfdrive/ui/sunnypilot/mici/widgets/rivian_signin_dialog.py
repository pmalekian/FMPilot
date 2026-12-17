"""FM Pilot: Rivian sign-in by QR code on the comma's screen, for Follow Rivian Navigation (no app, any phone).

Scanning opens a page that the comma itself sends over the local network (signin_server.py). Layout and lifetime follow
sunnypilot's screen saver upload dialog: the server only runs while this is on screen, code on the left, words on the
right. Opened from Settings > rivian sign-in, or from Sunnylink (FM_RivianSignIn).
"""
from __future__ import annotations

import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.common.qrcode import make_texture
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.fm_rivian_nav.signin_server import SIGNIN_WINDOW_S, RivianSignInServer
from openpilot.selfdrive.ui.ui_state import device
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.widgets.label import UnifiedLabel
from openpilot.system.ui.widgets.nav_widget import NavWidget

PADDING = 16
GAP = 20
CLOSE_AFTER_DONE_S = 6.0


class RivianSignInDialogMici(NavWidget):
  def __init__(self):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, gui_app.width, gui_app.height))
    self._params = Params()
    self._server = RivianSignInServer()
    self._qr_texture: rl.Texture | None = None
    self._done_t: float | None = None
    self._title = UnifiedLabel("rivian sign-in", font_size=34, font_weight=FontWeight.BOLD, line_height=0.9)
    self._body = UnifiedLabel(self._body_text, font_size=24, line_height=1.1, text_color=rl.Color(255, 255, 255, int(255 * 0.65)))

  def show_event(self):
    super().show_event()
    self._done_t = None
    device.set_override_interactive_timeout(SIGNIN_WINDOW_S)  # keep the screen on while someone types on their phone
    if self._server.start():
      self._build_qr(self._server.url or "")
    else:
      self._unload_qr()

  def hide_event(self):
    super().hide_event()
    self._server.stop()
    self._unload_qr()
    device.set_override_interactive_timeout(None)
    self._params.remove("FM_RivianSignIn")

  def __del__(self):
    try:
      self._server.stop()
    except Exception:
      pass

  def _body_text(self) -> str:
    if not self._server.running:
      if self._server.done:
        return "signed in. the comma now follows the truck's navigation."
      return "not connected to a network. join wi-fi or your phone's hotspot, then open this again."
    if self._server.status:
      return self._server.status.lower()
    return f"scan with your phone's camera. phone and comma on the same wi-fi or hotspot.\n{self._server.address}"

  def _update_state(self):
    super()._update_state()
    if self._server.running and self._server.done:
      self._server.stop()
      self._unload_qr()
      self._done_t = rl.get_time()
    elif self._server.expired:
      self._server.stop()
      self._unload_qr()
      self.dismiss()
    if self._done_t is not None and rl.get_time() - self._done_t > CLOSE_AFTER_DONE_S:
      self._done_t = None
      self.dismiss()

  def _build_qr(self, url: str):
    self._unload_qr()
    try:
      texture = make_texture(url, inverted=True)  # the small UI's dark ground, like the stock pairing dialog
      self._qr_texture = texture if texture.id != 0 else None
    except Exception:
      cloudlog.exception("fm rivian sign-in: QR code generation failed")
      self._qr_texture = None

  def _unload_qr(self):
    if self._qr_texture is not None and self._qr_texture.id != 0:
      rl.unload_texture(self._qr_texture)
    self._qr_texture = None

  def _render(self, _):
    rect = self._rect
    qr_side = 0.0
    if self._qr_texture is not None:
      qr_side = rect.height - 2 * PADDING
      scale = qr_side / self._qr_texture.height
      rl.draw_texture_ex(self._qr_texture, rl.Vector2(round(rect.x + PADDING), round(rect.y + PADDING)), 0.0, scale, rl.WHITE)

    text_x = rect.x + PADDING + (qr_side + GAP if qr_side else 0)
    text_width = int(rect.x + rect.width - PADDING - text_x)
    if text_width <= 0:
      return
    self._title.set_max_width(text_width)
    self._title.set_position(text_x, rect.y + PADDING)
    self._title.render()
    self._body.set_max_width(text_width)
    self._body.set_position(text_x, rect.y + PADDING + 44)
    self._body.render()
