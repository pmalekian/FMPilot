"""FM Pilot: sign in to Rivian from any phone's browser, no app (iPhone or Android).

The comma shows a QR code (rivian_signin_dialog.py). It opens a page that this server sends over the local network (the
phone's hotspot or home Wi-Fi). The person types their Rivian email, password and the code Rivian sends; the comma signs
in itself (rivian_login.py) and keeps only the session token, in the file fm_rivian_navd reads (save_session).

Who can use it: the QR code carries a random 256-bit key after the "#", which a browser never sends to a server. Every
request and answer is sealed with it (ChaCha20-Poly1305, RFC 8439), so only someone who scanned the comma's screen can
sign in, and nothing typed crosses the network readable. The page has to do this itself: a browser only offers its
built-in encryption on https or localhost pages.

Like sunnypilot's screen saver upload (logo_upload_server.py), the server only exists while the dialog is on screen,
and it closes after SIGNIN_WINDOW_S or too many bad requests.
"""
from __future__ import annotations

import base64
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives.ciphers.aead import ChaCha20Poly1305

from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.sunnypilot.lib.logo_upload_server import default_route_ip
from openpilot.sunnypilot.fm_rivian_nav.rivian_login import LoginError, RivianLogin
from openpilot.sunnypilot.fm_rivian_nav.rivian_navd import save_session

PORT = 8083  # copyparty uses 8080, the screen saver upload 8081
SIGNIN_WINDOW_S = 600
MAX_BAD_REQUESTS = 20
MAX_BODY = 8192
AAD_UP = b"fm-rivian-signin up"
AAD_DOWN = b"fm-rivian-signin down"
PAGE_PATH = os.path.join(os.path.dirname(__file__), "signin_page.html")


def b64url(b: bytes) -> str:
  return base64.urlsafe_b64encode(b).rstrip(b"=").decode()


def seal(key: bytes, obj: dict, aad: bytes = AAD_DOWN) -> dict:
  nonce = os.urandom(12)
  ct = ChaCha20Poly1305(key).encrypt(nonce, json.dumps(obj).encode(), aad)
  return {"n": base64.b64encode(nonce).decode(), "c": base64.b64encode(ct).decode()}


def unseal(key: bytes, box: dict, aad: bytes = AAD_UP) -> tuple[bytes, dict]:
  """(nonce, message); raises ValueError for anything not sealed with key."""
  try:
    nonce = base64.b64decode(box["n"], validate=True)
    ct = base64.b64decode(box["c"], validate=True)
    if len(nonce) != 12:
      raise ValueError("nonce")
    msg = json.loads(ChaCha20Poly1305(key).decrypt(nonce, ct, aad))
  except (KeyError, TypeError, ValueError, InvalidTag) as e:
    raise ValueError("not sealed with this key") from e
  if not isinstance(msg, dict):
    raise ValueError("not an object")
  return nonce, msg


class SignInFlow:
  """The steps after the page is opened: email + password -> code (if Rivian asks) -> vehicle (if more than one)."""

  def __init__(self, login: RivianLogin | None = None, save=save_session):
    self.login = login or RivianLogin()
    self.save = save
    self.vehicles: list[dict] = []
    self.done = False

  def handle(self, msg: dict) -> dict:
    step = msg.get("step")
    try:
      if self.done:
        return {"state": "done"}
      if step == "login":
        email, password = str(msg.get("email") or ""), str(msg.get("password") or "")
        if not email or not password:
          return {"state": "login", "error": "Enter your Rivian email and password"}
        if self.login.start(email, password) == "otp":
          return {"state": "otp", "target": self.login.otp_target}
        return self._signed_in()
      if step == "otp":
        self.login.verify("".join(ch for ch in str(msg.get("code") or "") if ch.isdigit()))  # "123 456" from a pasted SMS
        return self._signed_in()
      if step == "resend":
        self.login.resend()
        return {"state": "otp", "target": self.login.otp_target, "info": "Rivian sent a new code"}
      if step == "vehicle":
        vid = str(msg.get("id") or "")
        if not any(v["id"] == vid for v in self.vehicles):
          return {"state": "vehicle", "vehicles": self.vehicles, "error": "Pick one of these"}
        return self._finish(vid)
      return {"state": "login"}
    except LoginError as e:
      back = "otp" if step in ("otp", "resend") and self.login.otp_token else "login"
      out = {"state": back, "error": str(e)}
      if back == "otp":
        out["target"] = self.login.otp_target
      return out

  def _signed_in(self) -> dict:
    self.vehicles = self.login.vehicles()
    if not self.vehicles:
      return {"state": "login", "error": "Signed in, but this Rivian account has no vehicles"}
    if len(self.vehicles) == 1:
      return self._finish(self.vehicles[0]["id"])
    return {"state": "vehicle", "vehicles": self.vehicles}

  def _finish(self, vehicle_id: str) -> dict:
    self.save(self.login.user_session, vehicle_id)
    self.done = True
    name = next((v["name"] for v in self.vehicles if v["id"] == vehicle_id), "your Rivian")
    return {"state": "done", "vehicle": name}


class _Handler(BaseHTTPRequestHandler):
  server_version = "FMPilot"
  sys_version = ""

  @property
  def owner(self) -> RivianSignInServer:
    return self.server.owner  # type: ignore[attr-defined]

  def log_message(self, fmt, *args):
    pass  # requests carry sealed sign-in details: never log them

  def _send(self, status: int, body: bytes, ctype: str):
    self.send_response(status)
    self.send_header("Content-Type", ctype)
    self.send_header("Content-Length", str(len(body)))
    self.send_header("Cache-Control", "no-store")
    self.send_header("Referrer-Policy", "no-referrer")
    self.send_header("X-Frame-Options", "DENY")
    self.send_header("Content-Security-Policy",
                     "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; form-action 'none'")
    self.end_headers()
    self.wfile.write(body)

  def do_GET(self):
    if self.path.split("?")[0] not in ("/", "/index.html"):
      self._send(404, b"not found", "text/plain")
      return
    self._send(200, self.owner.page, "text/html; charset=utf-8")

  def do_POST(self):
    if self.path != "/api":
      self._send(404, b"not found", "text/plain")
      return
    n = int(self.headers.get("Content-Length") or 0)
    if n <= 0 or n > MAX_BODY:
      self._send(413, b"{}", "application/json")
      return
    raw = self.rfile.read(n)
    reply = self.owner.handle(raw)
    if reply is None:
      self._send(403, json.dumps({"error": "key"}).encode(), "application/json")
    else:
      self._send(200, json.dumps(reply).encode(), "application/json")


class RivianSignInServer:
  """Owns the port and the key. Start it when the dialog opens, stop it when it closes."""

  def __init__(self, port: int = PORT, flow_factory=SignInFlow, window_s: float = SIGNIN_WINDOW_S):
    self._port = port
    self._flow_factory = flow_factory
    self._window_s = window_s
    self._httpd: ThreadingHTTPServer | None = None
    self._thread: threading.Thread | None = None
    self._lock = threading.Lock()
    self._address: str | None = None
    self.key = b""
    self.flow: SignInFlow | None = None
    self.seen: set[bytes] = set()
    self.bad = 0
    self.started = 0.0
    self.status = ""
    with open(PAGE_PATH, "rb") as f:
      self.page = f.read()

  @property
  def running(self) -> bool:
    return self._httpd is not None

  @property
  def done(self) -> bool:
    return self.flow is not None and self.flow.done

  @property
  def expired(self) -> bool:
    return self.running and (time.monotonic() - self.started > self._window_s or self.bad >= MAX_BAD_REQUESTS)

  @property
  def url(self) -> str | None:
    if self._address is None:
      return None
    return f"http://{self._address}:{self._port}/#k={b64url(self.key)}"

  @property
  def address(self) -> str:
    return f"{self._address}:{self._port}" if self._address else ""

  def start(self, address: str | None = None) -> bool:
    if self._httpd is not None:
      return True
    self._address = address or default_route_ip()
    if self._address is None:
      return False
    try:
      httpd = ThreadingHTTPServer(("0.0.0.0", self._port), _Handler)
    except OSError:
      cloudlog.exception("fm rivian sign-in: could not open the port")
      self._address = None
      return False
    self._port = httpd.server_address[1]  # port 0 (tests) -> the one the OS picked
    httpd.daemon_threads = True
    httpd.owner = self  # type: ignore[attr-defined]
    self.key = os.urandom(32)
    self.flow = self._flow_factory()
    self.seen.clear()
    self.bad = 0
    self.status = ""
    self.started = time.monotonic()
    self._httpd = httpd
    self._thread = threading.Thread(target=httpd.serve_forever, kwargs={"poll_interval": 0.2}, daemon=True)
    self._thread.start()
    return True

  def stop(self):
    httpd, thread = self._httpd, self._thread
    self._httpd, self._thread, self._address = None, None, None
    self.key = b""
    if httpd is None:
      return
    try:
      httpd.shutdown()
      httpd.server_close()
    except Exception:
      cloudlog.exception("fm rivian sign-in: failed to stop cleanly")
    if thread is not None:
      thread.join(timeout=2.0)

  def handle(self, raw: bytes) -> dict | None:
    """A sealed request -> a sealed answer, or None (403) when it isn't from someone who scanned the code."""
    with self._lock:  # one sign-in step at a time
      key = self.key
      if not key or self.expired:
        return None
      try:
        nonce, msg = unseal(key, json.loads(raw))
      except ValueError:
        self.bad += 1
        return None
      if nonce in self.seen:  # a replayed request
        self.bad += 1
        return None
      self.seen.add(nonce)
      assert self.flow is not None
      try:
        out = self.flow.handle(msg)
      except Exception as e:  # never echo what was typed; the type is enough to debug
        cloudlog.exception("fm rivian sign-in: step failed")
        out = {"state": "login", "error": f"Something went wrong on the comma ({type(e).__name__})"}
      self.status = {"otp": "waiting for the code from Rivian", "vehicle": "pick your vehicle on the phone",
                     "done": "signed in", "login": out.get("error", "")}.get(out.get("state", ""), "")
      return seal(key, out)
