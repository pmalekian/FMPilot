#!/usr/bin/env python3
"""
FM Pilot Tailscale Remote SSH: keeps the comma on your Tailscale network (tailnet) so a PC can SSH into it from anywhere,
a phone hotspot included, without comma prime or comma's servers.

Off by default (FM_Tailscale). With it on, this process:
- installs Tailscale on first use: downloads the official static arm64 build (pinned version, sha256 checked) from
  pkgs.tailscale.com into /data/tailscale, which survives FM Pilot updates;
- keeps tailscaled running (restarted with backoff) in userspace networking: no tun device, no root, no route or
  firewall changes. Inbound tailnet connections reach the comma's own ports, so SSH goes to its normal sshd and keys
  (Tailscale SSH stays off). Tailscale's log upload is off to save hotspot data;
- logs the comma in when it isn't: starts `tailscale up` and publishes the login link in fmTailscaleStatus (1 Hz, not
  logged), read through comma connect's athena (tools/fm/connect.py tailscale), and in FM_TailscaleStatus, shown in
  Sunnylink > Developer as Tailscale Status. Approving the link adds
  the comma to the tailnet; the login is kept in /data/tailscale/state after that.

Nothing here talks to the car or any openpilot control process, and selfdrived ignores this process, so it exiting can't
raise an alert. Runs on the small cores at low priority. Log: /data/tailscale/tailscaled.log (512 KB, rotated).
"""
import hashlib
import json
import logging
import os
import shutil
import signal
import subprocess
import tarfile
import tempfile
import threading
import time
from logging.handlers import RotatingFileHandler

from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.swaglog import cloudlog

PARAM = "FM_Tailscale"
OWNER = "fm_tailscaled"
SERVICE = "fmTailscaleStatus"
STATUS_PARAM = "FM_TailscaleStatus"  # the same, as one line of text for Sunnylink's Tailscale Status
TS_DIR = "/data/tailscale"
HOSTNAME = "fm-comma"

# Pinned build. To update: new version, sha256 from https://pkgs.tailscale.com/stable/tailscale_<v>_arm64.tgz.sha256
VERSION = "1.104.7"
TARBALL_SHA256 = "d6bed2720310b328b861f943d7b4016c5358a9bad60575eb51e8143b79068484"
TARBALL_URL = f"https://pkgs.tailscale.com/stable/tailscale_{VERSION}_arm64.tgz"

SMALL_CORES = (0, 1, 2, 3)
RESTART_MIN_S = 2.0
RESTART_MAX_S = 60.0
INSTALL_RETRY_S = 120.0
STATUS_PERIOD_S = 2.0
LOGIN_RESTART_S = 30 * 60  # a fresh login link after this long unapproved
NEEDS_UP = ("NeedsLogin", "Stopped")


def should_run(started: bool, params: Params, CP) -> bool:
  """Onroad and offroad, while the setting is on."""
  try:
    return params.get_bool(PARAM)
  except UnknownKeyName:
    return False  # a prebuilt whose params library predates this setting


class TsPaths:
  def __init__(self, ts_dir: str = TS_DIR):
    self.dir = ts_dir
    self.tailscaled = os.path.join(ts_dir, "tailscaled")
    self.tailscale = os.path.join(ts_dir, "tailscale")
    self.socket = os.path.join(ts_dir, "tailscaled.sock")
    self.state = os.path.join(ts_dir, "state")
    self.log = os.path.join(ts_dir, "tailscaled.log")
    self.version = os.path.join(ts_dir, "VERSION")


def installed_version(p: TsPaths) -> str:
  try:
    if os.access(p.tailscaled, os.X_OK) and os.access(p.tailscale, os.X_OK):
      with open(p.version) as f:
        return f.read().strip()
  except OSError:
    pass
  return ""


def install(p: TsPaths, tarball: str, sha256: str = TARBALL_SHA256, version: str = VERSION) -> None:
  """Check the tarball's sha256, then put tailscale and tailscaled in place (rename, so a running copy is fine)."""
  h = hashlib.sha256()
  with open(tarball, "rb") as f:
    for chunk in iter(lambda: f.read(1 << 20), b""):
      h.update(chunk)
  if h.hexdigest() != sha256:
    raise ValueError(f"sha256 mismatch: {h.hexdigest()}")
  os.makedirs(p.dir, exist_ok=True)
  with tarfile.open(tarball) as tf:
    for name in ("tailscale", "tailscaled"):
      member = next((m for m in tf.getmembers() if m.isfile() and os.path.basename(m.name) == name), None)
      if member is None:
        raise ValueError(f"{name} missing from the tarball")
      src = tf.extractfile(member)
      assert src is not None
      tmp = os.path.join(p.dir, f".{name}.new")
      with open(tmp, "wb") as out:
        shutil.copyfileobj(src, out)
      os.chmod(tmp, 0o755)
      os.replace(tmp, os.path.join(p.dir, name))
  with open(p.version + ".new", "w") as f:
    f.write(version)
  os.replace(p.version + ".new", p.version)


def download(url: str, dest: str) -> None:
  import requests
  with requests.get(url, stream=True, timeout=30) as r:
    r.raise_for_status()
    with open(dest, "wb") as f:
      for chunk in r.iter_content(1 << 20):
        f.write(chunk)


def daemon_command(p: TsPaths) -> list[str]:
  return [
    p.tailscaled,
    "--tun=userspace-networking",
    f"--statedir={p.state}",
    f"--socket={p.socket}",
    "--port=41641",
    "--no-logs-no-support",
  ]


def up_command(p: TsPaths) -> list[str]:
  return [p.tailscale, f"--socket={p.socket}", "up", f"--hostname={HOSTNAME}", "--accept-dns=false", "--ssh=false"]


def parse_status(text: str) -> dict:
  """`tailscale status --json` -> state, authUrl, ip, hostname."""
  d = json.loads(text)
  me = d.get("Self") or {}
  ips = [ip for ip in (me.get("TailscaleIPs") or d.get("TailscaleIPs") or []) if ":" not in ip]
  return {
    "state": d.get("BackendState") or "",
    "authUrl": d.get("AuthURL") or "",
    "ip": ips[0] if ips else "",
    "hostname": (me.get("DNSName") or "").split(".")[0] or me.get("HostName") or "",
  }


def status_text(st: dict) -> str:
  """One line for Sunnylink: the login link while waiting for approval, else the state."""
  state = st.get("state", "")
  if st.get("authUrl"):
    return f"Approve this comma: {st['authUrl']}"
  if state == "Running":
    return f"Connected as {st.get('hostname') or HOSTNAME} ({st.get('ip', '')}). ssh comma-ts works."
  if state == "installing":
    return "Downloading Tailscale..."
  if state == "install failed":
    return f"Download failed, retrying: {st.get('error', '')}"
  if state in ("", "starting", "NoState", "Starting"):
    return "Starting Tailscale..."
  if state == "NeedsLogin":
    return "Getting a login link..."
  return f"{state} {st.get('error', '')}".strip()


def next_delay(delay: float, ran_s: float) -> float:
  """Back off while tailscaled keeps exiting quickly; start over after a long run."""
  if ran_s > RESTART_MAX_S:
    return RESTART_MIN_S
  return min(max(delay * 2, RESTART_MIN_S), RESTART_MAX_S)


def _die_with_parent() -> None:
  """In a child: get SIGTERM if this process dies, so a killed manager never leaves a stray tailscaled."""
  try:
    import ctypes
    ctypes.CDLL("libc.so.6", use_errno=True).prctl(1, signal.SIGTERM)  # PR_SET_PDEATHSIG
  except (OSError, AttributeError):
    pass


def _file_log(p: TsPaths) -> logging.Logger:
  log = logging.getLogger(OWNER)
  log.setLevel(logging.INFO)
  log.propagate = False
  if not log.handlers:
    handler = RotatingFileHandler(p.log, maxBytes=512 * 1024, backupCount=1)
    handler.setFormatter(logging.Formatter("%(asctime)s %(message)s"))
    log.addHandler(handler)
  return log


def _pipe_to_log(proc: subprocess.Popen, log: logging.Logger) -> None:
  assert proc.stdout is not None
  for line in proc.stdout:
    log.info(line.rstrip())


class Supervisor:
  def __init__(self, p: TsPaths, pm=None, params: Params | None = None):
    self.p = p
    self.pm = pm
    self.params = params
    self.last_text: str | None = None
    self.status = {"state": "", "authUrl": "", "ip": "", "hostname": "", "version": "", "error": ""}
    self.daemon: subprocess.Popen | None = None
    self.daemon_started = 0.0
    self.delay = 0.0
    self.next_start = 0.0
    self.login: subprocess.Popen | None = None
    self.login_started = 0.0
    self.next_install = 0.0
    self.next_status = 0.0
    self.log: logging.Logger | None = None

  def publish(self) -> None:
    text = status_text(self.status)
    if self.params is not None and text != self.last_text:
      self.params.put(STATUS_PARAM, text, block=True)  # only on a change: these are rare
      self.last_text = text
    if self.pm is None:
      return
    import openpilot.cereal.messaging as messaging
    msg = messaging.new_message(SERVICE, valid=True)
    s = getattr(msg, SERVICE)
    for k, v in self.status.items():
      setattr(s, k, v)
    self.pm.send(SERVICE, msg)

  def ensure_installed(self, now: float) -> bool:
    version = installed_version(self.p)
    if version == VERSION:
      self.status["version"] = version
      return True
    if now < self.next_install:
      return bool(version)  # an older install keeps working until the update lands
    self.status["state"] = "installing"
    self.publish()
    try:
      os.makedirs(self.p.dir, exist_ok=True)
      with tempfile.TemporaryDirectory(dir=self.p.dir) as tmp:
        tarball = os.path.join(tmp, "tailscale.tgz")
        download(TARBALL_URL, tarball)
        install(self.p, tarball)
      cloudlog.info(f"{OWNER}: installed Tailscale {VERSION}")
      self.status.update(version=VERSION, error="")
      if self.daemon is not None and self.daemon.poll() is None:
        self.daemon.terminate()  # restart on the new build
      return True
    except Exception as e:
      self.next_install = now + INSTALL_RETRY_S
      self.status.update(state="install failed", error=f"install: {e}"[:200])
      cloudlog.warning(f"{OWNER}: install failed: {e}")
      return bool(version)

  def ensure_daemon(self, now: float) -> None:
    if self.daemon is not None and self.daemon.poll() is not None:
      ran = now - self.daemon_started
      self.delay = next_delay(self.delay, ran)
      self.next_start = now + self.delay
      self.status["error"] = f"tailscaled exited with {self.daemon.returncode} after {ran:.0f} s"
      cloudlog.warning(f"{OWNER}: {self.status['error']}, restarting in {self.delay:.0f} s")
      self.daemon = None
    if self.daemon is None and now >= self.next_start:
      os.makedirs(self.p.state, mode=0o700, exist_ok=True)
      if self.log is None:
        self.log = _file_log(self.p)
      try:
        self.daemon = subprocess.Popen(daemon_command(self.p), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                       errors="replace", preexec_fn=_die_with_parent)
      except OSError as e:
        self.status["error"] = f"start: {e}"
        self.delay = next_delay(self.delay, 0)
        self.next_start = now + self.delay
        return
      self.daemon_started = now
      self.status["state"] = "starting"
      threading.Thread(target=_pipe_to_log, args=(self.daemon, self.log), daemon=True).start()

  def check_status(self, now: float) -> None:
    if self.daemon is None or now < self.next_status:
      return
    self.next_status = now + STATUS_PERIOD_S
    try:
      out = subprocess.run([self.p.tailscale, f"--socket={self.p.socket}", "status", "--json"],
                           capture_output=True, text=True, timeout=5)
      self.status.update(parse_status(out.stdout))
    except (OSError, subprocess.SubprocessError, ValueError):
      return  # tailscaled still starting
    login_alive = self.login is not None and self.login.poll() is None
    if self.status["state"] in NEEDS_UP:
      if login_alive and now - self.login_started > LOGIN_RESTART_S:
        assert self.login is not None
        self.login.terminate()
        login_alive = False
      if not login_alive:
        try:
          self.login = subprocess.Popen(up_command(self.p), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                        preexec_fn=_die_with_parent)
          self.login_started = now
          cloudlog.info(f"{OWNER}: logging in")
        except OSError as e:
          self.status["error"] = f"login: {e}"
    elif self.status["state"] == "Running":
      self.status["error"] = ""

  def step(self, now: float) -> None:
    if self.ensure_installed(now):
      self.ensure_daemon(now)
      self.check_status(now)
    self.publish()

  def stop(self) -> None:
    for proc in (self.login, self.daemon):
      if proc is not None and proc.poll() is None:
        proc.terminate()
    for proc in (self.login, self.daemon):
      if proc is not None:
        try:
          proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
          proc.kill()
    if self.params is not None:
      self.params.remove(STATUS_PARAM)


def main() -> None:
  try:
    os.sched_setaffinity(0, SMALL_CORES)
    os.nice(15)
  except (AttributeError, OSError):
    pass

  import openpilot.cereal.messaging as messaging
  sup = Supervisor(TsPaths(), messaging.PubMaster([SERVICE]), Params())
  stopping = threading.Event()
  signal.signal(signal.SIGINT, lambda *_: stopping.set())
  signal.signal(signal.SIGTERM, lambda *_: stopping.set())
  try:
    while not stopping.is_set():
      sup.step(time.monotonic())
      stopping.wait(1.0)
  finally:
    sup.stop()


if __name__ == "__main__":
  main()
