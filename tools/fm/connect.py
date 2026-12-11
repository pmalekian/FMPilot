#!/usr/bin/env python3
"""Fetch rlogs from the comma through comma connect (api.commadotai.com + athena), from anywhere the comma is online.

Finds drives and segments by time or route, asks the comma to upload any rlog that isn't in the cloud yet (the same
athena calls Connect's "upload" button makes), waits for it, and downloads to ~/fm-logs/<route>--<n>/rlog.zst, the
layout the other tools read. Nothing on the comma is changed; it only lists files and uploads logs.

  python connect.py login                      # once: sign in with Google (github / apple also work)
  python connect.py login --jwt eyJ...         # or paste a token from https://jwt.comma.ai
  python connect.py drives --since 2d          # recent drives, local times, segments
  python connect.py fetch --latest --segs last3
  python connect.py fetch --at "10m ago" --around 1
  python connect.py fetch --at "2026-11-28 14:05" --around 2
  python connect.py fetch --from "13:50" --to "14:02"
  python connect.py fetch --route 000001a3--c20ba54385 --segs 3-7
  python connect.py find                       # find the comma on the home network, point `ssh comma` at it
  python connect.py tailscale                  # the comma's Tailscale state and login link (Tailscale Remote SSH)

Times are local (the PC's zone, or --tz). Uploads use the comma's current connection, a phone hotspot included
(--wifi-only waits for unmetered Wi-Fi). Output ends with the folders written, one per line, after "FOLDERS:".
"""
import argparse
import datetime as dt
import json
import os
import re
import sys
import time
from zoneinfo import ZoneInfo

import requests

API_HOST = os.getenv("API_HOST", "https://api.commadotai.com")
ATHENA_HOST = os.getenv("ATHENA_HTTP_HOST", "https://athena.comma.ai")
COMMA_HOME = os.path.expanduser(os.getenv("COMMA_HOME", "~/.comma"))
AUTH_FILE = os.path.join(COMMA_HOME, "auth.json")  # same file as openpilot's tools/lib/auth.py
STATE_FILE = os.path.join(COMMA_HOME, "fm_connect.json")  # the picked dongle id
OUT_DIR = os.path.expanduser(os.getenv("FM_LOGS", "~/fm-logs"))
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

SEG_S = 60.0
LOG_ID = re.compile(r"(?:[0-9]{4}-[0-9]{2}-[0-9]{2}--[0-9]{2}-[0-9]{2}-[0-9]{2}|[0-9a-f]{8}--[a-z0-9]{10})")
DEVICE_FILE = re.compile(rf"^(?P<log_id>{LOG_ID.pattern})--(?P<seg>[0-9]+)/(?P<name>[^/]+)$")


class Offline(Exception):
  """The comma isn't connected to athena right now."""


class ConnectError(Exception):
  pass


# ---------- API ----------

class Connect:
  def __init__(self, token, session=None):
    self.s = session or requests.Session()
    self.s.headers["User-Agent"] = "fm-tools"
    self.dl = requests.Session()  # file downloads: signed storage URLs, which refuse the API's Authorization header
    if token:
      self.s.headers["Authorization"] = "JWT " + token

  def _json(self, r):
    try:
      body = r.json()
    except ValueError:
      body = {"error": r.text[:200]}
    if r.status_code in (401, 403):
      raise ConnectError("not signed in or token expired: run `python connect.py login`")
    if r.status_code >= 400 or (isinstance(body, dict) and body.get("error")):
      raise ConnectError(f"{r.status_code}: {body.get('description') or body.get('error') if isinstance(body, dict) else body}")
    return body

  def get(self, path, **params):
    return self._json(self.s.get(f"{API_HOST}/{path}", params=params or None, timeout=30))

  def post(self, path, body):
    return self._json(self.s.post(f"{API_HOST}/{path}", json=body, timeout=30))

  def devices(self):
    return self.get("v1/me/devices/")

  def routes(self, dongle, start_ms, end_ms):
    r = self.get(f"v1/devices/{dongle}/routes_segments", start=int(start_ms), end=int(end_ms))
    return sorted((parse_route(x) for x in r), key=lambda x: x["start"])

  def route_files(self, fullname):
    return self.get(f"v1/route/{fullname}/files")

  def upload_urls(self, dongle, paths):
    return self.post(f"v1/{dongle}/upload_urls/", {"paths": paths, "expiry_days": 1})

  def rpc(self, dongle, method, params=None, timeout=30):
    body = {"method": method, "params": params or {}, "jsonrpc": "2.0", "id": 0}
    try:
      r = self.s.post(f"{ATHENA_HOST}/{dongle}", json=body, timeout=timeout)
    except requests.RequestException as e:
      raise Offline(f"athena did not answer ({e.__class__.__name__})") from e
    try:
      resp = r.json()
    except ValueError:
      resp = {"error": r.text[:200]}
    if r.status_code in (401, 403):
      raise ConnectError("not signed in or token expired: run `python connect.py login`")
    err = resp.get("error") if isinstance(resp, dict) else None
    if r.status_code == 404 or r.status_code >= 500 or (err and re.search(r"not connected|timed? ?out|offline", str(err), re.I)):
      raise Offline(str(err or r.status_code))
    if err or r.status_code >= 400:
      raise ConnectError(f"{method}: {err or r.status_code}")
    return resp.get("result")


def parse_route(r):
  """One routes_segments entry -> {fullname, log_id, start, end (UTC seconds), segs: {n: (start, end)}, ...}."""
  start = r.get("start_time_utc_millis") or r.get("segment_start_times", [0])[0]
  end = r.get("end_time_utc_millis") or start
  nums = r.get("segment_numbers") or list(range((r.get("maxqlog", 0) or 0) + 1))
  starts = r.get("segment_start_times") or [start + n * SEG_S * 1000 for n in nums]
  ends = r.get("segment_end_times") or [s + SEG_S * 1000 for s in starts]
  fullname = r.get("fullname") or f"{r['dongle_id']}|{r['log_id']}"
  return {"fullname": fullname, "log_id": fullname.split("|")[-1], "start": start / 1000, "end": end / 1000,
          "segs": {int(n): (s / 1000, e / 1000) for n, s, e in zip(nums, starts, ends, strict=False)},
          "branch": r.get("git_branch"), "commit": (r.get("git_commit") or "")[:8], "km": r.get("distance") or r.get("length")}


# ---------- auth / device ----------

def load_token():
  try:
    with open(AUTH_FILE) as f:
      return json.load(f)["access_token"]
  except (OSError, ValueError, KeyError):
    return None


def save_json(path, obj):
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    json.dump(obj, f)
  os.chmod(tmp, 0o600)
  os.replace(tmp, path)


def pick_dongle(api, wanted=None):
  if wanted:
    return wanted
  try:
    with open(STATE_FILE) as f:
      d = json.load(f).get("dongle_id")
      if d:
        return d
  except (OSError, ValueError):
    pass
  devs = api.devices()
  if not devs:
    raise ConnectError("no devices on this comma account: pair the comma in Connect first")
  if len(devs) > 1:
    names = ", ".join(f"{d['dongle_id']} ({d.get('alias') or d.get('device_type')})" for d in devs)
    raise ConnectError(f"several devices on this account, pass --dongle one of: {names}")
  save_json(STATE_FILE, {"dongle_id": devs[0]["dongle_id"]})
  return devs[0]["dongle_id"]


# ---------- time and segment parsing ----------

def wall_now():
  return time.time()  # noqa: TID251  # wall clock: drive times are UTC timestamps


def local_tz(name=None):
  name = name or os.getenv("TZ")
  if not name:
    try:
      with open("/etc/timezone") as f:
        name = f.read().strip()
    except OSError:
      name = None
  try:
    return ZoneInfo(name) if name else dt.datetime.now().astimezone().tzinfo
  except Exception:
    return dt.datetime.now().astimezone().tzinfo


def parse_time(text, tz, now=None):
  """UTC seconds for: 'now', '10m ago' / '-10m' / '2h ago' / '90s ago', 'HH:MM[:SS]' (today, or yesterday if that's
  in the future), 'YYYY-MM-DD HH:MM[:SS]', ISO 8601 with an offset, or a bare unix time."""
  now = wall_now() if now is None else now
  t = text.strip().lower()
  if t == "now":
    return now
  m = re.fullmatch(r"-?\s*(\d+(?:\.\d+)?)\s*(s|sec|secs|m|min|mins|h|hr|hrs|d|day|days)\s*(ago)?", t)
  if m and (t.startswith("-") or m.group(3)):
    mult = {"s": 1, "m": 60, "h": 3600, "d": 86400}[m.group(2)[0]]
    return now - float(m.group(1)) * mult
  if re.fullmatch(r"\d{9,11}(\.\d+)?", t):
    return float(t)
  m = re.fullmatch(r"(\d{1,2}):(\d{2})(?::(\d{2}))?\s*(am|pm)?", t)
  if m:
    h, mi, s = int(m.group(1)), int(m.group(2)), int(m.group(3) or 0)
    if m.group(4):
      h = h % 12 + (12 if m.group(4) == "pm" else 0)
    today = dt.datetime.fromtimestamp(now, tz)
    d = today.replace(hour=h, minute=mi, second=s, microsecond=0)
    if d.timestamp() > now + 60:
      d -= dt.timedelta(days=1)
    return d.timestamp()
  try:
    d = dt.datetime.fromisoformat(text.strip().replace(" ", "T", 1) if re.match(r"\d{4}-\d{2}-\d{2} ", text.strip()) else text.strip())
  except ValueError:
    raise ConnectError(f"can't read the time {text!r}") from None
  if d.tzinfo is None:
    d = d.replace(tzinfo=tz)
  return d.timestamp()


def parse_segs(spec, available):
  """'all', 'N', 'A-B', 'A,B,C', 'lastK', 'firstK' -> sorted segment numbers (limited to the available ones)."""
  avail = sorted(available)
  spec = (spec or "all").replace(" ", "").lower()
  if spec == "all":
    return avail
  m = re.fullmatch(r"(last|first)(\d+)", spec)
  if m:
    k = int(m.group(2))
    return avail[-k:] if m.group(1) == "last" else avail[:k]
  out = set()
  for part in spec.split(","):
    if re.fullmatch(r"\d+-\d+", part):
      a, b = map(int, part.split("-"))
      out.update(range(a, b + 1))
    elif part.isdigit():
      out.add(int(part))
    else:
      raise ConnectError(f"can't read segments {spec!r} (use all, 3, 3-7, 2,5, last3, first2)")
  return sorted(out & set(avail)) if avail else sorted(out)


def fmt(ts, tz):
  return dt.datetime.fromtimestamp(ts, tz).strftime("%a %b %d %H:%M:%S")


def seg_at(route, ts):
  """The segment containing ts, else the nearest (None if the route has none)."""
  for n, (s, e) in route["segs"].items():
    if s <= ts < e:
      return n
  if not route["segs"]:
    return None
  return min(route["segs"], key=lambda n: min(abs(route["segs"][n][0] - ts), abs(route["segs"][n][1] - ts)))


# ---------- device listing ----------

def device_segments(api, dongle, log_id=None):
  """{log_id: {seg: set(file names)}} from the comma's own data directory."""
  files = api.rpc(dongle, "listDataDirectory", {"prefix": f"{log_id}--" if log_id else ""}, timeout=60) or []
  out = {}
  for f in files:
    m = DEVICE_FILE.match(f)
    if m:
      out.setdefault(m["log_id"], {}).setdefault(int(m["seg"]), set()).add(m["name"])
  return out


def route_order(log_id):
  """Sort key: v2 ids by their counter, old date ids by date."""
  return (1, int(log_id[:8], 16)) if re.match(r"[0-9a-f]{8}--", log_id) else (0, log_id)


# ---------- resolve what to fetch ----------

def resolve(api, dongle, a, tz, now=None):
  """-> (log_id, fullname, [segs], notes)"""
  now = wall_now() if now is None else now
  notes = []
  if a.route:
    m = LOG_ID.search(a.route)
    if not m:
      raise ConnectError(f"can't read the route {a.route!r}")
    log_id = m.group(0)
    route = None
    try:
      route = parse_route(api.get(f"v1/route/{dongle}|{log_id}"))
    except ConnectError:
      notes.append("route not in the cloud yet; using the comma's own segment list")
    avail = route["segs"].keys() if route else (device_segments(api, dongle, log_id).get(log_id, {}).keys())
    return log_id, f"{dongle}|{log_id}", parse_segs(a.segs, avail), notes

  if a.latest:
    routes = api.routes(dongle, (now - 14 * 86400) * 1000, (now + 3600) * 1000)
    cloud = routes[-1] if routes else None
    try:
      dev = device_segments(api, dongle)
    except Offline:
      dev = {}
      notes.append("comma offline: latest drive taken from the cloud list")
    newest_dev = max(dev, key=route_order) if dev else None
    if newest_dev and (not cloud or route_order(newest_dev) > route_order(cloud["log_id"])):
      notes.append("the newest drive on the comma isn't in the cloud list yet")
      return newest_dev, f"{dongle}|{newest_dev}", parse_segs(a.segs, dev[newest_dev].keys()), notes
    if not cloud:
      raise ConnectError("no drives in the last 14 days")
    avail = set(cloud["segs"]) | set(dev.get(cloud["log_id"], {}).keys())
    return cloud["log_id"], cloud["fullname"], parse_segs(a.segs, avail), notes

  if a.at or a.frm:
    t0 = parse_time(a.at or a.frm, tz, now)
    t1 = parse_time(a.to, tz, now) if a.to else t0
    if t1 < t0:
      t0, t1 = t1, t0
    routes = api.routes(dongle, (t0 - 6 * 3600) * 1000, (t1 + 6 * 3600) * 1000)
    hit = [r for r in routes if r["start"] - 30 <= t1 and r["end"] + 90 >= t0]
    if not hit and routes and routes[-1]["end"] <= t0 and t0 - routes[-1]["end"] < 3 * 3600:
      # maybe the latest drive is still going (or its last qlogs aren't processed): the comma knows how far it got
      last = routes[-1]
      try:
        dev = device_segments(api, dongle)
      except Offline:
        dev = {}
      newer = [lid for lid in dev if route_order(lid) > route_order(last["log_id"])]
      dev_last = max(dev.get(last["log_id"], {0: None}))
      est = max(last["segs"]) + int((t0 - last["segs"][max(last["segs"])][0]) // SEG_S)
      if not newer and dev_last > max(last["segs"]) and est <= dev_last + 1:
        hit = [last]
      elif newer:
        notes.append(f"the comma has a newer drive the cloud hasn't timed yet ({max(newer, key=route_order)}): try --latest")
    if not hit:
      near = min(routes, key=lambda r: min(abs(r["start"] - t0), abs(r["end"] - t0)), default=None)
      hint = f"; nearest drive {near['log_id']} {fmt(near['start'], tz)} - {fmt(near['end'], tz)}" if near else ""
      raise ConnectError(f"no drive at {fmt(t0, tz)}{hint}" + "".join(f"; {n}" for n in notes))
    if len(hit) > 1:
      notes.append("several drives in that window, taking the first: " + ", ".join(r["log_id"] for r in hit))
    r = hit[0]
    known = list(r["segs"])
    if a.at:
      n = seg_at(r, t0)
      last_s, last_e = r["segs"][max(known)]
      if t0 >= last_e:
        # the cloud only knows segments whose qlog it has processed; a drive still going is further along
        n = max(known) + int((t0 - last_s) // SEG_S)
        notes.append(f"{fmt(t0, tz)} is past the last segment the cloud knows (--{max(known)}); estimated --{n}")
      lo, hi = max(0, n - a.around), n + a.around
    else:
      inside = [n for n, (s, e) in r["segs"].items() if s < t1 and e > t0]
      lo, hi = (min(inside), max(inside)) if inside else (seg_at(r, t0), seg_at(r, t1))
    segs = list(range(lo, hi + 1))
    return r["log_id"], r["fullname"], segs, notes

  raise ConnectError("say what to fetch: --latest, --route, --at or --from/--to")


# ---------- upload and download ----------

def cloud_rlogs(api, fullname, qlog=False):
  """{seg: url} of the rlogs (or qlogs) already in the cloud."""
  files = api.route_files(fullname)
  out = {}
  for url in files.get("qlogs" if qlog else "logs", []):
    m = re.search(r"/(\d+)/[qr]log(\.\w+)?(\?|$)", url)
    if m:
      out[int(m.group(1))] = url
  return out


def request_uploads(api, dongle, log_id, segs, qlog, allow_cellular, say):
  """Ask the comma to upload the given segments' logs. -> {seg: reason} for the ones it can't."""
  name = "qlog" if qlog else "rlog"
  dev = device_segments(api, dongle, log_id).get(log_id, {})
  skip, paths = {}, []
  for n in segs:
    names = dev.get(n)
    if names is None:
      skip[n] = "not on the comma (deleted, or not recorded)"
    elif f"{name}.lock" in names or "rlog.lock" in names:
      skip[n] = "still being recorded"
    elif not names & {name, f"{name}.zst", f"{name}.bz2"}:
      skip[n] = f"no {name} on the comma"
    else:
      paths.append(f"{log_id}--{n}/{name}.zst")
  if not paths:
    return skip
  urls = api.upload_urls(dongle, paths)
  files = [{"fn": p, "url": u["url"], "headers": u.get("headers", {}), "allow_cellular": allow_cellular, "priority": 0}
           for p, u in zip(paths, urls, strict=True)]
  resp = api.rpc(dongle, "uploadFilesToUrls", {"files_data": files}) or {}
  for fn in resp.get("failed", []):
    skip[int(DEVICE_FILE.match(fn)["seg"])] = "the comma couldn't find the file"
  say(f"asked the comma to upload {len(paths) - len(resp.get('failed', []))} {name}(s) "
      f"({'any connection' if allow_cellular else 'Wi-Fi only'})")
  return skip


def download(url, dest, session=None):
  os.makedirs(os.path.dirname(dest), exist_ok=True)
  tmp = dest + ".part"
  s = session or requests
  with s.get(url, stream=True, timeout=60) as r:
    r.raise_for_status()
    with open(tmp, "wb") as f:
      for chunk in r.iter_content(1 << 20):
        f.write(chunk)
  if url.split("?")[0].endswith(".bz2"):  # old drives: the tools read .zst or plain
    import bz2
    plain = dest[:-len(".zst")] if dest.endswith(".zst") else dest
    with open(tmp, "rb") as f, open(plain, "wb") as g:
      g.write(bz2.decompress(f.read()))
    os.unlink(tmp)
    return plain
  os.replace(tmp, dest)
  return dest


def fetch(api, dongle, log_id, fullname, segs, a, say=print, sleep=time.sleep, clock=time.monotonic):
  name = "qlog" if a.qlog else "rlog"
  out = {}
  todo = []
  for n in segs:
    d = os.path.join(a.out, f"{log_id}--{n}")
    have = [p for p in (os.path.join(d, f"{name}.zst"), os.path.join(d, name)) if os.path.isfile(p) and os.path.getsize(p) > 0]
    if have and not a.force:
      out[n] = d
    else:
      todo.append(n)
  if out:
    say(f"already on this PC: {', '.join(f'--{n}' for n in sorted(out))}")
  if not todo:
    return out, {}

  cloud = cloud_rlogs(api, fullname, a.qlog)
  missing = [n for n in todo if n not in cloud]
  skip = {}
  if missing and not a.no_upload:
    try:
      skip = request_uploads(api, dongle, log_id, missing, a.qlog, not a.wifi_only, say)
    except Offline as e:
      say(f"the comma is offline ({e}): only segments already in the cloud can be fetched")
      skip = dict.fromkeys(missing, "comma offline")
  elif missing:
    skip = dict.fromkeys(missing, "not in the cloud (--no-upload)")

  waiting = [n for n in missing if n not in skip]
  deadline = clock() + a.wait
  last_say = 0.0
  while waiting and clock() < deadline:
    sleep(5)
    cloud = cloud_rlogs(api, fullname, a.qlog)
    waiting = [n for n in waiting if n not in cloud]
    if waiting and clock() - last_say > 30:
      last_say = clock()
      try:
        q = api.rpc(dongle, "listUploadQueue") or []
        mine = [i for i in q if log_id in i.get("path", "")]
        cur = [i for i in mine if i.get("current")]
        prog = f", uploading {os.path.basename(os.path.dirname(cur[0]['path']))} {cur[0].get('progress', 0) * 100:.0f}%" \
          + (f" (try {cur[0]['retry_count'] + 1})" if cur[0].get("retry_count") else "") \
          if cur else ""
        say(f"waiting on {len(waiting)} upload(s): {len(mine)} in the comma's queue{prog}")
        if not mine:
          sleep(10)  # the queue empties a moment before the cloud lists the file
      except Offline:
        say(f"waiting on {len(waiting)} upload(s): the comma dropped offline, it resumes when it's back")
  for n in waiting:
    skip[n] = f"upload not finished after {a.wait:.0f} s (run the same fetch again later)"

  for n in todo:
    if n in cloud and n not in skip:
      dest = os.path.join(a.out, f"{log_id}--{n}", f"{name}.zst")
      try:
        path = download(cloud[n], dest, api.dl)
      except requests.RequestException as e:
        skip[n] = f"download failed ({e.__class__.__name__}: {str(e)[:120]})"
        continue
      out[n] = os.path.dirname(path)
      say(f"downloaded --{n} ({os.path.getsize(path) / 1e6:.1f} MB)")
  return out, skip


# ---------- find the comma on the home network ----------

SSH_CONFIG = os.path.expanduser("~/.ssh/config")


def ssh_host_ip(host="comma", path=SSH_CONFIG):
  """The HostName of `Host <host>` in the ssh config, or None."""
  try:
    lines = open(path).read().splitlines()
  except OSError:
    return None
  inside = False
  for ln in lines:
    w = ln.split()
    if w and w[0].lower() == "host":
      inside = host in w[1:]
    elif inside and len(w) >= 2 and w[0].lower() == "hostname":
      return w[1]
  return None


def set_ssh_host_ip(text, ip, host="comma"):
  """The ssh config text with `Host <host>`'s HostName set to ip (the block is added if missing)."""
  lines = text.splitlines()
  start = next((i for i, ln in enumerate(lines) if ln.split()[:1] and ln.split()[0].lower() == "host" and host in ln.split()[1:]), None)
  if start is None:
    block = [f"Host {host}", f"  HostName {ip}", "  User comma", "  StrictHostKeyChecking accept-new", "  ConnectTimeout 5"]
    return "\n".join(lines + ([""] if lines and lines[-1].strip() else []) + block) + "\n"
  end = next((i for i in range(start + 1, len(lines)) if lines[i].split()[:1] and lines[i].split()[0].lower() in ("host", "match")),
             len(lines))
  for i in range(start + 1, end):
    if lines[i].split()[:1] and lines[i].split()[0].lower() == "hostname":
      lines[i] = re.sub(r"(?i)(hostname\s+)\S+", lambda m: m.group(1) + ip, lines[i])
      break
  else:
    lines.insert(start + 1, f"  HostName {ip}")
  return "\n".join(lines) + "\n"


def subnet_hosts(subnet):
  import ipaddress
  net = ipaddress.ip_network(subnet, strict=False)
  if net.num_addresses > 1024:
    raise ConnectError(f"{subnet} is too big to scan; give a /22 or smaller")
  return [str(h) for h in net.hosts()]


def ssh_hosts(ips, port=22, timeout=0.8):
  """IPs answering with an SSH banner."""
  import concurrent.futures
  import socket

  def probe(ip):
    try:
      with socket.create_connection((ip, port), timeout=timeout) as s:
        s.settimeout(1.5)
        return ip if s.recv(8).startswith(b"SSH-") else None
    except OSError:
      return None
  with concurrent.futures.ThreadPoolExecutor(128) as ex:
    return [ip for ip in ex.map(probe, ips) if ip]


def comma_dongle_at(ip, timeout=8):
  """The dongle id the host at ip reports over ssh as user comma, or None (not a comma, or the key isn't accepted).
  Unknown hosts get only the public key offered; nothing is written to known_hosts here."""
  import subprocess
  try:
    r = subprocess.run(["ssh", "-F", "none", "-o", "BatchMode=yes", "-o", f"ConnectTimeout={timeout}", "-o", "StrictHostKeyChecking=no",
                        "-o", "UserKnownHostsFile=/dev/null", "-o", "LogLevel=ERROR", f"comma@{ip}", "cat /data/params/d/DongleId"],
                       capture_output=True, text=True, timeout=timeout + 5, check=False)
  except (OSError, subprocess.TimeoutExpired):
    return None
  out = r.stdout.strip()
  return out if r.returncode == 0 and re.fullmatch(r"[0-9a-f]{16}", out) else None


def trust_host_key(ip):
  """Replace known_hosts' entry for ip with the key it serves now (it was just verified as the comma)."""
  import subprocess
  kh = os.path.expanduser("~/.ssh/known_hosts")
  subprocess.run(["ssh-keygen", "-R", ip, "-f", kh], capture_output=True, check=False)
  keys = subprocess.run(["ssh-keyscan", "-T", "5", ip], capture_output=True, text=True, check=False).stdout
  if keys.strip():
    with open(kh, "a") as f:
      f.write(keys if keys.endswith("\n") else keys + "\n")


def find_comma(dongle, subnets, current=None, say=print, scan=ssh_hosts, ident=comma_dongle_at):
  """IP of the comma with this dongle id on the given subnets (the current address is tried first), or None."""
  if current and ident(current) == dongle:
    return current
  for subnet in subnets:
    hosts = scan(subnet_hosts(subnet))
    say(f"{subnet}: ssh answers at {', '.join(hosts) or 'no address'}")
    for ip in hosts:
      if ip != current and ident(ip) == dongle:
        return ip
  return None


def cmd_find(a, api, dongle, tz):
  current = ssh_host_ip()
  subnets = a.subnet or [re.sub(r"\.\d+$", ".0/24", current) if current and re.fullmatch(r"(\d+\.){3}\d+", current)
                         else "192.168.1.0/24"]
  try:
    net = api.rpc(dongle, "getNetworkType", timeout=15)
    say_net = {0: "no network", 1: "Wi-Fi", 2: "2G", 3: "3G", 4: "LTE", 5: "5G", 6: "ethernet"}.get(net, str(net))
    print(f"the comma is online on {say_net}")
  except Offline:
    print("the comma is offline in comma connect (asleep, or no network); scanning anyway")
  ip = find_comma(dongle, subnets, current)
  if not ip:
    print(f"error: no comma {dongle} reachable over ssh on {', '.join(subnets)}. It may be off or asleep, on another "
          "network (try --subnet), or SSH may be off (comma: Settings > Developer > Enable SSH).", file=sys.stderr)
    return 1
  if ip == current:
    print(f"the comma is at {ip}; `ssh comma` already points there")
    return 0
  if a.no_save:
    print(f"the comma is at {ip} (ssh config not changed)")
    return 0
  try:
    text = open(SSH_CONFIG).read()
  except OSError:
    text = ""
  if text:
    with open(SSH_CONFIG + ".bak", "w") as f:
      f.write(text)
  os.makedirs(os.path.dirname(SSH_CONFIG), mode=0o700, exist_ok=True)
  with open(SSH_CONFIG, "w") as f:
    f.write(set_ssh_host_ip(text, ip))
  os.chmod(SSH_CONFIG, 0o600)
  trust_host_key(ip)
  print(f"the comma is at {ip} (was {current or 'not set'}); `ssh comma` now points there")
  return 0


# ---------- commands ----------

def cmd_login(a):
  if a.jwt:
    save_json(AUTH_FILE, {"access_token": a.jwt})
  else:
    import subprocess
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([REPO, os.path.join(REPO, "openpilot")]))
    r = subprocess.run([sys.executable, "-m", "openpilot.tools.lib.auth", a.method], env=env, check=False)
    if r.returncode:
      raise ConnectError("sign-in failed; alternatively: python connect.py login --jwt <token from https://jwt.comma.ai>")
  api = Connect(load_token())
  me = api.get("v1/me")
  devs = api.devices()
  print(f"signed in as {me.get('email') or me.get('username') or me.get('id')}; devices: "
        + ", ".join(f"{d['dongle_id']} ({d.get('alias') or d.get('device_type')})" for d in devs))


def cmd_drives(a, api, dongle, tz):
  now = wall_now()
  if a.date:
    day = dt.datetime.fromisoformat(a.date).replace(tzinfo=tz)
    t0, t1 = day.timestamp(), (day + dt.timedelta(days=1)).timestamp()
  else:
    t0 = parse_time(a.since if re.search(r"ago|^-", a.since) else f"{a.since} ago", tz, now)
    t1 = now + 3600
  routes = api.routes(dongle, t0 * 1000, t1 * 1000)
  for r in routes:
    km = f" {r['km'] * 1.609:.1f} km" if isinstance(r["km"], int | float) and r["km"] else ""
    print(f"{r['log_id']}  {fmt(r['start'], tz)} - {dt.datetime.fromtimestamp(r['end'], tz):%H:%M:%S}  "
          f"{(r['end'] - r['start']) / 60:.0f} min  segs 0-{max(r['segs'], default=0)}{km}  {r['branch'] or ''} {r['commit']}")
  if not routes:
    print("no drives in that window")
  if a.device:
    try:
      dev = device_segments(api, dongle)
      print("\non the comma now (newest last):")
      for lid in sorted(dev, key=route_order)[-a.device:]:
        segs = dev[lid]
        rec = " (recording)" if any("rlog.lock" in v for v in segs.values()) else ""
        print(f"{lid}  segs {min(segs)}-{max(segs)}{rec}")
    except Offline as e:
      print(f"\nthe comma is offline ({e})")


def cmd_fetch(a, api, dongle, tz):
  log_id, fullname, segs, notes = resolve(api, dongle, a, tz)
  for n in notes:
    print("note:", n)
  if not segs:
    raise ConnectError("no segments match")
  limit = a.max_segs or (300 if a.qlog else 30)
  if len(segs) > limit:
    raise ConnectError(f"{len(segs)} segments asked (over --max-segs {limit}); narrow it or raise --max-segs")
  print(f"drive {log_id}: segments {', '.join(f'--{n}' for n in segs)}")
  got, skip = fetch(api, dongle, log_id, fullname, segs, a)
  for n in sorted(skip):
    print(f"skipped --{n}: {skip[n]}")
  print("FOLDERS:")
  for n in sorted(got):
    print(got[n])
  if not a.qlog and not getattr(a, "no_tuner", False) and start_tuner([got[n] for n in sorted(got)]):
    print("tuner: parsing these and writing a turn report in the background (~/fmpilot_tuner/reports/LATEST.md)")
  return 0 if got else 1


TUNER_HOOK = os.path.expanduser("~/fmpilot_tuner/fmtuner/on_fetch.py")


def start_tuner(folders, hook=TUNER_HOOK, popen=None):
  """Hand fresh rlog folders to the local FMPilot Tuner, if it's on this PC: it parses them and writes a turn report
  (~/fmpilot_tuner/reports/LATEST.md). Detached and niced, so fetch returns at once. -> True if started."""
  if not folders or not os.path.isfile(hook):
    return False
  import subprocess
  py = os.path.join(os.path.dirname(os.path.dirname(hook)), ".venv", "bin", "python")
  (popen or subprocess.Popen)([py if os.path.isfile(py) else sys.executable, hook, *folders], stdin=subprocess.DEVNULL,
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
  return True


def tailscale_status(api, dongle):
  """The comma's fmTailscaleStatus through athena (free, no prime): state, login link, tailnet IP."""
  try:
    msg = api.rpc(dongle, "getMessage", {"service": "fmTailscaleStatus", "timeout": 4000}, timeout=20) or {}
  except (ConnectError, Offline) as e:
    if "TimeoutError" in str(e):  # athena answered: nothing published fmTailscaleStatus (setting off or old build)
      return None
    raise
  return msg.get("fmTailscaleStatus") or None


def cmd_tailscale(a, api, dongle, tz):
  st = tailscale_status(api, dongle)
  if st is None:
    print("The comma is online but not running Tailscale: turn on Sunnylink > Developer > Tailscale Remote SSH "
          "(and update to an FM Pilot build that has it).")
    return 1
  for k in ("state", "hostname", "ip", "version", "error"):
    if st.get(k):
      print(f"{k}: {st[k]}")
  if st.get("authUrl"):
    print(f"login link: {st['authUrl']}")
    print("Open it on your phone and approve the comma.")
  return 0


def main(argv=None):
  p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
  p.add_argument("--dongle", help="device id (only needed with several devices on the account)")
  p.add_argument("--tz", help="time zone for times you type and print (default: this PC's)")
  sub = p.add_subparsers(dest="cmd", required=True)

  lg = sub.add_parser("login", help="sign in to comma connect")
  lg.add_argument("method", nargs="?", default="google", choices=["google", "github", "apple"])
  lg.add_argument("--jwt", help="a token from https://jwt.comma.ai instead of the browser sign-in")

  dr = sub.add_parser("drives", help="list drives")
  dr.add_argument("--since", default="2d", help="how far back, e.g. 6h, 2d (default 2d)")
  dr.add_argument("--date", help="one local day, YYYY-MM-DD")
  dr.add_argument("--device", type=int, nargs="?", const=5, default=0,
                  help="also list the newest N routes on the comma itself (default 5)")

  fd = sub.add_parser("find", help="find the comma on the home network and point `ssh comma` at it")
  fd.add_argument("--subnet", action="append", help="network to scan, e.g. 192.168.1.0/24 (default: the /24 of `ssh comma`)")
  fd.add_argument("--no-save", action="store_true", help="only print the address, don't change ~/.ssh/config")

  sub.add_parser("tailscale", help="the comma's Tailscale state and login link (Tailscale Remote SSH)")

  f = sub.add_parser("fetch", help="upload if needed and download rlogs")
  g = f.add_mutually_exclusive_group(required=True)
  g.add_argument("--latest", action="store_true", help="the most recent drive")
  g.add_argument("--route", help="route id, e.g. 000001a3--c20ba54385 (a Connect URL or dongle|route works too)")
  g.add_argument("--at", help="the segment at this time, e.g. '10m ago', '14:05', '2026-11-28 14:05'")
  g.add_argument("--from", dest="frm", help="start of a time window (with --to)")
  f.add_argument("--to", help="end of the time window (default: same as --from)")
  f.add_argument("--around", type=int, default=0, help="with --at: also N segments before and after")
  f.add_argument("--segs", help="with --latest/--route: all, 3, 3-7, 2,5, last3, first2 (default all)")
  f.add_argument("--qlog", action="store_true", help="qlogs instead of rlogs (small, lower rate)")
  f.add_argument("--out", default=OUT_DIR, help=f"where to put <route>--<n>/ folders (default {OUT_DIR})")
  f.add_argument("--wait", type=float, default=900, help="seconds to wait for uploads (default 900)")
  f.add_argument("--wifi-only", action="store_true", help="let the comma upload only on unmetered Wi-Fi")
  f.add_argument("--no-upload", action="store_true", help="only download what is already in the cloud")
  f.add_argument("--force", action="store_true", help="download again even if the folder already has the log")
  f.add_argument("--max-segs", type=int, help="refuse more segments than this (default 30 rlogs, 300 qlogs)")
  f.add_argument("--no-tuner", action="store_true", help="don't hand the logs to ~/fmpilot_tuner (turn report)")

  a = p.parse_args(argv)
  try:
    if a.cmd == "login":
      return cmd_login(a) or 0
    token = load_token()
    if not token:
      raise ConnectError("not signed in: run `python connect.py login` first")
    api = Connect(token)
    dongle = pick_dongle(api, a.dongle)
    tz = local_tz(a.tz)
    return {"drives": cmd_drives, "fetch": cmd_fetch, "find": cmd_find, "tailscale": cmd_tailscale}[a.cmd](a, api, dongle, tz) or 0
  except (ConnectError, Offline) as e:
    print(f"error: {e}", file=sys.stderr)
    return 2


if __name__ == "__main__":
  sys.exit(main())
