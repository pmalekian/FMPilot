"""connect.py against a fake comma API and athena (no network).

run: cd tools/fm && python -m pytest tests
"""
import argparse
import datetime as dt
import os
import sys
from zoneinfo import ZoneInfo

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import connect

TZ = ZoneInfo("America/Chicago")
DONGLE = "0123456789abcdef"
LOG_A = "000001a3--c20ba54385"
LOG_B = "000001a4--d31cb65496"
T_A = dt.datetime(2026, 11, 28, 13, 0, tzinfo=TZ).timestamp()  # drive A: 13:00, 10 segments
T_B = dt.datetime(2026, 11, 28, 15, 0, tzinfo=TZ).timestamp()  # drive B: 15:00, 5 segments in the cloud so far


def route(log_id, t0, nseg):
  return {"fullname": f"{DONGLE}|{log_id}", "start_time_utc_millis": t0 * 1000, "end_time_utc_millis": (t0 + nseg * 60) * 1000,
          "segment_numbers": list(range(nseg)), "segment_start_times": [(t0 + n * 60) * 1000 for n in range(nseg)],
          "segment_end_times": [(t0 + n * 60 + 60) * 1000 for n in range(nseg)], "git_branch": "fm-dev-sync",
          "git_commit": "c9a814ce8aa", "distance": 3.2}


class Resp:
  def __init__(self, data):
    self.data = data

  def __enter__(self):
    return self

  def __exit__(self, *a):
    return False

  def raise_for_status(self):
    pass

  def iter_content(self, n):
    yield self.data


class FakeSession:
  def get(self, url, **kw):
    return Resp(b"\x28\xb5\x2f\xfd" + url.encode())


class FakeApi:
  """Cloud has rlogs for drive A segments in `cloud`; the comma holds `device`; uploads land after `upload_polls` polls."""

  def __init__(self, online=True, upload_polls=1):
    self.s = None  # the API session must not be used for downloads
    self.dl = FakeSession()
    self.online = online
    self.cloud = {LOG_A: {0, 1, 2}, LOG_B: set()}
    self.device = {LOG_A: {n: {"rlog.zst", "qlog.zst"} for n in range(10)},
                   LOG_B: {n: {"rlog.zst", "qlog.zst"} for n in range(8)}}
    self.device[LOG_B][7].add("rlog.lock")  # drive B still recording its segment 7
    self.routes_list = [route(LOG_A, T_A, 10), route(LOG_B, T_B, 5)]
    self.pending = {}
    self.upload_polls = upload_polls
    self.calls = []

  def devices(self):
    return [{"dongle_id": DONGLE, "alias": "R1S"}]

  def routes(self, dongle, start_ms, end_ms):
    return sorted((connect.parse_route(r) for r in self.routes_list
                   if r["end_time_utc_millis"] >= start_ms and r["start_time_utc_millis"] <= end_ms), key=lambda r: r["start"])

  def get(self, path, **params):
    lid = path.split("|")[-1]
    for r in self.routes_list:
      if r["fullname"].endswith(lid):
        return r
    raise connect.ConnectError("404: not found")

  def route_files(self, fullname):
    lid = fullname.split("|")[-1]
    for key, polls in list(self.pending.items()):
      self.pending[key] = polls - 1
      if polls - 1 <= 0:
        self.cloud[key[0]].add(key[1])
        del self.pending[key]
    return {"logs": [f"https://blob/{DONGLE}/{lid}/{n}/rlog.zst?sig=x" for n in sorted(self.cloud.get(lid, ()))], "qlogs": []}

  def upload_urls(self, dongle, paths):
    return [{"url": f"https://up/{p}?sas=1", "headers": {"x-ms-blob-type": "BlockBlob"}} for p in paths]

  def rpc(self, dongle, method, params=None, timeout=30):
    self.calls.append((method, params))
    if not self.online:
      raise connect.Offline("Device not connected")
    if method == "listDataDirectory":
      pre = params.get("prefix", "")
      return [f"{lid}--{n}/{f}" for lid, segs in self.device.items() for n, fs in segs.items() for f in fs
              if f"{lid}--{n}/{f}".startswith(pre)]
    if method == "uploadFilesToUrls":
      for fd in params["files_data"]:
        m = connect.DEVICE_FILE.match(fd["fn"])
        self.pending[(m["log_id"], int(m["seg"]))] = self.upload_polls
      return {"enqueued": len(params["files_data"]), "items": []}
    if method == "listUploadQueue":
      return [{"path": f"/data/media/0/realdata/{k[0]}--{k[1]}/rlog.zst", "current": True, "progress": 0.5} for k in self.pending]
    raise AssertionError(method)


def args(tmp_path, **kw):
  base = {"route": None, "latest": False, "at": None, "frm": None, "to": None, "around": 0, "segs": None, "qlog": False,
          "out": str(tmp_path), "wait": 120, "wifi_only": False, "no_upload": False, "force": False, "max_segs": 30}
  return argparse.Namespace(**(base | kw))


def run_fetch(api, a):
  log_id, fullname, segs, notes = connect.resolve(api, DONGLE, a, TZ, now=T_B + 10 * 60)
  clock = iter(range(0, 10_000, 5))
  got, skip = connect.fetch(api, DONGLE, log_id, fullname, segs, a, say=lambda *_: None, sleep=lambda s: None,
                            clock=lambda: next(clock))
  return log_id, segs, notes, got, skip


def test_parse_time():
  now = dt.datetime(2026, 11, 28, 15, 10, tzinfo=TZ).timestamp()
  assert connect.parse_time("10m ago", TZ, now) == now - 600
  assert connect.parse_time("-2h", TZ, now) == now - 7200
  assert connect.parse_time("14:05", TZ, now) == dt.datetime(2026, 11, 28, 14, 5, tzinfo=TZ).timestamp()
  assert connect.parse_time("2:05 pm", TZ, now) == dt.datetime(2026, 11, 28, 14, 5, tzinfo=TZ).timestamp()
  assert connect.parse_time("23:30", TZ, now) == dt.datetime(2026, 11, 27, 23, 30, tzinfo=TZ).timestamp()  # yesterday
  assert connect.parse_time("2026-11-27 09:15", TZ, now) == dt.datetime(2026, 11, 27, 9, 15, tzinfo=TZ).timestamp()
  assert connect.parse_time("2026-11-27T09:15:00+00:00", TZ, now) == dt.datetime(2026, 11, 27, 9, 15, tzinfo=dt.UTC).timestamp()
  with pytest.raises(connect.ConnectError):
    connect.parse_time("yesterday-ish", TZ, now)


def test_parse_segs():
  avail = range(10)
  assert connect.parse_segs(None, avail) == list(range(10))
  assert connect.parse_segs("3-5", avail) == [3, 4, 5]
  assert connect.parse_segs("2,7", avail) == [2, 7]
  assert connect.parse_segs("last3", avail) == [7, 8, 9]
  assert connect.parse_segs("first2", avail) == [0, 1]
  assert connect.parse_segs("8-12", avail) == [8, 9]


def test_at_time_with_around(tmp_path):
  api = FakeApi()
  a = args(tmp_path, at="2026-11-28 13:04:30", around=1)
  log_id, segs, notes, got, skip = run_fetch(api, a)
  assert (log_id, segs, skip) == (LOG_A, [3, 4, 5], {})
  assert sorted(got) == [3, 4, 5]
  assert open(os.path.join(tmp_path, f"{LOG_A}--4", "rlog.zst"), "rb").read().startswith(b"\x28\xb5\x2f\xfd")
  up = [p for m, p in api.calls if m == "uploadFilesToUrls"][0]["files_data"]
  assert [f["fn"] for f in up] == [f"{LOG_A}--{n}/rlog.zst" for n in (3, 4, 5)]
  assert all(f["allow_cellular"] for f in up)


def test_segments_in_cloud_need_no_upload(tmp_path):
  api = FakeApi(online=False)
  log_id, segs, notes, got, skip = run_fetch(api, args(tmp_path, route=LOG_A, segs="1-2"))
  assert sorted(got) == [1, 2] and not skip
  assert not [m for m, _ in api.calls if m == "uploadFilesToUrls"]


def test_offline_reports_missing(tmp_path):
  api = FakeApi(online=False)
  _, _, _, got, skip = run_fetch(api, args(tmp_path, route=LOG_A, segs="2-3"))
  assert sorted(got) == [2] and skip == {3: "comma offline"}


def test_latest_prefers_drive_on_device_and_skips_recording(tmp_path):
  api = FakeApi()
  api.routes_list = [route(LOG_A, T_A, 10)]  # drive B not processed by the cloud yet
  log_id, segs, notes, got, skip = run_fetch(api, args(tmp_path, latest=True, segs="last2"))
  assert log_id == LOG_B and segs == [6, 7]
  assert sorted(got) == [6] and skip[7] == "still being recorded"


def test_time_past_cloud_end_is_estimated(tmp_path):
  api = FakeApi()  # cloud knows drive B through --4 (15:05); asking 15:07:30 -> --7
  a = args(tmp_path, at="15:07:30")
  log_id, fullname, segs, notes = connect.resolve(api, DONGLE, a, TZ, now=T_B + 10 * 60)
  assert (log_id, segs) == (LOG_B, [7]) and "estimated" in notes[0]


def test_window_and_already_downloaded(tmp_path):
  api = FakeApi()
  d = os.path.join(tmp_path, f"{LOG_A}--5")
  os.makedirs(d)
  with open(os.path.join(d, "rlog.zst"), "wb") as f:
    f.write(b"x")
  log_id, segs, notes, got, skip = run_fetch(api, args(tmp_path, frm="13:04:10", to="13:06:20"))
  assert segs == [4, 5, 6] and sorted(got) == [4, 5, 6]
  up = [p for m, p in api.calls if m == "uploadFilesToUrls"][0]["files_data"]
  assert [f["fn"] for f in up] == [f"{LOG_A}--4/rlog.zst", f"{LOG_A}--6/rlog.zst"]


def test_upload_timeout(tmp_path):
  api = FakeApi(upload_polls=10_000)
  _, _, _, got, skip = run_fetch(api, args(tmp_path, route=LOG_A, segs="5", wait=60))
  assert not got and "not finished" in skip[5]


def test_no_drive_at_time(tmp_path):
  with pytest.raises(connect.ConnectError, match="no drive"):
    connect.resolve(FakeApi(), DONGLE, args(tmp_path, at="2026-11-28 08:00"), TZ, now=T_B)


def test_time_past_device_end_is_not_guessed(tmp_path):
  api = FakeApi()  # the comma has drive B through --7; 15:30 is well past it
  with pytest.raises(connect.ConnectError, match="no drive"):
    connect.resolve(api, DONGLE, args(tmp_path, at="15:30"), TZ, now=T_B + 40 * 60)


CONFIG = """Host other
  HostName 10.0.0.5

Host comma
  HostName 192.168.1.246
  User comma
  StrictHostKeyChecking accept-new
"""


def test_ssh_config_edit(tmp_path):
  p = tmp_path / "config"
  p.write_text(CONFIG)
  assert connect.ssh_host_ip("comma", str(p)) == "192.168.1.246"
  new = connect.set_ssh_host_ip(CONFIG, "192.168.1.77")
  assert "  HostName 192.168.1.77\n  User comma" in new and "HostName 10.0.0.5" in new and "246" not in new
  added = connect.set_ssh_host_ip("Host other\n  HostName 10.0.0.5\n", "192.168.1.77")
  assert added.endswith("Host comma\n  HostName 192.168.1.77\n  User comma\n  StrictHostKeyChecking accept-new\n  ConnectTimeout 5\n")
  assert connect.set_ssh_host_ip("Host comma\n  User comma\n", "1.2.3.4") == "Host comma\n  HostName 1.2.3.4\n  User comma\n"


def test_find_comma():
  ids = {"192.168.1.18": None, "192.168.1.30": "fedcba9876543210", "192.168.1.31": DONGLE}
  scans = []
  def scan(ips):
    scans.append(len(ips))
    return list(ids)
  def find(current):
    return connect.find_comma(DONGLE, ["192.168.1.0/24"], current, say=lambda *_: None, scan=scan, ident=ids.get)
  assert find("192.168.1.246") == "192.168.1.31" and scans == [254]
  scans.clear()
  assert find("192.168.1.31") == "192.168.1.31" and not scans  # still there: no scan
  ids["192.168.1.31"] = None
  assert find(None) is None


class TailscaleApi:
  def __init__(self, result=None, error=None):
    self.result, self.error, self.calls = result, error, []

  def rpc(self, dongle, method, params=None, timeout=30):
    self.calls.append((method, params))
    if self.error:
      raise self.error
    return self.result


def test_tailscale_login_link(capsys):
  api = TailscaleApi({"fmTailscaleStatus": {"state": "NeedsLogin", "authUrl": "https://login.tailscale.com/a/abc",
                                            "version": "1.104.7", "ip": "", "hostname": "", "error": ""}})
  assert connect.cmd_tailscale(None, api, DONGLE, None) == 0
  assert api.calls == [("getMessage", {"service": "fmTailscaleStatus", "timeout": 4000})]
  out = capsys.readouterr().out
  assert "login link: https://login.tailscale.com/a/abc" in out and "state: NeedsLogin" in out


def test_tailscale_not_running(capsys):
  for err in (connect.ConnectError("getMessage: {'data': {'type': 'TimeoutError'}}"), connect.Offline("{'type': 'TimeoutError'}")):
    assert connect.cmd_tailscale(None, TailscaleApi(error=err), DONGLE, None) == 1
    assert "Tailscale Remote SSH" in capsys.readouterr().out
  with pytest.raises(connect.Offline):
    connect.cmd_tailscale(None, TailscaleApi(error=connect.Offline("Device not connected")), DONGLE, None)


def test_start_tuner_runs_hook_detached(tmp_path):
  hook = tmp_path / "fmtuner" / "on_fetch.py"
  hook.parent.mkdir()
  hook.write_text("")
  calls = []
  assert connect.start_tuner(["/x/r--1", "/x/r--2"], hook=str(hook), popen=lambda cmd, **kw: calls.append((cmd, kw)))
  cmd, kw = calls[0]
  assert cmd[1:] == [str(hook), "/x/r--1", "/x/r--2"] and kw["start_new_session"]


def test_start_tuner_skips_without_tuner_or_folders(tmp_path):
  calls = []
  assert not connect.start_tuner(["/x/r--1"], hook=str(tmp_path / "missing.py"), popen=lambda *a, **k: calls.append(a))
  assert not connect.start_tuner([], hook=__file__, popen=lambda *a, **k: calls.append(a))
  assert not calls
