"""Shared helpers for the FM Pilot log tools: read an rlog/qlog (.zst or plain) with the fork's own cereal schema."""
import argparse
import glob
import json
import os
import re
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
for p in (REPO, os.path.join(REPO, "opendbc_repo")):
  if p not in sys.path:
    sys.path.insert(0, p)

import capnp
import numpy as np

SCHEMA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "schema")


def load_schema(name):
  """The cereal log schema of one FM Pilot branch line, kept under schema/<name> (log.capnp with its includes, and
  opendbc's car.capnp). A separate parser per schema, so two branches' files with the same capnp IDs can be loaded side
  by side."""
  base = os.path.join(SCHEMA_DIR, name)
  return capnp.SchemaParser().load(os.path.join(base, "cereal", "log.capnp"), imports=[os.path.join(base, "car")])


# drives recorded on fm-dev-nav-settle and the branches before it (FM fields appended to sunnypilot's structs)
log_old = load_schema("fm-dev-nav-settle")
# drives from fm-dev-sync on: the repo's own schema, FM's data in its own messages (fmControls, fmModel, ...)
log_new = capnp.SchemaParser().load(os.path.join(REPO, "openpilot", "cereal", "log.capnp"),
                                    imports=[os.path.join(REPO, "opendbc_repo", "opendbc", "car")])
log = log_old  # the tests write synthetic logs in the old layout with this

# FM-owned messages that only the fm-dev-sync layout has; one of them in a log means the new schema
NEW_FM_MSGS = frozenset(("fmControls", "fmModel", "fmPlan", "fmCarState", "fmRadarLead", "fmJetlinkStatus"))
NEW_BRANCH_PREFIXES = ("fm-dev-sync", "fm-sync/")
SCHEMA_SCAN = 3000  # events looked at for an FM-owned message when initData's branch doesn't say


def pick_schema(data):
  """'new' or 'old': the schema one rlog was written with. FM_SCHEMA=old|new overrides. Otherwise new when initData's
  branch is fm-dev-sync (or an fm-sync/ PR branch), or one of the first SCHEMA_SCAN events is an FM-owned message;
  old for everything else (fm-dev-nav-settle and earlier, AP, sunnypilot)."""
  forced = os.environ.get("FM_SCHEMA", "").lower()
  if forced in ("old", "new"):
    return forced
  for i, e in enumerate(log_new.Event.read_multiple_bytes(data)):
    w = e.which()
    if w in NEW_FM_MSGS:
      return "new"
    if w == "initData" and e.initData.gitBranch.startswith(NEW_BRANCH_PREFIXES):
      return "new"
    if i >= SCHEMA_SCAN:
      break
  return "old"


# FM data that moved between the two layouts: part -> ((old message, old field), (new message, new field)); field None
# is the whole message. Fields inside a part keep their names, except the settle ones (old fmTurnSettle* on
# modelDataV2SP, new turnSettle* on fmModel: see settle_field) and Turn Boost's, which the new layout dropped.
FM_PARTS = {
  "turnAssist": (("carControlSP", "turnAssist"), ("fmControls", "turnAssist")),
  "releaseGuard": (("carControlSP", "releaseGuard"), ("fmControls", "releaseGuard")),
  "lowSpeed": (("carControlSP", "fmLowSpeed"), ("fmControls", "lowSpeed")),
  "steerCap": (("carStateSP", "fmSteerCap"), ("fmCarState", "steerCap")),
  "settle": (("modelDataV2SP", None), ("fmModel", None)),
}
FM_PART_MSGS = {part: frozenset(m for m, _ in v) for part, v in FM_PARTS.items()}


FM_PART_MARK = {"settle": ("fmTurnSettle", "turnSettle")}  # a whole-message part: one of these fields must exist


def fm_part(e, part):
  """The FM part (a sub-message or a value) carried by event e in either layout, or None when e doesn't carry it
  (another message, or the same message in the other layout: the new carControlSP has no turnAssist)."""
  w = e.which()
  for msg, field in FM_PARTS[part]:
    if w != msg:
      continue
    m = getattr(e, w)
    if field is not None:
      return getattr(m, field, None)
    if any(getattr(m, f, None) is not None for f in FM_PART_MARK[part]):
      return m
  return None


def settle_field(m, name):
  """A Settle After Turn field (new-layout name, e.g. 'turnSettlePhase') of an fmModel or an old modelDataV2SP."""
  v = getattr(m, name, None)
  return v if v is not None else getattr(m, "fm" + name[0].upper() + name[1:])

MPH = 2.23694


# route names: on the device 000001a3--c20ba54385, on Comma Connect 2026-11-03--09-12-33; then --<segment>
SEG_RE = re.compile(r"([0-9a-f]{8}--[0-9a-f]{10}|\d{4}-\d{2}-\d{2}--\d{2}-\d{2}-\d{2})--(\d+)(?![0-9])")
GAP_S = 2.0  # a jump in time longer than this is a missing piece of the drive, never bridged


# the fields a report needs of modelV2 to tell the small model from a Jetlink big model and time it: with keep, a modelV2
# is kept as a copy of only these (a whole one is about 8 KB at 20 Hz, five times everything else events.py keeps)
SLIM = {"modelV2": ("big", "modelExecutionTime")}


def _slim(e, fields, schema):
  out = schema.Event.new_message()
  out.logMonoTime, out.valid = e.logMonoTime, e.valid
  src, dst = getattr(e, e.which()), out.init(e.which())
  for f in fields:
    setattr(dst, f, getattr(src, f))
  return out.as_reader()


def read(path, keep=None):
  """All events of one log file. keep: a set of message types to keep; the rest are dropped and the kept ones copied
  out, so the file's whole buffer can be freed (an hour of logs otherwise runs out of memory). With keep, the types in
  SLIM keep only SLIM's fields."""
  with open(path, "rb") as f:
    data = f.read()
  if data[:4] == b"\x28\xb5\x2f\xfd":
    import zstandard
    data = zstandard.ZstdDecompressor().stream_reader(data).read()
  elif data[:3] == b"BZh":
    import bz2
    data = bz2.decompress(data)
  schema = log_new if pick_schema(data) == "new" else log_old

  def complete(it):
    # a segment still being written, or cut off when the comma lost power, ends in a partial message: keep the rest
    try:
      yield from it
    except Exception as err:
      if "ends prematurely" not in str(err):
        raise
      print(f"note: {path} ends in a partial message (cut off); read up to it", file=sys.stderr)

  evs = complete(schema.Event.read_multiple_bytes(data))
  if keep is None:
    evs = list(evs)
  else:
    # copies sized to the message (the default first segment is 8 KB each, which an hour of small messages can't afford)
    evs = [_slim(e, SLIM[e.which()], schema) if e.which() in SLIM else
           e.as_builder(num_first_segment_words=e.total_size.word_count + 1).as_reader() for e in evs if e.which() in keep]
  # rlogs are not strictly in time order (00000073--8: a modelDataV2SP sent at 13.440 s is stored after a carState
  # from 13.469 s), so put them in the order they were sent; a stable sort keeps same-time messages as stored
  evs.sort(key=lambda e: e.logMonoTime)
  return evs


def log_msg(e):
  try:
    return json.loads(e.logMessage)["msg"]
  except Exception:
    return e.logMessage


def _bundle(raw):
  try:
    return json.loads(raw)
  except Exception:
    return None


def _pkl_name(path):
  """/data/.../fm_opm16d_rlm_splice_tinygrad.pkl -> fm_opm16d_rlm_splice (as the old custom-model label named it)."""
  name = os.path.basename(str(path).strip())
  for suffix in (".pkl", "_tinygrad"):
    if name.endswith(suffix):
      name = name[:-len(suffix)]
  return name


def jetlink_status(evs):
  """[(logMonoTime ns, {field: value})] of the fmJetlinkStatus messages, in time order: what the Jetlink big-model link
  was doing and which model drove, live (FM Pilot builds from Nov 19, 2026 on). Empty before that."""
  out = []
  for e in evs:
    if e.which() == "fmJetlinkStatus":
      m = e.fmJetlinkStatus
      out.append((e.logMonoTime, {f: getattr(m, f) for f in m.schema.fieldnames}))
  return out


def big_model_label(d):
  """'Fairy tale model (November 18, 2026)' for a status dict, else its hash prefix, else '?'."""
  return d["drivingName"] or (d["drivingSha256"][:8] if d["drivingSha256"] else "?")


def big_models(evs):
  """The Jetlink big models that drove this log, in the order they started: names (or hash prefixes) from the status
  message. [] when none drove or the log has no status message."""
  seen = []
  for _, d in jetlink_status(evs):
    if d["bigDriving"]:
      label = big_model_label(d)
      if label not in seen:
        seen.append(label)
  return seen


def big_frames(evs):
  """(frames the big model drove, frames) from modelV2.big (drivingModelData.big stays 0 in these logs, so it is only the
  fallback when modelV2 wasn't read); (0, 0) when neither was read."""
  kind = next((k for k in ("modelV2", "drivingModelData") if any(e.which() == k for e in evs)), None)
  if kind is None:
    return 0, 0
  frames = [getattr(e, kind).big for e in evs if e.which() == kind]
  return sum(frames), len(frames)


def model_info(evs):
  """(name, confirmed) of the driving model this log ran.

  initData, in every segment, is a copy of the params taken when the drive started, so it can name only what was picked
  before the drive: the selected bundle, or, in drives on builds that still had the custom (splice) model (removed Nov 8,
  2026), the FM custom file when FM_CustomModelEnabled was on and FM_CustomModelBaseRef was the selected bundle.
  modeld's own "loading combined pkl" line is only in the first segment (--0); when it's there it confirms (or overrides)
  the answer. That is the small model: with the Jetlink link on, a big model drives instead whenever modelV2.big is set,
  and the settings can't say which (the Jetlink pick is made in the app, mid-drive if you like). So the answer is the
  big model fmJetlinkStatus names when the log has it; a log from before that message that still shows big frames says
  so rather than naming the small model."""
  name, confirmed = small_model_info(evs)
  bigs = big_models(evs)
  n_big, n = big_frames(evs)
  if bigs:
    names = " > ".join(bigs)
    if n and n_big < n:
      return f"{names} (Jetlink big model on {100 * n_big / n:.0f}% of frames; small model {name})", True
    return f"{names} (Jetlink big model)", True
  if n_big:
    return f"Jetlink big model, not named in this log (small model {name})", True
  return name, confirmed


def small_model_info(evs):
  """model_info for the model modeld runs itself: the settings, confirmed by the load line when the segment has one."""
  p = raw_params(evs)
  bundle = _bundle(p.get("ModelManager_ActiveBundle", b""))
  name = base = None
  if bundle:
    name = base = bundle.get("displayName") or bundle.get("internalName")
    path, base_ref = p.get("FM_CustomModelPath", b"").decode(errors="replace"), p.get("FM_CustomModelBaseRef", b"").decode(errors="replace")
    if path and base_ref and bundle.get("ref") == base_ref and p.get("FM_CustomModelEnabled") == b"1":
      name = _pkl_name(path)
  for e in evs:
    if e.which() == "logMessage" and "loading combined pkl" in e.logMessage:
      loaded = _pkl_name(str(log_msg(e)).split(":", 1)[-1])
      files = [_pkl_name(m.get("artifact", {}).get("fileName", "")) for m in (bundle or {}).get("models", [])]
      if loaded == name:
        return name, True
      return (base if base and loaded in files else loaded), True  # e.g. custom file missing: modeld fell back
  return (name or "?"), False


def model_name(evs):
  """The driving model, marked "(from settings)" when the segment has no load line to confirm it (any but --0)."""
  name, confirmed = model_info(evs)
  return name if confirmed or name == "?" else f"{name} (from settings)"


def raw_params(evs):
  for e in evs:
    if e.which() == "initData":
      return {p.key: bytes(p.value) for p in e.initData.params.entries}
  return {}


def params(evs, keys=None):
  for e in evs:
    if e.which() == "initData":
      return {p.key: bytes(p.value).decode(errors="replace") for p in e.initData.params.entries if keys is None or p.key in keys}
  return {}


def version(evs):
  for e in evs:
    if e.which() == "initData":
      return e.initData.gitCommit[:8]
  return "?"


def route_segment(path):
  """(route, segment number) from a path like .../000001a3--c20ba54385--3/rlog.zst, else (None, None)."""
  found = list(SEG_RE.finditer(str(path).replace("\\", "/")))
  m = found[-1] if found else None
  return (m.group(1), int(m.group(2))) if m else (None, None)


def expand(args):
  """Paths from the command line: expands * and ? (PowerShell passes them through) and folders (every rlog/qlog in them)."""
  out = []
  for a in args:
    if os.path.isdir(a):
      found = sorted(p for p in glob.glob(os.path.join(a, "**", "*"), recursive=True)
                     if os.path.isfile(p) and re.search(r"[rq]log(\.zst|\.bz2)?$", os.path.basename(p)))
    elif any(c in a for c in "*?["):
      found = sorted(glob.glob(a))
    else:
      found = [a] if os.path.isfile(a) else []
    if not found:
      sys.exit(f"no log file at {a}")
    out += [p for p in found if p not in out]
  return out


class Drive:
  """One or more segments of one drive, joined on one clock. t is seconds since the first carState."""

  def __init__(self, route, segs):
    self.route = route
    self.segs = segs  # [(segment number or None, path, events)], in drive order
    self.evs = [e for _, _, evs in segs for e in evs]
    self.t0 = next((e.logMonoTime for e in self.evs if e.which() == "carState"), self.evs[0].logMonoTime if self.evs else 0)
    # a segment's start = its first carState: initData carries the drive's start time in every segment
    self.starts = [((self._first(evs) - self.t0) / 1e9 if evs else 0.0) for _, _, evs in segs]
    self.ends = [((evs[-1].logMonoTime - self.t0) / 1e9 if evs else 0.0) for _, _, evs in segs]

  @staticmethod
  def _first(evs):
    return next((e.logMonoTime for e in evs if e.which() == "carState"),
                min((e.logMonoTime for e in evs if e.which() != "initData"), default=evs[0].logMonoTime))

  def t(self, e):
    return (e.logMonoTime - self.t0) / 1e9

  @property
  def nums(self):
    return [n for n, _, _ in self.segs]

  def label(self):
    if len(self.segs) == 1:
      return self.segs[0][1]
    nums = self.nums
    if None in nums:
      return f"{len(nums)} files from {self.route or 'one drive'}"
    missing = sorted(set(range(nums[0], nums[-1] + 1)) - set(nums))
    gap = f" (missing --{', --'.join(map(str, missing))})" if missing else ""
    return f"{self.route} --{nums[0]}..--{nums[-1]}{gap}"

  def where(self, t):
    """'--3 +12.4s' for a drive time (segment and seconds into it); the drive time when segments aren't known or t is
    in a gap between the files given."""
    i = max(0, sum(1 for s in self.starts if s <= t) - 1)
    n = self.segs[i][0]
    if n is None or t > self.ends[i] + 1.0:
      return f"{t:6.1f}s"
    return f"--{n} +{t - self.starts[i]:4.1f}s"


def load_drives(paths, each=False, keep=None):
  """Read logs and join the segments of each drive. Files are grouped by the route in their path and put in segment
  order; files whose path names no route are taken as one drive in time order. each=True keeps every file separate."""
  loaded = [(*route_segment(p), p, read(p, keep)) for p in expand(paths)]
  if each:
    return [Drive(r, [(n, p, evs)]) for r, n, p, evs in loaded]
  groups = {}
  for r, n, p, evs in loaded:
    groups.setdefault(r, []).append((n, p, evs))
  drives = []
  for r, segs in groups.items():
    segs.sort(key=lambda s: (s[0] if s[0] is not None else -1, s[2][0].logMonoTime if s[2] else 0))
    drives.append(Drive(r, segs))
  return drives


def model_requests(drive):
  """[(t, curvature)] per modelV2 frame: what the model asked for.

  While openpilot steers it's modelV2.action.desiredCurvature, the request the controls follow. While it doesn't,
  modeld (openpilot #39091, in FM Pilot since Nov 8, 2026) seeds that smoothed request from the truck's own curvature,
  so it leans toward the driver's steering; there the raw model request, modelDataV2SP.modelCurvature (logged since the
  Nov 5 Blendful build), is used instead. Older logs without it keep the action value throughout."""
  T = drive.t
  mv, raw, cc = [], [], []
  for e in drive.evs:
    w = e.which()
    if w == "modelV2":
      mv.append((T(e), e.modelV2.action.desiredCurvature))
    elif w == "modelDataV2SP":
      raw.append((T(e), e.modelDataV2SP.modelCurvature))
    elif w == "carControl":
      cc.append((T(e), float(e.carControl.latActive)))
  out = np.array(mv, float).reshape(-1, 2)
  raw = np.array(raw, float).reshape(-1, 2)
  if not len(out) or not len(cc) or not len(raw) or not np.any(raw[:, 1] != 0.0):
    return out
  cc = np.array(cc, float)
  i = np.clip(np.searchsorted(cc[:, 0], out[:, 0], side="right") - 1, 0, len(cc) - 1)
  off = cc[i, 1] < 0.5
  j = np.clip(np.searchsorted(raw[:, 0], out[:, 0]), 1, len(raw) - 1)
  j = np.where(np.abs(raw[j - 1, 0] - out[:, 0]) <= np.abs(raw[j, 0] - out[:, 0]), j - 1, j)
  near = np.abs(raw[j, 0] - out[:, 0]) < 0.03  # the same model frame (both are sent together)
  out[off & near, 1] = raw[j[off & near], 1]
  return out


def split_runs(t, mask, gap=GAP_S):
  """Index arrays of consecutive True samples in mask, also broken wherever t jumps by more than gap seconds."""
  idx = np.flatnonzero(mask)
  if not idx.size:
    return []
  breaks = np.flatnonzero((np.diff(idx) > 1) | (np.diff(t[idx]) > gap)) + 1
  return np.split(idx, breaks)


def pct(x):
  """'42%', or 'n/a' when there was nothing to measure."""
  return "n/a" if np.isnan(x) else f"{x:3.0f}%"


def log_args(doc, **extra):
  """Common command line: one or more rlogs / folders / wildcards, joined per drive unless --each."""
  ap = argparse.ArgumentParser(description=doc, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("rlog", nargs="+", help="rlog.zst files, folders, or wildcards; segments of one drive are joined")
  ap.add_argument("--each", action="store_true", help="analyze every file on its own instead of joining a drive")
  for name, kw in extra.items():
    ap.add_argument(name, **kw)
  return ap
