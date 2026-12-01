#!/usr/bin/env python3
"""Dual-intercept angle harness check: which network the comma sees on which bus, and how the stock ACM's angle
messages look on the second (front-object) network. For the first drives of fm-dev-sync-a, with the external red panda
listening only (its relay off, so harness box #2 passes the truck's wiring straight through).

usage: harness.py rlog.zst [rlog.zst ...] [--each]

Reports:
  pandas    what reported in pandaStates (internal first, then the red panda) and whether a panda showed up on USB
  buses     frames, rate, IDs and CAN FD frames (longer than 8 bytes) on every bus 0-6
  networks  which bus carries the primary-actuator, park-assist and front-object networks, and so how harness box #2's
            connector M2 is pinned: the DD-Angle doc puts front-object on the cut pins (red buses 4 and 6) and
            park-assist on the tap (bus 5); the wiring-diagram image has them swapped
  CAN FD    the red panda's bit rates, FD/BRS detection and error counters per bus
  copies    ACM_Status (0x100), ACM_SteeringControl (0x110) and ACM_lkaHbaCmd (0x120) on every bus, and how the copies
            on the other buses match the primary bus's ACM side (bus 2): same payload for the same counter, and the
            time between them as logged. CAN frames carry no time of their own: pandad stamps each batch it reads
            (every 10 ms), so the offset only shows whether copies arrive in the same cycle, not the bus timing.
            On the red panda's buses also whether each was sent as CAN FD or classic: on the CAN FD front-object
            network an 8-byte frame can be either, and our copy has to match (pandad logs it once a minute)
  Highway+  stock angle-steering engagements (ACM_FeatureStatus 2) seen on the primary bus, and when each bus saw them

Global bus numbers: 0 primary vehicle side, 1 HS tap, 2 primary ACM side (internal panda); 4-6 the red panda's
CAN0-CAN2 (local 0-2 + 4).
"""
from collections import Counter, defaultdict

import numpy as np
from fmlog import load_drives, log_args, log_msg

KEEP = {"can", "pandaStates", "deviceState", "carState", "initData", "logMessage"}
FORMATS_PREFIX = "external panda frame formats (bus:address:fd:classic):"

ACM_STATUS, STEERING_CONTROL, LKA_CMD, EPAS_ADAS = 0x100, 0x110, 0x120, 0x390
WATCH = (ACM_STATUS, STEERING_CONTROL, LKA_CMD, EPAS_ADAS)
NAMES = {ACM_STATUS: "ACM_Status", STEERING_CONTROL: "ACM_SteeringControl", LKA_CMD: "ACM_lkaHbaCmd", EPAS_ADAS: "EPAS_AdasStatus"}

# messages that only one network carries (rivian_primary_actuator.dbc, rivian_park_assist_can.dbc)
PRIMARY_SIGNS = {0x208, 0x380, 0x390, 0x38f, 0x150}  # ESP_Status, EPAS_SystemStatus, EPAS_AdasStatus, iBESP2, VDM_PropStatus
PARK_ASSIST_SIGNS = {0x31a, 0x350}  # WheelButtons, BSM_BlindSpotIndicator

PANDA_USB_IDS = {(0x3801, 0xddcc), (0x3801, 0xddee), (0xbbaa, 0xddcc), (0xbbaa, 0xddee)}
RED_BUSES = (4, 5, 6)
MATCH_WINDOW_S = 0.03


def counter(dat):
  return dat[1] & 0xF if len(dat) > 1 else None


def feature_status(dat):
  """ACM_FeatureStatus (0 off, 1 ACC, 2 Highway+ angle steering)."""
  return (dat[2] >> 5) & 0x7


def eac_enabled(dat):
  return (dat[1] >> 4) & 0x3


def angle_request(dat):
  return (((dat[2] << 7) | (dat[3] >> 1)) - 16384) * 0.1


class Collect:
  """Everything the report needs, gathered event by event (the CAN frames of a long drive don't fit in memory)."""

  def __init__(self):
    self.frames = Counter()            # bus -> frames
    self.ids = defaultdict(Counter)    # bus -> address -> frames
    self.lengths = defaultdict(Counter)  # bus -> payload length -> frames
    self.span = {}                     # bus -> [first t, last t]
    self.watch = defaultdict(list)     # (address, bus) -> [(t, bytes)]
    self.panda_counts = Counter()      # how many pandas reported, per pandaStates message
    self.pandas = {}                   # index -> last seen (type, safety model, harness)
    self.can_first, self.can_last = {}, {}  # (panda index, bus) -> can state
    self.usb = set()                   # (vendor, product) seen in deviceState.usbState
    self.formats = defaultdict(lambda: [0, 0])  # (bus, address) -> [CAN FD, classic] frames of up to 8 bytes
    self.refused = Counter()           # (bus, address) -> our frames a panda's safety refused (echoed on bus + 192)

  def add(self, e, t):
    w = e.which()
    if w == "can":
      for f in e.can:
        bus = f.src
        if bus >= 64:  # returned (+128) or refused (+192) copies of our own frames
          if bus >= 192 and f.address in WATCH:
            self.refused[(bus - 192, f.address)] += 1
          continue
        n = len(f.dat)
        self.frames[bus] += 1
        self.ids[bus][f.address] += 1
        self.lengths[bus][n] += 1
        s = self.span.setdefault(bus, [t, t])
        s[1] = t
        if f.address in WATCH:
          self.watch[(f.address, bus)].append((t, bytes(f.dat)))
    elif w == "pandaStates":
      pss = e.pandaStates
      self.panda_counts[len(pss)] += 1
      for i, ps in enumerate(pss):
        self.pandas[i] = (str(ps.pandaType), str(ps.safetyModel), str(ps.harnessStatus), ps.ignitionLine or ps.ignitionCan)
        for b, cs in enumerate((ps.canState0, ps.canState1, ps.canState2)):
          d = {k: getattr(cs, k) for k in ("canSpeed", "canDataSpeed", "canfdEnabled", "brsEnabled", "canfdNonIso", "busOff",
                                           "busOffCnt", "totalRxCnt", "totalTxCnt", "totalErrorCnt", "totalRxLostCnt",
                                           "receiveErrorCnt", "transmitErrorCnt")}
          d["lastError"] = str(cs.lastError)
          d["lastDataError"] = str(cs.lastDataError)
          self.can_first.setdefault((i, b), d)
          self.can_last[(i, b)] = d
    elif w == "logMessage":
      msg = log_msg(e)
      if isinstance(msg, str) and msg.startswith(FORMATS_PREFIX):
        for tok in msg[len(FORMATS_PREFIX):].split():
          try:
            bus, addr, fd, classic = tok.split(":")
            n = self.formats[(int(bus), int(addr, 16))]
            n[0] += int(fd)
            n[1] += int(classic)
          except ValueError:
            continue
    elif w == "deviceState":
      for dev in e.deviceState.usbState.devices:
        self.usb.add((dev.vendorId, dev.productId))


def collect(drive):
  c = Collect()
  for e in drive.evs:
    c.add(e, drive.t(e))
  return c


def identify(c):
  """{bus: network name} from signature messages, and a one-line verdict about M2."""
  nets = {}
  for bus, ids in c.ids.items():
    keys = set(ids)
    if keys & PARK_ASSIST_SIGNS and not keys & PRIMARY_SIGNS:
      nets[bus] = "park-assist"
    elif bus in (0, 2) and keys & PRIMARY_SIGNS:
      nets[bus] = "primary-actuator"
    elif bus == 1:
      nets[bus] = "HS"
    elif bus in RED_BUSES and keys:
      nets[bus] = "front-object?" if not keys & PARK_ASSIST_SIGNS else "park-assist"

  red = [b for b in RED_BUSES if c.frames[b]]
  if not red:
    return nets, "no traffic on buses 4-6: the red panda didn't connect or reported nothing (see pandas)"
  pa = [b for b in RED_BUSES if nets.get(b) == "park-assist"]
  fo = [b for b in RED_BUSES if nets.get(b) == "front-object?"]
  same_46 = bool(c.ids[4]) and bool(c.ids[6]) and (len(set(c.ids[4]) & set(c.ids[6])) >= 0.8 * min(len(c.ids[4]), len(c.ids[6])))
  if pa == [5] and set(fo) == {4, 6}:
    verdict = "as the DD-Angle doc: front-object on the cut pins (buses 4 and 6), park-assist on the tap (bus 5)"
  elif set(pa) == {4, 6} and fo == [5]:
    verdict = ("as the wiring-diagram image (SWAPPED): park-assist on the cut pins (4 and 6), front-object on the tap (5). "
               "The comma can't replace front-object traffic like this: two pairs in M2 need moving before angle steering")
  else:
    verdict = f"unclear: park-assist signature on {pa or 'no bus'}, other traffic on {fo or 'no bus'}"
  if fo and set(fo) == {4, 6} and not same_46:
    verdict += " (note: buses 4 and 6 differ; with the relay off they should carry the same network)"
  return nets, verdict


def match_copies(ref, other):
  """Pairs each frame of other with the reference frame of the same counter closest in time (within MATCH_WINDOW_S).
  Returns (matched, identical payloads, time offsets other - ref in ms)."""
  if not ref or not other:
    return 0, 0, np.array([])
  rt = np.array([t for t, _ in ref])
  matched = same = 0
  offs = []
  for t, dat in other:
    i = np.searchsorted(rt, t)
    best = None
    for j in range(max(0, i - 4), min(len(ref), i + 4)):
      if abs(rt[j] - t) <= MATCH_WINDOW_S and counter(ref[j][1]) == counter(dat):
        if best is None or abs(rt[j] - t) < abs(rt[best] - t):
          best = j
    if best is not None:
      matched += 1
      same += ref[best][1] == dat
      offs.append((t - rt[best]) * 1e3)
  return matched, same, np.array(offs)


def highway_runs(frames):
  """[(start t, end t)] of FeatureStatus == 2 on one bus's ACM_Status."""
  runs, start = [], None
  for t, dat in frames:
    on = len(dat) > 2 and feature_status(dat) == 2
    if on and start is None:
      start = t
    elif not on and start is not None:
      runs.append((start, t))
      start = None
  if start is not None:
    runs.append((start, frames[-1][0]))
  return runs


def report(drive):
  c = collect(drive)
  print(f"== {drive.label()}")

  print("\npandas")
  counts = ", ".join(f"{n} panda(s) in {k} messages" for n, k in sorted(c.panda_counts.items())) or "no pandaStates"
  print(f"  {counts}")
  for i, (ptype, model, harness, ign) in sorted(c.pandas.items()):
    print(f"  #{i}: {ptype:10s} safety {model:10s} harness {harness:13s} ignition {'on' if ign else 'off'}")
  usb = sorted(c.usb & PANDA_USB_IDS)
  print(f"  panda on USB (deviceState): {', '.join(f'{v:04x}:{p:04x}' for v, p in usb) if usb else 'none seen'}")

  nets, verdict = identify(c)
  print("\nbuses")
  print("  bus  network            frames     Hz   IDs  >8 bytes  max len")
  for bus in sorted(c.frames):
    span = c.span[bus][1] - c.span[bus][0]
    hz = c.frames[bus] / span if span > 0 else 0.0
    fd = sum(n for ln, n in c.lengths[bus].items() if ln > 8)
    print(f"  {bus:3d}  {nets.get(bus, '?'):17s} {c.frames[bus]:8d} {hz:6.0f} {len(c.ids[bus]):5d} {fd:9d} {max(c.lengths[bus]):8d}")
  print(f"\nnetworks: M2 wired {verdict}")

  red = [(b, c.can_first[(1, b)], c.can_last[(1, b)]) for b in range(3) if (1, b) in c.can_last]
  if red:
    print("\nCAN FD (red panda, per local bus: global bus = local + 4)")
    for b, first, last in red:
      d = {k: last[k] - first[k] for k in ("totalRxCnt", "totalTxCnt", "totalErrorCnt", "totalRxLostCnt", "busOffCnt")}
      print(f"  CAN{b} (bus {b + 4}): {last['canSpeed'] / 10:.0f}/{last['canDataSpeed'] / 10:.0f} kbps, FD {'yes' if last['canfdEnabled'] else 'no'}, "
            f"BRS {'yes' if last['brsEnabled'] else 'no'}, rx {d['totalRxCnt']}, errors {d['totalErrorCnt']}, rx lost {d['totalRxLostCnt']}, "
            f"bus off {d['busOffCnt']}, last error {last['lastError']} / data {last['lastDataError']}")

  print("\ncopies (reference: bus 2, the primary bus's ACM side; offsets are pandad's 10 ms batches, not bus timing)")
  for addr in (ACM_STATUS, STEERING_CONTROL, LKA_CMD):
    ref = c.watch.get((addr, 2), [])
    print(f"  0x{addr:03x} {NAMES[addr]}")
    for bus in sorted(b for a, b in c.watch if a == addr):
      fr = c.watch[(addr, bus)]
      span = fr[-1][0] - fr[0][0]
      lens = sorted({len(d) for _, d in fr})
      line = f"    bus {bus}: {len(fr):7d} frames, {len(fr) / span if span > 0 else 0:5.1f} Hz, length {lens}"
      if (bus, addr) in c.formats:
        fd, classic = c.formats[(bus, addr)]
        line += f", {'CAN FD' if fd and not classic else 'classic' if classic and not fd else 'mixed'} ({fd} FD / {classic} classic)"
      if bus != 2 and ref:
        m, same, offs = match_copies(ref, fr)
        if m:
          line += (f", {m / len(fr):4.0%} match a bus 2 frame by counter, {same / m:4.0%} of those identical, "
                   f"offset median {np.median(offs):+5.1f} ms (p5 {np.percentile(offs, 5):+5.1f}, p95 {np.percentile(offs, 95):+5.1f})")
        else:
          line += ", no frame matches bus 2 by counter within 30 ms"
      print(line)

  if c.refused:
    print("  REFUSED by panda safety (each is a gap in that stream): " +
          ", ".join(f"0x{a:03x} bus {b}: {n}" for (b, a), n in sorted(c.refused.items())))
  else:
    print("  no frame of ours refused by panda safety")

  print("\nHighway+ (ACM_FeatureStatus 2)")
  ref_runs = highway_runs(c.watch.get((ACM_STATUS, 2), []) or c.watch.get((ACM_STATUS, 0), []))
  if not ref_runs:
    print("  none on the primary bus")
  for start, end in ref_runs:
    line = f"  {drive.where(start)}  {end - start:6.1f} s"
    for bus in sorted(b for a, b in c.watch if a == ACM_STATUS and b != 2):
      runs = highway_runs(c.watch[(ACM_STATUS, bus)])
      near = [s for s, _ in runs if abs(s - start) < 1.0]
      line += f" | bus {bus} " + (f"{(near[0] - start) * 1e3:+.0f} ms" if near else "not seen")
    steer = [(t, d) for t, d in c.watch.get((STEERING_CONTROL, 2), []) if start - 0.1 <= t <= start + 0.1]
    eac = next((t for t, d in steer if eac_enabled(d) == 1), None)
    if eac is not None:
      line += f" | EacEnabled {(eac - start) * 1e3:+.0f} ms"
    print(line)


def main():
  args = log_args(__doc__).parse_args()
  for drive in load_drives(args.rlog, each=args.each, keep=KEEP):
    report(drive)
    print()


if __name__ == "__main__":
  main()
