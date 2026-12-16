"""FM Pilot: Rivian's windshield camera object list, for Queue Guard's Rivian-confirmed crawl hold (FM_TurnQueueGuardRivian).
FM original (Frankie Malekian), ported unchanged from FM Pilot c6f282951 (fm-evp-tt).

Front-object 0x225-0x22b (rivian_front_object.dbc, the red panda's bus 4) carry 14 object records, 2 per message, at
33 Hz: distance, lateral (positive right), speed over ground (signed) and lateral speed, decoded Dec 3, 2026 against
the Mando radar's tracks (FM_PILOT_HANDOFF.md). What the Dec 9 drive 00000156 --5 shows about the list (checked Dec 10):
- An empty record is all zero (distance raw 0, so it reads -0.29 m); records fill from slot 0, so the second half of
  0x228 and everything after are usually empty.
- The same car moves between slots from one cycle to the next (a car turning off took slots 0, 1, 2 in 1.5 s), so a
  reader has to match by position and speed, never by slot.
- One cycle is 7 frames with the same AUTOSAR E2E counter, but 0x22b leads its cycle by ~10 ms and the other six often
  arrive in the next CAN batch, so between batches the latest frames are a mix of two cycles.
- Lateral is a 9-bit field (+-12.8 m) and wraps past it (a car turning off read -9.95 m, then +12.75 m).

So FrontObjectList keeps the latest raw frame of each message (collect(), no decoding) and decodes only when a new whole
cycle is there: all 7 frames carry the same E2E counter, other than the last one taken, and every one passes its E2E
check (CRC-32/AUTOSAR with its own CAN ID as the data ID, riviancan.rivian_e2e_crc). A cycle with a frame that fails it
is skipped (the last whole cycle stays). Decoding once per cycle, and only the non-empty records, instead of every frame
in a CANParser: 5.1-5.6 -> 1.6-2.0 ms of card CPU per second on the PC (Dec 10, four segments, the same lists). The
last whole cycle is used until it is FRONT_OBJECTS_STALE_NS old, then there is no list.
"""
from dataclasses import dataclass

from opendbc.can.dbc import DBC
from opendbc.car.rivian.riviancan import rivian_e2e_crc

FRONT_OBJECTS_DBC = "rivian_front_object"
FRONT_OBJECT_MSGS = tuple(f"FO_Objects{i}" for i in range(7))
FRONT_OBJECTS_STALE_NS = 150_000_000  # 33 Hz cycles: 5 missed cycles (or the red panda gone) = no list
MIN_DISTANCE = 0.5  # m: below this a record is empty (raw 0 reads -0.29 m)
LATERAL_RAIL = 12.7  # m: at or past this the lateral field is at its end and may have wrapped
FRAME_SIZE = 64


@dataclass(frozen=True)
class FrontObject:
  slot: int
  distance: float      # m ahead
  lateral: float       # m, positive right
  speed: float         # m/s over ground, negative = oncoming
  lateral_speed: float  # m/s, positive right


def _decode(sig, dat: bytes) -> float:
  raw = sig.get_raw_value(dat)
  if sig.is_signed and raw >> (sig.size - 1):
    raw -= 1 << sig.size
  return raw * sig.factor + sig.offset


class FrontObjectList:
  """Whole cycles of the camera's object list from the raw bus-4 frames: collect() on every CAN update, then update()."""
  def __init__(self):
    dbc = DBC(FRONT_OBJECTS_DBC)
    msgs = [dbc.name_to_msg[m] for m in FRONT_OBJECT_MSGS]
    self.addresses = tuple(m.address for m in msgs)
    # the E2E header: length, counter (bytes 2-3), data ID, CRC (bytes 8-11), as the DBC has it
    assert all((m.sigs[f"{m.name}_E2eCounter"].msb, m.sigs[f"{m.name}_E2eCounter"].size) == (23, 16) and
               (m.sigs[f"{m.name}_E2eCrc"].msb, m.sigs[f"{m.name}_E2eCrc"].size) == (71, 32) for m in msgs)
    # slot i: (address, its distance, lateral, speed and lateral speed signals)
    self.slots = tuple((m.address, *(m.sigs[f"FO_Obj{i}{f}"] for f in ("Dist", "Lat", "Speed", "LatSpeed")))
                       for k, m in enumerate(msgs) for i in (2 * k, 2 * k + 1))
    self.frames: dict[int, tuple[int, bytes]] = {}  # address: (nanos, data), the latest of each
    self.new_frames = False  # a frame came in since the last update()
    self.now = 0  # nanos of the latest CAN update
    self.counter: int | None = None  # the last whole cycle taken
    self.skipped: int | None = None  # a cycle that failed its E2E check (not checked again)
    self.seen_nanos = 0
    self.objects: tuple[FrontObject, ...] = ()

  def collect(self, strings, bus: int) -> None:
    """Keep the latest object-list frame of each message from a CANParser-style update [(nanos, [(addr, dat, src)])]."""
    lo, hi = self.addresses[0], self.addresses[-1]
    for t, frames in strings:
      for address, dat, src in frames:
        if src == bus and lo <= address <= hi and len(dat) == FRAME_SIZE:
          self.frames[address] = (t, dat)
          self.new_frames = True
      self.now = t

  def update(self) -> tuple[FrontObject, ...] | None:
    """The latest whole cycle's objects, or None without a fresh one. Decodes only when a new whole cycle came in."""
    if self.new_frames and len(self.frames) == len(self.addresses):
      self.new_frames = False
      counters = {int.from_bytes(d[2:4], "big") for _, d in self.frames.values()}
      if len(counters) == 1:
        counter = counters.pop()
        if counter != self.counter and counter != self.skipped:
          if all(int.from_bytes(d[8:12], "big") == rivian_e2e_crc(a, None, bytearray(d)) for a, (_, d) in self.frames.items()):
            self.counter, self.seen_nanos = counter, max(t for t, _ in self.frames.values())
            self.objects = self._decode_cycle()
          else:
            self.skipped = counter
    if self.counter is None or self.now - self.seen_nanos > FRONT_OBJECTS_STALE_NS:
      return None
    return self.objects

  def _decode_cycle(self) -> tuple[FrontObject, ...]:
    objs = []
    for slot, (address, dist, lat, speed, lat_speed) in enumerate(self.slots):
      dat = self.frames[address][1]
      d = _decode(dist, dat)
      if d >= MIN_DISTANCE:
        objs.append(FrontObject(slot, d, _decode(lat, dat), _decode(speed, dat), _decode(lat_speed, dat)))
    return tuple(objs)
