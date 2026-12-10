"""FM Pilot: Rivian's windshield camera object list, for Queue Guard's Rivian-confirmed crawl hold (FM_TurnQueueGuardRivian).

Front-object 0x225-0x22b (rivian_front_object.dbc, the red panda's bus 4) carry 14 object records, 2 per message, at
33 Hz: distance, lateral (positive right), speed over ground (signed) and lateral speed, decoded Dec 3, 2026 against
the Mando radar's tracks (FM_PILOT_HANDOFF.md). What the Dec 9 drive 00000156 --5 shows about the list (checked Dec 10):
- An empty record is all zero (distance raw 0, so it reads -0.29 m); records fill from slot 0, so the second half of
  0x228 and everything after are usually empty.
- The same car moves between slots from one cycle to the next (a car turning off took slots 0, 1, 2 in 1.5 s), so a
  reader has to match by position and speed, never by slot.
- One cycle is 7 frames with the same AUTOSAR E2E counter, but 0x22b leads its cycle by ~10 ms and the other six often
  arrive in the next CAN batch, so between batches the parser holds a mix of two cycles. The list here is only taken
  when all 7 counters agree (a whole cycle), and a frame that fails its CRC or counter check (dropped by the parser)
  holds its cycle back; the last whole cycle is used until it is FRONT_OBJECTS_STALE_NS old, then there is no list.
- Lateral is a 9-bit field (+-12.8 m) and wraps past it (a car turning off read -9.95 m, then +12.75 m).
"""
from dataclasses import dataclass

FRONT_OBJECT_MSGS = tuple(f"FO_Objects{i}" for i in range(7))
FRONT_OBJECTS_STALE_NS = 150_000_000  # 33 Hz cycles: 5 missed cycles (or the red panda gone) = no list
MIN_DISTANCE = 0.5  # m: below this a record is empty (raw 0 reads -0.29 m)
LATERAL_RAIL = 12.7  # m: at or past this the lateral field is at its end and may have wrapped


@dataclass(frozen=True)
class FrontObject:
  slot: int
  distance: float      # m ahead
  lateral: float       # m, positive right
  speed: float         # m/s over ground, negative = oncoming
  lateral_speed: float  # m/s, positive right


class FrontObjectList:
  """Whole cycles of the camera's object list from a CANParser holding FRONT_OBJECT_MSGS."""
  def __init__(self):
    self.counter: int | None = None
    self.seen_nanos = 0
    self.objects: tuple[FrontObject, ...] = ()

  def update(self, cp) -> tuple[FrontObject, ...] | None:
    """The latest whole cycle's objects, or None without a fresh one."""
    counters, newest = [], 0
    for msg in FRONT_OBJECT_MSGS:
      ts = cp.ts_nanos[msg][f"{msg}_E2eCounter"]
      if ts == 0:
        return None
      counters.append(int(cp.vl[msg][f"{msg}_E2eCounter"]))
      newest = max(newest, ts)
    if all(c == counters[0] for c in counters) and counters[0] != self.counter:
      self.counter, self.seen_nanos = counters[0], newest
      objs = []
      for i in range(14):
        v = cp.vl[FRONT_OBJECT_MSGS[i // 2]]
        dist = float(v[f"FO_Obj{i}Dist"])
        if dist >= MIN_DISTANCE:
          objs.append(FrontObject(i, dist, float(v[f"FO_Obj{i}Lat"]), float(v[f"FO_Obj{i}Speed"]),
                                  float(v[f"FO_Obj{i}LatSpeed"])))
      self.objects = tuple(objs)
    if self.counter is None or cp._last_update_nanos - self.seen_nanos > FRONT_OBJECTS_STALE_NS:
      return None
    return self.objects
