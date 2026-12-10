"""FM Pilot: the camera object list reader (fm_front_objects.py) on packed FO_Objects0-6 cycles (0x225-0x22b): whole cycles
only, slot order kept, empty records dropped, a corrupted frame holding its cycle back, and the stale limit."""
import math

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car.rivian.carstate import FRONT_CAMERA_BUS, FRONT_CAMERA_DBC, FRONT_CAMERA_MSGS
from opendbc.car.rivian.fm_front_objects import FRONT_OBJECT_MSGS, FRONT_OBJECTS_STALE_NS, FrontObjectList

ADDR = {f"FO_Objects{i}": 0x225 + i for i in range(7)}
CYCLE_NS = 30_000_000


class Bus:
  def __init__(self):
    self.packer = CANPacker(FRONT_CAMERA_DBC)
    self.cp = CANParser(FRONT_CAMERA_DBC, [(m, math.nan) for m in (*FRONT_CAMERA_MSGS, *FRONT_OBJECT_MSGS)], FRONT_CAMERA_BUS)
    self.counter = 100
    self.t = 0

  def frame(self, msg, records):
    """records: {slot: (distance, lateral, speed, lateral_speed)}; a slot not given stays all zero bytes (empty)."""
    i0 = FRONT_OBJECT_MSGS.index(msg) * 2
    vals = {f"{msg}_E2eCounter": self.counter, f"{msg}_E2eDataId": ADDR[msg]}
    for slot in (i0, i0 + 1):
      if slot in records:
        d, y, v, vy = records[slot]
        vals.update({f"FO_Obj{slot}Dist": d, f"FO_Obj{slot}Lat": y, f"FO_Obj{slot}Speed": v, f"FO_Obj{slot}LatSpeed": vy})
    return ADDR[msg], bytes(self.packer.make_can_msg(msg, FRONT_CAMERA_BUS, vals)[1])

  def send(self, frames, dt=CYCLE_NS):
    self.t += dt
    self.cp.update([(self.t, [(a, d, FRONT_CAMERA_BUS) for a, d in frames])])

  def cycle(self, records, msgs=FRONT_OBJECT_MSGS, advance=True):
    if advance:
      self.counter += 1
    return [self.frame(m, records) for m in msgs]


def test_nothing_until_every_message_has_been_seen():
  bus, fol = Bus(), FrontObjectList()
  assert fol.update(bus.cp) is None
  bus.send(bus.cycle({0: (12.0, 0.5, 1.5, 0.1)}, msgs=FRONT_OBJECT_MSGS[:6]))
  assert fol.update(bus.cp) is None


def test_whole_cycle_in_slot_order_without_empty_records():
  bus, fol = Bus(), FrontObjectList()
  bus.send(bus.cycle({0: (12.0, 0.5, 1.5, 0.1), 1: (30.0, -3.2, 8.0, -0.2), 3: (45.0, 2.0, -10.0, 0.0)}))
  objs = fol.update(bus.cp)
  assert [o.slot for o in objs] == [0, 1, 3]
  o = objs[0]
  assert o.distance == pytest.approx(12.0, abs=0.06) and o.lateral == pytest.approx(0.5, abs=0.03)
  assert o.speed == pytest.approx(1.5, abs=0.03) and o.lateral_speed == pytest.approx(0.1, abs=0.03)
  assert objs[1].lateral < 0 and objs[2].speed < 0  # left of the truck; oncoming


def test_mixed_cycle_keeps_the_last_whole_one():
  # 0x22b leads its cycle by ~10 ms: the parser can hold it from the next cycle while the other six are from this one
  bus, fol = Bus(), FrontObjectList()
  bus.send(bus.cycle({0: (12.0, 0.0, 1.5, 0.0)}))
  first = fol.update(bus.cp)
  bus.send(bus.cycle({0: (11.0, 0.0, 1.5, 0.0), 13: (60.0, 0.0, 5.0, 0.0)}, msgs=FRONT_OBJECT_MSGS[6:]), dt=10_000_000)
  assert fol.update(bus.cp) == first
  bus.send(bus.cycle({0: (11.0, 0.0, 1.5, 0.0), 13: (60.0, 0.0, 5.0, 0.0)}, msgs=FRONT_OBJECT_MSGS[:6], advance=False))
  objs = fol.update(bus.cp)
  assert [o.slot for o in objs] == [0, 13] and objs[0].distance == pytest.approx(11.0, abs=0.06)


def test_corrupted_frame_holds_its_cycle_back():
  bus, fol = Bus(), FrontObjectList()
  bus.send(bus.cycle({0: (12.0, 0.0, 1.5, 0.0)}))
  first = fol.update(bus.cp)
  frames = bus.cycle({0: (9.0, 0.0, 1.5, 0.0)})
  addr, dat = frames[0]
  bad = bytearray(dat)
  bad[13] ^= 0x10  # a bit of slot 0's distance: the CRC no longer matches, so the parser drops the frame
  frames[0] = (addr, bytes(bad))
  bus.send(frames)
  assert fol.update(bus.cp) == first  # six of seven at the new counter: not a whole cycle


def test_stale_list_reads_none():
  bus, fol = Bus(), FrontObjectList()
  bus.send(bus.cycle({0: (12.0, 0.0, 1.5, 0.0)}))
  assert fol.update(bus.cp)
  bus.send([], dt=FRONT_OBJECTS_STALE_NS)  # the bus keeps going (other frames), the camera's list doesn't
  assert fol.update(bus.cp)
  bus.send([], dt=CYCLE_NS)
  assert fol.update(bus.cp) is None
  bus.send(bus.cycle({0: (12.0, 0.0, 1.5, 0.0)}))
  assert fol.update(bus.cp)


def test_empty_list_is_fresh_and_empty():
  bus, fol = Bus(), FrontObjectList()
  bus.send(bus.cycle({}))
  assert fol.update(bus.cp) == ()
