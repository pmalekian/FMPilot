"""FM Pilot: the camera object list reader (fm_front_objects.py, fed by carstate.FrontCameraParser) on packed FO_Objects0-6
cycles (0x225-0x22b): whole cycles only, slot order kept, empty records dropped, a frame failing its E2E check holding its
cycle back, the stale limit, the same values as the DBC decode, and one decode per cycle. Ported from FM Pilot c6f282951."""
import math

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car.rivian.carstate import FRONT_CAMERA_BUS, FRONT_CAMERA_DBC, FRONT_CAMERA_MSGS, FrontCameraParser
from opendbc.car.rivian.fm_front_objects import FRONT_OBJECT_MSGS, FRONT_OBJECTS_STALE_NS

ADDR = {f"FO_Objects{i}": 0x225 + i for i in range(7)}
CYCLE_NS = 30_000_000
# a real 0x2a3 frame (route 0000014a --3, Dec 7, 2026), both lane lines seen
LANES = "004039de000002a3b153dce900396765e16b80ac027bbb0324000017000000003761903978834a00000001997100000003000f10000000000000000000000000"


class Bus:
  def __init__(self):
    self.packer = CANPacker(FRONT_CAMERA_DBC)
    self.cp = FrontCameraParser(FRONT_CAMERA_DBC, [(m, math.nan) for m in FRONT_CAMERA_MSGS], FRONT_CAMERA_BUS)
    self.fol = self.cp.front_objects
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
  bus = Bus()
  fol = bus.fol
  assert fol.update() is None
  bus.send(bus.cycle({0: (12.0, 0.5, 1.5, 0.1)}, msgs=FRONT_OBJECT_MSGS[:6]))
  assert fol.update() is None


def test_whole_cycle_in_slot_order_without_empty_records():
  bus = Bus()
  fol = bus.fol
  bus.send(bus.cycle({0: (12.0, 0.5, 1.5, 0.1), 1: (30.0, -3.2, 8.0, -0.2), 3: (45.0, 2.0, -10.0, 0.0)}))
  objs = fol.update()
  assert [o.slot for o in objs] == [0, 1, 3]
  o = objs[0]
  assert o.distance == pytest.approx(12.0, abs=0.06) and o.lateral == pytest.approx(0.5, abs=0.03)
  assert o.speed == pytest.approx(1.5, abs=0.03) and o.lateral_speed == pytest.approx(0.1, abs=0.03)
  assert objs[1].lateral < 0 and objs[2].speed < 0  # left of the truck; oncoming


def test_mixed_cycle_keeps_the_last_whole_one():
  # 0x22b leads its cycle by ~10 ms: the parser can hold it from the next cycle while the other six are from this one
  bus = Bus()
  fol = bus.fol
  bus.send(bus.cycle({0: (12.0, 0.0, 1.5, 0.0)}))
  first = fol.update()
  bus.send(bus.cycle({0: (11.0, 0.0, 1.5, 0.0), 13: (60.0, 0.0, 5.0, 0.0)}, msgs=FRONT_OBJECT_MSGS[6:]), dt=10_000_000)
  assert fol.update() == first
  bus.send(bus.cycle({0: (11.0, 0.0, 1.5, 0.0), 13: (60.0, 0.0, 5.0, 0.0)}, msgs=FRONT_OBJECT_MSGS[:6], advance=False))
  objs = fol.update()
  assert [o.slot for o in objs] == [0, 13] and objs[0].distance == pytest.approx(11.0, abs=0.06)


def test_corrupted_frame_holds_its_cycle_back():
  bus = Bus()
  fol = bus.fol
  bus.send(bus.cycle({0: (12.0, 0.0, 1.5, 0.0)}))
  first = fol.update()
  frames = bus.cycle({0: (9.0, 0.0, 1.5, 0.0)})
  addr, dat = frames[0]
  bad = bytearray(dat)
  bad[13] ^= 0x10  # a bit of slot 0's distance: the CRC no longer matches
  frames[0] = (addr, bytes(bad))
  bus.send(frames)
  assert fol.update() == first  # the whole cycle is skipped, the last one stays
  assert fol.update() == first
  bus.send(bus.cycle({0: (8.0, 0.0, 1.5, 0.0)}))
  assert fol.update()[0].distance == pytest.approx(8.0, abs=0.06)


def test_frame_under_another_data_id_or_size_is_not_taken():
  bus = Bus()
  fol = bus.fol
  bus.send(bus.cycle({0: (12.0, 0.0, 1.5, 0.0)}))
  first = fol.update()
  frames = bus.cycle({0: (9.0, 0.0, 1.5, 0.0)})
  frames[1] = (frames[2][0], frames[1][1])  # 0x226's payload sent as 0x227 (its CRC is fine for 0x226 only)
  bus.send(frames)
  assert fol.update() == first
  frames = bus.cycle({0: (9.0, 0.0, 1.5, 0.0)})
  frames[3] = (frames[3][0], frames[3][1][:32])
  bus.send(frames)
  assert fol.update() == first  # a short frame is never kept, so 0x228 is still the old cycle


def test_same_values_as_the_dbc_decode():
  bus = Bus()
  recs = {i: (3.0 + 7.1 * i, -12.0 + 1.85 * i, -20.0 + 3.3 * i, -5.0 + 0.77 * i) for i in range(14)}
  frames = bus.cycle(recs)
  bus.send(frames)
  objs = bus.fol.update()
  ref = CANParser(FRONT_CAMERA_DBC, [(m, math.nan) for m in FRONT_OBJECT_MSGS], FRONT_CAMERA_BUS)
  ref.update([(bus.t, [(a, d, FRONT_CAMERA_BUS) for a, d in frames])])
  assert [o.slot for o in objs] == list(range(14))
  for o in objs:
    v = ref.vl[FRONT_OBJECT_MSGS[o.slot // 2]]
    assert (o.distance, o.lateral, o.speed, o.lateral_speed) == pytest.approx(
      (v[f"FO_Obj{o.slot}Dist"], v[f"FO_Obj{o.slot}Lat"], v[f"FO_Obj{o.slot}Speed"], v[f"FO_Obj{o.slot}LatSpeed"]), abs=1e-9)


def test_decodes_once_per_cycle_and_lane_lines_still_parse(monkeypatch):
  bus = Bus()
  calls = []
  orig = bus.fol._decode_cycle
  monkeypatch.setattr(bus.fol, "_decode_cycle", lambda: calls.append(1) or orig())
  for _ in range(3):
    bus.send(bus.cycle({0: (12.0, 0.0, 1.5, 0.0)}))
    for _ in range(3):  # card asks at 100 Hz, the list comes at 33 Hz
      assert bus.fol.update()
      bus.send([], dt=10_000_000)
  assert len(calls) == 3
  bus.send([(0x2a3, bytes.fromhex(LANES))])
  assert bus.cp.vl["FO_LaneLines"]["FO_LaneLeftDetected"] >= 1


def test_stale_list_reads_none():
  bus = Bus()
  fol = bus.fol
  bus.send(bus.cycle({0: (12.0, 0.0, 1.5, 0.0)}))
  assert fol.update()
  bus.send([], dt=FRONT_OBJECTS_STALE_NS)  # the bus keeps going (other frames), the camera's list doesn't
  assert fol.update()
  bus.send([], dt=CYCLE_NS)
  assert fol.update() is None
  bus.send(bus.cycle({0: (12.0, 0.0, 1.5, 0.0)}))
  assert fol.update()


def test_empty_list_is_fresh_and_empty():
  bus = Bus()
  fol = bus.fol
  bus.send(bus.cycle({}))
  assert fol.update() == ()


def test_raising_reader_reads_none_logs_once_and_starts_afresh(monkeypatch):
  bus = Bus()
  bus.send(bus.cycle({0: (12.0, 0.0, 1.5, 0.0)}))
  assert bus.cp.objects()
  logged = []
  monkeypatch.setattr("opendbc.car.rivian.carstate.carlog.exception", lambda msg: logged.append(msg))
  broken = bus.cp.front_objects
  monkeypatch.setattr(broken, "update", lambda: 1 / 0)
  assert bus.cp.objects() is None
  assert bus.cp.front_objects is not broken  # a fresh reader
  monkeypatch.setattr(bus.cp.front_objects, "update", lambda: 1 / 0)
  assert bus.cp.objects() is None
  assert len(logged) == 1
  monkeypatch.undo()
  bus.send(bus.cycle({0: (11.0, 0.0, 1.5, 0.0)}))
  assert bus.cp.objects()[0].distance == pytest.approx(11.0, abs=0.06)


def test_raising_collect_never_stops_the_lane_lines(monkeypatch):
  bus = Bus()
  monkeypatch.setattr("opendbc.car.rivian.carstate.carlog.exception", lambda msg: None)
  monkeypatch.setattr(bus.cp.front_objects, "collect", lambda strings, b: 1 / 0)
  bus.send([(0x2a3, bytes.fromhex(LANES)), *bus.cycle({0: (12.0, 0.0, 1.5, 0.0)})])
  assert bus.cp.vl["FO_LaneLines"]["FO_LaneLeftDetected"] >= 1
  assert bus.cp.objects() is None  # the fresh reader hasn't seen a cycle yet


def test_carstate_reads_the_objects_through_the_fail_safe_path():
  from pathlib import Path
  src = (Path(__file__).parents[1] / "carstate.py").read_text()
  assert "self.front_objects = cp_fc.objects() if isinstance(cp_fc, FrontCameraParser) else None" in src
