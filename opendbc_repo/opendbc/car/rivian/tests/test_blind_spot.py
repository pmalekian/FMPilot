"""Blind spot from the truck's park-assist network, through the real CarInterface, up to what uses it."""
import pytest

from opendbc.car.rivian.tests.test_set_speed import KIT, TAP, Truck


class BlindSpotTruck(Truck):
  left = right = 0

  def park_assist(self, name, bus, up, down):
    return [*super().park_assist(name, bus, up, down),
            (name.replace('WheelButtons', 'BSM_BlindSpotIndicator'), bus,
             {'BSM_BlindSpotIndicator_Left': self.left, 'BSM_BlindSpotIndicator_Right': self.right})]

  def sides(self, frames):
    self.run(frames)
    return self.cs.leftBlindspot, self.cs.rightBlindspot


@pytest.mark.parametrize('sources', ((KIT, TAP), (KIT,), (TAP,)))
@pytest.mark.parametrize('mode', (0, 1, 2))
@pytest.mark.parametrize('alpha', (False, True))
def test_sides(sources, mode, alpha):
  truck = BlindSpotTruck(sources, mode=1 if TAP in sources else mode, alpha=alpha)
  assert truck.sides(20) == (False, False)
  for value in (1, 2):
    truck.left, truck.right = value, 0
    assert truck.sides(5) == (True, False)
    truck.left, truck.right = 0, value
    assert truck.sides(5) == (False, True)
  truck.right = 0
  assert truck.sides(5) == (False, False)


def test_absent_or_quiet_source_is_no_fault():
  truck = BlindSpotTruck(())
  assert truck.sides(200) == (False, False)  # canValid is asserted on every frame
  truck.sources, truck.left = (TAP,), 1
  assert truck.sides(5) == (True, False)
  truck.sources = ()  # the red panda is gone: no stuck warning, and no CAN error
  assert truck.sides(60) == (False, False)


def test_raw_frames_from_the_logs():
  # route 00000193 --15 +3.9 s (R1) and --52 +0.03 s (L1); R2 only ever came with the right turn signal on
  parser = BlindSpotTruck().ci.can_parsers
  for data, expected in ((b'\x00\x00\x00\x40', (0, 1)), (b'\x00\x00\x00\x10', (1, 0)), (b'\x00\x00\x00\x80', (0, 2)), (b'\x00\x00\x00\x50', (1, 1))):
    for bus, address, slot, name in ((1, 0x1350, 'alt', 'BSM_BlindSpotIndicator_Fwd'), (5, 0x350, 'body', 'BSM_BlindSpotIndicator')):
      parser[slot].update([(9_000_000_000, [(address, data, bus)])])
      values = parser[slot].vl[name]
      assert (values['BSM_BlindSpotIndicator_Left'], values['BSM_BlindSpotIndicator_Right']) == expected
