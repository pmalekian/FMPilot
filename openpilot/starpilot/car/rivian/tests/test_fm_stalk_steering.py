"""FM Pilot stalk steering (AdventurePilot's Rivian Enhanced MADS on StarPilot's AOL): a stalk-up click from idle
toggles steering; with cruise engaged it stays the cancel. Panda grant, carstate mapping and the AOL intent."""
from types import SimpleNamespace

import pytest
from opendbc.car import structs
from opendbc.car.rivian.carstate import CarState
from opendbc.car.rivian.tests.test_base_driving import ControllerRig
from opendbc.car.rivian.values import RivianSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.starpilot.car.rivian.aol import RivianStockCardIntent

ButtonType = structs.CarState.ButtonEvent.Type
STALK = int(RivianSafetyFlags.STALK_STEERING)


class StalkRig:
  def __init__(self, param=STALK, alternative=32):
    self.car = ControllerRig()
    self.native = libsafety_py.libsafety
    self.native.init_tests()
    self.native.set_alternative_experience(alternative)
    assert self.native.set_safety_hooks(structs.CarParams.SafetyModel.rivian, param) == 0
    self.native.set_aol_test_heartbeat(True)
    self.tick = 0
    for _ in range(3):
      self.feed(feature=0)

  def feed(self, *, stalk=0, request=1, **kwargs):
    self.tick += 1
    self.native.set_timer(1_000_000 + self.tick * 10_000)
    self.car.feed(**kwargs)
    frames = [f for f in self.car.last_frames if not (f[0] == 0x162 and f[2] == 0)]
    frames.append(self.car.packer.make_can_msg('VDM_AdasSts', 0, {'VDM_AdasStatus_Counter': self.car.tick % 15,
                                                                 'VDM_UserAdasRequest': stalk}))
    for address, data, bus in frames:
      assert self.native.safety_rx_hook(libsafety_py.make_CANPacket(address, bus, data))
    self.native.safety_tick()
    self.native.aol_set_host_request(request)
    return self.native.aol_get_permission_mask()


def test_stalk_click_from_idle_grants_lateral():
  rig = StalkRig()
  assert rig.feed(feature=0) == 0  # standby is not a grant
  assert rig.feed(feature=0, stalk=1) == 0  # grant and request at the same instant can't join
  assert rig.feed(feature=0) == 1
  assert not rig.native.get_controls_allowed()  # lateral only
  assert rig.feed(feature=0, brake=True) == 1  # a brake keeps it
  assert rig.feed(feature=0, request=0) == 0


def test_no_grant_without_the_setting_or_aol():
  for param, alternative in ((0, 32), (STALK, 0)):
    rig = StalkRig(param=param, alternative=alternative)
    rig.feed(feature=0, stalk=1)
    assert rig.feed(feature=0) == 0
    assert rig.feed(feature=0) == 0


def test_click_with_cruise_engaged_is_not_a_grant():
  rig = StalkRig()
  rig.feed(feature=1)
  assert rig.feed(feature=1) == 1  # the engagement's own grant
  assert rig.feed(feature=1, gear=1) == 0  # Park ends that session
  rig.feed(feature=1, gear=4, request=0)
  rig.feed(feature=1, stalk=1, request=0)  # cruise still engaged: the click is the cancel, not a grant
  assert rig.feed(feature=1) == 0


def test_held_stalk_and_up2_release_grant_once():
  rig = StalkRig()
  rig.feed(feature=0, stalk=2)
  rig.feed(feature=0, stalk=1)  # UP_2's release passes UP_1: no grant
  assert rig.feed(feature=0) == 0


def test_unanswered_grant_lapses():
  rig = StalkRig()
  rig.feed(feature=0, stalk=1, request=0)
  for _ in range(35):  # > 300 ms with no host request
    rig.feed(feature=0, request=0)
  assert rig.feed(feature=0) == 0


def test_corrupt_stalk_frame_is_refused():
  rig = StalkRig()
  address, data, bus = rig.car.packer.make_can_msg('VDM_AdasSts', 0, {'VDM_AdasStatus_Counter': 3, 'VDM_UserAdasRequest': 1})
  data = bytes([data[0] ^ 0xFF]) + data[1:]
  assert not rig.native.safety_rx_hook(libsafety_py.make_CANPacket(address, bus, data))


class TestCarStateMapping:
  def cs(self):
    from opendbc.car import gen_empty_fingerprint
    from opendbc.car.car_helpers import interfaces
    from opendbc.car.rivian.steering_config import apply_steering_settings
    from opendbc.car.rivian.values import CAR
    fp = gen_empty_fingerprint()
    fp[0][0x321] = 7
    CP = apply_steering_settings(interfaces[CAR.RIVIAN_R1].get_params(CAR.RIVIAN_R1, fp, [], False, False, False), 0, 0, True)
    CP.alternativeExperience = 32
    return CarState(CP)

  def events(self, cs, sequence, cruise=False):
    out = []
    for request in sequence:
      out.append([(e.type, e.pressed) for e in cs._stalk_events(request, cruise)])
    return out

  def test_click_from_idle_is_a_late_lkas(self):
    assert self.events(self.cs(), [0, 1, 1, 0]) == [[], [], [(ButtonType.lkas, True)], [(ButtonType.lkas, False)]]

  def test_short_click(self):
    assert self.events(self.cs(), [1, 0]) == [[], [(ButtonType.lkas, True), (ButtonType.lkas, False)]]

  def test_click_with_cruise_is_the_cancel(self):
    assert self.events(self.cs(), [1, 0], cruise=True) == [[(ButtonType.cancel, True)], [(ButtonType.cancel, False)]]

  def test_way_to_up2_toggles_nothing(self):
    assert self.events(self.cs(), [1, 2, 2, 1, 0]) == [[], [], [], [], []]


def car_state(**kw):
  values = {'canValid': True, 'gearShifter': structs.CarState.GearShifter.drive}
  values.update(kw)
  cs = structs.CarState(**{k: v for k, v in values.items() if k not in ('available', 'engaged', 'events')})
  cs.cruiseState.available = kw.get('available', True)
  cs.cruiseState.enabled = kw.get('engaged', False)
  cs.buttonEvents = [structs.CarState.ButtonEvent(type=t, pressed=p) for t, p in kw.get('events', [])]
  return cs.as_reader()


@pytest.fixture
def intent():
  settings = SimpleNamespace(enabled=True, cancel_actions=(0, 0, 0), lkas_action=0, main_action=0, distance_actions=(),
                             mode_actions=(), custom_actions=(), default_physical_buttons=True)
  i = RivianStockCardIntent.__new__(RivianStockCardIntent)
  RivianStockCardIntent.__init__(i, settings, stalk_steering=True)
  return i


def test_intent_toggles_on_then_off(intent):
  intent._stalk_toggle(car_state(), now_ns=10, fault_active=False)
  assert intent.allowed_latch and not intent.pause_lateral
  intent._stalk_toggle(car_state(), now_ns=20, fault_active=False)
  assert not intent.allowed_latch


@pytest.mark.parametrize('blocker', ['engaged', 'park', 'fault', 'disabled'])
def test_intent_does_not_arm_when_blocked(intent, blocker):
  kw = {}
  if blocker == 'engaged':
    kw['engaged'] = True
  elif blocker == 'park':
    kw['gearShifter'] = structs.CarState.GearShifter.park
  elif blocker == 'fault':
    kw['steerFaultTemporary'] = True
  else:
    intent.settings.enabled = False
  intent._stalk_toggle(car_state(**kw), now_ns=10, fault_active=False)
  assert not intent.allowed_latch
