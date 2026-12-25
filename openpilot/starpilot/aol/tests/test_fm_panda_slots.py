"""FM Pilot: the Rivian dual-intercept harness's red panda as pandas[1]. Its mirror-only config (rivian, exactly
SECONDARY_TX) is matched against CarParams but never grants controls, and in stock torque mode (one config) it is a
passive panda beyond the config list. Neither may turn the internal panda's checks off or on by itself."""
import pytest

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.starpilot.aol.panda_slots import authority_config, configured_pandas, mirror_config, passive_model
from openpilot.starpilot.aol.runtime import native_inventory_matches_cp
from openpilot.starpilot.aol.wire import PandaSlot, SafetyState

RIVIAN = int(car.CarParams.SafetyModel.rivian)
NO_OUTPUT = int(car.CarParams.SafetyModel.noOutput)
SILENT = int(car.CarParams.SafetyModel.silent)


def make_cp(*configs, alternative_experience=32):
  cp = car.CarParams.new_message()
  cp.brand = 'rivian'
  cp.alternativeExperience = alternative_experience
  cp.init('safetyConfigs', len(configs))
  for slot, (model, param) in zip(cp.safetyConfigs, configs, strict=True):
    slot.safetyModel = model
    slot.safetyParam = param
  return cp.as_reader()


def panda_states(*states):
  ps = log.Event.new_message().init('pandaStates', len(states))
  for panda, (model, param, allowed) in zip(ps, states, strict=True):
    panda.safetyModel = model
    panda.safetyParam = param
    panda.controlsAllowed = allowed
  return ps


def test_mirror_config():
  angle = make_cp(('rivian', 5), ('rivian', 2))
  assert not mirror_config(angle, 0) and mirror_config(angle, 1)
  assert authority_config(angle, 0) and not authority_config(angle, 1)
  assert not authority_config(angle, 2)
  # only slot 1+, only rivian, only exactly SECONDARY_TX
  assert not mirror_config(make_cp(('rivian', 2), ('rivian', 4)), 0)
  assert not mirror_config(make_cp(('rivian', 4), ('rivian', 3)), 1)
  assert not mirror_config(make_cp(('rivian', 4), ('ford', 2)), 1)
  assert not mirror_config(make_cp(('rivian', 4)), 1)
  # an ordinary second config keeps its authority
  honda = make_cp(('noOutput', 0), ('hondaBosch', 1))
  assert not authority_config(honda, 0) and authority_config(honda, 1)


def test_passive_model():
  assert passive_model(SILENT) and passive_model(NO_OUTPUT) and not passive_model(RIVIAN)
  cp = make_cp(('silent', 0), ('noOutput', 0), ('rivian', 0))
  assert [passive_model(c.safetyModel) for c in cp.safetyConfigs] == [True, True, False]


def test_configured_pandas():
  stock = make_cp(('rivian', 0))
  # stock torque mode: the red panda beyond the list is passive
  for model in ('noOutput', 'silent'):
    pairs = configured_pandas(stock, panda_states(('rivian', 0, True), (model, 0, False)))
    assert pairs is not None and [index for index, _, _ in pairs] == [0]
  assert configured_pandas(stock, panda_states(('rivian', 0, True), ('noOutput', 0, True))) is None
  assert configured_pandas(stock, panda_states(('rivian', 0, True), ('rivian', 2, False))) is None
  assert configured_pandas(stock, panda_states(('rivian', 0, True), ('noOutput', 1, False))) is None
  # angle modes: two configs need two pandas
  angle = make_cp(('rivian', 4), ('rivian', 2))
  assert configured_pandas(angle, panda_states(('rivian', 4, True))) is None
  assert len(configured_pandas(angle, panda_states(('rivian', 4, True), ('rivian', 2, False)))) == 2
  assert configured_pandas(make_cp(), panda_states(('rivian', 0, True))) is None


def slot(index, serial, model, param, allowed=False, **kw):
  return PandaSlot(index, serial, model, param, 32, allowed, **kw)


def state(owner_param, *slots):
  return SafetyState(1, True, 1, 2, RIVIAN, owner_param, True, False, True, False, 'internal', 'session', 1, tuple(slots))


@pytest.mark.parametrize('mirror_allowed', [False, True])
def test_inventory_mirror_is_matched_but_never_the_owner(mirror_allowed):
  cp = make_cp(('rivian', 4), ('rivian', 2))
  good = state(4, slot(0, 'internal', RIVIAN, 4, True), slot(1, 'red', RIVIAN, 2, mirror_allowed))
  assert native_inventory_matches_cp(good, cp)
  # the mirror must still be what CarParams says, and healthy
  assert not native_inventory_matches_cp(state(4, slot(0, 'internal', RIVIAN, 4, True), slot(1, 'red', RIVIAN, 6)), cp)
  assert not native_inventory_matches_cp(state(4, slot(0, 'internal', RIVIAN, 4, True), slot(1, 'red', NO_OUTPUT, 0)), cp)
  assert not native_inventory_matches_cp(state(4, slot(0, 'internal', RIVIAN, 4, True),
                                               slot(1, 'red', RIVIAN, 2, safetyRxChecksInvalid=True)), cp)
  # the red panda can't be the selected owner
  assert not native_inventory_matches_cp(SafetyState(1, True, 1, 2, RIVIAN, 2, True, False, True, False, 'red', 'session', 1,
                                                     good.pandaInventory), cp)


def test_inventory_two_ordinary_owners_still_rejected():
  cp = make_cp(('rivian', 4), ('rivian', 3))
  assert not native_inventory_matches_cp(state(4, slot(0, 'internal', RIVIAN, 4), slot(1, 'red', RIVIAN, 3)), cp)


def test_inventory_stock_torque_mode_extra_passive_panda():
  cp = make_cp(('rivian', 0))
  for model in (NO_OUTPUT, SILENT):
    assert native_inventory_matches_cp(state(0, slot(0, 'internal', RIVIAN, 0), slot(1, 'red', model, 0)), cp)
  assert not native_inventory_matches_cp(state(0, slot(0, 'internal', RIVIAN, 0), slot(1, 'red', NO_OUTPUT, 0, True)), cp)
  assert not native_inventory_matches_cp(state(0, slot(0, 'internal', RIVIAN, 0), slot(1, 'red', RIVIAN, 2)), cp)
  assert not native_inventory_matches_cp(state(0, slot(0, 'internal', RIVIAN, 0), slot(1, 'red', NO_OUTPUT, 0, heartbeatLost=True)), cp)
  # a single panda with a single config is unchanged
  assert native_inventory_matches_cp(state(0, slot(0, 'internal', RIVIAN, 0)), cp)
  # more configs than pandas is still rejected
  assert not native_inventory_matches_cp(state(4, slot(0, 'internal', RIVIAN, 4)), make_cp(('rivian', 4), ('rivian', 2)))


@pytest.mark.parametrize('steer_mode', [0, 1, 2])
@pytest.mark.parametrize('tune', [0, 1, 2, 3])
def test_the_internal_panda_owns_aol_in_every_steering_mode(steer_mode, tune):
  """The drive's real CarParams: the acknowledgement is checked against slot 0, not the last config (the mirror)."""
  from opendbc.car import gen_empty_fingerprint
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.rivian.steering_config import apply_steering_settings
  from opendbc.car.rivian.values import CAR, RivianFlags
  from openpilot.starpilot.aol.vehicle import native_matches_cp
  fp = gen_empty_fingerprint()
  fp[0][0x321] = 7
  cp = interfaces[CAR.RIVIAN_R1].get_params(CAR.RIVIAN_R1, fp, [], True, False, False)
  cp.flags |= RivianFlags.DUAL_INTERCEPT.value
  cp.alternativeExperience = 32
  apply_steering_settings(cp, steer_mode, tune, True)
  assert len(cp.safetyConfigs) == (1 if steer_mode == 0 else 2)
  param = int(cp.safetyConfigs[0].safetyParam)
  assert native_matches_cp(cp, RIVIAN, param)
  assert not native_matches_cp(cp, RIVIAN, 2) and not native_matches_cp(cp, RIVIAN, param ^ 32)
