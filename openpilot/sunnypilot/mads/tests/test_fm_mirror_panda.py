"""FM Pilot (fm-dev-sync-a): the Rivian dual-intercept harness's red panda mirrors the angle/status copies only and never
grants controls. The controls-allowed agreement checks must skip it: before, every engagement ended in
controlsMismatchLateral about 4 s in (route 0000010f--485e6740c6). Any other panda still counts. Ported from FM Pilot
c6f282951 (77e424e37)."""
from opendbc.car import structs
from opendbc.car.rivian.values import RivianSafetyFlags
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.mads.helpers import is_mirror_panda
from openpilot.sunnypilot.mads.tests.test_mads_steering_mode import make_mads, make_panda_state
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake

SafetyModel = structs.CarParams.SafetyModel


def _cp(brand="rivian", second_param=RivianSafetyFlags.SECONDARY_TX):
  cp = structs.CarParams()
  cp.brand = brand
  a, b = structs.CarParams.SafetyConfig(), structs.CarParams.SafetyConfig()
  a.safetyModel = b.safetyModel = SafetyModel.rivian
  a.safetyParam = int(RivianSafetyFlags.ANGLE_CONTROL)  # AP's internal panda config on the harness
  b.safetyParam = int(second_param)
  cp.safetyConfigs = [a, b]
  return cp


class TestMirrorPanda(OpenpilotTestCase):
  def test_is_mirror_panda(self):
    assert is_mirror_panda(_cp(), 1)
    assert not is_mirror_panda(_cp(), 0)            # the internal panda gates actuation
    assert not is_mirror_panda(_cp(), 2)            # no such config
    assert not is_mirror_panda(_cp(second_param=0), 1)
    assert not is_mirror_panda(_cp(brand="hyundai"), 1)

  def _counter(self, mocker, second_param):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    sd.CP = _cp(second_param=second_param)
    mads.active = True
    sd.enabled = False
    internal = make_panda_state(mocker, True)
    internal.safetyModel = SafetyModel.rivian
    red = make_panda_state(mocker, False)
    red.safetyModel = SafetyModel.rivian
    sd.sm['pandaStates'] = [internal, red]
    for _ in range(5):
      mads.data_sample()
    return mads.lateral_mismatch_counter

  def test_mads_skips_the_mirror_panda(self, mocker):
    assert self._counter(mocker, RivianSafetyFlags.SECONDARY_TX) == 0

  def test_mads_still_checks_a_gating_second_panda(self, mocker):
    assert self._counter(mocker, 0) == 5
