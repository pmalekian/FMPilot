"""FM Max (steer_tune.py preset 4): the numbers of the StarPilot port it comes from, what the panda must allow for it, and
who may use it. PLAN section 3, 4.2, 6.2, 7."""
import json
import re
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car import structs
from opendbc.car.rivian import steer_tune
from opendbc.car.rivian.tests.test_fm_dual_intercept_detection import _cp
from opendbc.car.rivian.tests.test_harness_configs import _get_cp
from opendbc.sunnypilot.car.rivian.values import RivianSafetyFlagsSP

SP = json.loads((Path(__file__).parent / 'data' / 'sp_fm_max_tune.json').read_text())
RIVIAN_H = Path(__file__).parents[3] / 'safety' / 'modes' / 'rivian.h'
SPEEDS = np.arange(0.0, 45.0, 0.05)
FM_MAX = 4


def tune():
  return steer_tune.PRESETS[steer_tune.PRESET_FM_MAX]


def _get(**kw):
  return kw.get


def test_numbers_are_the_starpilot_ports():
  assert steer_tune.PRESET_FM_MAX == FM_MAX and RivianSafetyFlagsSP.FM_MAX_TORQUE == 4
  for i, v in enumerate(SP['speed']):
    assert (tune().steer_scale(v), tune().steer_cap(v)) == (SP['scale'][i], SP['cap'][i]), v
    assert tune().headroom(v) == pytest.approx(SP['headroom'][i], abs=1e-12), v
    assert (tune().delta_up_fast if v < steer_tune.FAST_RAMP_MAX_SPEED else tune().delta_up) == SP['up'][i], v
  assert tune().delta_down == SP['down'] and tune().high_angle_cap == SP['high_angle_cap'] == 1.0


def test_known_points():
  assert [tune().steer_scale(v) for v in (9, 13, 25, 27)] == [385, 350, 295, 275]
  assert [tune().steer_cap(v) for v in (0, 9, 17, 25, 27, 40)] == [580, 580, 332, 295, 275, 275]
  assert tune().headroom(9.0) == pytest.approx(580 / 385) and tune().headroom(17.0) == 1.0


def test_every_other_tune_is_untouched():
  for preset, t in steer_tune.PRESETS.items():
    if preset == FM_MAX:
      continue
    for v in np.arange(0, 40, 0.5):
      assert t.steer_scale(v) == t.steer_cap(v) == round(float(np.interp(v, *t.lookup)))
      assert t.headroom(v) == 1.0
    assert t.high_angle_cap == 0.95 and not t.fm_max
    assert getattr(t, 'delta_up_fast', None) in (None, t.delta_up)


def test_resolve():
  for raw in (4, '4', b'4'):
    assert steer_tune.resolve(_get(RivianSteerTune=raw)) == tune()
  assert steer_tune.resolve(_get(RivianSteerTune=5)) == steer_tune.STOCK


def test_controller_uses_it_only_with_its_own_panda_flag():
  fm, extended = _get(RivianSteerTune=4), _get(RivianSteerTune=2)
  assert steer_tune.for_controller(False, fm, fm_max_allowed=True) == tune()
  for flags in ((False, False), (True, False), (True, True)):  # both flags: neither envelope holds the other
    held = steer_tune.for_controller(flags[0], fm, fm_max_allowed=flags[1])
    assert held.lookup == steer_tune.STOCK.lookup and held.steer_cap(5.0) == 385 and not held.extended and not held.fm_max, flags
  assert steer_tune.for_controller(True, extended) == steer_tune.PRESETS[2]
  assert not steer_tune.for_controller(True, extended, fm_max_allowed=True).extended
  assert not steer_tune.for_controller(False, extended, fm_max_allowed=True).extended


@pytest.mark.parametrize('cp', [_cp, _get_cp], ids=['dual_intercept', 'torque_harness'])
def test_controller_headroom(cp):
  CP, CP_SP = cp(), structs.CarParamsSP()
  assert {steer_tune.controller_headroom(CP, CP_SP)(v) for v in (0., 9., 30.)} == {1.0}
  CP_SP.safetyParam = RivianSafetyFlagsSP.EXTENDED_TORQUE
  assert steer_tune.controller_headroom(CP, CP_SP)(9.0) == 1.0
  CP_SP.safetyParam = RivianSafetyFlagsSP.FM_MAX_TORQUE | RivianSafetyFlagsSP.ENHANCED_MADS
  assert steer_tune.controller_headroom(CP, CP_SP)(9.0) == pytest.approx(580 / 385)
  other = structs.CarParams(brand='toyota')
  assert steer_tune.controller_headroom(other, CP_SP)(9.0) == 1.0


# --- the panda's side: rivian.h (Stage 2 step 1) ----------------------------------------------------------------------
def _panda_block():
  src = RIVIAN_H.read_text()
  for block in re.findall(r'TorqueSteeringLimits \w+ = \{(.*?)\n  \};', src, re.S):
    if re.search(r'\.max_torque = 580\b', block):
      return block
  raise AssertionError('rivian.h has no 580 limits')


def test_panda_limits_are_the_starpilot_ports():
  block = _panda_block()
  number = lambda s: float(s.strip().rstrip('fU'))  # noqa: E731
  x, y = re.search(r'\.max_torque_lookup = \{\s*\{([^}]*)\},\s*\{([^}]*)\}', block).groups()
  assert [[number(v) for v in s.split(',') if v.strip()] for s in (x, y)] == SP['panda']['lookup']
  for key, name in (('max_rate_down', 'down'), ('max_rt_delta', 'rt_delta'), ('driver_torque_multiplier', 'driver_multiplier'),
                    ('driver_torque_allowance', 'driver_allowance')):
    assert int(number(re.search(r'\.' + key + r' = ([^,]+),', block).group(1))) == SP['panda'][name], key
  assert [int(v) for v in re.search(r'\.max_rate_up = \(?\w+ \? (\d+) : (\d+)', block).groups()] == [SP['panda']['up_fast'], SP['panda']['up']]
  for kept in ('has_steer_req_tolerance = true', 'min_valid_request_frames = 89', 'max_invalid_request_frames = 2', 'type = TorqueDriverLimited'):
    assert kept in block, kept


def test_every_request_fits_the_panda():
  """lateral.h with dynamic_max_torque: the lookup 1 m/s slower plus 1, truncated, at most .max_torque. Rate: 5 in python
  below 25 mph, in the panda below 12.5 m/s of its highest recent speed."""
  xs, ys = SP['panda']['lookup']
  allowed = np.minimum(np.trunc(np.interp(SPEEDS - 1.0, xs, ys) + 1.0), SP['panda']['max_torque'])
  assert all(tune().steer_cap(v) <= a for v, a in zip(SPEEDS, allowed, strict=True))
  assert steer_tune.FAST_RAMP_MAX_SPEED == pytest.approx(25 * 0.44704) and steer_tune.FAST_RAMP_MAX_SPEED < SP['panda']['fast_ramp_below'] == 12.5


# --- the torque channel (Stage 2 step 1) ------------------------------------------------------------------------------
@pytest.mark.parametrize('speed', [2.0, 9.0, 11.0, 11.3, 13.0, 20.0, 27.0])
@pytest.mark.parametrize('angle', [0.0, 120.0])
def test_channel_ramps_and_settles(speed, angle):
  from opendbc.car.rivian.ext_controller import ExternalController
  from opendbc.car.rivian.tests.test_harness_configs import _mock_cs
  CP = _get_cp()
  erc, cs = ExternalController(CP, tune()), _mock_cs(CP, v_ego=speed)
  cs.out.steeringAngleDeg = angle
  sent = []
  for _ in range(400):
    erc.update(cs, True, SimpleNamespace(torque=tune().headroom(speed), curvature=0.0))
    sent.append(erc.torque_limited)
  steps = np.diff([0, *sent])
  assert max(sent) == tune().steer_cap(speed)  # 100 % past 90 degrees too
  assert steps.max() == (5 if speed < 25 * 0.44704 else 3)


# --- the overlap (PLAN v3 item 6): it ends because torque holds the curve, not because time ran out -------------------
@pytest.mark.parametrize('wheel', [30.0, 95.0, 120.0, 250.0])
@pytest.mark.parametrize('speed', [2.0, 5.0, 8.0, 9.0, 11.1, 11.3, 12.0])
@pytest.mark.parametrize('preset', [0, 1, 2, 4])
def test_overlap_reaches_its_release_point(preset, speed, wheel):
  from opendbc.car.rivian.ext_controller import TORQUE_PREARM_EXIT_FRAC, ExternalController
  from opendbc.car.rivian.tests.test_harness_configs import _mock_cs
  CP, t = _get_cp(xnor_box=True), steer_tune.PRESETS[preset]
  for settle in (0, 40, 88):  # where the high-angle release falls in the ramp
    erc, cs = ExternalController(CP, t), _mock_cs(CP, v_ego=speed)
    cs.out.steeringAngleDeg, cs.toi_active = wheel, True
    ask = SimpleNamespace(torque=t.headroom(speed), curvature=0.0)
    erc.update(cs, True, ask)
    cs.eac_status = 2
    for _ in range(settle):
      erc.update(cs, True, ask)
    erc.force_torque, sent = True, []
    for _ in range(400):
      erc.update(cs, True, ask)
      sent.append(erc.torque_limited)
      if erc.torque_active:
        break
    assert erc.prearm_last_outcome == 'reached', (erc.prearm_last_outcome, erc.prearm_last_frames, erc.prearm_last_peak, erc.prearm_last_hold)
    assert erc.prearm_last_peak >= TORQUE_PREARM_EXIT_FRAC * erc.prearm_last_hold and erc.prearm_last_hold <= t.steer_cap(speed)
    if preset != 4:
      assert erc.prearm_last_frames < 150  # AP's limit, unchanged for the other tunes


@pytest.mark.parametrize('preset', [0, 2, 4])
def test_overlap_while_the_wheel_moves_through_90(preset):
  """The 2-frame releases start and stop as the wheel crosses 90 deg: anywhere in the ramp, either way, or back and forth."""
  from opendbc.car.rivian.ext_controller import ExternalController
  from opendbc.car.rivian.tests.test_harness_configs import _mock_cs
  CP, t, worst = _get_cp(xnor_box=True), steer_tune.PRESETS[preset], (0, None)
  paths = {f'{start} at {rate} deg/s': (lambda i, start=start, rate=rate: start + rate * i / 100) for start in (30, 60, 80, 89)
           for rate in (10, 40, 90)}
  paths |= {f'{start} at {-rate} deg/s': (lambda i, start=start, rate=rate: start - rate * i / 100) for start in (95, 110, 150) for rate in (10, 40, 90)}
  paths |= {f'around 90, {period} frames': (lambda i, period=period: 90 + 12 * np.sin(2 * np.pi * i / period)) for period in (60, 150, 300)}
  for speed in (5.0, 8.0, 11.0, 11.17, 11.2, 11.5, 12.0):
    for name, path in paths.items():
      for wait in (0, 30, 60, 89):  # held on angle this long first: moves the crossing against the release cycle
        erc, cs = ExternalController(CP, t), _mock_cs(CP, v_ego=speed)
        cs.toi_active, ask = True, SimpleNamespace(torque=t.headroom(speed), curvature=0.0)
        cs.out.steeringAngleDeg = float(path(0))
        erc.update(cs, True, ask)
        cs.eac_status = 2
        for i in range(wait):
          cs.out.steeringAngleDeg = float(path(i))
          erc.update(cs, True, ask)
        erc.force_torque = True
        for i in range(400):
          cs.out.steeringAngleDeg = float(path(wait + i))
          erc.update(cs, True, ask)
          if erc.torque_active or erc.prearm_last_outcome:
            break
        assert erc.prearm_last_outcome == 'reached', (speed, name, wait, erc.prearm_last_outcome, erc.prearm_last_frames)
        worst = max(worst, (erc.prearm_last_frames, (speed, name, wait)))
  assert worst[0] < (200 if preset == 4 else 150), worst
  print('slowest overlap', preset, worst)
