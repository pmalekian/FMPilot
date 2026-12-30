"""With every option at its default this tree steers exactly like clean AdventurePilot 7176ee58a: same bytes on the bus,
same controller output, same desires and curvature. PLAN 6.1.

record_stock.py runs in its own process with an empty Params folder; the clean base was recorded the same way into
fixtures/stock_7176ee58a.vec. FM_STOCK_TREE=<checkout of the base> records it again instead of reading the fixture.
"""
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import pytest

from openpilot.sunnypilot.fm_tests import drives, planner_bench

HERE = Path(__file__).resolve().parent
TREE = HERE.parents[2]
DUAL_INTERCEPT, SECONDARY_TX = 4, 2
LOG = ('speed', 'angle', 'torque', 'torque_limited', 'reported', 'angle_command', 'angle_active', 'torque_active', 'overlap', 'request', 'curvature', 'toi')


def record(tree):
  with tempfile.TemporaryDirectory(dir='/dev/shm' if os.path.isdir('/dev/shm') else None) as folder:
    paths = [str(Path(tree) / p) for p in ('', 'opendbc_repo', 'msgq_repo', 'rednose_repo', 'tinygrad_repo', 'teleoprtc_repo', 'panda')]
    env = {**os.environ, 'PYTHONPATH': ':'.join(paths), 'PARAMS_ROOT': folder + '/params', 'PYTHONDONTWRITEBYTECODE': '1'}
    env.pop('OPENPILOT_PREFIX', None)
    done = subprocess.run([sys.executable, str(HERE / 'record_stock.py'), folder + '/out.vec'], env=env, cwd=tree, capture_output=True, text=True, timeout=300)
    assert done.returncode == 0, done.stderr[-3000:]
    return read(folder + '/out.vec')


def read(path):
  with np.load(path) as f:
    return {k: f[k] for k in f.files}


@pytest.fixture(scope='module')
def stock():
  tree = os.environ.get('FM_STOCK_TREE')
  return record(tree) if tree else read(HERE / 'fixtures' / 'stock_7176ee58a.vec')


@pytest.fixture(scope='module')
def ours():
  return record(TREE)


def explain(a, b, name):
  """Where two drives part, in the numbers behind the bytes."""
  n = min(len(a), len(b))
  first = int(np.flatnonzero((a[:n] != b[:n]).any(axis=1))[0]) if (a[:n] != b[:n]).any() else n
  row = {k: (float(a[first][i]), float(b[first][i])) for i, k in enumerate(LOG) if first < n and a[first][i] != b[first][i]}
  return f'{name}: first difference at frame {first} (stock, ours): {row}'


CUT_SHORT = 'cut_short'  # the one drive where this tree does something else on purpose


@pytest.mark.parametrize('name', [name for name in drives.DRIVES if name != CUT_SHORT])
def test_dual_intercept_sends_what_ap_sends_on_its_own_angle_harness(stock, ours, name):
  """His truck: every frame on the internal panda's buses equals the xnor angle harness on the clean base; the red panda
  gets the 0x110 / 0x100 copies on bus 4 every frame and nothing else."""
  for part in ('index', 'data'):
    assert np.array_equal(stock[f'can/angle/{name}/{part}'], ours[f'can/dual/{name}/{part}']), \
      explain(stock[f'can/angle/{name}/trace'], ours[f'can/dual/{name}/trace'], name)
  assert np.array_equal(stock[f'can/angle/{name}/trace'], ours[f'can/dual/{name}/trace']), 'reported torque or state'
  frames, copied = ours[f'copies/{name}']
  assert frames == copied == drives.DRIVES[name][2]


def test_an_overlap_cut_short_is_the_only_difference(stock, ours):
  """Always-Torque Below Speed ends while torque still builds up under the angle. AdventurePilot leaves that torque request on
  until the next switch, this tree ends it with the forced torque (approved by Frankie, Dec 29, 2026). Up to there every byte is
  the same; from there to the next grab only the torque message differs, and angle steers the same."""
  index, data = ([part[f'can/{tag}/{CUT_SHORT}/{k}'] for part, tag in ((stock, 'angle'), (ours, 'dual'))] for k in ('index', 'data'))
  a, b = (dict(zip(LOG, part[f'can/{tag}/{CUT_SHORT}/trace'].T, strict=True)) for part, tag in ((stock, 'angle'), (ours, 'dual')))
  assert np.array_equal(index[0], index[1]) and len(data[0]) == len(data[1])
  differs = {(int(index[0][m][0]), int(index[0][m][1])) for m in np.unique(np.repeat(np.arange(len(index[0])), index[0][:, 3])[data[0] != data[1]])}
  ended, grab = int(np.flatnonzero(np.diff(b['overlap']) < 0)[0]) + 1, int(np.flatnonzero(np.diff(b['torque_active']) > 0)[-1]) + 1
  assert ended == min(frame for frame, _ in differs) and grab - ended > 200
  assert {address for frame, address in differs if frame < grab} == {0x120}
  assert a['overlap'][ended:grab].all() and a['toi'][ended:grab].all()  # theirs stays on
  assert not any(b[k][ended:grab].any() for k in ('overlap', 'toi', 'torque'))
  for k in ('speed', 'angle', 'angle_command', 'angle_active', 'torque_active', 'curvature'):
    assert np.array_equal(a[k][:grab], b[k][:grab]), k


def test_the_drives_do_reach_every_case(stock):
  t = {name: dict(zip(LOG, stock[f'can/angle/{name}/trace'].T, strict=True)) for name in drives.DRIVES}
  to_torque = lambda name: int((np.diff(t[name]['torque_active']) > 0).sum())  # noqa: E731
  to_angle = lambda name: int(((np.diff(t[name]['angle_active']) > 0) & (t[name]['torque_active'][:-1] > 0)).sum())  # noqa: E731
  for name in ('override', 'override_highway', 'epas_dead', 'below_speed', 'below_speed_tight', 'icon_tap'):
    assert to_torque(name) >= 1 and to_angle(name) >= 1, name
  for name in ('late_rack', 'error_at_start'):
    assert to_angle(name) == 1, name
  for name in ('below_speed', 'below_speed_tight', 'icon_tap'):
    assert t[name]['overlap'].sum() > 20, name
  back, again = (np.flatnonzero(np.diff(t['regrab'][k]) > 0) + 1 for k in ('angle_active', 'torque_active'))
  assert 20 <= again[1] - back[1] <= 50  # his hand is back 0.2 s after angle got the wheel
  assert not t['torque_only']['angle_active'].any() and np.abs(t['torque_only']['torque']).max() == 385
  assert np.abs(t['torque_only']['angle']).max() > 95  # past 90 deg: the 2-frame releases and the 95 % cap


@pytest.mark.parametrize('name', ['steady', 'override', 'faults'])
def test_plain_torque_harness(stock, ours, name):
  for part in ('index', 'data', 'trace'):
    assert np.array_equal(stock[f'can/torque/{name}/{part}'], ours[f'can/torque/{name}/{part}']), part


def test_car_params(stock, ours):
  for key in ('torque/0', 'torque/1', 'xnor/0', 'xnor/1'):
    assert json.loads(str(stock['car/' + key])) == json.loads(str(ours['car/' + key])), key
  for long in '01':
    want, got = (json.loads(str(x)) for x in (stock['car/xnor/' + long], ours['car/dual/' + long]))
    got['CP']['flags'] &= ~DUAL_INTERCEPT
    red = got['CP']['safetyConfigs'].pop()
    assert red['safetyParam'] == SECONDARY_TX and got == want


@pytest.mark.parametrize('law', ['v1', 'v0'])
def test_stock_torque_controllers(stock, ours, law):
  assert str(stock[f'controller/{law}/class']) == str(ours[f'controller/{law}/class'])
  np.testing.assert_array_equal(stock[f'controller/{law}'], ours[f'controller/{law}'])


@pytest.mark.parametrize('part', ['blendful', 'desire_fresh/0', 'desire_fresh/1', 'controlsd', 'modeld/default', 'modeld/blendful', 'modeld/lane_turn'])
def test_model_side_and_controlsd(stock, ours, part):
  """desire_fresh: Lane Turn Desire off and on, every press begun with lateral on. controlsd: curvature and torque that leave
  state_control. modeld: the desire the network gets and what modeld_v2's main loop sends. Turn signals are in all of them, so Turn
  Assist's hooks run, switched off."""
  np.testing.assert_array_equal(stock[part], ours[part])


@pytest.mark.parametrize('lane_turn', [0, 1])
def test_a_press_held_since_before_engaging_is_the_only_difference(stock, ours, lane_turn):
  """openpilot #39549, always on: clean AdventurePilot starts a lane change from it, this tree doesn't. With those presses in, this
  tree does exactly what AdventurePilot does without them."""
  held, fresh = f'desire/{lane_turn}', f'desire_fresh/{lane_turn}'
  np.testing.assert_array_equal(ours[held], stock[fresh])
  started = lambda rows: int((np.diff((rows[:, 1] == 2).astype(int)) > 0).sum())  # noqa: E731  laneChangeStarting
  assert started(stock[held]) > started(ours[held]) > 10


@pytest.mark.parametrize('part', ['published', 'saved/420', 'saved/30'])
def test_learned_torque_values(stock, ours, part):
  """torqued on a default install: the same values, saved in the same bytes, picked up again by the next drive."""
  np.testing.assert_array_equal(stock[f'torqued/{part}'], ours[f'torqued/{part}'])


@pytest.mark.parametrize('part', [*(f'planner/{name}' for name in (*planner_bench.DRIVES, 'speed_boost')), *(f'longcontrol/{h}' for h in (-0.2, 0.0, 0.25))])
def test_longitudinal(stock, ours, part):
  """Set Speed Assist and Crawl Guard off: the planner's and the longitudinal controller's output, bit for bit."""
  np.testing.assert_array_equal(stock[part], ours[part])


def test_the_longitudinal_drives_do_something(stock):
  x = dict(zip(planner_bench.KEYS, stock['planner/behind_a_lead'].T, strict=True))
  assert x['v'].min() == 0.0 and x['v'].max() > 19 and len(np.unique(x['source'])) >= 3 and x['should_stop'].any()
  assert not np.array_equal(stock['planner/speed_boost'], stock['planner/free_road'])
  creeps = stock['longcontrol/0.25']  # clean AdventurePilot: next to no braking, or throttle, for a plan of -0.13
  assert (creeps[(creeps[:, 2] < 0.6) & (creeps[:, 2] > 0.3), 0] > -0.02).all()


@pytest.mark.parametrize('part', ['sustained/dropped', 'just_under/dropped', 'just_under/counter', 'with_cruise'])
def test_a_panda_that_refuses_steering(stock, ours, part):
  """MADS without cruise drops after as many steps in a row as before, and selfdrived's own counter with cruise is the same."""
  a, b = stock[f'mismatch/{part}'], ours[f'mismatch/{part}']
  if part == 'just_under/counter':  # up to the first good step
    a, b = a[:499], b[:499]
  np.testing.assert_array_equal(a, b)
  if part == 'sustained/dropped':
    assert a[0] == 300 + 199  # 200 steps, 2.0 s
  if part == 'just_under/dropped':
    assert a[0] == -1


def test_what_the_mismatch_counter_does_differently(stock, ours):
  """Single bad samples no longer add up over a drive. The other side of it: refused for 1.9 s, allowed for 0.1 s and refused again
  dropped steering at 2.1 s on clean AdventurePilot, here it goes on (the panda blocks what it refuses in both)."""
  assert stock['mismatch/isolated/dropped'][0] == 500 + 19 * 1000 + 9 and ours['mismatch/isolated/dropped'][0] == -1
  assert ours['mismatch/isolated/counter'].max() == 10
  assert stock['mismatch/come_and_go/dropped'][0] == 100 + 209 and ours['mismatch/come_and_go/dropped'][0] == -1
  assert ours['mismatch/come_and_go/counter'].max() == 190


def test_sunnylink_settings_only_grew():
  """No stock row disappeared or changed its param's choices, except the ones PLAN section 2 changes."""
  from openpilot.sunnypilot.sunnylink.tools import compile_settings_ui  # noqa: F401  (the page sources stay compiled; test_compile_settings_ui checks that)
  ours_ui = settings_rows(json.loads((TREE / 'openpilot/sunnypilot/sunnylink/settings_ui.json').read_text()))
  stock_ui = json.loads((HERE / 'fixtures' / 'stock_settings_rows.json').read_text())
  assert set(stock_ui) <= set(ours_ui)
  changed = {k for k, v in stock_ui.items() if ours_ui[k] != v}
  assert changed <= {'RivianSteerTune', 'RivianEnableAngleSteering'}, changed
  assert ours_ui['RivianSteerTune'][:4] == stock_ui['RivianSteerTune']  # the stock tunes keep their numbers; FM Max added


def settings_rows(node):
  """{param key: [option values]} of every row, at any depth."""
  rows = {}
  if isinstance(node, dict):
    if isinstance(node.get('key'), str) and 'widget' in node:
      rows[node['key']] = [o.get('value') for o in node.get('options') or []]
    node = list(node.values())
  if isinstance(node, list):
    for child in node:
      rows.update(settings_rows(child))
  return rows
