"""Learned torque values, one saved set per torque scale: each tune picks up what it learned itself, the stock scale stays
AdventurePilot's own param. Through torqued's real main loop, a drive at a time. PLAN v3 item 10, CONTRACTS section 6.
That a default install behaves like clean AdventurePilot is in fm_tests/test_stock_equivalence.py."""
import base64
import os
import shutil
import tempfile

import pytest

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.sunnypilot.fm_tests import torqued_bench
from openpilot.sunnypilot.fm_tests.controls_bench import ControlsBench

STOCK_KEY, MAP_KEY = 'LiveTorqueParameters', 'FM_LiveTorqueParametersByScale'
STOCK, HIGHWAY, AGGRESSIVE, CUSTOM, FM_MAX, FM_MAX_V2 = range(6)
LEARN, LOOK = 420, 2  # s: enough to have a valid fit; a glance at what a drive starts with


@pytest.fixture(autouse=True)
def own_params(monkeypatch):
  folder = tempfile.mkdtemp(prefix='fmtest', dir='/dev/shm' if os.path.isdir('/dev/shm') else None)
  monkeypatch.setenv('PARAMS_ROOT', folder + '/params')
  monkeypatch.delenv('OPENPILOT_PREFIX', raising=False)
  yield
  shutil.rmtree(folder, ignore_errors=True)


def tune(preset, low=0, high=0, up=3, down=5):
  return {'RivianSteerTune': preset, 'RivianSteerLowBoost': low, 'RivianSteerHighBoost': high, 'RivianSteerDeltaUp': up, 'RivianSteerDeltaDown': down}


def drive(settings, factor=2.6, seconds=LEARN):
  """(what the drive started with, what it ended with)"""
  sent = torqued_bench.drive(settings, seconds=seconds, factor=factor)
  return torqued_bench.learned(sent[0]), torqued_bench.learned(sent[-1])


def starts_with(settings):
  """The values the next drive would start with. Nothing it saves is kept."""
  params, before = Params(), {key: Params().get(key) for key in (STOCK_KEY, MAP_KEY)}
  start, _ = drive(settings, seconds=LOOK)
  for key, value in before.items():
    if value is None:
      params.remove(key)
    else:
      params.put(key, value, block=True)
  return start


FRESH = (2.8, 0.0, 0.07, 0, 50.0)


def is_fresh(values):
  return values[3] <= 5 and values[:3] == pytest.approx(FRESH[:3], abs=1e-6)


def saved():
  """Every set in the store: the stock one under its own name."""
  return {'stock': Params().get(STOCK_KEY), **(Params().get(MAP_KEY) or {})}


def last_saved(raw):
  with log.Event.from_bytes(raw) as event:
    m = event.lateralTorqueParameters
    return m.latAccelFactorFiltered, len(m.points), m.version


def test_back_and_forth_between_two_scales():
  _, stock_end = drive(tune(STOCK), factor=2.3)
  assert stock_end[0] < 2.77 and set(saved()) == {'stock'}  # learned something, in AdventurePilot's param only
  stock_bytes = saved()['stock']

  start, aggressive_end = drive(tune(AGGRESSIVE), factor=3.2)
  assert is_fresh(start) and aggressive_end[0] > 2.83  # its own start, not Stock's values
  assert saved()['stock'] == stock_bytes and len(saved()) == 2  # and Stock's set untouched, to the byte
  (name, entry), = Params().get(MAP_KEY).items()

  for settings, raw in ((tune(STOCK), stock_bytes), (tune(AGGRESSIVE), base64.b64decode(entry)), (tune(STOCK), stock_bytes)):
    start = starts_with(settings)
    factor, points, _ = last_saved(raw)
    assert start[0] == pytest.approx(factor, abs=2e-3) and abs(start[3] - points) <= 5
  start, _ = drive(tune(STOCK), factor=2.3)
  assert Params().get(MAP_KEY) == {name: entry}  # driving on Stock again changed nothing of Aggressive's
  assert start[0] < 2.77


@pytest.mark.parametrize('first,second', [
  (tune(STOCK), tune(FM_MAX)), (tune(STOCK), tune(CUSTOM, up=4, down=7)),  # stock's scale: faster steps don't change it
  (tune(AGGRESSIVE), tune(FM_MAX_V2)), (tune(AGGRESSIVE), tune(CUSTOM, low=100, high=100)), (tune(FM_MAX_V2), tune(CUSTOM, low=100, high=100, up=4, down=7)),
  (tune(HIGHWAY), tune(CUSTOM, high=100)), (tune(CUSTOM, low=50, high=20), tune(CUSTOM, low=50, high=20, up=4, down=6))])
def test_tunes_with_the_same_scale_share(first, second):
  drive(first, factor=2.3)
  before = saved()
  (raw,) = (base64.b64decode(v) if isinstance(v, str) else v for v in before.values() if v)
  assert last_saved(raw)[0] < 2.77 and starts_with(second)[0] == pytest.approx(last_saved(raw)[0], abs=2e-3)
  drive(second, factor=2.3, seconds=LOOK)
  assert set(saved()) == set(before)


@pytest.mark.parametrize('first,second', [
  (tune(STOCK), tune(HIGHWAY)), (tune(STOCK), tune(AGGRESSIVE)), (tune(FM_MAX), tune(FM_MAX_V2)), (tune(HIGHWAY), tune(AGGRESSIVE)),
  (tune(AGGRESSIVE), tune(CUSTOM, low=90, high=100)), (tune(CUSTOM, low=50), tune(CUSTOM, high=50)), (tune(CUSTOM, low=10), tune(STOCK))])
def test_other_scales_do_not(first, second):
  drive(first, factor=2.3)
  before = saved()
  assert is_fresh(starts_with(second))
  drive(second, factor=3.2, seconds=LOOK)
  after = saved()
  assert all(after[name] == data for name, data in before.items() if data is not None) and len([v for v in after.values() if v]) == 2


def test_stock_never_writes_the_new_param():
  for settings in ({}, tune(STOCK), tune(FM_MAX), tune(CUSTOM)):
    drive(settings, seconds=LOOK)
    assert Params().get(MAP_KEY) is None and Params().get(STOCK_KEY) is not None
  assert last_saved(Params().get(STOCK_KEY))[2] == 1  # AdventurePilot's own version number


def test_six_sets_are_kept_the_longest_unsaved_goes():
  scales = [tune(CUSTOM, low=percent) for percent in (10, 20, 30, 40, 50, 60)]
  names = []
  for settings in scales:
    drive(settings, seconds=LOOK)
    names.append(list(Params().get(MAP_KEY))[-1])
  assert list(Params().get(MAP_KEY)) == names and len(set(names)) == 6
  drive(scales[0], seconds=LOOK)  # used again: now the freshest
  drive(tune(AGGRESSIVE), seconds=LOOK)
  assert list(Params().get(MAP_KEY))[:-1] == [*names[2:], names[0]] and len(Params().get(MAP_KEY)) == 6


@pytest.mark.parametrize('junk', [b'{"broken', b'[1, 2]', b'"text"', b'', b'null'])
def test_an_unreadable_map_is_an_empty_one(junk):
  params = Params()
  drive(tune(STOCK), seconds=LOOK)
  stock = params.get(STOCK_KEY)
  with open(params.get_param_path(MAP_KEY), 'wb') as f:
    f.write(junk)
  assert is_fresh(drive(tune(AGGRESSIVE), seconds=LOOK)[0])
  assert len(params.get(MAP_KEY)) == 1 and params.get(STOCK_KEY) == stock


@pytest.mark.parametrize('junk', ['not base64 !', base64.b64encode(b'not a message').decode(), '', 7, None])
def test_an_unreadable_set_only_loses_itself(junk):
  params = Params()
  drive(tune(HIGHWAY), factor=2.3)
  highway = params.get(MAP_KEY)
  drive(tune(AGGRESSIVE), seconds=LOOK)
  (name,) = set(params.get(MAP_KEY)) - set(highway)
  params.put(MAP_KEY, {**highway, name: junk}, block=True)
  assert is_fresh(drive(tune(AGGRESSIVE), seconds=LOOK)[0])
  assert highway.items() <= params.get(MAP_KEY).items() and params.get(MAP_KEY)[name] != junk


@pytest.mark.parametrize('controller', [{'FM_SteerController': 0}, {'FM_SteerController': 0, 'TorqueControlTune': 0.0}, {'FM_SteerController': 1}],
                         ids=['stock', 'v0', 'starpilot'])
def test_learned_values_do_steer_his_truck(controller):
  """CONTRACTS section 7: on a default install torqued says useParams for the Rivian, and controlsd hands the live values to
  whichever controller runs, every frame."""
  sent = torqued_bench.drive({}, seconds=LOOK)
  assert all(m.useParams for m in sent)
  bench = ControlsBench(settings=controller)
  law, live = bench.controls.LaC, bench.sm['lateralTorqueParameters']
  live.useParams = sent[-1].useParams
  for values in ((2.6, 0.02, 0.09), (2.9, -0.03, 0.06)):
    live.latAccelFactorFiltered, live.latAccelOffsetFiltered, live.frictionCoefficientFiltered = values
    bench.step(v=20.0, curvature=0.002)
    used = law.torque_params
    assert (used.latAccelFactor, used.latAccelOffset, used.friction) == pytest.approx(values, abs=1e-6)
  live.useParams = False
  live.latAccelFactorFiltered = 1.0
  bench.step(v=20.0)
  assert law.torque_params.latAccelFactor == pytest.approx(2.9, abs=1e-6)
