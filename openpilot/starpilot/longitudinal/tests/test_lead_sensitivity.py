"""Custom Lead Sensitivity in radard: the toggle and the cutoffs.

From FM Pilot's AdventurePilot build (sunnypilot, MIT), adjusted to the fixed values and StarPilot's radard.
"""
import random
from pathlib import Path
from types import SimpleNamespace

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.radard import KalmanParams, Track, get_lead, get_lead_custom
from openpilot.starpilot.longitudinal.lead_sensitivity import CUSTOM, KEY, LeadSensitivityConfig, LeadSensitivitySettings, supported

STOCK = LeadSensitivityConfig(camera=0.5, radar=0.5, smooth=False, ignore_ghosts=False)
CUTOFFS = LeadSensitivityConfig(smooth=False, ignore_ghosts=False)  # the fixed cutoffs alone


def lead_msg(x=40.0, y=0.0, v=20.0, a=0.0, prob=0.99):
  """Camera lead in the model frame (y right-positive; radard compares the radar's yRel to -y)."""
  return SimpleNamespace(x=[x], xStd=[2.0], y=[y], yStd=[1.0], v=[v], vStd=[1.5], a=[a], aStd=[1.0], prob=prob)


def track(ident, d_rel, y_rel, v_lead, v_ego):
  t = Track(ident, v_lead, KalmanParams(DT_MDL))
  t.update(d_rel, y_rel, v_lead - v_ego, v_lead)
  return t


def custom(tracks, msg, v_ego, config, prob=None, low_speed_override=True, **kwargs):
  prob = msg.prob if prob is None else prob
  return get_lead_custom(v_ego, True, {t.identifier: t for t in tracks}, msg, v_ego, prob, config,
                         low_speed_override=low_speed_override, **kwargs)


def stock(tracks, msg, v_ego, prob=None, low_speed_override=True):
  prob = msg.prob if prob is None else prob
  return get_lead(v_ego, True, {t.identifier: t for t in tracks}, msg, v_ego, prob,
                  low_speed_override=low_speed_override)


# --- the toggle ---

class SavedParams:
  """The saved files radard reads the toggle from."""
  def __init__(self, path, **values):
    self.path = Path(path)
    for key, value in values.items():
      self.save(key, value)

  def save(self, key, value):
    (self.path / key).write_bytes(value)

  def get_param_path(self, key):
    return str(self.path / key)


def test_one_toggle_turns_everything_on(tmp_path):
  assert LeadSensitivitySettings().config is None
  params = SavedParams(tmp_path)
  assert LeadSensitivitySettings(params).config is None  # off by default
  params.save(KEY, b'1')
  config = LeadSensitivitySettings(params).config
  assert config is CUSTOM
  assert (config.camera, config.radar, config.smooth, config.ignore_ghosts) == (0.45, 0.35, True, True)
  for value in (b'0', b'', b'2', b'true'):
    params.save(KEY, value)
    assert LeadSensitivitySettings(params).config is None


def test_safe_mode_turns_it_off(tmp_path):
  assert LeadSensitivitySettings(SavedParams(tmp_path, **{KEY: b'1', 'SafeMode': b'1'})).config is None
  assert LeadSensitivitySettings(SavedParams(tmp_path, **{KEY: b'1', 'SafeMode': b'0'})).config is CUSTOM


def test_param_is_one_bool_default_off():
  from openpilot.common.params import Params, ParamKeyType
  params = Params()
  assert params.get_type(KEY) == ParamKeyType.BOOL and params.get_default_value(KEY) is False
  keys = {key.decode() if isinstance(key, bytes) else key for key in params.all_keys()}
  assert not keys & {'CameraLeadConfidence', 'RadarLeadConfidence', 'SmoothLeadHandoffs', 'IgnoreStationaryRadarGhosts'}


def test_toggle_reread_once_per_second(tmp_path):
  params = SavedParams(tmp_path, **{KEY: b'1'})
  settings = LeadSensitivitySettings(params)
  settings.update()  # frame 0 reads
  params.save(KEY, b'0')
  for _ in range(round(1 / DT_MDL) - 1):
    settings.update()
  assert settings.config is CUSTOM
  settings.update()
  assert settings.config is None


def test_only_the_rivian_port_with_openpilot_longitudinal():
  from opendbc.car.honda.interface import CarInterface as Honda
  from opendbc.car.honda.values import CAR as HONDA
  from opendbc.car.rivian.tests.test_fm_angle_harness import car_params
  assert supported(car_params(1, 3, alpha=True)) and supported(car_params(0, 0, alpha=True))
  assert not supported(car_params(1, 3, alpha=False)) and not supported(None)
  assert not supported(Honda.get_non_essential_params(HONDA.HONDA_CIVIC))


# --- radard ---

def test_stock_cutoffs_match_stock_get_lead():
  rng = random.Random(0)
  for _ in range(2000):
    v_ego = rng.uniform(0., 35.)
    tracks = [track(i, rng.uniform(1., 120.), rng.uniform(-4., 4.), rng.uniform(0., 35.), v_ego) for i in range(rng.randint(0, 4))]
    msg = lead_msg(x=rng.uniform(2., 120.), y=rng.uniform(-4., 4.), v=rng.uniform(0., 35.), a=rng.uniform(-4., 2.),
                   prob=rng.uniform(0., 1.))
    low_speed_override = rng.random() < 0.5
    assert custom(tracks, msg, v_ego, STOCK, low_speed_override=low_speed_override) == \
           stock(tracks, msg, v_ego, low_speed_override=low_speed_override)


def test_radar_confirmed_car_followed_below_stock_cutoff():
  v_ego = 25.
  car = track(1, 58.5, 0., 22., v_ego)
  msg = lead_msg(x=60., v=22., prob=0.38)
  assert not stock([car], msg, v_ego)['present']
  out = custom([car], msg, v_ego, CUTOFFS)
  assert out['present'] and out['radar'] and out['radarTrackId'] == 1


def test_camera_only_car_needs_camera_cutoff():
  v_ego = 25.
  msg = lead_msg(x=60., v=22.)
  assert not custom([], msg, v_ego, CUTOFFS, prob=0.40)['present']
  out = custom([], msg, v_ego, CUTOFFS, prob=0.47)
  assert out['present'] and not out['radar']


def test_radar_cutoff_above_camera_has_no_effect():
  v_ego = 25.
  car = track(1, 58.5, 0., 22., v_ego)
  msg = lead_msg(x=60., v=22., prob=0.42)
  out = custom([car], msg, v_ego, LeadSensitivityConfig(camera=0.40, radar=0.50, smooth=False, ignore_ghosts=False))
  assert out['radar'] and out['radarTrackId'] == 1


def test_low_speed_override_unchanged():
  v_ego = 3.
  obstacle = track(9, 8., 0.2, 0., v_ego)
  msg = lead_msg(x=30., v=8., prob=0.99)
  out = custom([obstacle], msg, v_ego, CUTOFFS)
  assert out['radar'] and out['radarTrackId'] == 9
