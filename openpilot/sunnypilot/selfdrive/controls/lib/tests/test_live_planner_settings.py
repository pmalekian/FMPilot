"""The planner's settings follow the store while driving, and the speed learner's own writes don't count as the driver's."""
from types import SimpleNamespace
from unittest import mock

import pytest

from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.sunnypilot.selfdrive.controls.lib import longitudinal_planner as lp


class Store(dict):
  def get(self, key, return_default=False):
    return self[key]

  def get_bool(self, key):
    return bool(self[key])


def planner(kit=False, **settings):
  p = lp.LongitudinalPlannerSP.__new__(lp.LongitudinalPlannerSP)
  p._params = Store(SPStopDistance=60, SPStopDistancePersonality=False, SPFollowingTimeOffset=0, SPLiveSpeedCorrectionEnabled=False,
                    SPCruiseSpeedOffset=0, RivianMaxCruiseSpeed=0, IsMetric=False, **settings)
  p.mpc, p.limit_sets_speed, p.openpilot_longitudinal = SimpleNamespace(), not kit, True
  p._spd_offset_read = p._spd_offset_learned = None
  p._settings_frame, p.events_sp, p.e2e_alerts_helper = 0, mock.Mock(), mock.Mock()
  p._update_curve_speed, p._update_speed_learner = mock.Mock(), mock.Mock()
  p._read_settings()
  return p


def drive(p, frames=lp.SETTINGS_REFRESH_FRAMES):
  for _ in range(frames):
    p.update({})


def test_changes_arrive_within_a_second():
  p = planner()
  assert (p.mpc.stop_distance, p.mpc.t_follow_offset_pct, p.cruise_speed_offset_ms) == (6.0, 0, 0.0)
  p._params.update(SPStopDistance=45, SPStopDistancePersonality=True, SPFollowingTimeOffset=-20, SPLiveSpeedCorrectionEnabled=True, SPCruiseSpeedOffset=2,
                   RivianMaxCruiseSpeed=65)
  drive(p)
  assert (p.mpc.stop_distance, p.mpc.personality_linked, p.mpc.t_follow_offset_pct) == (4.5, True, -20)
  assert p.cruise_speed_offset_ms == pytest.approx(2 * CV.KPH_TO_MS) and p.max_cruise_speed == pytest.approx(65 * CV.MPH_TO_MS)
  p._params.update(SPLiveSpeedCorrectionEnabled=False, RivianMaxCruiseSpeed=0)
  drive(p)
  assert p.cruise_speed_offset_ms == 0.0 and p.max_cruise_speed == pytest.approx(V_CRUISE_MAX * CV.KPH_TO_MS)


def test_the_learners_late_write_is_not_the_drivers():
  p = planner()
  p._params['SPLiveSpeedCorrectionEnabled'] = True
  drive(p)
  p._spd_ewa, p._spd_offset_learned = 1.6, 2  # learned, its write not in the store yet
  drive(p)
  assert p._spd_ewa == 1.6 and p.cruise_speed_offset_ms == pytest.approx(2 * CV.KPH_TO_MS)
  p._params['SPCruiseSpeedOffset'] = 2
  drive(p)
  assert p._spd_ewa == 1.6
  p._params['SPCruiseSpeedOffset'] = -1  # by hand
  drive(p)
  assert p._spd_ewa == -1.0 and p.cruise_speed_offset_ms == pytest.approx(-1 * CV.KPH_TO_MS)
