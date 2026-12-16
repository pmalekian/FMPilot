"""FM Pilot Park Sensors icon (FM_ParkSensorsUI): zones, their delays and the speed/reverse gate. Ported from FM Pilot
c6f282951; the zone-source tests are new glue for fm-ap-dev-src (Curb Guard is ported separately)."""
from openpilot.selfdrive.ui.sunnypilot import ui_state as ui_state_sp
from openpilot.selfdrive.ui.sunnypilot.onroad.park_sensors import (N_SENSORS, ZONE_AMBER, ZONE_NONE, ZONE_ORANGE, ZONE_RED,
                                                                   ParkSensorZones, zone_of)

DT = 0.05
NONE = [5.1] * N_SENSORS


def run(z, dists, seconds, v=0.0, reverse=False):
  shown = False
  for _ in range(round(seconds / DT)):
    shown = z.update(dists, v, reverse, DT)
  return shown


def with_(i, d):
  out = list(NONE)
  out[i] = d
  return out


def test_zone_edges():
  # Curb Guard's slider defaults: Slow From 1.6 (amber), halfway 1.25 (orange), Hold At 0.9 (red)
  assert zone_of(5.1) == ZONE_NONE and zone_of(1.61) == ZONE_NONE
  assert zone_of(1.6) == ZONE_AMBER and zone_of(1.25) == ZONE_AMBER
  assert zone_of(1.24) == ZONE_ORANGE and zone_of(0.9) == ZONE_ORANGE
  assert zone_of(0.89) == ZONE_RED


def test_zones_follow_the_sliders():
  assert zone_of(2.4, 2.5, 1.0) == ZONE_AMBER and zone_of(1.7, 2.5, 1.0) == ZONE_ORANGE and zone_of(0.95, 2.5, 1.0) == ZONE_RED
  assert zone_of(1.0, 1.0, 0.5) == ZONE_AMBER and zone_of(0.6, 1.0, 0.5) == ZONE_ORANGE and zone_of(0.45, 1.0, 0.5) == ZONE_RED
  z = ParkSensorZones()
  for _ in range(round(0.25 / DT)):
    z.update(with_(0, 1.5), 0.0, False, DT, 2.5, 1.0)
  assert z.zones[0] == ZONE_ORANGE


def test_nothing_close_stays_hidden():
  assert not run(ParkSensorZones(), NONE, 2.0)


def test_closer_needs_0_2_s():
  z = ParkSensorZones()
  assert not run(z, with_(3, 0.3), 0.15)  # FPM red for 0.15 s: not yet
  assert run(z, with_(3, 0.3), 0.05)
  assert z.zones[3] == ZONE_RED and z.zones.count(ZONE_NONE) == N_SENSORS - 1


def test_a_short_blip_never_shows():
  z = ParkSensorZones()
  for _ in range(10):
    run(z, with_(0, 0.5), 0.1)
    run(z, NONE, 0.1)
  assert z.zones == [ZONE_NONE] * N_SENSORS


def test_farther_waits_0_5_s():
  z = ParkSensorZones()
  run(z, with_(8, 0.3), 0.3)
  assert z.zones[8] == ZONE_RED
  run(z, with_(8, 1.0), 0.45)
  assert z.zones[8] == ZONE_RED  # still red after 0.45 s of orange
  run(z, with_(8, 1.0), 0.05)
  assert z.zones[8] == ZONE_ORANGE
  assert not run(z, NONE, 0.5)


def test_hidden_when_moving_unless_reverse():
  z = ParkSensorZones()
  assert run(z, with_(0, 0.3), 0.3, v=3.0)  # 11 km/h
  assert run(z, with_(0, 0.3), 0.3, v=4.5)  # 16 km/h: still on (hides above 18)
  assert not run(z, with_(0, 0.3), 0.3, v=5.2)  # 19 km/h
  assert not run(z, with_(0, 0.3), 0.3, v=4.5)  # 16 km/h on the way down: stays off until under 15
  assert run(z, with_(0, 0.3), 0.3, v=4.5, reverse=True)
  assert run(z, with_(0, 0.3), 0.3, v=4.0)


def test_no_data_hides():
  z = ParkSensorZones()
  run(z, with_(0, 0.3), 0.3)
  assert not z.update(None, 0.0, False, DT)
  assert not z.update([], 0.0, False, DT)
  assert z.zones == [ZONE_NONE] * N_SENSORS


class _Params:
  def __init__(self, store):
    self.store = store

  def get(self, key, return_default=False):
    if key not in self.store:
      raise KeyError(key)  # like an unregistered key
    return self.store[key]


def test_zones_default_without_curb_guard(monkeypatch):
  monkeypatch.setattr(ui_state_sp, "_curb_distances", None)
  assert ui_state_sp.curb_zone_distances(_Params({})) == (ui_state_sp.CURB_SLOW_DEFAULT_M, ui_state_sp.CURB_HOLD_DEFAULT_M)


def test_zones_follow_curb_guard_sliders_when_there(monkeypatch):
  monkeypatch.setattr(ui_state_sp, "_curb_distances", lambda slow, hold: (float(slow), float(hold)))
  assert ui_state_sp.curb_zone_distances(_Params({"FM_CurbGuardSlowDist": 2.5, "FM_CurbGuardHoldDist": 1.0})) == (2.5, 1.0)
  # Curb Guard's module there but its sliders not registered: the defaults
  assert ui_state_sp.curb_zone_distances(_Params({})) == (ui_state_sp.CURB_SLOW_DEFAULT_M, ui_state_sp.CURB_HOLD_DEFAULT_M)
