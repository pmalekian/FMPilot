"""FM Pilot: what must not end steering for good on the Rivian, with pandad's real 10 Hz reports in every timing phase.

A cycle is one 10 ms step longer than a whole number of pandad reports, so ten cycles meet every phase."""
import pytest

from openpilot.starpilot.car.rivian.tests.test_aol_lifecycle import run_lifecycle

PHASES = 10
CRUISE, GAS, BRAKE = {'feature': 1}, {'feature': 1, 'gas': True}, {'brake': True}
BRAKING_OUT = {'feature': 1, 'brake': True}  # the ACM leaves ACC 20-30 ms after the brake

BRAKE_OUT = [(60, CRUISE), (2, BRAKING_OUT), (30, BRAKE), (59, {})]
BRAKE_TAP = [(60, CRUISE), (2, BRAKING_OUT), (6, BRAKE), (53, {})]
GAS_THEN_BRAKE = [(30, CRUISE), (35, GAS), (2, BRAKING_OUT), (30, BRAKE), (44, {})]
GAS_ONLY = [(35, GAS), (46, CRUISE)]


def cycles(segments):
  """Engage cruise and brake out of it, or stay in it if the first segment is in cruise. Then repeat the segments (steps,
  step arguments[, steers]) in every phase. The latch must never clear, and steering must stay on unless steers is False."""
  assert sum(s[0] for s in segments) % PHASES == 1

  def scenario(step, card, trace):
    def run(steps, kwargs, steers=True):
      for i in range(steps):
        row = step(**kwargs)
        where = (len(trace), kwargs, i, row['latch_reason'], [str(e['name']) for e in row['events']])
        assert row['latch'], where
        assert row['cc_lat'] or not steers, where
      return row
    for _ in range(120):
      step()
    for _ in range(60):
      row = step(**CRUISE)
    assert row['latch'] and row['cc_lat']
    if 'feature' not in segments[0][1]:
      run(2, BRAKING_OUT)
      run(30, BRAKE)
      run(50, {})
    for _ in range(PHASES):
      for segment in segments:
        row = run(*segment)
    assert row['steers']
  return scenario


@pytest.mark.parametrize('steer_mode,host_lag', [(0, 1), (1, 1)], ids=['torque', 'torque-angle'])
@pytest.mark.parametrize('segments', [BRAKE_OUT, BRAKE_TAP, GAS_THEN_BRAKE, GAS_ONLY], ids=['brake', 'brake-tap', 'gas-brake', 'gas'])
def test_pedals_in_cruise_keep_steering(segments, steer_mode, host_lag, monkeypatch, tmp_path):
  run_lifecycle(cycles(segments), monkeypatch, tmp_path, steer_mode=steer_mode, pandad_period=10, host_lag=host_lag)


@pytest.mark.parametrize('host_lag', [0, 2])
def test_pedals_in_cruise_keep_steering_with_other_lags(host_lag, monkeypatch, tmp_path):
  run_lifecycle(cycles(GAS_THEN_BRAKE), monkeypatch, tmp_path, steer_mode=2, pandad_period=10, host_lag=host_lag)


@pytest.mark.parametrize('segments', [BRAKE_OUT, GAS_THEN_BRAKE], ids=['brake', 'gas-brake'])
def test_pedals_in_cruise_keep_steering_with_health_first(segments, monkeypatch, tmp_path):
  run_lifecycle(cycles(segments), monkeypatch, tmp_path, steer_mode=1, pandad_period=10, health_first=True)


def test_pedals_in_stock_cruise_keep_steering(monkeypatch, tmp_path):
  run_lifecycle(cycles(GAS_THEN_BRAKE), monkeypatch, tmp_path, alpha=False, steer_mode=1, pandad_period=10, host_lag=1)


@pytest.mark.parametrize('steer_mode,pandad_phase', [(0, 0), (1, 3), (1, 8), (2, 5)])
def test_first_engagement_with_the_gas_pressed_steers(steer_mode, pandad_phase, monkeypatch, tmp_path):
  """The foot on the gas when cruise first engages: steering within a report or two, and it survives the next brake."""
  def scenario(step, card, trace):
    for _ in range(120):
      step(gas=True)
    for _ in range(35):
      step(**GAS)
    for steps, kwargs in ((100, GAS), (60, CRUISE), (2, BRAKING_OUT), (30, BRAKE), (60, {})):
      for i in range(steps):
        row = step(**kwargs)
        assert row['latch'] and row['cc_lat'], (kwargs, i, row['latch_reason'])
      assert row['cc_long'] == (kwargs == CRUISE) or kwargs == BRAKING_OUT
    assert row['steers']
  run_lifecycle(scenario, monkeypatch, tmp_path, steer_mode=steer_mode, pandad_period=10, pandad_phase=pandad_phase, host_lag=1)


@pytest.mark.parametrize('pause', ['fault', 'unavailable'])
@pytest.mark.parametrize('pedal', [{}, {'gas': True}, BRAKE, GAS], ids=['coast', 'gas', 'brake', 'gas-in-cruise'])
def test_rack_pause_keeps_the_latch(pedal, pause, monkeypatch, tmp_path):
  """ToiFlt / ToiUnavailable: the rack takes no torque, steering comes back by itself, whatever the feet do."""
  segments = [(30, pedal), (14, pedal | {pause: True}, False), (20, pedal, False), (67, pedal)]
  run_lifecycle(cycles(segments), monkeypatch, tmp_path, steer_mode=1, pandad_period=10)


def aol_car_params():
  from opendbc.car.rivian.tests.test_fm_angle_harness import car_params
  cp = car_params(1, 3, alpha=True)
  cp.alternativeExperience = 32
  return cp


def test_long_denial_without_a_pedal_is_bounded():
  from types import SimpleNamespace as NS
  from opendbc.car import structs
  from openpilot.starpilot.car.rivian.aol import long_denial_expired, native_long_withdrawal_supported
  cp, owner, requested = aol_car_params(), NS(), NS(desired_longitudinal=True)
  native = NS(requestedLongitudinal=True, longitudinalAllowed=False, requestedLateral=True, lateralAllowed=True)
  state = structs.CarState(canValid=True, gearShifter='drive')
  state.cruiseState.available = True
  assert native_long_withdrawal_supported(cp, state)

  def expired(now_ms, driver=False, **changes):
    return long_denial_expired(owner, cp, state, NS(**(native.__dict__ | changes)), requested, enabled=True, driver_override=driver,
                               now_ns=now_ms * 1_000_000)
  assert not expired(1) and not expired(1000) and expired(1001)  # still a fault after 1 s
  assert not expired(1100, driver=True) and not expired(1200) and not expired(2100)  # a pedal starts it over
  assert not expired(2150, longitudinalAllowed=True) and not expired(2200) and expired(3200)
  assert not expired(3300, lateralAllowed=False)  # losing LAT has its own check
  state.accFaulted = True
  assert not native_long_withdrawal_supported(cp, state)
