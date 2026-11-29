import numpy as np

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.common.parameterized import parameterized

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, MPC_MODE_DEFAULT, MPC_MODE_OP
from openpilot.selfdrive.selfdrived.selfdrived import LONGITUDINAL_PERSONALITY_MAP
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver


# TODO: make new FCW tests
def create_maneuvers(kwargs):
  maneuvers = [
    Maneuver(
      'approach stopped car at 25m/s, initial distance: 120m',
      duration=20.,
      initial_speed=25.,
      lead_relevancy=True,
      initial_distance_lead=120.,
      speed_lead_values=[30., 0.],
      breakpoints=[0., 1.],
      **kwargs,
    ),
    Maneuver(
      'approach stopped car at 20m/s, initial distance 90m',
      duration=20.,
      initial_speed=20.,
      lead_relevancy=True,
      initial_distance_lead=90.,
      speed_lead_values=[20., 0.],
      breakpoints=[0., 1.],
      **kwargs,
    ),
    Maneuver(
      'steady state following a car at 20m/s, then lead decel to 0mph at 1m/s^2',
      duration=50.,
      initial_speed=20.,
      lead_relevancy=True,
      initial_distance_lead=35.,
      speed_lead_values=[20., 20., 0.],
      breakpoints=[0., 15., 35.0],
      **kwargs,
    ),
    Maneuver(
      'steady state following a car at 20m/s, then lead decel to 0mph at 2m/s^2',
      duration=50.,
      initial_speed=20.,
      lead_relevancy=True,
      initial_distance_lead=35.,
      speed_lead_values=[20., 20., 0.],
      breakpoints=[0., 15., 25.0],
      **kwargs,
    ),
    Maneuver(
      'steady state following a car at 20m/s, then lead decel to 0mph at 3m/s^2',
      duration=50.,
      initial_speed=20.,
      lead_relevancy=True,
      initial_distance_lead=35.,
      speed_lead_values=[20., 20., 0.],
      breakpoints=[0., 15., 21.66],
      **kwargs,
    ),
    Maneuver(
      'steady state following a car at 20m/s, then lead decel to 0mph at 3+m/s^2',
      duration=40.,
      initial_speed=20.,
      lead_relevancy=True,
      initial_distance_lead=35.,
      speed_lead_values=[20., 20., 0.],
      prob_lead_values=[0., 1., 1.],
      cruise_values=[20., 20., 20.],
      breakpoints=[2., 2.01, 8.8],
      **kwargs,
    ),
    Maneuver(
      "approach stopped car at 20m/s, with prob_lead_values",
      duration=30.,
      initial_speed=20.,
      lead_relevancy=True,
      initial_distance_lead=120.,
      speed_lead_values=[0.0, 0., 0.],
      prob_lead_values=[0.0, 0., 1.],
      cruise_values=[20., 20., 20.],
      breakpoints=[0.0, 2., 2.01],
      **kwargs,
    ),
    Maneuver(
      "approach slower cut-in car at 20m/s",
      duration=20.,
      initial_speed=20.,
      lead_relevancy=True,
      initial_distance_lead=50.,
      speed_lead_values=[15., 15.],
      breakpoints=[1., 11.],
      only_lead2=True,
      **kwargs,
    ),
    Maneuver(
      "stay stopped behind radar override lead",
      duration=20.,
      initial_speed=0.,
      lead_relevancy=True,
      initial_distance_lead=10.,
      speed_lead_values=[0., 0.],
      prob_lead_values=[0., 0.],
      breakpoints=[1., 11.],
      only_radar=True,
      **kwargs,
    ),
    Maneuver(
      "NaN recovery",
      duration=30.,
      initial_speed=15.,
      lead_relevancy=True,
      initial_distance_lead=60.,
      speed_lead_values=[0., 0., 0.0],
      breakpoints=[1., 1.01, 11.],
      cruise_values=[float("nan"), 15., 15.],
      **kwargs,
    ),
    Maneuver(
      'cruising at 25 m/s while disabled',
      duration=20.,
      initial_speed=25.,
      lead_relevancy=False,
      enabled=False,
      **kwargs,
    ),
  ]
  if not kwargs['force_decel']:
    # controls relies on planner commanding to move for stock-ACC resume spamming
    maneuvers.append(Maneuver(
      "resume from a stop",
      duration=20.,
      initial_speed=0.,
      lead_relevancy=True,
      initial_distance_lead=STOP_DISTANCE,
      speed_lead_values=[0., 0., 7.],
      breakpoints=[1., 10., 15.],
      ensure_start=True,
      **kwargs,
    ))
  return maneuvers


# Adversarial maneuvers: openpilot #39445 (7837414, Nov 28, 2026, Armand du Parc Locmaria, MIT), unchanged. The model
# predicts the lead wrongly; the planner must still stop and follow safely. FM Pilot runs them for both MPC modes.
def create_approach_stopped_adv_maneuvers(kwargs):
  return [
    Maneuver(
      f"approaching stopped lead that doesn't go ({v0:g}m/s from {d0:g}m), "
      + ("radar only" if model_a is None else f"model wrongly predicts +{model_a:g}m/s^2"),
      duration=duration,
      initial_speed=v0,
      lead_relevancy=True,
      initial_distance_lead=d0,
      speed_lead_values=[0., 0.],
      breakpoints=[0., duration],
      model_speed_lead_values=None if model_a is None else [0., model_a * (duration + 15.)],
      model_breakpoints=[0., duration + 15.],
      only_radar=model_a is None,
      **kwargs,
    )
    for v0, d0, duration in ((30., 200., 25.), (15., 70., 20.), (8., 25., 18.))
    for model_a in (None, 1., 2., 4.)
  ]


def create_stopped_adv_maneuvers(kwargs):
  return [
    Maneuver(
      f"stopped behind a lead that doesn't go ({d0:g}m), "
      + ("radar only" if model_a is None else f"model wrongly predicts +{model_a:g}m/s^2"),
      duration=20.,
      initial_speed=0.,
      lead_relevancy=True,
      initial_distance_lead=d0,
      speed_lead_values=[0., 0.],
      breakpoints=[0., 20.],
      model_speed_lead_values=None if model_a is None else [0., model_a * 35.],
      model_breakpoints=[0., 35.],
      only_radar=model_a is None,
      **kwargs,
    )
    for d0 in (STOP_DISTANCE, 4.)
    for model_a in (None, 1., 2., 4.)
  ]


def create_hard_braking_adv_maneuvers(kwargs):
  return [
    Maneuver(
      f"steady following ({v0:g}m/s) then lead brakes hard (-{decel:g}m/s^2), "
      + ("radar only" if model_a is None else f"model wrongly predicts {model_a:+g}m/s^2"),
      duration=15. + v0 / decel + 10.,
      initial_speed=v0,
      cruise_values=[v0, v0, v0],
      lead_relevancy=True,
      initial_distance_lead=d0,
      speed_lead_values=[v0, v0, 0.],
      breakpoints=[0., 15., 15. + v0 / decel],
      model_speed_lead_values=None if model_a is None else [v0, v0, v0 + model_a * (v0 / decel + 25.)],
      model_breakpoints=[0., 15., 15. + v0 / decel + 25.],
      only_radar=model_a is None,
      **kwargs,
    )
    for v0, d0 in ((10., 20.), (20., 35.), (30., 50.))
    for decel in (2., 3., 3.5)
    for model_a in (None, 0., 2.)
  ]


def create_approach_slower_adv_maneuvers(kwargs):
  return [
    Maneuver(
      f"approaching slower lead ({v0:g}m/s to {v_lead:g}m/s from {d0:g}m), "
      + ("radar only" if model_a is None else f"model wrongly predicts +{model_a:g}m/s^2"),
      duration=40.,
      initial_speed=v0,
      cruise_values=[v0, v0],
      lead_relevancy=True,
      initial_distance_lead=d0,
      speed_lead_values=[v_lead, v_lead],
      breakpoints=[0., 40.],
      model_speed_lead_values=None if model_a is None else [v_lead, v_lead + model_a * 55.],
      model_breakpoints=[0., 55.],
      only_radar=model_a is None,
      **kwargs,
    )
    for v0, v_lead, d0 in ((30., 15., 100.), (25., 10., 80.), (20., 10., 60.))
    for model_a in (None, 1., 2., 4.)
  ]


def create_cutin_adv_maneuvers(kwargs):
  return [
    Maneuver(
      f"slower cut-in ({v0:g}m/s to {v_lead:g}m/s at {d0:g}m), "
      + ("radar only" if model_a is None else f"model wrongly predicts +{model_a:g}m/s^2"),
      duration=40.,
      initial_speed=v0,
      cruise_values=[v0, v0],
      lead_relevancy=True,
      initial_distance_lead=d0,
      speed_lead_values=[v_lead, v_lead],
      breakpoints=[0., 40.],
      model_speed_lead_values=None if model_a is None else [v_lead, v_lead + model_a * 55.],
      model_breakpoints=[0., 55.],
      only_radar=model_a is None,
      **kwargs,
    )
    for v0, v_lead, d0 in ((10., 5., 12.), (20., 15., 21.), (30., 25., 30.))
    for model_a in (None, 1., 2., 4.)
  ]


def create_adv_maneuvers(kwargs):
  return (
    create_approach_stopped_adv_maneuvers(kwargs)
    + create_stopped_adv_maneuvers(kwargs)
    + create_hard_braking_adv_maneuvers(kwargs)
    + create_approach_slower_adv_maneuvers(kwargs)
    + create_cutin_adv_maneuvers(kwargs)
  )



MPC_MODE_NAMES = {MPC_MODE_DEFAULT: "default_mpc", MPC_MODE_OP: "op_mpc"}
# FM Pilot: Frankie's closest Default MPC gap settings: 4.5 m stop distance linked to personality, -20 % follow time.
# OP MPC must ignore them (it has its own set, fm_long_mpc_mode.py).
AGGRESSIVE_GAP = {"SPStopDistance": 45, "SPStopDistancePersonality": True, "SPFollowingTimeOffset": -20}
AGGRESSIVE = log.LongitudinalPersonality.aggressive
# OP MPC's own closest settings: the 5.5 m floor for every personality (not linked) and no offset. Stops are added at a
# 43 kph cruise, under the 50 kph gate, so the reduced stop distance is actually in force (comma's run at 50 m/s cruise).
OP_FLOOR_GAP = {"FM_OpMpcStopDistance": 55, "FM_OpMpcStopDistancePersonality": False, "FM_OpMpcFollowingTimeOffset": 0}
LOW_CRUISE = {"cruise_values": [12., 12.]}


def create_op_floor_maneuvers(kwargs):
  return (create_adv_maneuvers(kwargs) + create_stopped_adv_maneuvers(kwargs | LOW_CRUISE)
          + [m for m in create_approach_stopped_adv_maneuvers(kwargs | LOW_CRUISE) if m.initial_v_ego <= 12.])


def _mpc(mode, settings=None):
  return {"FM_LongMpcMode": mode} | (settings or {})


class TestLongitudinalControl(OpenpilotTestCase):
  @parameterized.expand([m for mode in MPC_MODE_NAMES for force_decel in (True, False)
                         for m in create_maneuvers({"force_decel": force_decel, "settings": _mpc(mode)})],
                        ids=lambda m: f"{m.title}_force_decel_{m.force_decel}_{MPC_MODE_NAMES[m.settings['FM_LongMpcMode']]}")
  def test_maneuver(self, maneuver):
    valid, _ = maneuver.evaluate()
    assert valid

  @parameterized.expand([m for mode in MPC_MODE_NAMES for p in LONGITUDINAL_PERSONALITY_MAP
                         for m in create_adv_maneuvers({"personality": p, "settings": _mpc(mode)})],
                        ids=lambda m: f"{m.title}_personality_{LONGITUDINAL_PERSONALITY_MAP[m.personality]}"
                                      + f"_{MPC_MODE_NAMES[m.settings['FM_LongMpcMode']]}")
  def test_adv_maneuver(self, maneuver):
    valid, _ = maneuver.evaluate()
    assert valid

  @parameterized.expand(create_hard_braking_adv_maneuvers({"personality": AGGRESSIVE,
                                                           "settings": _mpc(MPC_MODE_OP, AGGRESSIVE_GAP)}),
                        ids=lambda m: f"{m.title}_op_mpc_default_gap_stored")
  def test_op_mpc_ignores_default_gap_settings(self, maneuver):
    """Default MPC's closest settings stored: OP MPC drives exactly as with stock settings."""
    valid, out = maneuver.evaluate()
    assert valid
    stock = Maneuver(maneuver.title, maneuver.duration, **(maneuver.kwargs | {"settings": _mpc(MPC_MODE_OP)}))
    _, stock_out = stock.evaluate()
    np.testing.assert_array_equal(out, stock_out)

  @parameterized.expand([m for p in LONGITUDINAL_PERSONALITY_MAP
                         for m in create_op_floor_maneuvers({"personality": p, "settings": _mpc(MPC_MODE_OP, OP_FLOOR_GAP)})],
                        ids=lambda m: f"{m.title}_personality_{LONGITUDINAL_PERSONALITY_MAP[m.personality]}_op_mpc_floor")
  def test_adv_maneuver_op_mpc_floor(self, maneuver):
    valid, _ = maneuver.evaluate()
    assert valid
