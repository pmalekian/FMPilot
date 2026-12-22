"""FM Pilot: dual-intercept angle harness, steering modes and torque tunes (math and state, no replay)."""
import math
import time

import numpy as np
import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.lateral import MAX_LATERAL_ACCEL, MAX_LATERAL_JERK
from opendbc.car.rivian import stock_aol
from opendbc.car.rivian.angle_steer import (ANGLE_SAT_FRAMES, AngleSaturation, EPAS_FW_MAX_ANGLE_BP, EPAS_FW_MAX_ANGLE_V, Channel, Hands, Handover,
                                            RateBudget, TorqueFallback, limit_angle)
from opendbc.car.rivian.interface import angle_harness_present
from opendbc.car.rivian.steering_config import apply_steering_settings
from opendbc.car.rivian.values import (CAR, RivianSafetyFlags, TORQUE_TUNES, TUNE_SAFETY_SHIFT, angle_mode, base_gen1,
                                       steer_mode_flags, stock_safety_param, torque_tune)
from opendbc.car.vehicle_model import VehicleModel

SteerControlType = structs.CarParams.SteerControlType

# the panda's torque envelopes (rivian.h): breakpoints, values
PANDA_TORQUE = (
  ([9., 17., 17.], [350., 250., 250.]),
  ([9., 25., 27.], [385., 295., 275.]),
  ([13., 25., 27.], [440., 325., 305.]),
  ([9., 25., 27.], [580., 295., 275.]),
)
PANDA_RATES = ((3, 5), (3, 5), (4, 7), (3, 5))


def harness_fingerprint(dual_intercept=True, gen2=False):
  fp = gen_empty_fingerprint()
  if not gen2:
    fp[0][0x321] = 7
  if dual_intercept:
    fp[4][0x100] = 8
    fp[4][0x110] = 8
  return fp


def car_params(mode=0, tune=0, dual_intercept=True, alpha=False, gen2=False):
  CP = interfaces[CAR.RIVIAN_R1].get_params(CAR.RIVIAN_R1, harness_fingerprint(dual_intercept, gen2), [], alpha, False, False)
  return apply_steering_settings(CP, mode, tune)


class TestTorqueTunes:
  def test_caps_match_the_agreed_table(self):
    speeds = (9., 13., 17., 20., 25., 27.)
    expected = {
      "StarPilot": (350, 300, 250, 250, 250, 250),
      "AdventurePilot": (385, 350, 332, 318, 295, 275),
      "AdventurePilot extended": (440, 420, 388, 365, 325, 305),
      "FM Max": (580, 456, 332, 318, 295, 275),
    }
    for tune in TORQUE_TUNES:
      assert tuple(tune.steer_cap(v) for v in speeds) == expected[tune.name], tune.name

  def test_panda_envelope_covers_the_car_code(self):
    # the car code's cap must never exceed what the panda allows; the panda looks the cap up at (min speed - 1 m/s)
    for i, tune in enumerate(TORQUE_TUNES):
      for v in np.arange(0., 45., 0.05):
        panda = float(np.interp(v - 1., *PANDA_TORQUE[i])) + 1
        assert tune.steer_cap(v) <= panda, (tune.name, v)
      up_slow, down = PANDA_RATES[i]
      assert tune.delta_up <= up_slow and tune.delta_down <= down
      # FM Max ramps 5 below 25 mph; the panda allows 5 below 12.5 m/s by the highest recent speed
      assert tune.delta_up_fast <= (5 if tune.high is not None else up_slow)

  def test_headroom_only_for_fm_max(self):
    for tune in TORQUE_TUNES:
      for v in (0., 9., 13., 17., 25., 35.):
        h = tune.headroom(v)
        assert h >= 1.0
        if tune.high is None or v >= 17.:
          assert h == 1.0
    fm = TORQUE_TUNES[3]
    assert fm.headroom(9.) == pytest.approx(580 / 385, abs=1e-3)


class TestSteeringConfig:
  def test_harness_detection(self):
    assert angle_harness_present(harness_fingerprint(True))
    assert not angle_harness_present(harness_fingerprint(False))
    fp = harness_fingerprint(True)
    fp[4][0x31a] = 8  # park-assist on bus 4: wired the other way round, no angle
    assert not angle_harness_present(fp)

  @pytest.mark.parametrize("tune", range(4))
  def test_stock_torque_mode(self, tune):
    CP = car_params(0, tune)
    assert CP.steerControlType == SteerControlType.torque
    assert len(CP.safetyConfigs) == 1  # the red panda stays silent: front-object passes through
    assert not angle_mode(CP) and torque_tune(CP) is TORQUE_TUNES[tune]
    assert (CP.safetyConfigs[0].safetyParam >> TUNE_SAFETY_SHIFT) & 3 == tune
    assert base_gen1(CP) and stock_safety_param(CP.safetyConfigs[0].safetyParam) == 0

  @pytest.mark.parametrize("mode", (1, 2))
  def test_angle_modes(self, mode):
    CP = car_params(mode, 3, alpha=True)
    assert steer_mode_flags(CP) == (mode == 1, mode == 2)
    assert CP.steerControlType == (SteerControlType.angle if mode == 2 else SteerControlType.torque)
    assert CP.safetyConfigs[0].safetyParam & RivianSafetyFlags.ANGLE_CONTROL
    assert CP.safetyConfigs[1].safetyModel == structs.CarParams.SafetyModel.rivian
    assert CP.safetyConfigs[1].safetyParam == RivianSafetyFlags.SECONDARY_TX
    assert CP.steerActuatorDelay == pytest.approx(0.1)
    assert base_gen1(CP) and stock_safety_param(CP.safetyConfigs[0].safetyParam) == int(RivianSafetyFlags.LONG_CONTROL)

  def test_angle_mode_needs_the_harness(self):
    CP = car_params(2, 1, dual_intercept=False)
    assert not angle_mode(CP) and len(CP.safetyConfigs) == 1 and CP.steerControlType == SteerControlType.torque
    assert torque_tune(CP).name == "AdventurePilot"

  def test_gen2_untouched(self):
    CP = car_params(2, 3, gen2=True)
    assert not angle_mode(CP) and torque_tune(CP).name == "StarPilot"
    assert CP.safetyConfigs[0].safetyParam == 0

  @pytest.mark.parametrize("mode", (0, 1, 2))
  def test_starpilot_aol_still_admits(self, mode):
    CP = car_params(mode, 2)
    CP.alternativeExperience = 32
    assert stock_aol.qualified(CP, marked_only=True)


def vm():
  return VehicleModel(car_params(2, 0))


def panda_max_delta_can(v, VM):
  # rivian.h / lateral.h steer_angle_cmd_checks_vm at the fudged speed, +1 CAN unit
  fudged = max(v - 1., 1.)
  rate = math.degrees(VM.get_steer_from_curvature(MAX_LATERAL_JERK / fudged ** 2, fudged, 0))
  return rate / 100 * 10 + 1.


def panda_max_angle_can(v, VM):
  fudged = max(v - 1., 1.)
  return math.degrees(VM.get_steer_from_curvature(MAX_LATERAL_ACCEL / fudged ** 2, fudged, 0)) * 10 + 1.


class TestLimitAngle:
  @pytest.mark.parametrize("v", (0.5, 2., 5., 9., 15., 22., 32.))
  def test_inside_panda_and_rack(self, v):
    VM = vm()
    budget = RateBudget()
    last = 0.
    budget.reset(last)
    rng = np.random.default_rng(0)
    for i in range(400):
      desired = 300. * math.sin(i / 15.) + rng.normal(0, 20)
      angle = limit_angle(desired, last, v, 0., 0., True, VM, budget)
      # the panda compares CAN units
      assert abs(round(angle * 10) - round(last * 10)) <= panda_max_delta_can(v, VM)
      assert abs(round(angle * 10)) <= panda_max_angle_can(v, VM)
      assert abs(angle) <= np.interp(v, EPAS_FW_MAX_ANGLE_BP, EPAS_FW_MAX_ANGLE_V)
      budget.push(angle)
      last = angle

  def test_inactive_is_the_wheel(self):
    assert limit_angle(40., 3., 10., 0., -7.5, False, vm(), RateBudget()) == -7.5


class Rig:
  """Handover driven frame by frame."""
  def __init__(self):
    self.ho = Handover()
    self.hands = Hands()

  def step_until(self, channel, limit=500, **kw):
    for _ in range(limit):
      if self.step(**kw) == channel:
        return True
    return False

  def step(self, n=1, *, lat=True, torsion=0., touch=False, level=0, pressed=False, eac=2, err=0, angle=0., rate=0.,
           desired=0., recovering=False):
    for _ in range(n):
      self.hands.update(torsion, touch, level)
      self.ho.update(lat, self.hands, pressed, eac, err, angle, rate, desired, recovering)
    return self.ho.channel


class TestHandover:
  def test_engage_by_rack_state(self):
    r = Rig()
    assert r.step(eac=1) == Channel.ANGLE
    r = Rig()
    assert r.step(eac=0) == Channel.TORQUE

  def test_push_builds_torque_under_angle_then_override_releases(self):
    r = Rig()
    r.step(5)
    assert r.step(5, torsion=2.0) == Channel.TO_TORQUE
    assert r.ho.angle_active and r.ho.prearming and r.ho.torque_wanted
    assert r.step(1, torsion=5.0, pressed=True) == Channel.TORQUE
    assert not r.ho.angle_active

  def test_prearm_given_back_without_override(self):
    r = Rig()
    r.step(5)
    r.step(5, torsion=2.0)
    assert r.ho.channel == Channel.TO_TORQUE
    assert r.step(40, torsion=0.) == Channel.ANGLE
    assert r.ho.lockout > 0
    assert r.step(5, torsion=2.0) == Channel.ANGLE  # locked out for a moment

  def test_rack_not_active_falls_back_to_torque(self):
    r = Rig()
    r.step(1, eac=1)
    assert r.step(20, eac=1) == Channel.TORQUE

  def test_hands_on_error_goes_to_torque(self):
    r = Rig()
    r.step(5)
    assert r.step(1, err=12) == Channel.TORQUE

  def test_handback_needs_hands_off_small_angle_and_rack_available(self):
    r = Rig()
    r.step(1, eac=0)
    r.step(60, eac=1, angle=40.)
    assert r.ho.channel == Channel.TORQUE  # wheel beyond 25 deg
    assert r.step_until(Channel.TO_ANGLE, eac=1, angle=5., desired=6.)
    assert r.ho.angle_active and not r.ho.torque_wanted  # the rack won't take angle with the torque request on
    assert r.step(1, eac=2) == Channel.ANGLE

  def test_handback_times_out_back_to_torque(self):
    r = Rig()
    r.step(1, eac=0)
    assert r.step_until(Channel.TO_ANGLE, eac=1)
    assert r.step(20, eac=1) == Channel.TORQUE
    assert r.ho.handback_lockout > 0

  def test_disengage_resets(self):
    r = Rig()
    r.step(10)
    assert r.step(1, lat=False) == Channel.TORQUE
    assert not r.ho.angle_active and not r.ho.torque_wanted


class TestAngleSaturation:
  def run(self, frames, *, v=7., desired=250., sent=170., curvature_limited=False, active=True, accel=2.):
    sat = AngleSaturation(VehicleModel(car_params(1, 3)))
    return [sat.update(active, desired, sent, accel, v, curvature_limited) for _ in range(frames)]

  def test_a_turn_past_the_rack_limit_warns_after_a_moment(self):
    out = self.run(100)
    assert out.index(True) == ANGLE_SAT_FRAMES - 1 and all(out[ANGLE_SAT_FRAMES:])

  @pytest.mark.parametrize("kwargs", (
    {"desired": 100., "sent": 100.},  # in reach
    {"desired": 150., "sent": 60.},  # only the rate limit: turning in
    {"sent": 250.},  # the torque overlay steers: carOutput has the desired angle
    {"accel": 0.5}, {"active": False}, {"v": 9., "desired": 100., "sent": 100., "curvature_limited": True},
  ))
  def test_no_nuisance(self, kwargs):
    assert not any(self.run(200, **kwargs))

  def test_curvature_limit_counts_at_speed(self):
    assert self.run(100, v=20., desired=30., sent=30., accel=3., curvature_limited=True)[-1]


class TestTorqueFallback:
  def test_feedforward_holds_the_curve(self):
    CP = car_params(2, 0)
    VM = VehicleModel(CP)
    fb = TorqueFallback(CP, VM)
    v, curvature = 15., 0.01  # positive right
    wheel = -math.degrees(VM.get_steer_from_curvature(curvature, v, 0.))  # angle positive left
    out = fb.update(False, v, 0., curvature, wheel, False, 1.0)
    laf = CP.lateralTuning.torque.latAccelFactor
    assert out == pytest.approx(-curvature * v ** 2 / laf, abs=0.02)  # a right curve: right (negative) torque

  def test_integrator_only_while_steering_by_torque(self):
    CP = car_params(2, 0)
    fb = TorqueFallback(CP, VehicleModel(CP))
    for _ in range(100):
      fb.update(True, 15., 0., 0.01, 0., False, 1.0)
    assert fb.i != 0.
    fb.update(False, 15., 0., 0.01, 0., False, 1.0)
    assert fb.i == 0.

  def test_clipped_to_headroom(self):
    CP = car_params(2, 3)
    fb = TorqueFallback(CP, VehicleModel(CP))
    assert abs(fb.update(False, 8., 0., 0.2, 0., False, 1.3)) <= 1.3


class AngleRig:
  """CarInterface in an angle mode fed with packed CAN: checks the frames the car code sends."""
  def __init__(self, mode, tune=0, aol=False):
    self.cp = car_params(mode, tune)
    if aol:
      self.cp.alternativeExperience = 32
    self.ci = interfaces[CAR.RIVIAN_R1](self.cp)
    self.ci.update([])
    self.packer = CANPacker('rivian_primary_actuator')
    self.tx_parser = CANParser('rivian_primary_actuator', [("ACM_SteeringControl", float('nan')), ("ACM_Status", float('nan')),
                                                          ("ACM_lkaHbaCmd", float('nan'))], 0)
    self.tick = 0

  def feed(self, *, eac=2, err=0, angle=0., torsion=0., brake=False, toi_active=False, feature=1, speed=15.):
    self.tick += 1
    c = self.tick % 15
    msgs = [
      ('ESP_Status', 0, {'ESP_Status_Counter': c, 'ESP_Vehicle_Speed': speed * 3.6, 'ESP_Vehicle_Speed_Q': 1}),
      ('VDM_PropStatus', 0, {'VDM_PropStatus_Counter': c, 'VDM_VehicleSpeed': speed * 3.6, 'VDM_VehicleSpeedQ': 1,
                            'VDM_Prndl_Status': 4}),
      ('iBESP2', 0, {'iBESP2_AliveCounter': c, 'iBESP2_BrakePedalApplied': brake, 'iBESP2_BrakePedalApplied_Q': 1}),
      ('EPAS_SystemStatus', 0, {'EPAS_SystemStatus_Counter': c, 'EPAS_TorsionBarTorque': torsion, 'H_CAN_EPSS_ToiActive': toi_active}),
      ('EPAS_AdasStatus', 0, {'EPAS_AdasStatus_Counter': c, 'EPAS_InternalSas': angle, 'EPAS_EacStatus': eac, 'EPAS_EacErrorCode': err,
                             'EPAS_SteeringAngleSpeed': 0.}),
      ('VDM_AdasSts', 0, {'VDM_AdasStatus_Counter': c}),
      ('RCM_Status', 0, {'RCM_Status_IND_WARN_BELT_DRIVER': 0}),
      ('SCCM_WheelTouch', 0, {'SCCM_WheelTouch_Counter': c}),
      ('ACM_Status', 2, {'ACM_Status_Counter': c, 'ACM_FeatureStatus': feature}),
      ('ACM_lkaHbaCmd', 2, {'ACM_lkaHbaCmd_Counter': c}),
      ('ACM_AebRequest', 2, {}),
      ('Cluster', 1, {'Cluster_Unit': 0, 'Cluster_VehicleSpeed': speed * 3.6}),
      ('IndicatorLights', 1, dict.fromkeys(('RearDriverDoor', 'FrontPassengerDoor', 'DriverDoor', 'RearPassengerDoor'), 2)),
      ('ACM_Status', 6, {'ACM_Status_Counter': c, 'ACM_FeatureStatus': feature, 'ACM_Unkown1': 1}),
    ]
    frames = [self.packer.make_can_msg(n, b, v) for n, b, v in msgs]
    return self.ci.update([(time.clock_gettime_ns(time.CLOCK_BOOTTIME), frames)])

  def control(self, *, lat=True, angle=0., torque=0., curvature=0.):
    cc = structs.CarControl(enabled=True, latActive=lat)
    cc.actuators.steeringAngleDeg, cc.actuators.torque, cc.actuators.curvature = angle, torque, curvature
    _, sends = self.ci.apply(cc.as_reader(), time.monotonic_ns())
    return sends


class TestAngleCarController:
  @pytest.mark.parametrize("mode", (1, 2))
  def test_streams_angle_and_status_on_both_networks(self, mode):
    rig = AngleRig(mode)
    for _ in range(3):
      rig.feed(eac=1)
      sends = rig.control(angle=2.)
    by_addr = {}
    for addr, _dat, bus in sends:
      by_addr.setdefault(addr, set()).add(bus)
    assert by_addr[0x110] == {0, 4} and by_addr[0x100] == {0, 4} and by_addr[0x120] == {0}

  def test_brake_drops_angle_on_the_same_frame(self):
    rig = AngleRig(2)
    for _ in range(5):
      rig.feed()
      rig.control(angle=2.)
    assert rig.ci.CC.handover.angle_active
    rig.feed(brake=True)
    rig.control(angle=2.)
    assert not rig.ci.CC.handover.angle_active  # the panda ends controls on this frame's brake press

  def test_handback_with_torque_on_reaches_angle(self):
    """Route 00000008 (Dec 21): the rack stays Available while the torque request is on, so an overlapped hand-back
    never finished and left the wheel unpowered in curves."""
    rig = AngleRig(1, tune=3)
    eac, channels, gap = 0, [], 0
    for _ in range(400):
      rig.feed(eac=eac if len(channels) > 1 else 0, toi_active=eac != 2, angle=-20.)  # engages by torque
      sends = {addr: dat for addr, dat, bus in rig.control(angle=-22., torque=-0.4) if bus == 0}
      angle_request, torque_request = bool((sends[0x110][1] >> 4) & 3), bool((sends[0x120][3] >> 4) & 1)
      channels.append((rig.ci.CC.handover.channel.name, rig.ci.CC.apply_torque_last))
      gap += eac != 2 and not torque_request and len(channels) > 60
      eac = 2 if angle_request and (eac == 2 or not torque_request) else 1
    names = [c for c, _ in channels]
    start = names.index('TO_ANGLE')
    assert abs(channels[start - 1][1]) > 50  # it was holding a curve
    assert names[-1] == 'ANGLE' and 'TORQUE' not in names[start:]
    assert gap <= 3

  def test_front_object_status_keeps_the_stock_field(self):
    rig = AngleRig(1)
    rig.feed()
    rig.feed()
    sends = rig.control()
    fo = [dat for addr, dat, bus in sends if addr == 0x100 and bus == 4]
    assert len(fo) == 1
    assert rig.ci.CS.acm_unknown1_fo == 1
