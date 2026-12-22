"""AdventurePilot's Rivian fault guards on StarPilot: the car code run against the panda code it has to agree with."""
import itertools

import numpy as np
import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.rivian.steering_config import apply_steering_settings
from opendbc.car.rivian.values import CAR, TORQUE_TUNES, CarControllerParams
from opendbc.safety.tests.libsafety import libsafety_py

LongState = structs.CarControl.Actuators.LongControlState


class Truck:
  """The Rivian port and the panda on one CAN stream: every frame the car code sends goes through the panda."""
  def __init__(self, mode=0, tune=0, alpha=True, aol=True, phase=0, host_lag=0):
    self.host_lag, self.delayed = host_lag, []  # frames by which openpilot sees the truck's CAN after the panda
    fp = gen_empty_fingerprint()
    fp[0][0x321] = 7
    fp[4][0x100] = 8
    CP = apply_steering_settings(interfaces[CAR.RIVIAN_R1].get_params(CAR.RIVIAN_R1, fp, [], alpha, False, False), mode, tune, True)
    CP.alternativeExperience = 32 if aol else 0
    self.CP, self.ci = CP, interfaces[CAR.RIVIAN_R1](CP)
    self.ci.update([])
    self.packer = CANPacker('rivian_primary_actuator')
    self.panda = libsafety_py.libsafety
    self.panda.init_tests()
    self.panda.set_alternative_experience(CP.alternativeExperience)
    assert self.panda.set_safety_hooks(structs.CarParams.SafetyModel.rivian, CP.safetyConfigs[0].safetyParam) == 0
    self.panda.set_aol_test_heartbeat(True)
    self.n, self.refused, self.echo = phase, [], []
    for _ in range(20):
      self.step(feature=0, lat=False, enabled=False)
    self.refused.clear()

  def step(self, *, speed=5., angle=0., feature=1, stalk=0, brake=False, gas=False, gear=4, eac=1, err=0, toi=True, enabled=True, lat=True,
           torque=0., accel=0., state=LongState.pid, cancel=False, steer_angle=None, driver=0., request=None):
    self.n += 1
    c, ns = self.n % 15, 1_000_000_000 + self.n * 10_000_000
    self.panda.set_timer(ns // 1000)
    msgs = [
      ('ESP_Status', 0, {'ESP_Status_Counter': c, 'ESP_Vehicle_Speed': speed * 3.6, 'ESP_Vehicle_Speed_Q': 1}),
      ('VDM_PropStatus', 0, {'VDM_PropStatus_Counter': c, 'VDM_VehicleSpeed': speed * 3.6, 'VDM_VehicleSpeedQ': 1, 'VDM_Prndl_Status': gear,
                             'VDM_AcceleratorPedalPosition': int(gas)}),
      ('iBESP2', 0, {'iBESP2_AliveCounter': c, 'iBESP2_BrakePedalApplied': brake, 'iBESP2_BrakePedalApplied_Q': 1}),
      ('EPAS_SystemStatus', 0, {'EPAS_SystemStatus_Counter': c, 'H_CAN_EPSS_ToiActive': toi, 'EPAS_HandsOnLevel': 1, 'EPAS_TorsionBarTorque': driver}),
      ('EPAS_AdasStatus', 0, {'EPAS_AdasStatus_Counter': c, 'EPAS_InternalSas': angle, 'EPAS_EacStatus': eac,
                               'EPAS_EacErrorCode': err, 'EPAS_SteeringAngleSpeed': 0.}),
      ('VDM_AdasSts', 0, {'VDM_AdasStatus_Counter': c, 'VDM_UserAdasRequest': stalk}),
      ('RCM_Status', 0, {}), ('SCCM_WheelTouch', 0, {'SCCM_WheelTouch_Counter': c}),
      ('ACM_Status', 2, {'ACM_Status_Counter': c, 'ACM_FeatureStatus': feature}),
      ('ACM_lkaHbaCmd', 2, {'ACM_lkaHbaCmd_Counter': c}), ('ACM_AebRequest', 2, {}),
      ('Cluster', 1, {'Cluster_VehicleSpeed': speed * 3.6}),
      ('IndicatorLights', 1, dict.fromkeys(('RearDriverDoor', 'FrontPassengerDoor', 'DriverDoor', 'RearPassengerDoor'), 2)),
    ]
    frames = [self.packer.make_can_msg(*m) for m in msgs]
    for a, d, b in frames:
      self.panda.safety_rx_hook(libsafety_py.make_CANPacket(a, b, d))
    self.panda.safety_tick()
    self.panda.aol_set_host_request((1 if lat else 0) | (2 if enabled else 0) if request is None else request)
    self.delayed.append(frames)
    if len(self.delayed) > self.host_lag:
      frames = self.delayed.pop(0)
    self.cs = self.ci.update([(ns, frames + self.echo)])
    cc = structs.CarControl(enabled=enabled, latActive=lat, longActive=enabled)
    cc.actuators.torque, cc.actuators.accel, cc.actuators.longControlState = torque, accel, state
    cc.actuators.steeringAngleDeg = angle if steer_angle is None else steer_angle
    cc.cruiseControl.cancel = cancel
    self.out, sends = self.ci.apply(cc.as_reader(), ns)
    self.echo = []
    for a, d, b in sends:
      if b < 4 and not self.panda.safety_tx_hook(libsafety_py.make_CANPacket(a, b, d)):
        self.refused.append((self.n, hex(a)))
        self.echo.append((a, d, b + 192))
    self.sent = {}
    for (name, addr, bus) in (('ACM_lkaHbaCmd', 0x120, 0), ('ACM_longitudinalRequest', 0x160, 0), ('VDM_AdasSts', 0x162, 2)):
      mine = [s for s in sends if s[0] == addr and s[2] == bus]
      if mine:
        p = CANParser('rivian_primary_actuator', [(name, float('nan'))], bus)
        p.update([(ns, mine)])
        self.sent[name] = dict(p.vl[name])
    return self.sent

  def engage(self, **kw):
    for _ in range(40):
      self.step(**kw)
    self.refused.clear()
    return self


@pytest.mark.parametrize('tune', range(4))
@pytest.mark.parametrize('angle', (0., 120.))
def test_full_ramp_is_never_refused(tune, angle):
  # real driving: Alpha Long + AOL. The ramp start sweeps the panda's 250 ms window and the high-angle release cycle.
  for phase, wait, speed in itertools.product((0, 11), (0, 7, 50, 80), (5., 10.)):
    truck = Truck(tune=tune, phase=phase).engage(speed=speed, angle=angle)
    for _ in range(wait):
      truck.step(speed=speed, angle=angle)
    peak = 0
    for sign in (1, -1):
      for _ in range(260):
        truck.step(speed=speed, angle=angle, torque=sign * 1.6)
        peak = max(peak, abs(truck.out.torqueOutputCan))
    assert not truck.refused, (phase, wait, speed, truck.refused[:3])
    assert peak >= 0.94 * TORQUE_TUNES[tune].steer_cap(speed)


@pytest.mark.parametrize('tune', range(4))
def test_random_requests_and_driver_torque_are_never_refused(tune):
  rng = np.random.default_rng(tune)
  for phase in range(4):
    truck = Truck(tune=tune, phase=phase).engage(speed=6., angle=100.)
    torque = driver = 0.
    speed = 6.
    for i in range(1500):
      if i % 40 == 0:
        torque, driver = rng.uniform(-1.6, 1.6), rng.choice((0., rng.uniform(-6, 6)))
      speed = float(np.clip(speed + rng.uniform(-.05, .05), 3., 20.))
      truck.step(speed=speed, angle=100. if i % 700 < 500 else 40., torque=torque, driver=driver)
    assert not truck.refused, truck.refused[:4]


@pytest.mark.parametrize('mode', (0, 1, 2))
def test_torque_survives_the_90_degree_lockout(mode):
  # eac=0: the rack isn't taking angle, so the angle modes steer by torque
  truck = Truck(mode=mode, tune=1).engage(angle=120., eac=0)
  kw = {'angle': 120., 'eac': 0, 'torque': 0.6, 'steer_angle': 135.}
  for _ in range(300):
    truck.step(**kw)
  request, torque = [], []
  for _ in range(400):
    lka = truck.step(**kw)['ACM_lkaHbaCmd']
    request.append(int(lka['ACM_lkaActToi']))
    torque.append(abs(lka['ACM_lkaStrToqReq']))
  assert not truck.refused
  off = [len(list(g)) for v, g in itertools.groupby(request) if v == 0]
  assert off and max(off) <= 2, "released for 2 frames, never longer"
  assert max(len(list(g)) for v, g in itertools.groupby(request) if v == 1) <= 89
  steering = [t for t, r in zip(torque, request, strict=True) if r]
  assert min(steering) > 0.9 * max(steering), "torque resumes where it was, no ramp from zero"


def test_refused_torque_restarts_from_zero():
  truck = Truck(tune=1).engage()
  for _ in range(50):
    truck.step(torque=1.)
  truck.echo = [truck.packer.make_can_msg('ACM_lkaHbaCmd', 192, {'ACM_lkaStrToqReq': 100})]
  truck.step(torque=1.)
  assert 0 < truck.out.torqueOutputCan <= 3


def test_steering_without_cruise_sends_the_lane_keep_symbol():
  # stalk up from idle, and after a brake: CC.enabled is False. The EPAS rejects torque with the symbol off
  truck = Truck()
  truck.step(feature=0, stalk=1, enabled=False, lat=False)
  for _ in range(30):
    lka = truck.step(feature=0, enabled=False, torque=.3)['ACM_lkaHbaCmd']
    assert not lka['ACM_lkaActToi'] or lka['ACM_lkaSymbolState'] == 3
  assert lka['ACM_lkaActToi'] and lka['ACM_lkaStrToqReq'] != 0 and not truck.refused


@pytest.mark.parametrize('mode', (0, 1, 2))
def test_alpha_long_cancels_a_dropped_acc(mode):
  truck = Truck(mode=mode).engage()
  seen = [truck.step(enabled=False, cancel=True)['VDM_AdasSts'] for _ in range(20)]
  asked = [i for i, m in enumerate(seen) if m['VDM_UserAdasRequest'] == 1]
  assert asked == [5, 6, 7, 8, 9]  # 50 ms in, well before the ACM's ~270 ms fault
  assert all(seen[i]['VDM_AdasInterfaceStatus'] == 1 for i in asked) and seen[-1]['VDM_AdasInterfaceStatus'] == 0
  assert not truck.refused


def test_alpha_long_engage_race_is_not_a_dropout():
  truck = Truck()
  for _ in range(4):
    assert truck.step(enabled=False, cancel=True)['VDM_AdasSts']['VDM_UserAdasRequest'] == 0


def test_alpha_long_hides_a_cruise_press_openpilot_would_refuse():
  truck = Truck()
  cc = truck.ci.CC
  kw = {'feature': 0, 'enabled': False, 'lat': False}
  assert truck.step(stalk=3, **kw)['VDM_AdasSts']['VDM_UserAdasRequest'] == 3
  truck.step(**kw)
  cc.openpilot_engageable = False
  assert truck.step(stalk=3, **kw)['VDM_AdasSts']['VDM_UserAdasRequest'] == 0
  assert cc.engage_request_blocked
  assert truck.step(stalk=1, **kw)['VDM_AdasSts']['VDM_UserAdasRequest'] == 1  # up always passes
  cc.engage_request_blocked = False
  truck.step(stalk=3, gear=2, **kw)
  assert not cc.engage_request_blocked  # a gear change isn't a cruise press


def test_drag_compensation_only_while_controlling_speed():
  truck = Truck(tune=0).engage()
  for v in (0.5, 5., 13., 25.):
    drag = np.interp(v, CarControllerParams.ACCEL_FF_DRAG_BP, CarControllerParams.ACCEL_FF_DRAG_V)
    for _ in range(60):
      sent = truck.step(speed=v, accel=0.5)['ACM_longitudinalRequest']['ACM_AccelerationRequest']
    assert sent == pytest.approx(0.5 + drag, abs=0.02)
  assert truck.step(speed=5., accel=0.5, gas=True)['ACM_longitudinalRequest']['ACM_AccelerationRequest'] == 0
  assert truck.step(speed=5., accel=0.5, brake=True)['ACM_longitudinalRequest']['ACM_AccelerationRequest'] == 0
  assert not [r for r in truck.refused if r[1] == '0x160']


def test_accel_never_exceeds_the_trucks_limits():
  truck = Truck().engage()
  for v in (0.5, 5., 15., 30.):
    for asked, sent in ((3.5, 2.0), (1.95, 2.0 if v > 1. else 1.95), (-5., -3.5)):
      for _ in range(3):
        request = truck.step(speed=v, accel=asked)['ACM_longitudinalRequest']['ACM_AccelerationRequest']
      assert request == pytest.approx(sent, abs=0.02), (v, asked)


def test_standstill_hold_until_a_real_move_off():
  truck = Truck().engage()
  request = lambda **kw: truck.step(speed=0., **kw)['ACM_longitudinalRequest']['ACM_AccelerationRequest']  # noqa: E731
  assert request(accel=0., state=LongState.stopping) == pytest.approx(-0.2, abs=.01)
  for i in range(60):  # the plan hovering on the stop / go threshold
    assert request(accel=.15, state=LongState.pid if i % 20 < 10 else LongState.stopping) == pytest.approx(-0.2, abs=.01)
  for _ in range(21):
    sent = request(accel=.8)
  assert sent == pytest.approx(.8, abs=.01)


@pytest.mark.parametrize('mode', (1, 2))
@pytest.mark.parametrize('aol', (True, False))
def test_angle_stream_never_breaks(mode, aol):
  """A refused 0x110 is a counter gap that faults the rack until the truck sleeps. Random grabs, brakes, gas and targets,
  a rack that follows the angle command, and openpilot reacting two frames after the panda."""
  rng = np.random.default_rng(mode)
  truck = Truck(mode=mode, tune=3, aol=aol)
  angle, speed, target, driver, brake, gas, feature, eac = 0., 15., 0., 0., False, False, 1, 1
  allowed = [False] * 3
  channels = set()
  for i in range(9000):
    if i % 60 == 0:
      # grabs and wide targets in the first third, then calm long enough to hand back
      calm = i % 900 >= 300
      target, driver = rng.uniform(-8, 8) if calm else rng.uniform(-60, 60), 0. if calm else rng.uniform(-6, 6)
      brake, gas = rng.random() < .1, rng.random() < .1
    feature = 0 if brake else (1 if i % 1800 > 5 else 0)
    speed = float(np.clip(speed + rng.uniform(-.06, .06), 3., 30.))
    lat = allowed[-3]
    sent = truck.step(speed=speed, angle=round(angle, 1), feature=feature, brake=brake, gas=gas, driver=driver, eac=eac, lat=lat,
                      enabled=lat and feature == 1, toi=eac != 2, steer_angle=target, torque=rng.uniform(-1, 1), request=3)
    allowed.append(bool(truck.panda.lateral_controls_allowed()))
    ho = truck.ci.CC.handover
    channels.add(ho.channel.name)
    # the rack doesn't take the angle while the torque request is on, but keeps it if it already had it
    eac = 2 if ho.angle_active and (eac == 2 or not sent['ACM_lkaHbaCmd']['ACM_lkaActToi']) else 1
    angle += np.clip(truck.ci.CC.apply_angle_last - angle, -2, 2) if ho.angle_active else driver * .2 + (target - angle) * .02
    angle = float(np.clip(angle, -100, 100))
  assert channels == {'ANGLE', 'TO_TORQUE', 'TORQUE', 'TO_ANGLE'}
  assert not [r for r in truck.refused if r[1] in ('0x110', '0x100', '0x120')], truck.refused[:5]


@pytest.mark.parametrize('mode', (1, 2))
def test_first_angle_frame_on_a_moving_wheel_is_never_refused(mode):
  """Without permission the panda restarts its rate limit from its newest wheel angle, which openpilot sees a frame later.
  pandad passes the request on between two of our frames, so the first active 0x110 could come straight after that: refused
  on a wheel turning 20 deg/s or more, and a refused 0x110 latches EacErrorCode 7."""
  for (rate, speed), lag in itertools.product(((20., 30.), (-45., 20.), (100., 12.), (-200., 8.), (120., 30.)), (0, 1, 2)):
    truck = Truck(mode=mode, tune=3, host_lag=lag)
    angle, allowed, steered = -rate * 0.13, False, False  # through straight ahead as steering starts
    for i in range(60):
      angle += rate * 0.01 if i < 30 else 0.
      truck.step(speed=speed, angle=round(angle, 1), feature=int(i >= 8), lat=allowed, enabled=allowed, steer_angle=angle,
                 request=3 if allowed else 0)
      if i >= 12:
        truck.panda.aol_set_host_request(3)
        allowed = bool(truck.panda.lateral_controls_allowed())
      steered |= truck.ci.CC.handover.angle_active
    assert steered and not truck.refused, (rate, speed, lag, truck.refused[:3])


@pytest.mark.parametrize('mode', (1, 2))
@pytest.mark.parametrize('speed,angle', ((30., 20.), (20., 40.), (12., 95.)))
def test_engaging_past_the_angle_limit_steers_by_torque(mode, speed, angle):
  # the panda refuses any angle past its lateral accel limit, the wheel's own included
  truck = Truck(mode=mode, tune=3)
  for _ in range(60):
    truck.step(speed=speed, angle=angle, steer_angle=angle, torque=.3)
  assert truck.ci.CC.handover.channel.name == 'TORQUE' and abs(truck.out.torqueOutputCan) > 20
  assert '0x110' not in {address for _, address in truck.refused}, truck.refused[:3]


@pytest.mark.parametrize('mode', (0, 1, 2))
def test_angle_channel_error_keeps_torque(mode):
  """Drives of Dec 21: EacErrorCode 9 / 3 (EacStatus 0) on a fast wheel cut the torque too. The rack keeps torque on."""
  truck = Truck(mode=mode, tune=3).engage(eac=0, angle=15., torque=.5, steer_angle=20.)
  assert abs(truck.out.torqueOutputCan) > 50
  for err in (9, 3, 12):
    for _ in range(40):
      sent = truck.step(eac=0, err=err, angle=15., torque=.5, steer_angle=20.)
      assert not truck.cs.steerFaultTemporary
      assert sent['ACM_lkaHbaCmd']['ACM_lkaActToi'] and abs(truck.out.torqueOutputCan) > 50
  assert not truck.refused


@pytest.mark.parametrize('err', (9, 12))
def test_panda_refuses_angle_through_an_error(err):
  from opendbc.car.rivian.riviancan import create_angle_steering
  truck = Truck(mode=1, tune=3).engage()

  def allowed(active):
    a, d, b = create_angle_steering(truck.packer, truck.n, 0., active)
    return bool(truck.panda.safety_tx_hook(libsafety_py.make_CANPacket(a, b, d)))
  assert allowed(True)
  for i in range(40):
    truck.step(eac=0, err=err)
    assert allowed(True) == (i <= 10), i  # openpilot has 100 ms to stop asking
    assert allowed(False)
  assert not truck.refused  # openpilot's own stream never breaks
  truck.step()
  assert allowed(True)
