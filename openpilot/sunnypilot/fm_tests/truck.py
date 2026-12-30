"""A Rivian R1 on one CAN stream: the car port, the selected lateral controller and, if asked, the real panda safety code,
closed through a simple wheel and rack. Nothing here checks anything; it is the bench the FM tests drive.

It imports only what AdventurePilot 7176ee58a has, so record_stock.py can run the same frames in the clean base. The
truck is generated (no VIN, no logs). Settings are Params in whatever store the process has: give it an empty one.
"""
import math
from collections import namedtuple

import numpy as np

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.rivian.values import CAR
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, get_lat_smooth_seconds
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.sunnypilot.selfdrive.car.interfaces import initialize_params
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt

DUAL, XNOR, TORQUE = 'dual', 'xnor', 'torque'
LIVE_DELAY = 0.3
Lp = namedtuple('Lp', 'roll angleOffsetDeg steerRatio stiffnessFactor')
_KEEP: list = []
LongState = structs.CarControl.Actuators.LongControlState


def fingerprint(harness):
  fp = gen_empty_fingerprint()
  fp[0][0x321] = 7
  if harness == DUAL:
    fp[4][0x7a0] = fp[6][0x7a0] = 64
    fp[5][0x31a] = 8
  elif harness == XNOR:
    fp[1][0x1310] = 8
  return fp


def write_settings(settings):
  """What manager does at boot (declared defaults for what is missing) and then the driver's choices. Params.get_bool does
  not fall back to the default, so without this an empty store has angle steering off."""
  params = Params()
  for key in params.all_keys():
    name = key.decode() if isinstance(key, bytes) else key
    if name.startswith(('Rivian', 'FM_', 'TorqueControlTune')) and params.get(name) is None:
      default = params.get(name, return_default=True)
      if default is not None:
        params.put(name, default, block=True)
  for name, value in settings.items():
    params.put(name, value, block=True)
  return params


def build_car(harness=DUAL, alpha_long=False, alternative_experience=0):
  """CarParams the way card builds them: fingerprint, then the settings that are read once per drive."""
  CI, args = interfaces[CAR.RIVIAN_R1], (CAR.RIVIAN_R1, fingerprint(harness), [], alpha_long, False, False)
  CP = CI.get_params(*args)
  CP_SP = CI.get_params_sp(CP, *args)
  setup_interfaces(CI, CP, CP_SP, initialize_params(Params()))
  CP.alternativeExperience = alternative_experience
  return CP, CP_SP, CI(CP, CP_SP)


def build_controller(CP, CP_SP, CI):
  """The torque controller controlsd would run for the stored settings."""
  reader = CP.as_reader()
  ext = ControlsExt.__new__(ControlsExt)  # its __init__ waits for card
  ext.CP, ext.CP_SP, ext.params = reader, CP_SP, Params()
  return ControlsExt.initialize_lateral_control(ext, LatControlTorque(reader, CP_SP, CI, 0.01), CI, 0.01)


class Panda:
  """The internal panda: opendbc's libsafety, built from this tree."""
  def __init__(self, CP, CP_SP):
    from opendbc.safety.tests.libsafety import libsafety_py
    self.py, self.c = libsafety_py, libsafety_py.libsafety
    self.c.init_tests()
    self.c.set_current_safety_param_sp(int(CP_SP.safetyParam))
    self.c.set_alternative_experience(int(CP.alternativeExperience))
    assert self.c.set_safety_hooks(structs.CarParams.SafetyModel.rivian, int(CP.safetyConfigs[0].safetyParam)) == 0
    self.c.init_tests()
    self.c.set_current_safety_param_sp(int(CP_SP.safetyParam))

  def rx(self, frames, us):
    self.c.set_timer(us)
    for a, d, b in frames:
      self.c.safety_rx_hook(self.py.make_CANPacket(a, b, d))
    self.c.safety_tick()

  def tx(self, frame):
    a, d, b = frame
    return bool(self.c.safety_tx_hook(self.py.make_CANPacket(a, b, d)))


class Truck:
  def __init__(self, harness=DUAL, settings=None, *, panda=True, alpha_long=False, alternative_experience=0, speed=10.0, angle=0.0, phase=0,
               safety_param_sp=None, controlsd=None, driver_lag=0, strict_rack=False, free_wheel=False):
    """controlsd: a controls_bench.ControlsBench to run the real Controls object instead of the lines repeated in step().
    driver_lag: frames by which the car port's driver torque is older than the panda's (negative: newer).
    strict_rack: as measured on the truck (Dec 21 and 29 logs), the rack goes Active on angle three frames after the request, only
    with ACM_FeatureStatus 2 and never while torque is requested. Once Active it stays so with torque requested too, and only
    applies that torque once the angle request is off.
    free_wheel: the torsion bar also carries what it takes to turn the steering wheel along with the column (0.0205 kg*m^2 on
    51 Nm/rad), as the truck's does."""
    self.params = write_settings(settings or {})
    self.CP, self.CP_SP, self.ci = build_car(harness, alpha_long, alternative_experience)
    if safety_param_sp is not None:  # flags our own code never produces
      self.CP_SP.safetyParam = safety_param_sp
      self.ci = interfaces[CAR.RIVIAN_R1](self.CP, self.CP_SP)
    self.controlsd = controlsd
    self.lac = build_controller(self.CP, self.CP_SP, self.ci) if controlsd is None else controlsd.controls.LaC
    self.vm, self.packer = VehicleModel(self.CP.as_reader()), CANPacker('rivian_primary_actuator')
    self.panda = Panda(self.CP, self.CP_SP) if panda else None
    self.erc = self.ci.CC.erc
    # Params' destructor aborts the process when its writer thread raced the last non-blocking put (params.cc, in the clean
    # base too): objects the car port writes with stay alive until the process ends
    _KEEP.extend((self.params, self.ci.CC._params))
    self.n, self.speed, self.angle, self.rate = phase, speed, angle, 0.0
    self.eac, self.eac_wait = 1, 0
    self.toi_active, self.echo = False, []
    self.request, self.limited, self.torque_request = 0.0, False, 0.0
    self.to_card, self.reported = None, 0.0  # carControl on its way to card, and card's last actuatorsOutput.torque
    self.refused, self.log, self.integral = [], [], []
    self.strict_rack, self.feature_status, self.preparing, self.preload, self.waiting, self.unsmoothed = strict_rack, [], [], [], [], []
    self.free_wheel, self.wheel_free, self.wheel_rate, self.bar = free_wheel, math.radians(angle), 0.0, 0.0
    self.driver_lag, self.driver_seen = driver_lag, [0.0] * (abs(driver_lag) + 1)
    for _ in range(30):  # parsers and the panda see the truck before anything steers
      self.step(lat=False, cruise=False)
    self.refused.clear()
    self.log.clear()
    self.integral.clear()
    self.feature_status.clear()
    self.preparing.clear()
    self.preload.clear()
    self.waiting.clear()
    self.unsmoothed.clear()

  # --- the truck ------------------------------------------------------------------------------------------------------
  def _can(self, *, driver, hands, brake, gas, cruise, gear, eac_error, eac, stalk, toi_fault, left, right, level):
    c = self.n % 15
    hands = bool(hands) if isinstance(hands, np.bool_) else hands
    door = dict.fromkeys(('RearDriverDoor', 'FrontPassengerDoor', 'DriverDoor', 'RearPassengerDoor'), 2)
    door |= {'TurnLightLeft': int(left), 'TurnLightRight': int(right)}
    kph = self.speed * 3.6
    msgs = [
      ('ESP_Status', 0, {'ESP_Status_Counter': c, 'ESP_Vehicle_Speed': kph, 'ESP_Vehicle_Speed_Q': 1}),
      ('VDM_PropStatus', 0, {'VDM_PropStatus_Counter': c, 'VDM_VehicleSpeed': kph, 'VDM_VehicleSpeedQ': 1, 'VDM_Prndl_Status': gear,
                             'VDM_AcceleratorPedalPosition': int(gas)}),
      ('iBESP2', 0, {'iBESP2_AliveCounter': c, 'iBESP2_BrakePedalApplied': int(brake), 'iBESP2_BrakePedalApplied_Q': 1}),
      ('EPAS_SystemStatus', 0, {'EPAS_SystemStatus_Counter': c, 'H_CAN_EPSS_ToiActive': int(self.toi_active), 'H_CAN_EPSS_ToiFlt': int(toi_fault),
                                'EPAS_HandsOnLevel': level, 'EPAS_TorsionBarTorque': driver}),
      ('EPAS_AdasStatus', 0, {'EPAS_AdasStatus_Counter': c, 'EPAS_InternalSas': self.angle, 'EPAS_SteeringAngleSpeed': self.rate,
                              'EPAS_EacStatus': eac, 'EPAS_EacErrorCode': eac_error}),
      ('VDM_AdasSts', 0, {'VDM_AdasStatus_Counter': c, 'VDM_UserAdasRequest': stalk}),
      ('RCM_Status', 0, {}),
      ('SCCM_WheelTouch', 0, {'SCCM_WheelTouch_Counter': c, 'SCCM_WheelTouch_CapacitiveValue': 200 if hands is True else int(hands),
                              'SCCM_WheelTouch_Calibration': 100}),
      ('ACM_Status', 2, {'ACM_Status_Counter': c, 'ACM_FeatureStatus': int(cruise)}),
      ('ACM_lkaHbaCmd', 2, {'ACM_lkaHbaCmd_Counter': c}), ('ACM_AebRequest', 2, {}),
      ('Cluster', 1, {'Cluster_VehicleSpeed': kph}), ('IndicatorLights', 1, door),
    ]
    return [self.packer.make_can_msg(*m) for m in msgs]

  def _move(self, *, driver, epas_dead):
    """The wheel: the rack holds the commanded angle when it takes it, otherwise torque (and the driver) against what the
    tires push back. Rough, but smooth, signed right and settling near what the torque holds."""
    was = self.angle
    if self.erc.angle_active and self.eac == 2:
      self.angle += float(np.clip((self.erc.apply_angle_last - self.angle) * 0.25, -3.0, 3.0))
    else:
      torque = self.erc.torque_cmd / 385.0 * 2.8 + driver * 0.6  # m/s^2, positive left
      push_back = self.vm.calc_curvature(math.radians(self.angle), max(self.speed, 0.1), 0.0) * self.speed ** 2 + self.angle * 0.004
      self.angle += float(np.clip((torque - push_back) * 0.6, -4.0, 4.0))
    self.angle = float(np.clip(self.angle, -480.0, 480.0))
    self.rate = (self.angle - was) * 100.0
    if self.free_wheel:
      start, move = math.radians(was), math.radians(self.angle - was)
      for i in range(1, 51):
        bar = 51.0 * (self.wheel_free - start - move * i / 50)
        self.wheel_rate += (-bar - 0.156 * self.wheel_rate - 0.141 * math.tanh(self.wheel_rate / 0.0066)) / 0.0205 * 2e-4
        self.wheel_free += self.wheel_rate * 2e-4
      self.bar = 51.0 * (self.wheel_free - math.radians(self.angle))
    # the rack takes external angle a frame after EacEnabled, and lets go as soon as it drops
    if epas_dead:
      self.eac = 0
    elif self.erc.angle_active and self.strict_rack and self.eac != 2:
      waited = self.feature_status[-1] == 2 and not self.erc.toi_act_cmd
      self.eac, self.eac_wait = (2, 0) if self.eac_wait >= 2 else (1, self.eac_wait + 1 if waited else 0)
    elif self.erc.angle_active:
      self.eac = 2
    else:
      self.eac, self.eac_wait = 1, 0
    self.toi_active = bool(self.erc.toi_act_cmd) and not (self.strict_rack and self.eac == 2)

  def _controlsd(self, CS, active, *, lat, cruise, curvature, torque, accel, published, lp):
    """What controlsd does for steering, without its other features (test_the_bench_runs_controlsd_in_its_own_order)."""
    self.vm.update_params(lp.stiffnessFactor, lp.steerRatio)
    measured = -self.vm.calc_curvature(math.radians(CS.steeringAngleDeg), CS.vEgo, lp.roll)
    self.request, curvature_limited = clip_curvature(CS.vEgo, self.request, curvature if active else measured, lp.roll)
    if not active:
      self.lac.reset()
    self.torque_request, _, self.lac_log = self.lac.update(active, CS, self.vm, lp, self.limited, self.request, None, curvature_limited,
                                                           LIVE_DELAY + get_lat_smooth_seconds(CS.vEgo, self.CP.lateralSmoothSeconds))
    if torque is not None:
      self.torque_request = torque
    cc = self.to_card = structs.CarControl()
    cc.enabled, cc.latActive, cc.longActive = bool(cruise), active, bool(cruise)
    cc.actuators.torque, cc.actuators.curvature, cc.actuators.accel = float(self.torque_request), float(self.request), accel
    cc.actuators.longControlState = LongState.pid
    if lat:
      self.limited = abs(cc.actuators.torque - published) > 1e-2

  # --- one 10 ms frame ------------------------------------------------------------------------------------------------
  # In the order the processes run. card reads the CAN, publishes carState with the carOutput of its PREVIOUS apply, then
  # applies the carControl controlsd made from the previous carState. controlsd computes with the limited flag it set when
  # it last published, and sets the next one from its new request against that carOutput: a request two frames older.
  def step(self, *, speed=None, curvature=0.0, driver=0.0, hands=False, brake=False, gas=False, cruise=True, gear=4, lat=True, epas_dead=False,
           eac_error=0, eac=None, stalk=0, toi_fault=False, accel=0.0, torque=None, left=False, right=False, model=None, plan_stop=False, level=1,
           model_sp=None):
    """hands: True, or the capacitive value (a hand is about 100).
    torque: replaces the controller's request. model: a whole modelV2 for the real Controls object. eac: what the rack reports instead of its own state."""
    self.n += 1
    ns = 1_000_000_000 + self.n * 10_000_000
    if speed is not None:
      self.speed = float(speed)
    self.driver_seen = [*self.driver_seen[1:], driver + self.bar]
    seen = {'hands': hands, 'brake': brake, 'gas': gas, 'cruise': cruise, 'gear': gear, 'eac_error': eac_error, 'eac': self.eac if eac is None else eac,
            'stalk': stalk, 'toi_fault': toi_fault, 'left': left, 'right': right, 'level': level}
    frames = self._can(driver=self.driver_seen[0 if self.driver_lag > 0 else -1], **seen)
    if self.panda is not None:
      self.panda.rx(self._can(driver=self.driver_seen[0 if self.driver_lag < 0 else -1], **seen) if self.driver_lag else frames, ns // 1000)
    self.cs, _ = self.ci.update([(ns, frames + self.echo)])
    CS = self.cs
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill
    active = bool(lat and not CS.steerFaultTemporary and not CS.steerFaultPermanent and (not standstill or self.CP.steerAtStandstill))

    # card: the carControl of the frame before
    published = self.published = self.reported
    cc_sp = structs.CarControlSP()
    cc_sp.mads.available = True
    lp = Lp(0.0, 0.0, 15.2, 1.0)
    self.ci.CC.update_live_params(lp.roll, lp.angleOffsetDeg, lp.stiffnessFactor, lp.steerRatio)
    applied = self.to_card or structs.CarControl()
    self.out, sends = self.ci.apply(applied.as_reader(), cc_sp, ns)
    self.reported = self.out.torque

    if self.controlsd is not None:
      cc, _ = self.controlsd.step(v=0.0, car_state=CS, model=model, curvature=curvature, lat=lat, plan_stop=plan_stop, returned=published,
                                 **({} if model_sp is None else {'model_sp': model_sp, 'plan_accel': accel}))
      cc.enabled = cc.longActive = bool(cruise)
      self.to_card, active, self.limited = cc, bool(cc.latActive), self.controlsd.controls.steer_limited_by_safety
      self.torque_request, self.request = float(cc.actuators.torque), float(cc.actuators.curvature)
    else:
      self._controlsd(CS, active, lat=lat, cruise=cruise, curvature=curvature, torque=torque, accel=accel, published=published, lp=lp)

    self.echo = []
    if self.panda is not None:
      for frame in sends:
        if frame[2] < 4 and not self.panda.tx(frame):
          self.refused.append((self.n, hex(frame[0])))
          self.echo.append((frame[0], frame[1], frame[2] + 192))
    self.sends, self.active = sends, active
    self.preload.append(bool(getattr(self.erc, 'driver_preload', False)))  # Angle-Torque Overlap: torque for a push, under the angle
    self.unsmoothed.append(getattr(self.erc, 'unsmoothed_request', None) is not None)  # FM_TorqueSmoothingNotLimit: reports the request
    self.waiting.append(int(getattr(self.erc, 'handback', 0)))
    self.preparing.append(float(getattr(self.erc, 'handoff_torque', False)))  # DD-Angle: decided for angle, torque still steers
    self.feature_status.append(next((d[2] >> 5 for a, d, b in sends if (a, b) == (0x100, 0)), 0))
    self.log.append((self.speed, self.angle, self.erc.torque_cmd, self.erc.torque_limited, float(self.out.torque), self.erc.apply_angle_last,
                     float(self.erc.angle_active), float(self.erc.torque_active), float(self.erc.torque_prearm), float(applied.actuators.torque),
                     float(applied.actuators.curvature), float(self.erc.toi_act_cmd)))
    self.integral.append(float(self.lac.pid.i))
    self._move(driver=driver, epas_dead=epas_dead)
    return self

  def run(self, frames, **kw):
    """kw values may be functions of the frame number."""
    for i in range(frames):
      self.step(**{k: v(i) if callable(v) else v for k, v in kw.items()})
    return self

  LOG = ('speed', 'angle', 'torque', 'torque_limited', 'reported', 'angle_command', 'angle_active', 'torque_active', 'overlap', 'request', 'curvature', 'toi')

  def trace(self):
    return dict(zip(self.LOG, np.array(self.log).T, strict=True))
