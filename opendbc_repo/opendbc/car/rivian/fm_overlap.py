"""
Angle-Torque Overlap (FM_AngleTorqueOverlap): how the wheel changes hands between angle and torque, on top of any hand-over mode.

FM Pilot. The driver's torque comes from EVPilot's observer (fm_driver_torque.py). Constants and predictions are worked out on
the truck's logs of Dec 28 and 29, 2026.

- A release test of its own, next to the mode's: the driver's torque over 1.25 Nm, added up over time. A steady 1.5 Nm lets go
  after 0.32 s, 3 Nm after 0.05 s. The mode's own test stays as it is, and whichever fires first counts.
- A head start for torque: from 0.75 Nm on, torque builds up under the held angle, with the selected tune's limits. The rack
  takes no notice of it until angle lets go. openpilot is told 0, so its integral stays frozen as in all angle steering.
  Both requests are on for at most 1.5 s, the way back down to 0 included; if the push goes on, it starts over from 0.
- A softer return: the angle command stays at the wheel until the rack steers on angle (30 to 40 ms), and the distance to
  openpilot's angle is then blended out over 0.5 s.

Not here: AdventurePilot's own overlap for Always-Torque Below Speed and the wheel icon, which goes on as it was, and keeping
torque on into the return: the rack refuses angle while a torque request is on.
"""
import math
from enum import IntEnum
from types import SimpleNamespace

from opendbc.car import DT_CTRL
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.rivian.ext_controller import TOI_BLIP_FRAMES, TOI_MAX_ANGLE_FRAMES, ExternalController
from opendbc.car.rivian.fm_driver_torque import DriverTorqueObserver
from opendbc.car.rivian.fm_handover_dd import DDAngleController
from opendbc.car.rivian.fm_handover_evp import EVPilotController
from opendbc.car.rivian.values import RivianOverlapState, RivianReleaseReason

# release: with nobody touching the wheel the observer's torque stays under 1.0 Nm nine times out of ten in the worst case
IMPULSE_DEADBAND = 1.25      # Nm
IMPULSE_RELEASE = 0.08       # Nm*s over it, 1.6 times the most seen with nobody touching the wheel
IMPULSE_DECAY = IMPULSE_DEADBAND * DT_CTRL  # Nm*s per frame inside the deadband
NUDGE_MIN_SPEED = 20 * CV.MPH_TO_MS  # from here on a push towards the turn signal starts a lane change: it isn't counted

PRELOAD_LPF_RC = 0.032       # s
PRELOAD_TORQUE = 0.75        # Nm
PRELOAD_START_FRAMES = 2
PRELOAD_QUIET_FRAMES = 30    # the push has ended
PRELOAD_MAX_FRAMES = 150     # with both requests on, the way down included. The logs have no more than 1.5 s of it

HANDBACK_BLEND_TIME = 0.5    # s


class Preload(IntEnum):
  OFF = 0
  BUILDING = 1   # towards openpilot's request
  ENDING = 2     # back to 0 at the tune's step down


def minimum_jerk(x: float) -> float:
  x = min(max(x, 0.0), 1.0)
  return x ** 3 * (10.0 - 15.0 * x + 6.0 * x ** 2)


class OverlapMixin(ExternalController):
  def __init__(self, CP, *args, **kwargs):
    super().__init__(CP, *args, **kwargs)
    self.own_observer = DriverTorqueObserver() if self.observer is None else None
    # release
    self.push_impulse = 0.0       # Nm*s, positive left
    # preload
    self.push_lpf = FirstOrderFilter(0.0, PRELOAD_LPF_RC, DT_CTRL)
    self.push_frames = 0
    self.quiet_frames = 0
    self.preload = Preload.OFF
    self.preload_frames = 0       # with the torque request on, this one included
    self.preload_expired = False
    # the way back
    self.torque_had_wheel = False
    self.handback = RivianOverlapState.OFF  # WAITING, BLENDING or OFF
    self.handback_time = 0.0
    self.handback_start = 0.0     # deg, command minus openpilot's angle when the rack took over
    self.handback_offset = 0.0    # deg, the same now

  @property
  def driver_preload(self) -> bool:
    return self.preload != Preload.OFF

  def handover_log(self) -> dict[str, float]:
    state = RivianOverlapState.PRELOAD if self.driver_preload else self.handback
    return {**super().handover_log(), 'fmPushImpulse': self.push_impulse, 'fmOverlapState': int(state),
            'fmPreloadTorque': float(self.torque_cmd if self.driver_preload else 0), 'fmHandbackOffset': float(self.handback_offset)}

  def _update_hands_on(self, CS):
    super()._update_hands_on(CS)
    if self.own_observer is not None:  # for the tests below only: the mode goes by its own signals
      self.driver_torque = self.own_observer.update(CS.out.steeringAngleDeg, CS.out.steeringTorque)

  def _update_torque_active(self, CS, lat_active: bool, desired_angle: float, actuators):
    was_torque = self.torque_active
    super()._update_torque_active(CS, lat_active, desired_angle, actuators)
    if was_torque and lat_active and not self.torque_active and not self._inside_panda_limit(CS):
      # the first angle is the wheel's own, and the panda would refuse it: not yet
      self.torque_active = True
      self.eac_dead_frames = 0

    forced = self.force_torque or self.low_speed_force  # AdventurePilot's own overlap
    steers_on_angle = lat_active and not self.torque_active and self.angle_active and CS.eac_status == 2 and not forced
    self._update_impulse(CS, steers_on_angle)
    if abs(self.push_impulse) >= IMPULSE_RELEASE:
      self.torque_active = True
      self.torque_active_frames = 0
      self.hands_off_frames = 0  # the way back is timed from here, whatever the mode thought of this push
      self._begin_torque(RivianReleaseReason.IMPULSE)
      steers_on_angle = False
    self._update_preload(steers_on_angle)
    if not forced:
      self.torque_prearm = self.driver_preload

  def _update_impulse(self, CS, steers_on_angle: bool):
    torque = self.driver_torque
    if not steers_on_angle or self._lane_change_nudge(CS, torque):
      self.push_impulse = 0.0
    elif abs(torque) > IMPULSE_DEADBAND:
      self.push_impulse += (torque - math.copysign(IMPULSE_DEADBAND, torque)) * DT_CTRL
    else:
      self.push_impulse = math.copysign(max(abs(self.push_impulse) - IMPULSE_DECAY, 0.0), self.push_impulse)

  @staticmethod
  def _lane_change_nudge(CS, torque: float) -> bool:
    return CS.out.vEgo >= NUDGE_MIN_SPEED and bool(CS.out.leftBlinker if torque > 0 else CS.out.rightBlinker)

  def _update_preload(self, steers_on_angle: bool):
    pushing = abs(self.push_lpf.update(self.driver_torque)) > PRELOAD_TORQUE
    self.push_frames = self.push_frames + 1 if pushing else 0
    self.quiet_frames = 0 if pushing else self.quiet_frames + 1
    if not steers_on_angle or self.preload_frames >= PRELOAD_MAX_FRAMES or (self.preload == Preload.ENDING and self.apply_torque_last == 0):
      self.preload = Preload.OFF  # the request goes off for a frame at least, whatever comes next
    elif self.push_frames >= PRELOAD_START_FRAMES and (self.preload == Preload.OFF or not self.preload_expired):
      # a push during the way down builds up again at once, unless the time was up
      self.preload = Preload.BUILDING
      self.preload_expired = False
    self.preload_frames = self.preload_frames + 1 if self.driver_preload else 0
    if self.preload == Preload.BUILDING:
      # one more frame of building up, and the way down from there would no longer fit
      self.preload_expired = self.preload_frames + self._frames_down() > PRELOAD_MAX_FRAMES
      if self.preload_expired or self.quiet_frames >= PRELOAD_QUIET_FRAMES:
        self.preload = Preload.ENDING

  def _frames_down(self) -> int:
    """From one more step up to 0 at the tune's step down, with the blips that hold the torque past 90 deg of wheel."""
    highest = abs(self.apply_torque_last) + self.tune.steer_delta_up(0.0)  # the largest step of any speed
    frames = math.ceil(highest / self.tune.delta_down)
    return frames + TOI_BLIP_FRAMES * (1 + frames // TOI_MAX_ANGLE_FRAMES)

  def _update_torque(self, CS, actuators):
    if self.preload == Preload.ENDING:
      actuators = SimpleNamespace(torque=0.0)
      if self.torque_filter is not None:
        self.torque_filter.x = 0.0
    super()._update_torque(CS, actuators)

  def _update_angle(self, CS, lat_active: bool, desired_angle: float, desired_lat_accel: float):
    super()._update_angle(CS, lat_active, desired_angle, desired_lat_accel)
    if not self.angle_active:
      self.handback = RivianOverlapState.OFF
      self.handback_offset = 0.0
    self.torque_had_wheel = self._torque_requested() and not self.angle_active

  def _angle_target(self, CS, desired_angle: float) -> float:
    if self.torque_had_wheel:
      self.handback = RivianOverlapState.WAITING
    if self.handback == RivianOverlapState.WAITING:
      self.handback_start = self.handback_offset = CS.out.steeringAngleDeg - desired_angle
      self.handback_time = 0.0
      if CS.eac_status == 2:
        self.handback = RivianOverlapState.BLENDING
      return CS.out.steeringAngleDeg
    if self.handback == RivianOverlapState.BLENDING:
      self.handback_time += DT_CTRL
      self.handback_offset = self.handback_start * (1.0 - minimum_jerk(self.handback_time / HANDBACK_BLEND_TIME))
      if self.handback_time >= HANDBACK_BLEND_TIME - DT_CTRL / 2:
        self.handback = RivianOverlapState.OFF
        self.handback_offset = 0.0
    # DD-Angle's ease-in, a largest step that grows over 0.8 s, stays on top of the blend. Up to 30 deg from openpilot's angle it
    # doesn't act; further away the blend alone would turn the wheel faster than DD-Angle does without this feature
    return super()._angle_target(CS, desired_angle + self.handback_offset)


class StockOverlapController(OverlapMixin):
  pass


class DDAngleOverlapController(OverlapMixin, DDAngleController):
  pass


class EVPilotOverlapController(OverlapMixin, EVPilotController):
  pass
