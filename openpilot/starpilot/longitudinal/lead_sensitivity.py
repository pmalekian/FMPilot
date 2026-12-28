"""
FM Pilot Custom Lead Sensitivity: when radard starts following the camera's lead car, and how steady that lead stays.

Stock radard follows the driving model's lead car, and tries to pair it with a radar point, only once the model is more
than 50 % sure of it. One toggle (off by default) replaces that with fixed values:

- Camera-only confidence 45 %: how sure the model must be to follow a car that no radar point confirms.
- Radar-matched confidence 35 %: how sure the model must be before radard tries to pair the car with a radar point, so a
  car the radar confirms is followed sooner than one it doesn't.
- Smooth lead handoffs: one car stays steady as the lead. The next reading is the same car when it is within 1.5 m
  sideways, 4 m/s in speed and 4-10 m in distance of where the last one should be by now. For that car:
  - Release margin: it stays the lead until the model's confidence falls 5 points below the cutoff that admitted it.
  - Hold: if a radar-backed lead drops out while the camera still sees the same car on the path, the prediction is kept
    for up to 0.5 s.
  - Blend: when the source changes (radar to camera, or a new radar point for the same car), or after a hold, good news
    (farther, faster, braking less) is eased in over 0.75 s. Bad news always applies at once.
  - Radar pairing stays on the point already being followed while it still fits the camera's car.
- Stationary-ghost guard: radard keeps a pairing whenever the point is within 5 m (or 25 %) of the camera's distance and
  10 m/s of its speed, with no sideways check, so while the camera's car is under 10 m/s a parked car, pole, guardrail or
  barrier point (0 m/s) can pass whenever the real car isn't a radar point (ramps, city streets, construction zones), and
  the planner brakes for a "stopped car". A point moving under 1 m/s is not paired with a camera car moving over 5 m/s
  (11 mph) unless the camera sees that car braking harder than -1.5 m/s^2; radard then follows the camera's own estimate,
  if it clears the camera-only cutoff. The low-speed radar override is untouched.

With the toggle off radard runs its stock code.

Who follows from here: the lead reaches the planner, Converge to Set Speed, Conditional mode and the onroad lead marker
through radarState's present flag, so they all see the earlier lead. The planner's model-fused lead trajectory still
needs 50 %; below it the lead is extrapolated the ordinary way. Forward collision warnings still need 90 %.

From FM Pilot's AdventurePilot build (openpilot/sunnypilot/selfdrive/controls/lib/lead_sensitivity.py, MIT), where the
values are settings. The adjustable confidence cutoff is adapted from FrogPilot's Lead Detection Sensitivity (FrogAi, MIT).
"""
import math
from dataclasses import dataclass

from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.saved_source import read_saved

KEY = "CustomLeadSensitivity"
PARAMS_PERIOD = 1.0  # s

CAMERA_CONFIDENCE = 0.45
RADAR_CONFIDENCE = 0.35

# Smooth lead handoffs
RELEASE_MARGIN = 0.05
HOLD_FRAMES = round(0.5 / DT_MDL)
BLEND_FRAMES = round(0.75 / DT_MDL)
SAME_CAR_LATERAL = 1.5  # m
SAME_CAR_SPEED = 4.0  # m/s
HOLD_PATH_MARGIN = 2.0  # m from the model's path to the camera's car
DIRECT, BLEND, HOLD = range(3)

# Stationary-ghost guard
GHOST_TRACK_MAX_SPEED = 1.0  # m/s: the radar point is standing still
GHOST_VISION_MIN_SPEED = 5.0  # m/s (11 mph): the camera's car is clearly moving
GHOST_VISION_BRAKING = -1.5  # m/s^2: the camera's car braking harder than this keeps the radar point


@dataclass(frozen=True)
class LeadSensitivityConfig:
  camera: float = CAMERA_CONFIDENCE
  radar: float = RADAR_CONFIDENCE
  smooth: bool = True
  ignore_ghosts: bool = True

  @property
  def match(self) -> float:
    """Radar pairing starts at the lower of the two cutoffs."""
    return min(self.camera, self.radar)


CUSTOM = LeadSensitivityConfig()


def supported(cp) -> bool:
  """The Rivian port with openpilot longitudinal: other cars keep StarPilot's own lead policies."""
  return bool(cp is not None and cp.brand == "rivian" and cp.openpilotLongitudinalControl and
              not (cp.passive or cp.dashcamOnly or cp.notCar))


class LeadSensitivitySettings:
  """Reads the toggle once per second. config is None while it is off, unreadable or in Safe Mode, and always without
  params (other cars, tests and replay)."""

  def __init__(self, params=None):
    self.params = params
    self.config: LeadSensitivityConfig | None = None
    self.frame = -1
    self.read()

  def read(self) -> None:
    self.config = None
    if self.params is not None:
      try:
        raw, readable = read_saved(self.params, KEY, 8)
        safe, safe_readable = read_saved(self.params, "SafeMode", 8)
      except (OSError, RuntimeError, TypeError, ValueError):
        return
      if readable and raw == b"1" and safe_readable and safe in (None, b"0"):
        self.config = CUSTOM

  def update(self) -> None:
    self.frame += 1
    if self.params is not None and self.frame % round(PARAMS_PERIOD / DT_MDL) == 0:
      self.read()


def stationary_ghost(track_v_lead: float, vision_v: float, vision_a: float) -> bool:
  """A standing-still radar point paired with a camera car that is clearly moving and not braking hard: they can't be
  the same object."""
  return abs(track_v_lead) < GHOST_TRACK_MAX_SPEED and vision_v > GHOST_VISION_MIN_SPEED and vision_a > GHOST_VISION_BRAKING


def same_car_distance_margin(distance: float) -> float:
  """4-10 m: 10% of the gap."""
  return max(4.0, min(10.0, 0.1 * distance))


def same_car(predicted: dict | None, measured: dict | None) -> bool:
  if predicted is None or measured is None:
    return False
  return (abs(measured['dRel'] - predicted['dRel']) < same_car_distance_margin(predicted['dRel']) and
          abs(measured['yRel'] - predicted['yRel']) < SAME_CAR_LATERAL and
          abs(measured['vRel'] - predicted['vRel']) < SAME_CAR_SPEED)


def track_fits_camera(track, lead_msg, v_ego: float, vision_distance: float) -> bool:
  """The radar point already being followed is still at, beside and moving with the camera's car. The distance check
  matters at long range: radard's own pairing allows 25% of the gap, so without it a car that cuts in 15-20 m closer
  could lose to the point already followed."""
  return (abs(track.dRel - vision_distance) < same_car_distance_margin(vision_distance) and
          abs(track.yRel + lead_msg.y[0]) < SAME_CAR_LATERAL and abs(track.vRel + v_ego - lead_msg.v[0]) < SAME_CAR_SPEED)


def camera_on_path(lead_msg, model_path) -> bool:
  if model_path is None:
    return True
  x, y = model_path.x, model_path.y
  distance = lead_msg.x[0]
  for i in range(1, min(len(x), len(y))):
    if x[i - 1] <= distance <= x[i] and x[i] > x[i - 1]:
      fraction = (distance - x[i - 1]) / (x[i] - x[i - 1])
      lateral = y[i - 1] + fraction * (y[i] - y[i - 1])
      return abs(lead_msg.y[0] - lateral) < HOLD_PATH_MARGIN
  return False


class LeadHandoff:
  """Smooth lead handoffs for one lead slot: the last measurement (to recognize the same car) and the last published
  estimate (to predict from)."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.measurement: dict | None = None
    self.estimate: dict | None = None
    self.ego_speed = 0.0
    self.lateral_speed = 0.0
    self.held_frames = 0
    self.blend_frames = 0
    self.phase = DIRECT

  def predict(self, lead: dict | None, ego_speed: float) -> dict | None:
    if lead is None:
      return None
    speed_change = lead['aLeadK'] * DT_MDL
    next_speed = max(0.0, lead['vLead'] + speed_change)
    relative_speed = lead['vRel'] + next_speed - lead['vLead'] - (ego_speed - self.ego_speed)
    return dict(lead, dRel=max(0.0, lead['dRel'] + 0.5 * DT_MDL * (lead['vRel'] + relative_speed)),
                vRel=relative_speed, vLead=next_speed, vLeadK=max(0.0, lead['vLeadK'] + speed_change),
                yRel=lead['yRel'] + self.lateral_speed * DT_MDL)

  def update(self, lead: dict, camera: dict | None, camera_supports_hold: bool, ego_speed: float, probability: float,
             reset: bool = False) -> dict:
    prediction = self.predict(self.estimate, ego_speed)
    reference = self.predict(self.measurement, ego_speed)
    self.phase = DIRECT
    if reset:
      self.reset()
      return lead

    if not lead['present']:
      if (self.measurement is None or not self.measurement['radar'] or not camera_supports_hold or
          self.held_frames >= HOLD_FRAMES or not same_car(reference, camera)):
        self.reset()
        return lead

      assert prediction is not None  # a measurement always comes with an estimate
      self.held_frames += 1
      self.phase = HOLD
      self.measurement = reference
      self.estimate = dict(prediction, modelProb=probability)
      self.ego_speed = ego_speed
      return self.estimate

    if not all(math.isfinite(lead[key]) for key in ('dRel', 'yRel', 'vRel', 'vLead', 'vLeadK', 'aLeadK', 'aLeadTau')):
      self.reset()
      return lead

    if same_car(reference, lead):
      assert self.measurement is not None
      source_changed = self.measurement['radar'] != lead['radar'] or self.measurement['radarTrackId'] != lead['radarTrackId']
      if source_changed or self.held_frames:
        self.lateral_speed = 0.0
        if not self.blend_frames or self.held_frames:
          self.blend_frames = BLEND_FRAMES
      else:
        lateral_speed = (lead['yRel'] - self.measurement['yRel']) / DT_MDL
        self.lateral_speed = 0.75 * self.lateral_speed + 0.25 * max(-2.5, min(2.5, lateral_speed))
    else:
      self.reset()

    out = lead
    if self.blend_frames:
      assert prediction is not None  # blending only continues the same car
      out = dict(lead)
      # Compare against the prediction, so an expected change in gap isn't mistaken for good or bad news.
      for field in ('dRel', 'vRel', 'vLead', 'vLeadK', 'aLeadK'):
        if lead[field] > prediction[field]:
          out[field] = prediction[field] + (lead[field] - prediction[field]) / self.blend_frames
      self.phase = BLEND
      self.blend_frames -= 1

    self.held_frames = 0
    self.measurement = lead
    self.estimate = out
    self.ego_speed = ego_speed
    return out
