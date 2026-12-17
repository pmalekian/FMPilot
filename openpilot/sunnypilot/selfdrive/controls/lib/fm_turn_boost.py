"""FM Pilot Turn Boost (FM_TurnBoostScale, 0-100 %, default 100 % = unchanged). FM original (Frankie Malekian).

Chronos 1.1 and the Kronos models have a turn head: a 64-unit GRU (state_turn) whose output, tanh(x / 3) * 3 m/s^2, is
added to the steering action (action[0], lateral acceleration; modeld divides it by v^2) only while a turn-left or
turn-right desire is anywhere in the model's 132-row (~6.6 s) desire history. At crawl speeds that cap allows a
request near or past full lock (3 m/s^2 at 10 mph is a ~7 m radius).

The compiled models don't expose it, so a model compiled on this comma with the extra output `fm_turn_boost`
(fm_expose_turn_boost.py marks the head's output in the ONNX) is needed: modeld reads it after each run, turns it into
curvature the way it turns the action into its request (/ max(1, v)^2, the same lateral smoothing, nothing while crawl
hold replaces the request) and publishes it with the slider's share (modelDataV2SP.fmTurnBoost / fmTurnBoostScale /
fmTurnBoostAvailable). controlsd takes (1 - share) of it out of the request AFTER the turn followers (Tracker, FM
Pilot's, EVPilot's), so a follower can't add the removed boost back. At 100 % (or with a model without the output)
nothing changes.
"""
import numpy as np

from openpilot.selfdrive.controls.lib.drive_helpers import smooth_value

PARAM = "FM_TurnBoostScale"
OUTPUT = "fm_turn_boost"
SCALE_RATE = 1.0  # share per second: a slider change eases in over at most 1 s (modeld runs at 20 Hz)
MIN_LAT_CONTROL_SPEED = 0.3  # m/s, as ModelState: below it modeld holds the previous request


def scale_from_param(value) -> float:
  """FM_TurnBoostScale (percent) -> kept share 0..1; anything unreadable keeps today's behavior (1.0)."""
  try:
    return float(np.clip(float(value) / 100.0, 0.0, 1.0))
  except (TypeError, ValueError):
    return 1.0


class TurnBoost:
  """modeld side: the model's turn boost as curvature, smoothed like the request, and the eased slider share."""

  def __init__(self, dt: float = 0.05):
    self.dt = dt
    self.curvature = 0.0
    self.scale = 1.0
    self.available = False

  def update(self, boost_lat: float | None, v_ego: float, lat_smooth: float, held: bool, target_scale: float) -> None:
    step = SCALE_RATE * self.dt
    self.scale = float(np.clip(target_scale, self.scale - step, self.scale + step))
    self.available = boost_lat is not None and bool(np.isfinite(boost_lat))
    if not self.available:
      self.curvature = 0.0
      return
    k = float(boost_lat) / max(1.0, v_ego) ** 2
    if held:  # crawl hold replaced the request this frame: nothing of the boost is in it
      self.curvature = 0.0
    elif v_ego > MIN_LAT_CONTROL_SPEED:
      self.curvature = float(smooth_value(k, self.curvature, lat_smooth))
    # else: modeld keeps the previous request, and so the boost in it


def apply_turn_boost(curvature: float, boost_curvature: float, scale: float, available: bool, active: bool) -> float:
  """controlsd side, after the turn followers: take (1 - scale) of the model's turn boost out of the request."""
  if not (available and active) or scale >= 1.0:
    return curvature
  return curvature - (1.0 - max(scale, 0.0)) * boost_curvature


def model_turn_boost(adapter) -> float | None:
  """The model's turn boost (m/s^2) from its extra output, or None when the model doesn't have one."""
  outputs = getattr(adapter, 'outputs', None)
  if not isinstance(outputs, dict) or OUTPUT not in outputs:
    return None
  return float(np.asarray(outputs[OUTPUT].numpy(), dtype=np.float32).reshape(-1)[0])
