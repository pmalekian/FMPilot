"""FM Pilot display-only navigation cues on the comma 4 model path."""
import time

import numpy as np
import raylib_nb as rl

from openpilot.selfdrive.navigation.helpers import latest_gps_source
from openpilot.selfdrive.navigation.route import RouteTracker, local_meters
from openpilot.selfdrive.ui.mici.onroad.navigation import draw_maneuver
from openpilot.system.ui.lib.polygon import draw_polygon

TURN_RANGE = 60.0  # m before a turn where the chevrons follow the route around it and the turn sign stands on the road
TURN_MIN = 6.0  # m; nearer than this the corner is under the hood
EXIT_LEG = 20.0  # m of route after the turn that the chevrons may follow
EXIT_SHOWN = 15.0  # m of it drawn
ROUTE_STALE = 30.0  # s; navd resends the route every 10 updates, and makes none while it waits for a new route
MAX_TURN_MARKS = 24


class TurnRoute:
  """Local, road-level navigation geometry. Independent of model desire and turn signals."""
  def __init__(self):
    self.frame = -1
    self.tracker = None
    self.last_fix = None
    self.last_update = 0.
    self.target = 0.
    self.progress = 0.
    self.position = (0., 0.)
    self.fix_time = 0.

  def points(self, sm, nav):
    source = latest_gps_source(sm)
    if not source or not sm.valid['navRoute'] or not sm.seen['navRoute']:
      return None
    # navd resends the route, including when it has not changed. A fresh instruction already shows navd is running.
    now = time.monotonic()
    if not 0 <= now - sm.recv_time['navRoute'] < ROUTE_STALE:
      return None
    if sm.recv_frame['navRoute'] != self.frame:
      self.frame = sm.recv_frame['navRoute']
      coords = np.array([(c.longitude, c.latitude) for c in sm['navRoute'].coordinates])
      if self.tracker is None or not np.array_equal(coords, self.tracker.route):
        self.tracker = RouteTracker(coords) if len(coords) > 1 and np.isfinite(coords).all() else None
        self.last_fix = None
    if self.tracker is None:
      return None
    # RouteTracker searches near the previous fix. We only track on approach to a turn.
    if now - self.last_update > 2:
      self.tracker.progress = -np.inf
      self.last_fix = None
    self.last_update = now
    fix = (source, sm.recv_frame[source], sm.recv_frame['navInstruction'])
    if fix != self.last_fix:
      gps = sm[source]
      position = gps.longitude, gps.latitude
      if not np.isfinite(position).all():
        return None
      progress = self.tracker.project(*position)
      # navd runs at 1 Hz. Keep the turn fixed on the route between instructions as GPS advances.
      if self.last_fix is None or fix[2] != self.last_fix[2]:
        self.target = progress + nav.maneuverDistance
      self.last_fix = fix
      self.progress, self.position, self.fix_time = progress, position, now
    # GPS comes at 10 Hz or less. Carry the car forward at its speed in between, so the turn approaches smoothly.
    advance = max(0., sm['carState'].vEgo) * float(np.clip(now - self.fix_time, 0., 0.5))
    progress = self.progress + advance
    return turn_points(self.tracker, self.position, self.target - progress, nav.maneuverModifier, progress)


def turn_points(route, position, distance, modifier, progress=None):
  """Put the incoming route on the camera's forward axis. Reject a missed or mismatched turn."""
  if not TURN_MIN <= distance <= TURN_RANGE:
    return None
  if progress is None:
    progress = route.progress
  end = min(distance + EXIT_LEG, route.distance[-1] - progress)
  if end < distance:
    return None
  # One metre steps with padding to soften angular street-centerline corners.
  samples = progress + np.arange(-4, end + 5)
  local = np.column_stack([np.interp(samples, route.distance, axis) for axis in route.path.T])
  # The GPS fix has to be on the route. route.progress is where that fix was projected.
  fix = np.array([np.interp(route.progress, route.distance, axis) for axis in route.path.T])
  if np.linalg.norm(fix - local_meters(position, route.route[0])) > 12:
    return None
  heading = local[9] - local[0]
  length = np.linalg.norm(heading)
  if length < 4:
    return None
  east, north = heading / length
  xy = (local - local[4]) @ np.array([[east, north], [north, -east]])
  side = -1 if 'left' in modifier else 1
  # The route has to leave to the instruction's side at the turn. A bend earlier on the approach doesn't count,
  # and navd's distance can be several metres off the corner of the route.
  first = max(0, round(distance) - 12)
  near = xy[4 + first:-4] - xy[4 + first]
  along = near[3]  # the approach, before a corner that comes early
  along = along / max(1e-6, np.linalg.norm(along))
  lateral = (along[0] * near[:, 1] - along[1] * near[:, 0]) * side
  if lateral[-1] < 2 or lateral.min() < -2:
    return None
  ground = np.column_stack([np.convolve(axis, np.ones(9) / 9, mode='valid') for axis in xy.T])
  # Smoothing shortens corners. Keep the anchor on the same sample of the original route.
  arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(ground, axis=0), axis=1))]
  return ground, np.interp(distance, np.arange(len(arc)), arc)


# Metres along and across the road. Each vertex lies on the ground before perspective projection.
V_SHAPE = np.array([[-0.26, -0.88], [0.44, 0], [-0.26, 0.88], [-0.77, 0.74], [-0.11, 0], [-0.77, -0.74]])
ANGLES = np.linspace(0, 2 * np.pi, 24, endpoint=False)
FOOT = np.column_stack((np.sin(ANGLES), np.cos(ANGLES), np.zeros_like(ANGLES))) * 0.64


def project(world, transform):
  camera = world @ transform.T
  if not np.isfinite(camera).all() or np.any(camera[..., 2] < 0.1):
    return None
  return (camera[..., :2] / camera[..., 2:]).astype(np.float32)


def clip_at_lead(polygon, distance):
  """Clip a V in vehicle coordinates so even a partial marking can pass under the bumper."""
  result = []
  prev = polygon[-1]
  for point in polygon:
    if (prev[0] <= distance) != (point[0] <= distance):
      result.append(prev + (point - prev) * ((distance - prev[0]) / (point[0] - prev[0])))
    if point[0] <= distance:
      result.append(point)
    prev = point
  return np.array(result)


def ground_markers(ground, transform, height, limit, turn_distance=None, phase=0.):
  """Return projected road paint and the base of the upright turn sign, in camera pixels."""
  if len(ground) < 2 or not np.isfinite(ground).all() or not np.isfinite(limit):
    return (), None
  arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(ground[:, :2], axis=0), axis=1))]
  end = arc[-1]
  if turn_distance is not None:
    end = min(end, turn_distance + EXIT_SHOWN)
  if end < 1:
    return (), None

  def sample(s):
    return np.stack([np.interp(s, arc, axis) for axis in ground.T], axis=-1)

  # Start just above the torque bar in both camera zooms, then space the marks in metres.
  cut = transform[1] - (height - 54) * transform[2]
  # The turn sign stands on the turn. Nearer than the visible road it waits at the bottom, straight ahead, until the turn.
  foot = None
  if turn_distance is not None and turn_distance <= arc[-1]:
    base = sample(turn_distance)
    if base @ cut > 0 and cut[0] < -1e-6:
      origin = ground[0]
      base = np.array([-(cut[1] * origin[1] + cut[2] * origin[2]) / cut[0], origin[1], origin[2]])
    if 0 < base[0] + FOOT[:, 0].max() < limit:
      foot = project(base + FOOT, transform)
  crossing = ground @ cut
  visible = np.flatnonzero(crossing <= 0)
  if not len(visible):
    return (), foot
  i = visible[0]
  start = np.interp(0, crossing[i-1:i+1][::-1], arc[i-1:i+1][::-1]) if i else 0.
  stride = max(2.05, start * 0.19)
  # Nine markings ahead of the car. Towards a turn, as many as it takes to reach it and go around the corner.
  count = 9
  if turn_distance is not None:
    stride = max(stride, (end - start) / MAX_TURN_MARKS)
    count = max(9, int(np.ceil((end - start) / stride)))
  # During forward motion, fade in one extra marking at the bottom as the others advance.
  s = start + (np.arange(-1 if phase else 0, count) + phase) * stride
  s = s[(s > 0) & (s < end - 0.5)]
  if not len(s):
    return (), foot
  tangent = sample(s + 0.5) - sample(s - 0.5)
  tangent /= np.maximum(1e-6, np.linalg.norm(tangent[:, :2], axis=1, keepdims=True))
  across = np.column_stack((-tangent[:, 1], tangent[:, 0], np.zeros_like(s)))
  forward, lateral = V_SHAPE.T
  world = sample(s)[:, None, :] + (stride / 2.05) * forward[:, None] * tangent[:, None, :] + lateral[:, None] * across[:, None, :]
  # Clip before projection. A lead passing over a V hides the tip first, then the wings.
  if np.max(world[:, :, 0]) > limit:
    marks = []
    for polygon in world:
      if polygon[:, 0].min() >= limit:
        break
      clipped = clip_at_lead(polygon, limit) if polygon[:, 0].max() > limit else polygon
      pixels = project(clipped, transform)
      if pixels is not None:
        marks.append(pixels)
    if not marks:
      return (), foot
  else:
    marks = project(world, transform)
    if marks is None:
      return (), foot
  return marks, foot


def draw_turn_marker(rect, foot, nav, alpha):
  """The base follows the route on the road. Only the sign above it faces the driver."""
  x, y = foot.mean(axis=0)
  top = max(rect.y + 89, y - 53)
  if x < rect.x + 92 or x > rect.x + rect.width - 30 or top + 23 > y:
    return
  center = rl.Vector2(x, top)
  anchor = rl.Vector2(x, y)
  mint = rl.Color(83, 255, 212, round(250 * alpha))
  white = rl.Color(255, 255, 255, round(245 * alpha))
  rl.draw_line_ex(anchor, center, 14, rl.Color(12, 244, 204, round(70 * alpha)))
  rl.draw_line_ex(anchor, center, 3, mint)
  draw_polygon(rect, foot, mint)
  rl.draw_circle_v(anchor, 2.2, white)
  rl.draw_circle_v(center, 22, rl.Color(0, 22, 33, round(112 * alpha)))
  rl.draw_ring(center, 20.5, 22, 0, 360, 48, white)
  rl.draw_circle_v(center, 17.5, mint)
  rl.draw_circle_v(center, 15.5, rl.Color(5, 32, 46, round(247 * alpha)))
  draw_maneuver(x, top, 0.51, nav.maneuverType, nav.maneuverModifier, white, 3.0)


def draw_nav_chevrons(rect, ground, transform, nav, alpha, limit, turn_distance, phase):
  marks, foot = ground_markers(ground, transform, rect.height, limit, turn_distance, phase)
  offset = np.array([rect.x, rect.y], dtype=np.float32)
  for i, mark in enumerate(marks):
    opacity = alpha
    if phase and i == 0:
      opacity *= phase
    if phase and i == 9:
      opacity *= 1 - phase
    color = rl.Color(95, 255, 207, round(245 * opacity))
    rim = rl.Color(0, 63, 55, round(160 * opacity))
    mark += offset
    draw_polygon(rect, mark + (mark - mark.mean(axis=0)) * 0.06, rim)
    draw_polygon(rect, mark, color)
  if foot is not None:
    draw_turn_marker(rect, foot + offset, nav, alpha)
