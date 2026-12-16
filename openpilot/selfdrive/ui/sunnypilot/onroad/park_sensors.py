"""
FM Pilot: Park Sensors icon (FM_ParkSensorsUI, off by default, Dec 2026).

A small top-down truck in the top-right corner with one arc per ultrasonic (fmCarState.parkSensors, Frankie's order
FDS FDC FDM FPM FPC FPS RDS RDC RDM RPM RPC RPS). An arc shows only when its sensor sees something within Curb Guard's
Slow From (FM_CurbGuardSlowDist, 1.6 m by default): amber, then orange from halfway to Hold At (FM_CurbGuardHoldDist,
0.9 m), red inside Hold At (Dec 11 2026; it was a fixed 1.5 / 0.9 / 0.4 m); the closer the object, the closer and thicker the arc. Shown only below
15 km/h (hidden again above 18) or in reverse, and only while something is close; it fades in and out.
A sensor moves to a closer zone after 0.2 s and back out after 0.5 s, so a flicker doesn't flash the screen.
Display only: nothing here touches steering, speed or driver monitoring.
FM original (Frankie Malekian), ported from FM Pilot c6f282951 (fm-evp-tt). On fm-ap-dev-src the zones follow Curb
Guard's sliders once Curb Guard (opendbc/car/rivian/fm_curb_guard.py) is there, else its defaults (curb_zone_distances).
"""
import math

import raylib_nb as rl

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.sunnypilot.ui_state import CURB_HOLD_DEFAULT_M, CURB_SLOW_DEFAULT_M
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app

N_SENSORS = 12
ZONE_NONE, ZONE_AMBER, ZONE_ORANGE, ZONE_RED = range(4)
CLOSER_S, FARTHER_S = 0.2, 0.5  # time a sensor must read closer / farther before its arc changes
SHOW_BELOW_MS, HIDE_ABOVE_MS = 15 / 3.6, 18 / 3.6


def zone_of(dist_m: float, slow_m: float = CURB_SLOW_DEFAULT_M, hold_m: float = CURB_HOLD_DEFAULT_M) -> int:
  """Amber within Slow From, orange from halfway to Hold At, red inside Hold At (where Curb Guard would hold)."""
  if dist_m < hold_m:
    return ZONE_RED
  if dist_m < (slow_m + hold_m) / 2:
    return ZONE_ORANGE
  if dist_m <= slow_m:
    return ZONE_AMBER
  return ZONE_NONE


class ParkSensorZones:
  """Per-sensor zone with a short delay in each direction, and the speed/reverse gate."""
  def __init__(self):
    self.zones = [ZONE_NONE] * N_SENSORS
    self._closer_t = [0.0] * N_SENSORS
    self._farther_t = [0.0] * N_SENSORS
    self.slow = False

  def reset(self) -> None:
    self.zones = [ZONE_NONE] * N_SENSORS
    self._closer_t = [0.0] * N_SENSORS
    self._farther_t = [0.0] * N_SENSORS

  def update(self, dists: list[float] | None, v_ego: float, reverse: bool, dt: float,
             slow_m: float = CURB_SLOW_DEFAULT_M, hold_m: float = CURB_HOLD_DEFAULT_M) -> bool:
    """Returns whether the icon should be on screen."""
    if v_ego < SHOW_BELOW_MS:
      self.slow = True
    elif v_ego > HIDE_ABOVE_MS:
      self.slow = False
    if dists is None or len(dists) != N_SENSORS or not (self.slow or reverse):
      self.reset()
      return False
    for i, d in enumerate(dists):
      raw, shown = zone_of(d, slow_m, hold_m), self.zones[i]
      if raw > shown:
        self._closer_t[i] += dt
        self._farther_t[i] = 0.0
        if self._closer_t[i] >= CLOSER_S - 1e-9:
          self.zones[i], self._closer_t[i] = raw, 0.0
      elif raw < shown:
        self._farther_t[i] += dt
        self._closer_t[i] = 0.0
        if self._farther_t[i] >= FARTHER_S - 1e-9:
          self.zones[i], self._farther_t[i] = raw, 0.0
      else:
        self._closer_t[i] = self._farther_t[i] = 0.0
    return any(self.zones)


# drawing, in design units (the mockup Frankie approved), scaled by S; angles in degrees from straight ahead (front
# row) or straight back (rear row), positive toward the passenger side
S = 0.68
ARCS = [(-88, -58), (-52, -26), (-21, -3), (3, 21), (26, 52), (58, 88)]  # D side, D corner, D middle, P middle, ...
ROW_Y = 20  # front arcs centered 20 ahead of the truck's middle, rear arcs 20 behind
RADIUS = {ZONE_AMBER: 38, ZONE_ORANGE: 32, ZONE_RED: 26}
WIDTH = {ZONE_AMBER: 5.5, ZONE_ORANGE: 7.0, ZONE_RED: 9.0}
COLOR = {ZONE_AMBER: (245, 183, 0), ZONE_ORANGE: (255, 122, 26), ZONE_RED: (255, 59, 48)}
HALF_W, HALF_H = 55, 60  # icon box, design units
MARGIN_X, MARGIN_Y = 8, 6  # px from the top-right corner; stays above the right blind-spot icon (100 px down)


class ParkSensorsIcon:
  def __init__(self):
    self.zones = ParkSensorZones()
    self._alpha = FirstOrderFilter(0, 0.15, 1 / gui_app.target_fps)
    self._drawn = [ZONE_NONE] * N_SENSORS
    self._last_t: float | None = None

  def update(self) -> None:
    now = rl.get_time()
    dt = 1 / gui_app.target_fps if self._last_t is None else min(max(now - self._last_t, 0.0), 0.5)
    self._last_t = now

    show = False
    if ui_state.fm_park_sensors_ui:
      sm = ui_state.sm
      fm = sm['fmCarState']
      dists = list(fm.parkSensors) if sm.alive['fmCarState'] and fm.parkFresh else None
      CS = sm['carState']
      show = self.zones.update(dists, CS.vEgo, CS.gearShifter == "reverse", dt, ui_state.fm_curb_slow_m, ui_state.fm_curb_hold_m)
    else:
      self.zones.reset()
    if show:
      self._drawn = list(self.zones.zones)  # keep the last picture while it fades out
    self._alpha.update(1.0 if show else 0.0)

  def render(self, rect: rl.Rectangle) -> None:
    a = self._alpha.x
    if not ui_state.fm_park_sensors_ui or a < 0.01:
      return
    cx = rect.x + rect.width - MARGIN_X - HALF_W * S
    cy = rect.y + MARGIN_Y + HALF_H * S

    # soft dark backing so the arcs read against a bright sky
    rl.draw_rectangle_rounded(rl.Rectangle(cx - HALF_W * S, cy - HALF_H * S, 2 * HALF_W * S, 2 * HALF_H * S),
                              0.35, 10, rl.Color(0, 0, 0, int(90 * a)))

    for row, sign in ((0, -1), (1, 1)):  # front row above the truck, rear row below
      center = rl.Vector2(cx, cy + sign * ROW_Y * S)
      for k, (a0, a1) in enumerate(ARCS):
        zone = self._drawn[row * 6 + k]
        self._arc(center, sign, a0, a1, RADIUS[ZONE_AMBER], 2.0, (255, 255, 255), 0.13 * a)  # faint slot
        if zone:
          self._arc(center, sign, a0, a1, RADIUS[zone], WIDTH[zone], COLOR[zone], a)

    self._truck(cx, cy, a)

  @staticmethod
  def _arc(center: rl.Vector2, sign: int, a0: float, a1: float, r: float, w: float, rgb, alpha: float) -> None:
    # raylib angles: 0 = +x, clockwise on screen. Front row (sign -1): theta = a - 90; rear row: theta = 90 - a.
    t0, t1 = (a0 - 90, a1 - 90) if sign < 0 else (90 - a1, 90 - a0)
    color = rl.Color(*rgb, int(255 * alpha))
    r, w = r * S, w * S
    rl.draw_ring(center, r - w / 2, r + w / 2, t0, t1, 16, color)
    for t in (t0, t1):  # round caps
      rad = math.radians(t)
      rl.draw_circle_v(rl.Vector2(center.x + r * math.cos(rad), center.y + r * math.sin(rad)), w / 2, color)

  @staticmethod
  def _truck(cx: float, cy: float, alpha: float) -> None:
    def box(x, y, w, h):
      return rl.Rectangle(cx + x * S, cy + y * S, w * S, h * S)
    white = rl.Color(232, 232, 232, int(255 * alpha))
    rl.draw_rectangle_rounded(box(-17, -40, 34, 80), 0.53, 8, rl.Color(42, 45, 49, int(255 * alpha)))
    rl.draw_rectangle_rounded_lines_ex(box(-17, -40, 34, 80), 0.53, 8, 2 * S, white)
    rl.draw_rectangle_rounded(box(-13, -24, 26, 10), 0.4, 4, rl.Color(232, 232, 232, int(140 * alpha)))  # windshield
    rl.draw_rectangle_rounded(box(-13, 20, 26, 10), 0.4, 4, rl.Color(232, 232, 232, int(90 * alpha)))  # rear glass
    rl.draw_rectangle_rec(box(-20, -24, 3, 5), white)  # mirrors
    rl.draw_rectangle_rec(box(17, -24, 3, 5), white)
