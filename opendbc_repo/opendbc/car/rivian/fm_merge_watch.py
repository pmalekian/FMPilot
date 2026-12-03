"""
FM Pilot: Merge Watch (FM_MergeWatch, on by default at Frankie's request, Dec 2026).

In slow traffic a car right beside the front bumper can merge into the lane while openpilot's lead stays on the car
ahead: route 00000138--9821070a6f --34 (Dec 3, 17:01:04-12), a car 3-4 m ahead in the left lane drifted in at
0.15-0.3 m/s at the truck's speed; openpilot kept accelerating gently and only took it as the lead once it was in the lane,
4 s after Rivian's camera had it drifting in. This watches Rivian's windshield camera object list (front-object
0x225-0x22b via the red panda, rivian_front_object.dbc) for a moving car close ahead, just outside the lane, drifting
toward it (the record's own lateral speed) steadily for HOLD; the planner then stops accelerating and selfdrived chimes.
It never brakes. Only while the truck is moving slowly (EGO_MAX) and not turning (STEER_MAX: turning makes cars and posts
appear to slide sideways). Replay with openpilot's longitudinal engaged (0.7 h of Dec 2-3 and Dec 3 evening traffic,
this module): under 25 mph 8 triggers, 4 of them at 22-24 mph and not merges; under 20 mph 4: 3 real merges (incl.
17:01, at 17:01:05.7, 2.3 s before Frankie braked and 6 s before openpilot took it as the lead), 1 that drifted but
didn't come in.
"""
import math

DMAX = 12.0          # m ahead
Y_IN, Y_OUT = 1.4, 3.8   # m from our lane center: just outside it
VY_MIN = 0.2         # m/s toward our lane
ENTRY_MAX = 10.0     # s to reach Y_IN at that speed
OBJ_V_MIN = 1.0      # m/s over ground: a moving car, not a parked one or a post
EGO_MIN, EGO_MAX = 1.5, 8.9    # m/s (20 mph)
STEER_MAX = 30.0     # deg
HOLD = 1.0           # s the drift must hold
RELEASE = 0.5        # s with nothing before it lets go
MATCH_D, MATCH_Y = 1.5, 0.4


def candidate(o, v_ego, steer_deg) -> bool:
  d, y, v, vy = o
  toward = -math.copysign(1.0, y) * vy if y != 0 else 0.0
  return (0.5 < d < DMAX and Y_IN <= abs(y) <= Y_OUT and toward >= VY_MIN and (abs(y) - Y_IN) / toward < ENTRY_MAX and
          v >= OBJ_V_MIN and EGO_MIN < v_ego < EGO_MAX and abs(steer_deg) < STEER_MAX)


class MergeWatch:
  def __init__(self):
    self.tracks = []   # [((d, y, v, vy), held s)]
    self.active = False
    self.release = 0.0
    self.dist = 0.0
    self.side = 0      # +1 right, -1 left

  def update(self, objs, v_ego: float, steer_deg: float, dt: float) -> bool:
    """objs: the camera's objects [(distance m, lateral m positive right, speed over ground m/s, lateral speed m/s)]."""
    tracks = []
    for o in objs:
      if not candidate(o, v_ego, steer_deg):
        continue
      held = dt
      for p, h in self.tracks:
        if abs(p[0] - o[0]) < MATCH_D and abs(p[1] - o[1]) < MATCH_Y:
          held = max(held, h + dt)
      tracks.append((o, held))
    self.tracks = tracks
    firing = [o for o, h in tracks if h >= HOLD - 1e-6]
    if firing:
      o = min(firing, key=lambda x: x[0])
      self.active, self.release, self.dist, self.side = True, 0.0, o[0], (1 if o[1] > 0 else -1)
    elif self.active:
      self.release += dt
      if self.release >= RELEASE - 1e-6:
        self.active, self.dist, self.side = False, 0.0, 0
    return self.active
