"""
FM original (Frankie Malekian), ported unchanged to AdventurePilot from FM Pilot c6f282951 (fm-evp-tt).
FM Pilot Queue Guard: Rivian's windshield camera confirms the car the radar follows, for "Catch a Crawling Queue"
(FM_TurnQueueGuardRivian, under Catch Rolling Up to a Queue, off by default, Dec 2026; fm_queue_guard.py).

The camera's object list (fmCarState.rivianObjects, opendbc/car/rivian/fm_front_objects.py) is a second sensor for the
lead radard picked (radarState.leadOne): match_lead() finds the camera object at the lead's distance, speed and side,
and says whether it is the one car there and in the truck's path. The list is matched by position and speed every
frame, never by slot: objects change slots from cycle to cycle.

Gates from 61.5k frames with a radar lead within 40 m on the Dec 7-10 drives (147-15b): the best camera object sits
within 0.6 / 1.8 / 2.8 m of the radar distance (p50 / p90 / p95), 0.16 / 0.68 / 1.13 m/s of its speed and 0.16 / 0.53
/ 1.10 m of its side. With MATCH_* below, a moving lead under 4 m/s is matched 77-91 % of the time while the truck rolls
or waits, and a second distinct candidate (ambiguous) shows up in under 1 % of frames. Stopped cars are another matter:
the list is empty in 33-64 % of frames with the lead under 0.5 m/s (the camera seems to leave stationary objects out),
so this only ever confirms a moving car; stopped queues stay with Queue Guard's existing rules.
"""
import math

# what the camera says about the radar's lead this frame (logged in modelDataV2SP.fmQueueRivianMatch)
# (ERROR: matching raised, so no confirmation: Queue Guard carries on with today's rules)
OFF, NO_LIST, NO_MATCH, AMBIGUOUS, OUT_OF_PATH, CONFIRMED, ERROR = range(7)

MATCH_D = 2.0          # m: distance gate, or MATCH_D_FRAC of the distance if larger
MATCH_D_FRAC = 0.12
MATCH_V = 1.0          # m/s: speed over ground vs the radar lead's vLead
MATCH_Y = 1.0          # m: side vs the radar lead's yRel (camera positive right, radar positive left)
SAME_OBJECT_D = 1.0    # m / m: two records this close are one car (a slot handover caught mid-cycle)
SAME_OBJECT_Y = 0.5
LATERAL_RAIL = 12.7    # m: the camera's lateral field ends at +-12.8 m and wraps; a record at its end is not trusted
PATH_HALF_WIDTH = 1.5  # m: a car whose centre is this close to the truck's path is in it
PATH_MAX_OFFSET = 2.0  # m: the path's own bend at the car (0.5 curvature d^2) is capped at this


def path_offset(curvature: float, distance: float) -> float:
  """Where the truck's path is at that distance, m positive right (curvature positive right)."""
  return max(-PATH_MAX_OFFSET, min(PATH_MAX_OFFSET, 0.5 * curvature * distance ** 2))


def match_lead(objects, lead_distance: float, lead_y_left: float, lead_speed: float, curvature: float = 0.0):
  """(status, object) for the radar lead. objects: fmCarState.rivianObjects (fields distance, lateral, speed,
  lateralSpeed) or None when the list isn't fresh. object is the matched record for CONFIRMED and OUT_OF_PATH."""
  if objects is None:
    return NO_LIST, None
  if not (math.isfinite(lead_distance) and math.isfinite(lead_speed)):
    return NO_MATCH, None
  lead_y_right = -(lead_y_left if math.isfinite(lead_y_left) else 0.0)
  gate_d = max(MATCH_D, MATCH_D_FRAC * lead_distance)
  cands = []
  for o in objects:
    dd, dv, dy = o.distance - lead_distance, o.speed - lead_speed, o.lateral - lead_y_right
    if abs(dd) < gate_d and abs(dv) < MATCH_V and abs(dy) < MATCH_Y and abs(o.lateral) < LATERAL_RAIL:
      cands.append(((dd / gate_d) ** 2 + (dv / MATCH_V) ** 2 + (dy / MATCH_Y) ** 2, o))
  cands.sort(key=lambda c: c[0])
  distinct = []
  for _, o in cands:
    if not any(abs(o.distance - p.distance) < SAME_OBJECT_D and abs(o.lateral - p.lateral) < SAME_OBJECT_Y for p in distinct):
      distinct.append(o)
  if not distinct:
    return NO_MATCH, None
  if len(distinct) > 1:
    return AMBIGUOUS, None
  o = distinct[0]
  in_path = abs(o.lateral - path_offset(curvature, o.distance)) < PATH_HALF_WIDTH
  return (CONFIRMED if in_path else OUT_OF_PATH), o
