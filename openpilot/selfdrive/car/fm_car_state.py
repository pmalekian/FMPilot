"""FM Pilot: fmCarState, the Rivian data the red panda brings in (camera lane lines and objects, ultrasonics) and the
brakes' stop feedback (primary bus), for the planner, the desire helper, controlsd, the UI and the logs. FM original
(Frankie Malekian): from FM Pilot's fm-dev-sync-a line (card.py fill_rivian_lanes/fill_park), ported unchanged from
FM Pilot c6f282951 (fm-evp-tt) to fm-ap-dev-src."""
from openpilot.selfdrive.car.fm_rivian_lanes import fill_geometry

PARK_CORNERS = {"parkFrontLeft": ("PAM_FrontLeftSide", "PAM_FrontLeftCorner"),
                "parkFrontRight": ("PAM_FrontRightSide", "PAM_FrontRightCorner"),
                "parkRearLeft": ("PAM_RearLeftSide", "PAM_RearLeftCorner"),
                "parkRearRight": ("PAM_RearRightSide", "PAM_RearRightCorner")}
PARK_SIDES = {"parkFrontLeftSide": "PAM_FrontLeftSide", "parkRearLeftSide": "PAM_RearLeftSide",
              "parkFrontRightSide": "PAM_FrontRightSide", "parkRearRightSide": "PAM_RearRightSide"}
# all 12 in Frankie's order (FDS FDC FDM FPM FPC FPS RDS RDC RDM RPM RPC RPS), for fmCarState.parkSensors
PARK_ALL = ("PAM_FrontLeftSide", "PAM_FrontLeftCorner", "PAM_FrontLeftMiddle",
            "PAM_FrontRightMiddle", "PAM_FrontRightCorner", "PAM_FrontRightSide",
            "PAM_RearLeftSide", "PAM_RearLeftCorner", "PAM_RearLeftMiddle",
            "PAM_RearRightMiddle", "PAM_RearRightCorner", "PAM_RearRightSide")
PARK_NONE_M = 5.1
PARK_MIN_VALID_M = 0.1  # a raw 0 (blocked or faulted sensor) is not a reading
SIDE_WINDOW_FRAMES = 6  # card frames (100 Hz): 60 ms covers every 50 Hz ultrasonic frame for a 20 Hz reader


def park_reading(sensors: dict, key: str) -> float:
  v = sensors.get(key)
  return float(v) if v is not None and v >= PARK_MIN_VALID_M else PARK_NONE_M


def fill_rivian_lanes(fm, cam: dict) -> None:
  """Rivian's camera lane lines (carstate.front_camera) into fmCarState; left zero when not fresh."""
  near, outer = cam.get("FO_LaneLines"), cam.get("FO_LaneOuter")
  if near is not None:
    fm.rivianLanesFresh = True
    fm.rivianLeftSeen, fm.rivianRightSeen = near["FO_LaneLeftDetected"] >= 1, near["FO_LaneRightDetected"] >= 1
    fm.rivianLeftType, fm.rivianLeftColor = int(near["FO_LaneLeftType"]), int(near["FO_LaneLeftColor"])
    fm.rivianRightType, fm.rivianRightColor = int(near["FO_LaneRightType"]), int(near["FO_LaneRightColor"])
    fm.rivianLeftOffset, fm.rivianRightOffset = float(near["FO_LaneLeftOffset"]), float(near["FO_LaneRightOffset"])
    fm.rivianLeftCurvature, fm.rivianRightCurvature = float(near["FO_LaneLeftCurvature"]), float(near["FO_LaneRightCurvature"])
    fm.rivianLeftRange, fm.rivianRightRange = float(near["FO_LaneLeftRange"]), float(near["FO_LaneRightRange"])
    fm.rivianLeftHeading, fm.rivianRightHeading = float(near["FO_LaneLeftHeading"]), float(near["FO_LaneRightHeading"])
    fm.rivianLeftDetected, fm.rivianRightDetected = int(near["FO_LaneLeftDetected"]), int(near["FO_LaneRightDetected"])
    if "FO_LaneLeftCubicRaw" in near and "FO_LaneRightCubicRaw" in near:
      fill_geometry(fm.rivianLeftGeometry, near, "FO_LaneLeft")
      fill_geometry(fm.rivianRightGeometry, near, "FO_LaneRight")
      fm.rivianGeometryValid = True
  if outer is not None:
    fm.rivianOuterFresh = True
    fm.rivianOuterLeftSeen, fm.rivianOuterRightSeen = outer["FO_OuterLeftDetected"] >= 1, outer["FO_OuterRightDetected"] >= 1
    fm.rivianOuterLeftColor, fm.rivianOuterRightColor = int(outer["FO_OuterLeftColor"]), int(outer["FO_OuterRightColor"])
    fm.rivianOuterLeftOffset, fm.rivianOuterRightOffset = float(outer["FO_OuterLeftOffset"]), float(outer["FO_OuterRightOffset"])
    fm.rivianOuterLeftRange, fm.rivianOuterRightRange = float(outer["FO_OuterLeftRange"]), float(outer["FO_OuterRightRange"])


def fill_rivian_objects(fm, objects) -> None:
  """Rivian's camera object list (carstate.front_objects, the last whole cycle, fm_front_objects.py) into fmCarState;
  left empty and not fresh when there is none."""
  if objects is None:
    return
  fm.rivianObjectsFresh = True
  out = fm.init('rivianObjects', len(objects))
  for o, src in zip(out, objects, strict=True):
    o.slot, o.distance, o.lateral, o.speed, o.lateralSpeed = src.slot, src.distance, src.lateral, src.speed, src.lateral_speed


class ParkSideWindow:
  """The side sensors' closest reading over the last SIDE_WINDOW_FRAMES card frames."""
  def __init__(self):
    self.hist = {k: [] for k in PARK_SIDES}

  def update(self, sensors: dict | None) -> dict[str, float]:
    out = {}
    for field, key in PARK_SIDES.items():
      h = self.hist[field]
      h.append(park_reading(sensors, key) if sensors else PARK_NONE_M)
      del h[:-SIDE_WINDOW_FRAMES]
      out[field] = min(h)
    return out


def fill_park(fm, sensors: dict | None, sides: dict[str, float] | None = None) -> None:
  """The ultrasonics (carstate.park_sensors) into fmCarState: the closer of side and corner per bumper corner, and the
  side sensors (ParkSideWindow's closest recent reading, else the current one), and all 12 (raw 0 as nothing, and as
  sent for Test Mode)."""
  if not sensors:
    return
  fm.parkFresh = True
  for field, keys in PARK_CORNERS.items():
    setattr(fm, field, min(park_reading(sensors, k) for k in keys))
  for field, key in PARK_SIDES.items():
    setattr(fm, field, sides[field] if sides else park_reading(sensors, key))
  fm.parkSensors = [park_reading(sensors, k) for k in PARK_ALL]
  fm.parkSensorsRaw = [float(sensors.get(k, PARK_NONE_M)) for k in PARK_ALL]



def fill_brake(fm, fb: dict | None) -> None:
  """Soft Final Stop feedback (carstate.brake_feedback: 0x152 + 0x208 while both are fresh) into fmCarState; left
  zero/false otherwise."""
  if not fb:
    return
  fm.brakeFeedbackFresh = True
  fm.vdmLfcRequestType = int(fb["VDM_LfcRequestType"])
  fm.vdmLfcActive = fb["VDM_LfcActiveRequest"] >= 1
  fm.vdmBrakeTorqueRequest = float(fb["VDM_Lfc_BrakeTorqueRequest"])
  fm.vdmBrakeLightRequest = fb["VDM_BrakeLightRequest"] >= 1
  fm.vdmEpbRequest = int(fb["VDM_EpbRequest"])
  fm.espBrakeTorque = float(fb["ESP_BrkTrq"])
  fm.espLfcActive = fb["ESP_Lfc_Active"] >= 1
  fm.espHhcActive = fb["ESP_Hhc_Active"] >= 1
  fm.espBrakeLightActive = fb["ESP_BrakeLightActive"] >= 1
