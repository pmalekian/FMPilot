"""FM Pilot: which fork's logic passes the wheel between angle and torque on the angle harness (setting FM_HandoverMode).

A mode decides when to switch and how. How much torque is sent is the same in all of them: the selected torque tune and
controller, through ExternalController's own limiters. AdventurePilot's hand-over is ExternalController itself; every other mode is
a subclass that overrides what its fork does differently. Always-Torque Below Speed, the wheel icon and Steering Mode: Torque
only run AdventurePilot's code in every mode.
"""
from opendbc.car.rivian.ext_controller import ExternalController
from opendbc.car.rivian.fm_handover_dd import DDAngleController
from opendbc.car.rivian.fm_handover_evp import EVPilotController
from opendbc.car.rivian.fm_overlap import DDAngleOverlapController, EVPilotOverlapController, StockOverlapController
from opendbc.car.rivian.steer_tune import SteerTune
from opendbc.car.rivian.values import RivianFlags, RivianHandoverMode

PARAM_MODE = "FM_HandoverMode"
CONTROLLERS = {
  RivianHandoverMode.STOCK: ExternalController,
  RivianHandoverMode.DD_ANGLE: DDAngleController,
  RivianHandoverMode.EVPILOT: EVPilotController,
}
OVERLAP_CONTROLLERS = {
  RivianHandoverMode.STOCK: StockOverlapController,
  RivianHandoverMode.DD_ANGLE: DDAngleOverlapController,
  RivianHandoverMode.EVPILOT: EVPilotOverlapController,
}


def read_mode(params) -> RivianHandoverMode:
  """The setting; stock without a store or with a value that is no mode."""
  try:
    return RivianHandoverMode(int(params.get(PARAM_MODE, return_default=True)))
  except (AttributeError, TypeError, ValueError):
    return RivianHandoverMode.STOCK


def controller(CP, tune: SteerTune, mode: RivianHandoverMode, assist_yield: bool = False, overlap: bool = False) -> ExternalController:
  """A new angle / torque controller. overlap: Angle-Torque Overlap (FM_AngleTorqueOverlap) on top of the mode.
  Without the angle harness there is nothing to hand over: stock, no overlap."""
  if not CP.flags & RivianFlags.ANGLE_HARNESS:
    mode, overlap = RivianHandoverMode.STOCK, False
  return (OVERLAP_CONTROLLERS if overlap else CONTROLLERS)[mode](CP, tune, assist_yield)


def replace(old: ExternalController, mode: RivianHandoverMode, overlap: bool, feature_status: int) -> ExternalController:
  """The controller for a Handover Mode or an Angle-Torque Overlap picked while driving. Only while openpilot doesn't steer. What both
  controllers keep goes over (the hands, the angles sent, the panda's and the rack's faults); what only the new one keeps starts as at the
  start of a drive. feature_status: the ACM_FeatureStatus on the wire, which a mode that sequences it itself goes on from."""
  new = controller(old.CP, old.tune, mode, old.assist_yield, overlap)
  observer = old.observer or getattr(old, "own_observer", None)
  for name in vars(old).keys() & vars(new).keys() - {"observer", "own_observer"}:
    setattr(new, name, getattr(old, name))
  if observer is not None:
    if new.observer is not None:
      new.observer = observer
    elif getattr(new, "own_observer", None) is not None:
      new.own_observer = observer
  if new.feature_status is not None:
    new.feature_status = feature_status
    new.feat_held = 0
  return new
