"""Controllers as controlsd gets them: through ControlsExt.initialize_lateral_control, from params (PLAN section 3, 4.4)."""
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot.tests import port_side as P
from openpilot.sunnypilot.selfdrive.controls.lib.nnlc.helpers import get_nn_model_path

STOCK, STARPILOT = 0, 1


def set_params(controller=STOCK, values=None, v0=False, **others):
  """The settings as a driver would leave them. values: name -> internal fraction, None = the switch is off."""
  from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot import value_table
  params = Params()
  params.put('FM_SteerController', controller, block=True)
  params.put_bool('FM_SteerValuesApply', values is not None, block=True)
  for v in value_table.VALUES:
    params.put(v.param_key, float((values or {}).get(v.name, 0.0) * 100.0), block=True)
  params.put('TorqueControlTune', 0.0 if v0 else 1.0, block=True)
  for key, value in others.items():
    params.put(key, value, block=True)
  return params


def build_ext(tune=0, change=None, dual_intercept=True, handed_in=None, nnlc=False, **settings):
  """(ControlsExt, controller, CP) for the settings; tune is the Torque Tune, granted to the panda as card does. handed_in: what
  controlsd built itself, the stock torque law unless given. nnlc: Neural Network Lateral Control on, with the network
  AdventurePilot picks (the Rivian has none of its own: the closest name)."""
  from opendbc.sunnypilot.car.rivian.values import RivianSafetyFlagsSP
  params = set_params(**settings)
  CP, CP_SP = P.car_params(dual_intercept, change=change)
  CP_SP.safetyParam |= {1: RivianSafetyFlagsSP.EXTENDED_TORQUE, 2: RivianSafetyFlagsSP.EXTENDED_TORQUE, 4: RivianSafetyFlagsSP.FM_MAX_TORQUE,
                        5: RivianSafetyFlagsSP.FM_MAX_V2_TORQUE}.get(tune, 0)
  if nnlc:
    params.put_bool('NeuralNetworkLateralControl', True, block=True)
    CP_SP.neuralNetworkLateralControl.model.path = get_nn_model_path(CP)[0]
  CI = P.interface(CP, CP_SP)
  ext = ControlsExt.__new__(ControlsExt)  # its __init__ waits for card's CarParamsSP
  ext.CP, ext.CP_SP, ext.params = CP, CP_SP, params
  ext.LaC = ControlsExt.initialize_lateral_control(ext, handed_in or LatControlTorque(CP, CP_SP, CI, 0.01), CI, 0.01)
  return ext, ext.LaC, CP


def build(**kw):
  return build_ext(**kw)[1:]
