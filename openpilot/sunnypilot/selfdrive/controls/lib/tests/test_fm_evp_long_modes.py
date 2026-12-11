"""FM Pilot (fm-evp-dev): the MPC picker (EP / OP MPC, openpilot #39445) and the Accel picker's values (Off / EP: Set Speed / OP: Boost)."""
import numpy as np
import pytest

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, MPC_MODE_DEFAULT, MPC_MODE_OP
from openpilot.sunnypilot.selfdrive.controls.lib.fm_evp_long_modes import (ACCEL_EP_SET_SPEED, ACCEL_OFF, ACCEL_OP_BOOST, PARAM_ACCEL,
                                                                          PARAM_MPC, READ_PERIOD, FmEvpLongModes)


@pytest.fixture(autouse=True)
def prefix():
  with OpenpilotPrefix(shared_download_cache=True):
    yield


def test_defaults_are_evpilots():
  modes = FmEvpLongModes()
  assert modes.mpc_mode == MPC_MODE_DEFAULT
  assert modes.accel_mode == ACCEL_EP_SET_SPEED


@pytest.mark.parametrize("stored, mpc", [(0, MPC_MODE_DEFAULT), (1, MPC_MODE_OP), (7, MPC_MODE_DEFAULT)])
def test_mpc_values(stored, mpc):
  Params().put(PARAM_MPC, stored, block=True)
  assert FmEvpLongModes().mpc_mode == mpc


@pytest.mark.parametrize("stored, accel", [(0, ACCEL_OFF), (2, ACCEL_EP_SET_SPEED), (3, ACCEL_EP_SET_SPEED),
                                           (4, ACCEL_EP_SET_SPEED), (5, ACCEL_OP_BOOST)])
def test_accel_values_from_fm(stored, accel):
  """FM's Off and OP Personality read the same here; its other boosts (Sunny Boost, AP Accel Control) read as EP: Set Speed."""
  Params().put(PARAM_ACCEL, stored, block=True)
  assert FmEvpLongModes().accel_mode == accel


def test_settings_change_while_driving_within_half_a_second():
  modes = FmEvpLongModes()
  Params().put(PARAM_MPC, MPC_MODE_OP, block=True)
  Params().put(PARAM_ACCEL, ACCEL_OP_BOOST, block=True)
  frames = 0
  while modes.mpc_mode != MPC_MODE_OP or modes.accel_mode != ACCEL_OP_BOOST:
    modes.update()
    frames += 1
    assert frames * DT_MDL <= READ_PERIOD + DT_MDL


def _mpc(mode, v_ego=15.0):
  mpc = LongitudinalMpc()
  mpc.set_mode(mode)
  mpc.set_cur_state(v_ego, 0.0)
  return mpc


def _radar(d_rel, v_lead, prob):
  return log.RadarState.new_message(leadOne={'present': True, 'dRel': d_rel, 'vLead': v_lead, 'aLeadK': 0.0,
                                             'aLeadTau': 0.3, 'modelProb': prob})


def _model(a):
  model = log.ModelDataV2.new_message()
  for lead in model.init('leadsV3', 3):
    lead.a = [a] * 6
  return model


def _obstacles(mode, prob=0.9, model_a=2.0):
  mpc = _mpc(mode)
  mpc.update(_model(model_a), _radar(30.0, 10.0, prob))
  return mpc.params[:, 2].copy()


def test_op_mpc_uses_the_model_and_ep_does_not():
  assert not np.allclose(_obstacles(MPC_MODE_OP), _obstacles(MPC_MODE_DEFAULT))


def test_ep_mpc_ignores_the_model():
  assert np.array_equal(_obstacles(MPC_MODE_DEFAULT, model_a=2.0), _obstacles(MPC_MODE_DEFAULT, model_a=-3.0))


def test_op_mpc_needs_the_camera_over_half_sure():
  assert np.array_equal(_obstacles(MPC_MODE_OP, prob=0.5), _obstacles(MPC_MODE_DEFAULT, prob=0.5))


def test_op_mpc_falls_back_to_radar_for_a_hard_stop():
  """Stopped lead close enough that the radar-only plan needs hard braking: the fused lead is pulled to the radar's."""
  mpc = _mpc(MPC_MODE_OP, v_ego=20.0)
  radar = _radar(40.0, 0.0, 0.9).leadOne
  fused = mpc.process_lead(_model(2.0).leadsV3[0], radar)
  radar_only = mpc.process_lead(None, radar)
  assert np.allclose(fused, radar_only)


def test_switching_mpc_modes_keeps_solving():
  mpc = _mpc(MPC_MODE_DEFAULT)
  for mode in (MPC_MODE_OP, MPC_MODE_DEFAULT, MPC_MODE_OP):
    mpc.set_mode(mode)
    mpc.update(_model(0.0), _radar(30.0, 10.0, 0.9))
    assert mpc.mode == mode
    assert mpc.solution_status == 0
