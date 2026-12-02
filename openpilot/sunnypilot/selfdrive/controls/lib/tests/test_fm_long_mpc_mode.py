"""FM Pilot MPC picker (FM_LongMpcMode): live setting, Smooth Lead Handoffs bridge, the model gate and the fall-back."""
import numpy as np
import pytest

from openpilot.cereal import custom, log
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (LongitudinalMpc, MPC_MODE_DEFAULT, MPC_MODE_OP,
                                                                           STOP_DISTANCE)
from openpilot.sunnypilot.selfdrive.controls.lib.fm_long_mpc_mode import (DEFAULT_GAP_KEYS, OP_GAP_KEYS, PARAM_MODE, READ_PERIOD,
                                                                          FmLongMpcMode, GapSettings, lead_bridge,
                                                                          read_gap_settings)
from openpilot.sunnypilot.selfdrive.controls.lib.fm_radar import BLEND, DIRECT, HOLD


@pytest.fixture(autouse=True)
def prefix():
  with OpenpilotPrefix(shared_download_cache=True):
    yield


def test_default_is_op_mpc():  # fm-dev-tq: FM_LongMpcMode defaults to OP MPC
  assert FmLongMpcMode().mode == MPC_MODE_OP


def test_setting_changes_while_driving_within_a_second():
  picker = FmLongMpcMode()
  Params().put(PARAM_MODE, MPC_MODE_OP, block=True)
  frames = 0
  while picker.update() != MPC_MODE_OP:
    frames += 1
    assert frames * DT_MDL <= 1.0
  assert frames * DT_MDL <= READ_PERIOD


def test_unknown_value_reads_as_default():
  Params().put(PARAM_MODE, 7, block=True)
  assert FmLongMpcMode().mode == MPC_MODE_DEFAULT


def _fm_radar_lead(phases):
  msg = custom.FmRadarLead.new_message()
  decisions = msg.init('decisions', len(phases))
  for decision, phase in zip(decisions, phases, strict=True):
    decision.phase = phase
  return msg


def test_lead_bridge_is_the_hold_phase_only():
  assert lead_bridge({'fmRadarLead': _fm_radar_lead((HOLD, DIRECT))}) == (True, False)
  assert lead_bridge({'fmRadarLead': _fm_radar_lead((BLEND, HOLD))}) == (False, True)
  assert lead_bridge({'fmRadarLead': _fm_radar_lead((DIRECT,))}) == (False, False)
  assert lead_bridge({}) == (False, False)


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


def _obstacles(mode, prob=0.9, bridge=(False, False), model_a=2.0):
  mpc = _mpc(mode)
  mpc.update(_model(model_a) if mode == MPC_MODE_OP else None, _radar(30.0, 10.0, prob), lead_bridge=bridge)
  return mpc.params[:, 2].copy()


def test_op_mpc_uses_the_model_and_default_does_not():
  assert not np.allclose(_obstacles(MPC_MODE_OP), _obstacles(MPC_MODE_DEFAULT))


def test_op_mpc_needs_the_camera_over_half_sure():
  assert np.array_equal(_obstacles(MPC_MODE_OP, prob=0.5), _obstacles(MPC_MODE_DEFAULT, prob=0.5))


def test_op_mpc_uses_radar_only_while_smooth_lead_handoffs_holds_the_lead():
  assert np.array_equal(_obstacles(MPC_MODE_OP, bridge=(True, False)), _obstacles(MPC_MODE_DEFAULT))


def test_hard_stop_fallback_uses_the_stop_distance_in_force():
  """Lead stopped where the radar-only plan needs ~3 m/s² against 6 m but less against 4.5 m: the fall-back to the
  radar trajectory weighs in less with the shorter stop distance, so the fused lead differs."""
  mpc = _mpc(MPC_MODE_OP)
  radar = _radar(43.5, 0.0, 0.9).leadOne
  model_lead = _model(2.0).leadsV3[0]
  at_6 = mpc.process_lead(model_lead, radar, STOP_DISTANCE)
  at_45 = mpc.process_lead(model_lead, radar, 4.5)
  radar_only = mpc.process_lead(None, radar, 4.5)
  assert not np.allclose(at_6, at_45)
  # the fall-back pulls toward the radar-only trajectory, more so against the longer stop distance
  assert np.abs(at_6 - radar_only).sum() < np.abs(at_45 - radar_only).sum()


def test_switching_modes_back_and_forth_keeps_solving():
  mpc = _mpc(MPC_MODE_DEFAULT)
  for mode in (MPC_MODE_OP, MPC_MODE_DEFAULT, MPC_MODE_OP):
    mpc.set_mode(mode)
    mpc.update(_model(0.0), _radar(30.0, 10.0, 0.9))
    assert mpc.mode == mode
    assert mpc.solution_status == 0


# --- each MPC has its own gap settings (stop distance, link, following offset) ---

STOCK = GapSettings(6.0, False, 0)


def _store(keys, stop, linked, offset):
  params = Params()
  params.put(keys[0], stop, block=True)
  params.put_bool(keys[1], linked, block=True)
  params.put(keys[2], offset, block=True)


def test_fresh_install_both_sets_are_stock():
  picker = FmLongMpcMode()
  assert picker.default_gaps == STOCK and picker.op_gaps == STOCK


def test_each_mpc_reads_only_its_own_set():
  _store(DEFAULT_GAP_KEYS, 45, True, -20)
  _store(OP_GAP_KEYS, 55, True, 10)
  params = Params()
  assert read_gap_settings(params, MPC_MODE_DEFAULT) == GapSettings(4.5, True, -20)
  assert read_gap_settings(params, MPC_MODE_OP) == GapSettings(5.5, True, 10)


def test_op_mpc_floors_hold_whatever_is_stored():
  """5.5 m and 0 % are the closest OP MPC may get; a stored 4.5 m / -20 % (e.g. a synced or hand-written value) reads
  as the floor, never below it."""
  _store(OP_GAP_KEYS, 45, False, -20)
  assert read_gap_settings(Params(), MPC_MODE_OP) == GapSettings(5.5, False, 0)
  _store(OP_GAP_KEYS, 80, False, 50)
  assert read_gap_settings(Params(), MPC_MODE_OP) == GapSettings(6.0, False, 20)


def test_default_mpc_keeps_sunnypilots_clamp():
  _store(DEFAULT_GAP_KEYS, 10, False, -50)
  assert read_gap_settings(Params(), MPC_MODE_DEFAULT) == GapSettings(3.0, False, -20)


def _switch(picker, mode):
  Params().put(PARAM_MODE, mode, block=True)
  for _ in range(round(READ_PERIOD / DT_MDL)):
    picker.update()
  assert picker.mode == mode


def test_switching_to_op_applies_op_set_at_once_and_back_keeps_it_until_next_drive():
  _store(DEFAULT_GAP_KEYS, 45, True, -20)
  _store(OP_GAP_KEYS, 55, False, 0)
  Params().put(PARAM_MODE, MPC_MODE_DEFAULT, block=True)  # fm-dev-tq: OP MPC is the default
  picker = FmLongMpcMode()
  assert picker.gaps == GapSettings(4.5, True, -20)  # Default MPC drive
  _switch(picker, MPC_MODE_OP)
  assert picker.gaps == GapSettings(5.5, False, 0)
  _switch(picker, MPC_MODE_DEFAULT)
  assert picker.gaps == GapSettings(5.5, False, 0)  # Default MPC's closer gaps wait for the next drive
  assert FmLongMpcMode().gaps == GapSettings(4.5, True, -20)  # next drive


def test_op_drive_starts_with_op_set():
  _store(DEFAULT_GAP_KEYS, 45, True, -20)
  Params().put(PARAM_MODE, MPC_MODE_OP, block=True)
  assert FmLongMpcMode().gaps == STOCK
