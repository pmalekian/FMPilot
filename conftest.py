"""FM Pilot fm-dev-tq: run the fm-dev-sync feature tests with fm-dev-tq's locks off.

fm-dev-tq removes some settings and locks their behavior (OP MPC with stock gaps, Release Guard 150, Blendful as the only
lane keeping, no NNLC, no Finish Turn After Signal Cancels). The feature tests inherited from fm-dev-sync check every
choice those settings had, so for them this switches the locks off again. A test module that sets FM_TQ_LOCKS = True keeps them on (test_fm_tq_locks.py checks
the locked behavior). Only modules already imported are touched, so tests that never load them pay nothing.
"""
import sys

import pytest

# module, attribute, value with the lock off (fm-dev-sync's behavior)
_LOCKS = (
  ("openpilot.sunnypilot.selfdrive.controls.lib.fm_long_mpc_mode", "LOCKED", False),
  ("openpilot.sunnypilot.selfdrive.controls.lib.fm_release_guard", "LOCKED_LIMIT", None),
  ("openpilot.sunnypilot.selfdrive.controls.lib.fm_lane_keep_mode", "BLENDFUL_ONLY", False),
  ("openpilot.sunnypilot.selfdrive.controls.lib.nnlc.helpers", "NNLC_AVAILABLE", True),
  ("openpilot.sunnypilot.selfdrive.controls.lib.fm_turn_assist", "CARRY_AVAILABLE", True),
)


@pytest.fixture(autouse=True)
def _fm_tq_locks_off(request, monkeypatch):
  if getattr(request.module, "FM_TQ_LOCKS", False):
    yield
    return
  for module, attr, value in _LOCKS:
    mod = sys.modules.get(module)
    if mod is not None:
      monkeypatch.setattr(mod, attr, value)
  yield
