"""FM Pilot: controlsd runs on core 7 on the Rivian (off the full card/selfdrived core 4 and off camerad's core 6), core 4 on
other brands."""
from types import SimpleNamespace
from unittest import mock

from openpilot.common.realtime import Priority
from openpilot.selfdrive.controls import controlsd


def _run_main(brand):
  controls = mock.MagicMock()
  controls.CP = SimpleNamespace(brand=brand)
  with mock.patch.object(controlsd, "Controls", return_value=controls), \
       mock.patch.object(controlsd, "config_realtime_process") as rt:
    controlsd.main()
  controls.run.assert_called_once()
  return [c.args for c in rt.call_args_list]


def test_rivian_moves_to_core_7_same_priority():
  calls = _run_main("rivian")
  assert calls == [(4, Priority.CTRL_HIGH), (7, Priority.CTRL_HIGH)]


def test_rivian_core_is_not_camerads_core():
  assert controlsd.RIVIAN_CONTROLS_CORE != 6  # camerad, the camera IRQs and their per-CPU kernel work live on core 6


def test_other_brands_stay_on_core_4():
  for brand in ("toyota", "hyundai", "mock"):
    assert _run_main(brand) == [(4, Priority.CTRL_HIGH)]
