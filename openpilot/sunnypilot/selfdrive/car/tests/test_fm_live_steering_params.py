"""FM Pilot: the Rivian steering settings that can be changed while driving are read live by the processes that use them.
A key missing from params_keys.h raises UnknownKeyName on the device, which tests with fake params cannot see (IsOnroad on
fm-ap-dev-src's first drive), so check every literal key those readers use against the real Params."""
import re
from pathlib import Path

from openpilot.common.params import Params

ROOT = Path(__file__).resolve().parents[5]

# the settings that are live mid-drive, and the files that read them
LIVE_KEYS = {
  "FM_AngleHandBack": "opendbc_repo/opendbc/car/rivian/carcontroller.py",
  "RivianAngleSteerMinSpeed": "opendbc_repo/opendbc/car/rivian/carcontroller.py",
  "RivianOfftrackCompensationEnabled": "openpilot/sunnypilot/selfdrive/controls/lib/rivian_offtrack.py",
  "RivianOfftrackCompensationGain": "openpilot/sunnypilot/selfdrive/controls/lib/rivian_offtrack.py",
}

PARAM_CALL = re.compile(r'params\.(?:get|get_bool|put|put_bool|remove)\(\s*"([A-Za-z0-9_]+)"')


def _registered() -> set[str]:
  return {k.decode() for k in Params().all_keys()}


def test_live_settings_are_registered():
  registered = _registered()
  assert set(LIVE_KEYS) <= registered, f"not registered: {sorted(set(LIVE_KEYS) - registered)}"


def test_every_param_the_live_readers_touch_is_registered():
  registered = _registered()
  for key, path in LIVE_KEYS.items():
    source = (ROOT / path).read_text()
    used = set(PARAM_CALL.findall(source))
    assert key in used, f"{path} no longer reads {key} by its literal name"
    assert used <= registered, f"{path}: not registered: {sorted(used - registered)}"
