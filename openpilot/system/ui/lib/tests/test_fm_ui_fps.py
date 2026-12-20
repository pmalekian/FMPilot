"""FM Pilot Screen Frame Rate (FM_UiFps)."""
import os
from unittest import mock

from openpilot.system.ui.lib import application as app


def _with(val, env=None):
  params = mock.MagicMock()
  params.get.return_value = val
  saved = os.environ.pop("FPS", None)
  try:
    if env is not None:
      os.environ["FPS"] = env
    with mock.patch("openpilot.common.params.Params", return_value=params):
      return app._fm_ui_fps(60)
  finally:
    os.environ.pop("FPS", None)
    if saved is not None:
      os.environ["FPS"] = saved


def test_default_when_unset_or_zero():
  assert _with(0) == 60 and _with(None) == 60


def test_allowed_values():
  assert _with(30) == 30 and _with(20) == 20 and _with(60) == 60


def test_rejects_other_values():
  assert _with(45) == 60 and _with(-1) == 60


def test_env_wins():
  assert _with(30, env="20") == 60   # FPS set in the environment: the env-derived default passed in stands
