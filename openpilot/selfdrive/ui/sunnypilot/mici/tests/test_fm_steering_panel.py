"""The comma 4 steering panel: it opens, every row works on real params, the Custom tune shows its torque, and nothing that
could be stored makes it raise. PLAN section 2, v3 item 12."""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import pytest

SCRIPT = Path(__file__).with_name('steering_panel_smoke.py')
TRIES = 5


@pytest.mark.parametrize('harness', ['angle', 'torque'])
def test_steering_panel(harness):
  """A window sometimes dies while it opens on a PC (the clean base's too): try again, but only for that."""
  for _ in range(TRIES):
    with tempfile.TemporaryDirectory(dir='/dev/shm' if os.path.isdir('/dev/shm') else None) as folder:
      env = {**os.environ, 'PARAMS_ROOT': folder + '/params', 'SCALE': '1', 'BIG': '0'}
      env.pop('OPENPILOT_PREFIX', None)
      run = subprocess.run([sys.executable, str(SCRIPT), harness], env=env, capture_output=True, text=True, timeout=100)
    if run.returncode >= 0 or 'window up' in run.stdout:
      break
  else:
    pytest.skip(f'no window on this computer: {TRIES} starts died with signal {-run.returncode}')
  assert run.returncode == 0 and run.stdout.rstrip().endswith('OK'), (run.returncode, run.stdout[-1500:], run.stderr[-3000:])
