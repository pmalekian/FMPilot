"""controlsd moves to core 7 on the Rivian once it knows the car; every other car keeps core 4. What it does for the rate only the
truck can show (first drive: carControl at about 100 Hz, procLog has controlsd on processor 7, no gaps in the camera frames, no
modeldLagging)."""
from types import SimpleNamespace

import pytest

from openpilot.common.realtime import Priority
from openpilot.selfdrive.controls import controlsd


@pytest.mark.parametrize('brand,cores', [('rivian', [4, 7]), ('hyundai', [4]), ('tesla', [4]), ('mock', [4])])
def test_core(brand, cores, monkeypatch):
  asked, ran = [], []

  class Controls:
    CP = SimpleNamespace(brand=brand)

    def run(self):
      ran.append(list(asked))
  monkeypatch.setattr(controlsd, 'config_realtime_process', lambda core, priority: asked.append((core, priority)))
  monkeypatch.setattr(controlsd, 'Controls', Controls)
  controlsd.main()
  assert ran == [[(core, Priority.CTRL_HIGH) for core in cores]]  # before the loop starts, at the same priority
