"""FM Pilot: "Torque + angle" warns when the wheel can't follow while the angle steers, through the real controlsd."""
import pytest

from openpilot.selfdrive.controls import controlsd
from openpilot.starpilot.car.rivian.tests.test_aol_lifecycle import run_lifecycle

SPEED = 7.0


@pytest.mark.parametrize('curvature,warns', [(0.1, True), (0.05, False)], ids=['past-the-limit', 'in-reach'])
def test_turn_past_the_angle_limit_saturates(curvature, warns, monkeypatch, tmp_path):
  def scenario(step, card, trace):
    for _ in range(120):
      step(speed=SPEED)
    for _ in range(40):
      step(feature=1, speed=SPEED)
    monkeypatch.setattr(controlsd, 'clip_curvature', lambda *args, **kwargs: (curvature, False))
    for _ in range(200):
      row = step(feature=1, speed=SPEED)
    assert row['eac_enabled'] and row['cc_lat'] and card.CI.CC.handover.channel.name == 'ANGLE'
    assert row['saturated'] == warns
    monkeypatch.setattr(controlsd, 'clip_curvature', lambda *args, **kwargs: (0., False))
    for _ in range(20):
      row = step(feature=1, speed=SPEED)
    assert not row['saturated']
  run_lifecycle(scenario, monkeypatch, tmp_path, steer_mode=1)
