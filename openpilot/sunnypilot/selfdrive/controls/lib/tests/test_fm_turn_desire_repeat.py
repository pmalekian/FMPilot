"""FM Pilot Repeat the Turn Desire (FM_TurnDesireRepeat, sunnypilot #2097): the turn desire drops for one frame every 98."""
from openpilot.cereal import log, custom
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, TURN_REPULSE_FRAMES

TurnDirection = custom.ModelDataV2SP.TurnDirection


def _cs():
  cs = log.Event.new_message(carState={}).carState
  cs.vEgo = 3.0
  cs.leftBlinker = True
  return cs


def _desires(enabled: bool, frames: int):
  dh = DesireHelper()
  dh.fm_read_params = lambda: None
  dh.fm_turn_repeat = enabled
  dh.lane_turn_controller.update_params = lambda: None
  dh.lane_turn_controller.lane_turn_value = 10.0
  out = []
  for _ in range(frames):
    dh.update(_cs(), True, 0.0)
    out.append((dh.lane_turn_direction, dh.desire))
  return out


def test_off_holds_the_turn_desire():
  out = _desires(False, 3 * TURN_REPULSE_FRAMES)
  assert all(d == log.Desire.turnLeft for _, d in out)


def test_on_drops_one_frame_every_98():
  out = _desires(True, 3 * TURN_REPULSE_FRAMES)
  drops = [i + 1 for i, (_, d) in enumerate(out) if d == log.Desire.none]
  assert drops == [TURN_REPULSE_FRAMES, 2 * TURN_REPULSE_FRAMES, 3 * TURN_REPULSE_FRAMES]
  assert all(t == TurnDirection.turnLeft for t, _ in out)  # laneTurnDirection never drops
