"""FM Pilot Repeat the Turn Desire (FM_TurnDesireRepeat 1 = sunnypilot, sunnypilot #2097): with it picked, the turn desire
drops for one model frame every turn_repulse (98 by default, set by modeld_v2 from the model's desire history). Ported from
FM c6f282951; on AdventurePilot #2097 was always on, the picker's Off (the default) now sends one pulse per turn."""
from openpilot.cereal import log, custom
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, FM_TURN_REPEAT_PARAM

TurnDirection = custom.ModelDataV2SP.TurnDirection


class FakeParams:
  def __init__(self, values):
    self.values = values

  def get(self, key, return_default=False):
    # FM_TurnDesireRepeat is a selector now: True (the old toggle's "1") = sunnypilot's repeat
    return int(self.values.get(key, 0))

  def get_bool(self, key):  # Params API (FM's other turn features read their toggles this way; off here)
    return bool(self.values.get(key, False))


def _cs(left=True, v_ego=3.0):
  cs = log.Event.new_message(carState={}).carState
  cs.vEgo = v_ego
  cs.leftBlinker = left
  return cs


def _dh(enabled: bool):
  dh = DesireHelper()
  dh.fm_params = FakeParams({FM_TURN_REPEAT_PARAM: enabled})  # the real fm_read_params path, no Params on disk
  dh.alc.update_params = lambda: None
  dh.lane_turn_controller.update_params = lambda: None
  dh.lane_turn_controller.enabled = True  # LaneTurnDesire defaults off on AdventurePilot
  dh.lane_turn_controller.lane_turn_value = 10.0
  return dh


def _run(dh, frames, **cs):
  out = []
  for _ in range(frames):
    dh.update(_cs(**cs), True, 0.0)
    out.append((dh.lane_turn_direction, dh.desire))
  return out


def _drops(out):
  return [i + 1 for i, (_, d) in enumerate(out) if d == log.Desire.none]


def test_off_holds_the_turn_desire():
  dh = _dh(False)
  out = _run(dh, 3 * dh.turn_repulse)
  assert all(d == log.Desire.turnLeft for _, d in out)


def test_on_drops_one_frame_every_turn_repulse():
  dh = _dh(True)
  out = _run(dh, 3 * 98)
  assert _drops(out) == [98, 196, 294]
  assert all(t == TurnDirection.turnLeft for t, _ in out)  # laneTurnDirection never drops


def test_modeld_period_is_used():
  dh = _dh(True)
  dh.turn_repulse = 78  # as modeld_v2 sets it for a model with an 80-frame desire history
  assert _drops(_run(dh, 160)) == [78, 156]


def test_counter_restarts_with_each_turn():
  dh = _dh(True)
  _run(dh, 60)
  _run(dh, 5, left=False)  # turn ends: counter resets
  assert _drops(_run(dh, 98)) == [98]


def test_counter_restarts_after_a_queue_guard_hold():
  dh = _dh(True)
  _run(dh, 60)
  real_update = dh.fm_queue_guard.update
  dh.fm_queue_guard.update = lambda *a, **k: True  # hold: the turn desire is withheld
  held = _run(dh, 5)
  assert all(t == TurnDirection.none and d == log.Desire.none for t, d in held)
  dh.fm_queue_guard.update = real_update
  assert _drops(_run(dh, 98)) == [98]


def test_toggle_off_mid_turn_stops_the_drops():
  dh = _dh(True)
  _run(dh, 90)
  dh.fm_params.values[FM_TURN_REPEAT_PARAM] = False
  dh.fm_params_frame = 0  # next update re-reads
  assert _drops(_run(dh, 200)) == []


def test_drop_frame_is_none_not_a_lane_change_desire():
  dh = _dh(True)
  dh.lane_change_state = log.LaneChangeState.laneChangeStarting
  dh.lane_change_direction = log.LaneChangeDirection.left
  out = _run(dh, 98)
  assert out[97][1] == log.Desire.none
