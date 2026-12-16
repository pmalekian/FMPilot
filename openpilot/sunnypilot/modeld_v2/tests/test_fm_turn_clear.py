"""FM Pilot Forget a Cancelled Turn (FM_TurnDesireClear): with the toggle on and DesireHelper.turn_cancelled, the turn
channels (1, 2) are erased from the model's desire history in place, between runs, and prev_desire is reset."""
import numpy as np
from tinygrad.tensor import Tensor

from openpilot.cereal import log
from openpilot.sunnypilot.modeld_v2.fm_turn_clear import clear_turn_desire, desire_queues, forget_cancelled_turn, turn_rows
from openpilot.sunnypilot.modeld_v2.model_adapters import NativeTinygradAdapter, input_view

DESIRE_LEN, ROWS = 8, 132  # Chronos 1.1's state_desire_q is 132 x 1 x 8
DEVICE = 'PYTHON'  # runs anywhere (the CPU backend needs clang)


def _t(a):
  return Tensor(np.asarray(a, dtype=np.float32), device=DEVICE)


def _pulse(desire):
  v = np.zeros(DESIRE_LEN, dtype=np.float32)
  v[desire] = 1
  return v


def test_clear_zeroes_only_the_turn_channels():
  rng = np.random.default_rng(0)
  history = rng.random((ROWS, 1, DESIRE_LEN)).astype(np.float32)
  before = history.copy()
  out = clear_turn_desire(history)
  np.testing.assert_array_equal(history, before)  # pure: the input is untouched
  assert out.dtype == history.dtype and out.shape == history.shape
  assert not out[..., log.Desire.turnLeft].any() and not out[..., log.Desire.turnRight].any()
  others = [i for i in range(DESIRE_LEN) if i not in (1, 2)]
  np.testing.assert_array_equal(out[..., others], before[..., others])


def test_clear_any_history_shape():
  for shape in ((ROWS, 1, DESIRE_LEN), (4 * 25, 1, DESIRE_LEN), (DESIRE_LEN,)):  # native, legacy desire_q, one vector
    out = clear_turn_desire(np.ones(shape, dtype=np.float32))
    assert not out[..., 1:3].any() and out[..., 0].all() and out[..., 3:].all()


def test_turn_rows():
  h = np.zeros((ROWS, 1, DESIRE_LEN), dtype=np.float32)
  assert turn_rows(h) == 0
  h[-1, 0, log.Desire.turnLeft] = 1
  h[-40, 0, log.Desire.turnRight] = 1
  h[-50, 0, log.Desire.laneChangeLeft] = 1
  assert turn_rows(h) == 2


class _Adapter:  # the adapter attributes forget_cancelled_turn uses
  def __init__(self, queues):
    self.input_queues = queues


class _Model:
  def __init__(self, queues):
    self.adapter = _Adapter(queues)
    self.prev_desire = _pulse(log.Desire.turnLeft)


def _history_with_turn():
  h = np.zeros((ROWS, 1, DESIRE_LEN), dtype=np.float32)
  h[-3, 0] = _pulse(log.Desire.turnLeft)  # the turn desire's rising edge 3 frames ago
  h[-60, 0] = _pulse(log.Desire.laneChangeRight)
  h[:, 0, log.Desire.keepLeft] = 0.25
  return h


def test_param_off_does_not_clear():
  q = _t(_history_with_turn()).realize()
  model = _Model({'state_desire_q': q})
  assert forget_cancelled_turn(model, cancelled=True, enabled=False) is None
  np.testing.assert_array_equal(q.numpy(), _history_with_turn())
  np.testing.assert_array_equal(model.prev_desire, _pulse(log.Desire.turnLeft))


def test_not_cancelled_does_not_clear():
  q = _t(_history_with_turn()).realize()
  model = _Model({'state_desire_q': q})
  assert forget_cancelled_turn(model, cancelled=False, enabled=True) is None
  np.testing.assert_array_equal(q.numpy(), _history_with_turn())


def test_clears_in_place_and_resets_prev_desire():
  q = _t(_history_with_turn()).realize()
  buf = q.uop.buffer
  model = _Model({'state_desire_q': q, 'state_feat_q': _t(np.ones((4, 1, 3))).realize()})
  assert forget_cancelled_turn(model, cancelled=True, enabled=True) == 1
  assert model.adapter.input_queues['state_desire_q'] is q and q.uop.buffer is buf  # the buffer the model is bound to
  np.testing.assert_array_equal(q.numpy(), clear_turn_desire(_history_with_turn()))
  assert not model.prev_desire.any()  # a new blinker gives a fresh rising edge
  np.testing.assert_array_equal(model.adapter.input_queues['state_feat_q'].numpy(), np.ones((4, 1, 3)))  # not a desire queue


def test_legacy_desire_q_and_no_turn_present():
  h = np.zeros((4 * 25, 1, DESIRE_LEN), dtype=np.float32)
  h[10, 0] = _pulse(log.Desire.turnRight)
  q = _t(h).realize()
  model = _Model({'desire_q': q, 'img_q': _t(np.ones(3)).realize()})
  assert list(desire_queues(model)) == ['desire_q']
  assert forget_cancelled_turn(model, cancelled=True, enabled=True) == 1
  assert not q.numpy().any()
  assert forget_cancelled_turn(model, cancelled=True, enabled=True) == 0  # nothing left to erase


def test_model_without_an_adapter():
  class Bare:
    prev_desire = _pulse(log.Desire.turnRight)
  m = Bare()
  assert forget_cancelled_turn(m, cancelled=True, enabled=True) == 0
  assert not m.prev_desire.any()


def _native_adapter():
  """NativeTinygradAdapter with a fake run_model that does what Chronos 1.1 does with its desire history:
  next_state_desire_q = state_desire_q[1:] + this frame's desire; the policy sees the max over the rows.
  AdventurePilot port: the next-state output is a view of the state input's buffer, as AdventurePilot's adapter sets it up
  (the model writes the queue in place); with openpilot #39534's swap (row 50) the swap then exchanges two views of one
  buffer, so this test holds either way."""
  ad = object.__new__(NativeTinygradAdapter)
  ad.state_pairs = {'state_desire_q': 'next_state_desire_q'}
  state = _t(np.zeros((ROWS, 1, DESIRE_LEN))).realize()
  ad.input_queues = {'state_desire_q': state}
  ad.outputs = {'outputs': _t(np.zeros(DESIRE_LEN)).realize(),
                'next_state_desire_q': input_view(state.uop.buffer, (ROWS, 1, DESIRE_LEN), state.dtype, 0)}
  ad.host = None
  ad.frame_inputs = {}
  ad.desire = np.zeros(DESIRE_LEN, dtype=np.float32)

  def run_model(host, output_buffers, **inputs):
    nxt = inputs['state_desire_q'][1:].cat(_t(ad.desire).reshape(1, 1, DESIRE_LEN), dim=0).contiguous().realize()
    output_buffers['next_state_desire_q'].assign(nxt).realize()
    output_buffers['outputs'].assign(nxt.max(axis=(0, 1))).realize()  # what the policy sees
  ad.run_model = run_model
  return ad


def test_native_state_swap_end_to_end():
  ad = _native_adapter()
  model = _Model(ad.input_queues)
  model.adapter = ad
  ad.desire = _pulse(log.Desire.turnLeft)  # the rising edge
  ad.run()
  ad.desire = np.zeros(DESIRE_LEN, dtype=np.float32)
  for _ in range(5):
    seen = ad.run().numpy()
  assert seen[log.Desire.turnLeft] == 1  # still remembered 5 frames later (and would be for ~131)
  assert forget_cancelled_turn(model, cancelled=True, enabled=True) == 1
  seen = ad.run().numpy()
  assert seen[log.Desire.turnLeft] == 0  # forgotten on the very next run
  for _ in range(ROWS):  # stays forgotten as the queue keeps swapping
    assert not ad.run().numpy()[1:3].any()
  ad.desire = _pulse(log.Desire.turnRight)  # a new turn still gets through
  assert ad.run().numpy()[log.Desire.turnRight] == 1
