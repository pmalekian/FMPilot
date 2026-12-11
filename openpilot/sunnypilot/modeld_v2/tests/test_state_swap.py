"""FM Pilot: commaai/openpilot#39534 state handling in NativeTinygradAdapter.

The next-state outputs are separate buffers, swapped with the state inputs after each run, so the model never writes
into a queue it is still reading. A fake run_model shifts each queue by one row and appends a frame marker."""
import numpy as np
from tinygrad.tensor import Tensor

from openpilot.sunnypilot.modeld_v2.model_adapters import NativeTinygradAdapter

ROWS, WIDTH = 4, 3
DEVICE = 'PYTHON'  # runs anywhere (the CPU backend needs clang)


def _t(a):
  return Tensor(np.asarray(a, dtype=np.float32), device=DEVICE)


def _adapter():
  ad = object.__new__(NativeTinygradAdapter)
  ad.state_pairs = {'state_desire_q': 'next_state_desire_q'}
  ad.input_queues = {'state_desire_q': _t(np.zeros((ROWS, WIDTH))).realize()}
  ad.outputs = {'outputs': _t(np.zeros(2)).realize(),
                'next_state_desire_q': _t(np.zeros((ROWS, WIDTH))).realize()}
  ad.host = None
  ad.frame_inputs = {}
  ad.frame = 0

  def run_model(host, output_buffers, **inputs):
    ad.frame += 1
    q = inputs['state_desire_q']
    assert q is not output_buffers['next_state_desire_q']  # never written in place
    row = _t(np.full((1, WIDTH), ad.frame))
    output_buffers['next_state_desire_q'].assign(q[1:].cat(row, dim=0)).realize()
    output_buffers['outputs'].assign(_t([ad.frame, 0])).realize()
  ad.run_model = run_model
  return ad


def test_state_queue_shifts_every_frame():
  ad = _adapter()
  for f in range(1, 9):
    before = ad.input_queues['state_desire_q'].numpy().copy()
    out = ad.run().numpy()
    after = ad.input_queues['state_desire_q'].numpy()
    assert out[0] == f
    np.testing.assert_array_equal(after[:-1], before[1:])
    np.testing.assert_array_equal(after[-1], np.full(WIDTH, f))
  np.testing.assert_array_equal(ad.input_queues['state_desire_q'].numpy()[:, 0], [5, 6, 7, 8])


def test_reset_clears_the_live_queue():
  ad = _adapter()
  ad.packed_input = np.ones(4, dtype=np.uint8)
  ad._blob_cache = {}
  for _ in range(3):
    ad.run()
  ad.reset_warmup_buffers()
  assert not ad.input_queues['state_desire_q'].numpy().any()
  ad.run()
  np.testing.assert_array_equal(ad.input_queues['state_desire_q'].numpy()[:, 0], [0, 0, 0, 4])
