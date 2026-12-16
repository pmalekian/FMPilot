"""FM Pilot Forget a Cancelled Turn (FM_TurnDesireClear, off by default).

FM original (Frankie Malekian), ported unchanged to AdventurePilot from FM Pilot c6f282951 (fm-evp-tt). Works with
AdventurePilot's NativeTinygradAdapter as it is (next-state outputs as views of the state inputs) and with
openpilot #39534's swap (row 50): either way it writes the buffer the next run reads.

modeld gives the driving model a turn desire only on the frame it turns on (ModelState.run's rising edge), and the model
keeps that pulse in its desire history: each run appends the frame's desire vector and drops the oldest row, and the
policy sees the max over the history. On Chronos 1.1 (a native tinygrad model) the history is the recurrent input
state_desire_q, 132 x 1 x 8 float32 (next_state_desire_q = state_desire_q[1:] + this frame's desire), which
NativeTinygradAdapter keeps in adapter.input_queues and swaps with the output after each run; on older models it is
modeld's own desire_q (LegacyModelAdapter, shifted inside the compiled policy). Either way the pulse stays in for
~6.6 s, so a blinker cancelled a moment after the turn desire came on still turns the truck (route 00000163 --10
+38.5 s, Dec 12).

When DesireHelper.turn_cancelled says the turn request ended before the turn started, forget_cancelled_turn zeroes
the turnLeft / turnRight channels (1 and 2 of the 8-wide desire vector) in every row of that history, between two runs,
so the next frame's model no longer sees the turn; the other channels (lane change, keep) are left as they are. It
also resets modeld's prev_desire, so a new blinker gives a fresh rising edge.

The history lives in device buffers (QCOM on the comma) the compiled model reads by buffer: it is read back with
Tensor.numpy() and written in place with Buffer.copy_from from a host buffer (as helpers._upload loads the weights), so
the tensor and its buffer stay the ones the model is bound to. Nothing else in the model changes: Chronos 1.1's
other recurrent states (its turn GRU state_turn among them) are left alone.
"""
import numpy as np

from openpilot.cereal import log
from openpilot.common.swaglog import cloudlog

PARAM = "FM_TurnDesireClear"
TURN_CHANNELS = (log.Desire.turnLeft, log.Desire.turnRight)  # 1, 2


def clear_turn_desire(history: np.ndarray) -> np.ndarray:
  """A copy of a desire history (desire vectors on the last axis) with the turn channels zeroed in every row."""
  out = np.array(history, copy=True)
  if out.ndim and out.shape[-1] > max(TURN_CHANNELS):
    out[..., list(TURN_CHANNELS)] = 0
  return out


def turn_rows(history: np.ndarray) -> int:
  """Rows of a desire history that hold a turn desire."""
  if not history.ndim or history.shape[-1] <= max(TURN_CHANNELS):
    return 0
  turn = np.asarray(history)[..., list(TURN_CHANNELS)]
  return int(np.count_nonzero(turn.reshape(-1, turn.shape[-1]).any(axis=-1)))


def desire_queues(model) -> dict:
  """The model's desire history buffers: adapter.input_queues entries named *desire* (as modeld's turn_repulse)."""
  queues = getattr(getattr(model, 'adapter', None), 'input_queues', None) or {}
  return {name: q for name, q in queues.items() if 'desire' in name}


def _write(tensor, values: np.ndarray) -> None:
  """Overwrite a realized tensor's buffer in place (same buffer, so the compiled model keeps reading it)."""
  from tinygrad.device import Buffer
  buf = tensor.uop.buffer
  data = np.ascontiguousarray(values, dtype=values.dtype)
  assert data.nbytes == buf.nbytes, f"desire history size mismatch {data.nbytes} != {buf.nbytes}"
  src = Buffer("NPY", buf.nbytes, opaque=memoryview(bytearray(data.tobytes())))
  buf.copy_from(src)
  buf.allocator.dev.synchronize()


def forget_cancelled_turn(model, cancelled: bool, enabled: bool) -> int | None:
  """With the toggle on and the turn request cancelled this frame, erase the turn from the model's desire history.
  -> rows that held a turn desire (0: nothing to erase), or None when it didn't act (toggle off, not cancelled)."""
  if not (enabled and cancelled):
    return None
  rows, ok = 0, True
  try:
    for q in desire_queues(model).values():
      history = q.numpy()
      found = turn_rows(history)
      if found:
        _write(q, clear_turn_desire(history))
        ok = ok and turn_rows(q.numpy()) == 0
      rows += found
    if getattr(model, 'prev_desire', None) is not None:
      model.prev_desire[:] = 0
  except Exception:
    cloudlog.exception("fm_turn_desire_clear failed")
    ok = False
  cloudlog.event("fm_turn_desire_clear", rows=rows, ok=ok)
  return rows
