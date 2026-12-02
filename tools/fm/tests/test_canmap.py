"""canmap: bit fields come out as a DBC would read them, and the bit search finds a planted signal."""
import numpy as np

import canmap


def _pack(values, start, width, order):
  """64-byte payloads with `values` (unsigned) in one field, Intel (LSB-first bits) or Motorola (MSB-first stream)."""
  mat = np.zeros((len(values), 64), dtype=np.uint8)
  bits = np.zeros((len(values), 512), dtype=np.uint8)
  for k in range(width):
    bit = (values >> (k if order == "intel" else width - 1 - k)) & 1
    bits[:, start + k] = bit
  for i in range(len(values)):
    mat[i] = np.packbits(bits[i], bitorder="little" if order == "intel" else "big")
  return mat


def test_bitsearch_finds_a_planted_field():
  rng = np.random.default_rng(0)
  n = 2000
  y = np.cumsum(rng.normal(size=n))
  raw = np.round((y - y.min()) * 10).astype(np.int64) & 0x3FF
  for order in ("intel", "motorola"):
    mat = _pack(raw, 146, 10, order)
    mat[:, 0:8] = rng.integers(0, 256, size=(n, 8), dtype=np.uint8)   # noise elsewhere
    _, found = canmap.bitsearch_one(((4, 0x240), mat, np.ones(n, bool), {"ref": raw.astype(float)}, 3))
    a, r, name, got_order, sign, start, width, _ = found[0]
    assert (got_order, start, width, sign) == (order, 146, 10, "u") and r > 0.999


def test_fields_read_bytes_as_dbc_does():
  mat = np.array([[0x12, 0x34, 0x56, 0x78]], dtype=np.uint8)
  got = {name: fn(mat)[0] for name, fn in canmap.fields(4)}
  assert got["u16be[0]"] == 0x1234 and got["u16le[0]"] == 0x3412 and got["u8[2]"] == 0x56
  assert got["u12be[n0]"] == 0x123 and got["u12be[n1]"] == 0x234
