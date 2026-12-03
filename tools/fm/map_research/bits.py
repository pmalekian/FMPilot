"""Motorola bit fields of a CAN frame matrix (rows of bytes), numbered as np.unpackbits(bitorder='big') numbers them
(the numbering tools/fm/rivian_research uses on fm-dev-sync-a)."""
import numpy as np


def field(mat, idx, n, signed=False):
  bits = np.unpackbits(mat, axis=1, bitorder='big')[:, idx:idx + n].astype(np.int64)
  v = (bits * (1 << np.arange(n - 1, -1, -1))).sum(axis=1)
  return np.where(v >= 2 ** (n - 1), v - 2 ** n, v) if signed else v
