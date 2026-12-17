#!/usr/bin/env python3
"""FM Pilot Turn Boost: copy a driving model's ONNX with its turn head's output added as an extra graph output.

  python fm_expose_turn_boost.py in.onnx out.onnx      (needs the `onnx` package: run it on a PC, then compile out.onnx)

Chronos 1.1 and the Kronos models (Dec 2026) add the turn head to the steering action as
  action[0] += (3.0 * turn_desire_in_history) * tanh(head / 3.0)
This finds that one Mul (a Tanh of a Div by 3.0, times a gate) feeding the Add, and exposes its output as `fm_turn_boost`
(m/s^2, 1 x 1, cast to float32) next to the existing outputs. Nothing else in the graph changes, so every existing output stays the
same. Refuses a model where the pattern isn't found exactly once. See fm_turn_boost.py for how modeld and controlsd use
it (FM_TurnBoostScale).
"""
import sys

OUTPUT = "fm_turn_boost"


def _scalar(graph, name):
  import numpy as np
  from onnx import numpy_helper
  for init in graph.initializer:
    if init.name == name:
      a = numpy_helper.to_array(init)
      return float(a.reshape(-1)[0]) if a.size == 1 else None
  for node in graph.node:
    if node.op_type == "Constant" and node.output[0] == name:
      for attr in node.attribute:
        if attr.t is not None and attr.t.dims is not None:
          a = np.asarray(numpy_helper.to_array(attr.t))
          return float(a.reshape(-1)[0]) if a.size == 1 else None
  return None


def find_turn_boost(graph) -> str:
  """Name of the tensor holding the turn head's contribution to action[0]."""
  prod = {o: n for n in graph.node for o in n.output}
  cons: dict[str, list] = {}
  for n in graph.node:
    for i in n.input:
      cons.setdefault(i, []).append(n)
  hits = []
  for tanh in (n for n in graph.node if n.op_type == "Tanh"):
    div = prod.get(tanh.input[0])
    if div is None or div.op_type != "Div" or _scalar(graph, div.input[1]) != 3.0:
      continue
    for mul in cons.get(tanh.output[0], []):
      if mul.op_type != "Mul":
        continue
      gate = prod.get(next(i for i in mul.input if i != tanh.output[0]))
      if gate is None or gate.op_type != "Mul" or 3.0 not in [_scalar(graph, i) for i in gate.input]:
        continue
      if any(c.op_type == "Add" for c in cons.get(mul.output[0], [])):
        hits.append(mul.output[0])
  if len(hits) != 1:
    raise ValueError(f"turn boost pattern found {len(hits)} times (expected 1): not a supported model")
  return hits[0]


def expose(src: str, dst: str) -> str:
  import onnx
  from onnx import TensorProto, helper
  model = onnx.load(src)
  graph = model.graph
  if any(o.name == OUTPUT for o in graph.output):
    raise ValueError(f"{src} already has {OUTPUT}")
  tensor = find_turn_boost(graph)
  graph.node.append(helper.make_node("Cast", [tensor], [OUTPUT], name="fm_turn_boost_cast", to=TensorProto.FLOAT))  # the head is float16 in these files
  graph.output.append(helper.make_tensor_value_info(OUTPUT, TensorProto.FLOAT, [1, 1]))
  onnx.save(model, dst)
  return tensor


if __name__ == "__main__":
  if len(sys.argv) != 3:
    sys.exit(__doc__)
  print(f"exposed {expose(sys.argv[1], sys.argv[2])} as {OUTPUT} -> {sys.argv[2]}")
