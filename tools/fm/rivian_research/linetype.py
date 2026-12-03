"""Line type and color in front-object 0x2a3 (near lines) and 0x2a4 (next boundary out), Dec 2-3 drives.

Fields (Motorola bits in the 64-byte frame; slot A / slot B): type u3 from 117 / 269, color u2 from 166 / 342,
detected 191 / 391, offset s10 from 121 / 273 (0x2a4: unsigned, side fixed). Read from the data (Dec 3):
type 0 dashed, 1 solid, 4 double, 5 ?, 7 undecided?; color 1 white, 2 yellow, 0 none. In 0x2a4, color 0 entries are
road edges (type 2: r 0.91 vs openpilot's right road edge). Prints type x color shares and median speed per slot.
Usage (from tools/fm): python -I rivian_research/linetype.py [route globs ...]
"""
import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parent))
LOGS = __import__('os').path.expanduser('~/fm-logs')
from collections import defaultdict
import numpy as np
import canmap
from objrec import field

SLOTS = (("A", 191, 117, 166), ("B", 391, 269, 342))


def main():
  pats = sys.argv[1:] or ["0000011[4-9a-d]", "0000012[3-9]"]
  segs = canmap.load(sorted(sum((glob.glob(f"{LOGS}/{p}--*/rlog.zst") for p in pats), [])))
  for addr in (0x2a3, 0x2a4):
    for slot, flag, ts, cs in SLOTS:
      ct = defaultdict(list)
      for s in segs:
        if (4, addr) not in s.msgs:
          continue
        m, ok = canmap.sampled(s, (4, addr))
        v = np.nan_to_num(s.ref["vEgo"])
        B = np.unpackbits(m, axis=1, bitorder='big')
        mm = ok & (v > 3) & (B[:, flag] == 1)
        for t, c, vv in zip(field(m[mm], ts, 3), field(m[mm], cs, 2), v[mm], strict=True):
          ct[(int(t), int(c))].append(vv)
      tot = sum(len(x) for x in ct.values())
      print(f"\n{hex(addr)} slot {slot} ({'left' if slot == 'A' else 'right'}): type x color")
      for (t, c), vs in sorted(ct.items(), key=lambda kv: -len(kv[1])):
        if len(vs) / tot > 0.003:
          print(f"  type {t} color {c}: {len(vs) / tot:6.1%}  median {np.median(vs) * 2.237:4.0f} mph")


if __name__ == "__main__":
  main()
