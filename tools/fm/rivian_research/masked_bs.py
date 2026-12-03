import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
segs = canmap.load(sorted(glob.glob(f'{LOGS}/0000011[4-9a-d]--*/rlog.zst')))
refs_wanted = ["laneLeft", "laneRight", "laneLeft7", "laneRight7", "laneLeft19", "laneRight19", "laneLeft37", "laneRight37", "laneCenter", "laneCenter37"]
for a in (0x2a2, 0x2a3, 0x2a4):
  key = (4, a); have = [s for s in segs if key in s.msgs]
  mats, oks, refs = [], [], {r: [] for r in refs_wanted}
  for s in have:
    m, ok = canmap.sampled(s, key)
    flag = (np.unpackbits(m, axis=1, bitorder='big')[:, 191:195] * np.array([8, 4, 2, 1])).sum(axis=1)
    mats.append(m[::2]); oks.append((ok & (flag >= 8))[::2])
    d = canmap._derived(s.ref)
    for r in refs_wanted: refs[r].append(d[r][::2])
  mat, ok = np.vstack(mats), np.concatenate(oks)
  print(f"0x{a:x}: {ok.sum()} frames with the flag set")
  _, found = canmap.bitsearch_one(((4, a), mat, ok, {r: np.concatenate(v) for r, v in refs.items()}, 3))
  seen = set()
  for _, r, name, order, sign, start, w, n in found:
    if name in seen: continue
    seen.add(name); print(f"  {name:<13} r={r:+.3f}  {sign}{w} {order} start {start}  n={n}")
