import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
segs = canmap.load(sorted(glob.glob(f'{LOGS}/0000011[4-9a-d]--*/rlog.zst')))
def field(key, start, width, signed):
  xs, refs = [], {r: [] for r in ('laneCenter', 'laneLeft', 'laneRight', 'radarLeadD', 'modelLeadX', 'vEgo')}
  for s in segs:
    if key not in s.msgs: continue
    m, ok = canmap.sampled(s, key)
    bits = np.unpackbits(m, axis=1, bitorder='big')[:, start:start + width].astype(np.int64)
    v = (bits * (1 << np.arange(width - 1, -1, -1))).sum(axis=1).astype(float)
    if signed: v = np.where(v >= 2 ** (width - 1), v - 2 ** width, v)
    v[~ok] = np.nan; xs.append(v)
    d = canmap._derived(s.ref)
    for r in refs: refs[r].append(d[r])
  return np.concatenate(xs), {r: np.concatenate(v) for r, v in refs.items()}
for key, start, signed, ref, mask_v in (((4, 0x240), 146, True, 'laneCenter', True), ((4, 0x225), 102, False, 'radarLeadD', False)):
  print(f"bus 4 0x{key[1]:x} from bit {start} vs {ref}")
  for w in range(6, 17):
    x, R = field(key, start, w, signed)
    y = R[ref]; m = np.isfinite(x) & np.isfinite(y) & ((R['vEgo'] > 5) if mask_v else True)
    if m.sum() < 500: continue
    k, c = np.polyfit(x[m], y[m], 1); r = np.corrcoef(x[m], y[m])[0, 1]
    print(f"  width {w:2d}: r={r:+.3f}  {ref} = {k:+.5f} * raw {c:+.3f}   raw range {np.nanpercentile(x[m], 1):.0f}..{np.nanpercentile(x[m], 99):.0f}")
