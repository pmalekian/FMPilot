"""Per video second: decoded object records (slot: distance m) from 0x225-0x22b, to compare with the cluster annotations."""
import sys
import glob
import csv
import datetime
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
def field(mat, idx, n, signed=False):
  bits = np.unpackbits(mat, axis=1, bitorder='big')[:, idx:idx + n].astype(np.int64)
  v = (bits * (1 << np.arange(n - 1, -1, -1))).sum(axis=1)
  return np.where(v >= 2 ** (n - 1), v - 2 ** n, v) if signed else v
VIDEO_START = {"1000088019": "08:19:21.22", "1000088020": "08:20:16.09", "1000088021": "08:20:39.57"}   # video clock, from end time - duration
OFFSET = -1.0   # comma = video - 1.0 s
segs = canmap.load(sorted(glob.glob(f'{LOGS}/00000125--*/rlog.zst'))); r = segs[0].route
wall = next(s.wall for s in segs if np.isfinite(s.wall))
frames = {a: canmap.route_frames(segs, r, (4, a)) for a in range(0x225, 0x22c)}
def at(t):
  out = []
  for a, (tm, mat) in frames.items():
    i = max(0, np.searchsorted(tm, t) - 1)
    for k, off in enumerate((12, 38)):
      rec = mat[i:i + 1, off:off + 26]
      d = field(rec, 7, 11)[0]
      if d > 0:
        out.append(f"{(a - 0x225) * 2 + k}:{d}")
  return out
rows = list(csv.DictReader(open(f'{LOGS}/video-dec3/cluster_annotations.csv')))
for row in rows:
  vid = row["file"].split("_")[0]; sec = int(row["second"]) if row["second"].isdigit() else int(row["file"].split("_")[1][:3])
  h, m, s_ = VIDEO_START[vid].split(":")
  base = datetime.datetime(2026, 12, 3, int(h), int(m), 0) + datetime.timedelta(seconds=float(s_) + (sec - 1) + 0.5 + OFFSET)
  epoch = (base + datetime.timedelta(hours=6)).replace(tzinfo=datetime.UTC).timestamp()
  t = epoch - wall
  print(f"{vid}_{sec:03d} conf={row['frame_conf']:<4} screen: {row['vehicles']:<70} | records: {' '.join(at(t))}")
