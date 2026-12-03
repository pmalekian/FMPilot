import sys
import glob
import datetime
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap
route, on_hms, dur, tol = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
segs = canmap.load(sorted(glob.glob(f'{LOGS}/{route}--*/rlog.zst')))
r = segs[0].route; wall = next(s.wall for s in segs if np.isfinite(s.wall))
loc = lambda t: (datetime.datetime.fromtimestamp(t + wall, datetime.UTC) - datetime.timedelta(hours=6)).strftime("%H:%M:%S.%f")[:-4]
h, m, s_ = on_hms.split(":"); _, t_on = canmap.local_to_mono(segs, f"{h}:{m}:{int(float(s_))}", -6); t_on += float(s_) % 1
hits = []
for key in sorted({k for s in segs for k in s.msgs}):
  t, mat = canmap.route_frames(segs, r, key)
  if len(t) < 50: continue
  body = mat.copy(); body[:, :2] = 0
  if body.shape[1] > 12: body[:, 2:12] = 0
  for b in range(body.shape[1]):
    for bit in range(8):
      x = (body[:, b] >> bit) & 1
      ch = np.nonzero(np.diff(x))[0]
      if not 1 <= len(ch) <= 10: continue
      tc = t[ch + 1]
      for i in range(len(ch) - 1):
        if abs(tc[i] - t_on) <= tol and 0.65 * dur <= tc[i + 1] - tc[i] <= 1.45 * dur:
          hits.append((abs(tc[i] - t_on), key, b, bit, len(ch), loc(tc[i]), tc[i + 1] - tc[i], int(x[ch[i] + 1])))
hits.sort()
print(f"pulses near {on_hms} lasting about {dur} s (bits with at most 10 changes in the route): {len(hits)}")
for d, (bus, addr), b, bit, n, when, length, val in hits[:25]:
  print(f"  bus {bus} 0x{addr:x} byte {b} bit {bit} -> {val} at {when} for {length:.2f} s  ({n} changes in route)")
