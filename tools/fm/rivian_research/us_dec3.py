"""Dec 3 ultrasonic laser readings (Frankie, sensor codes FDS..RPS) vs park-assist 0x636-0x639, routes 0000012a-00000133.

The comma went offroad between batches, so most readings fall after their route ended. Each batch's truck position is
taken from the parked stretch (P/R, 0 m/s, before Frankie walked around it) in PARKED; times there are comma clock CST.
Frankie's body blanking each sensor as he held the laser to it (value 255 at the reading time) gave the order along the
bumper; the parked distances confirm it. Prints laser vs field for every reading with the map in SENSOR.
Usage (from tools/fm): python -I rivian_research/us_dec3.py
"""
import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap

READINGS = [  # (batch, code, laser m, phone time CST)
  (1, 'FPS', 1.238, '09:56:38'), (1, 'RPS', 1.340, '09:56:50'),
  (2, 'FPC', 0.258, '09:59:30'), (2, 'RPS', 1.415, '10:00:07'), (2, 'RPC', 1.241, '10:00:23'),
  (2, 'RPM', 1.185, '10:00:34'), (2, 'RDM', 1.207, '10:00:42'), (2, 'RDC', 1.303, '10:00:49'),
  (2, 'RDS', 2.912, '10:01:06'), (2, 'FDC', 2.711, '10:01:35'),
  (3, 'RPC', 0.519, '10:02:41'), (3, 'RPM', 0.458, '10:02:48'), (3, 'RDM', 0.473, '10:02:55'),
  (3, 'RDC', 0.561, '10:03:01'), (3, 'RDS', 2.230, '10:03:12'), (3, 'RPS', 1.468, '10:03:23'),
  (4, 'FDC', 1.652, '10:05:20'), (4, 'FDM', 1.277, '10:05:24'), (4, 'FPM', 1.281, '10:05:28'),
  (4, 'FPC', 1.722, '10:05:32'), (4, 'FPS', 1.462, '10:05:48'), (4, 'RPS', 1.671, '10:07:20'),
  (4, 'RDS', 1.644, '10:07:46'),
  (5, 'FDS', 2.382, '10:09:35'), (5, 'FDC', 0.886, '10:09:39'), (5, 'FDM', 0.655, '10:09:45'),
  (5, 'FPM', 0.658, '10:09:49'), (5, 'FPC', 0.928, '10:09:54'), (5, 'FPS', 1.457, '10:09:59'),
]
PARKED = {1: ('09:56:12', '09:56:18'), 2: ('09:58:54', '09:59:22'), 3: ('10:01:53', '10:02:21'),
          4: ('10:04:39', '10:04:51'), 5: ('10:09:15', '10:09:19')}
SENSOR = {'RDM': (0x636, 2), 'RDC': (0x636, 4), 'RDS': (0x636, 6), 'RPS': (0x637, 2), 'RPC': (0x637, 4), 'RPM': (0x637, 6),
          'FPM': (0x638, 2), 'FPC': (0x638, 4), 'FPS': (0x638, 6), 'FDS': (0x639, 2), 'FDC': (0x639, 4), 'FDM': (0x639, 6)}


def main():
  logs = sorted(glob.glob(f'{LOGS}/0000012[ef]--*/rlog.zst') + glob.glob(f'{LOGS}/0000013[0-3]--*/rlog.zst'))
  segs = canmap.load(logs)
  print("batch code field   laser   field (m)  diff")
  for batch, code, laser, _ in READINGS:
    a, b = SENSOR[code]
    seg, t0 = canmap.local_to_mono(segs, PARKED[batch][0], -6)
    _, t1 = canmap.local_to_mono(segs, PARKED[batch][1], -6)
    tm, mat = canmap.route_frames(segs, seg.route, (5, a))
    x = mat[(tm >= t0) & (tm <= t1), b]
    raw = float(np.median(x))
    m = raw * 0.02 if raw < 255 else float('nan')
    print(f"  {batch}   {code}  {a:x}[{b}]  {laser:5.3f}   {raw:3.0f} {m:5.2f}  {m - laser:+5.2f}")


if __name__ == '__main__':
  main()
