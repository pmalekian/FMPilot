"""Stock Highway Assist episodes in rlogs, on primary (buses 0/2) and the red panda's front-object network (4/6).

Fields (Frankie's Nov 17 research, existing DBC): 0x100 ACM_FeatureStatus (b2>>5)&7 (0 standby, 1 ACC, 2 Highway
Assist, 4 faulted), 0x110 ACM_EacEnabled (b1>>4)&3 and angle ((b2<<8|b3)>>1)*0.1-1638.4, 0x390 EPAS_EacStatus
(b4>>1)&7 (1 available, 2 active, 4 fault), EPAS_EacErrorCode b4>>4, measured angle ((b5<<6)|(b6>>2))*0.1-819.2.
usage: hwa.py <rlogs...>
"""
import datetime
import sys

sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
from fmlog import read

WATCH = {0x100, 0x110, 0x390}
UTC_OFFSET_H = -6


def decode(addr, d):
  if addr == 0x100:
    return {"feat": (d[2] >> 5) & 7}
  if addr == 0x110:
    return {"eac": (d[1] >> 4) & 3, "req": (((d[2] << 8) | d[3]) >> 1) * 0.1 - 1638.4}
  if addr == 0x390 and len(d) >= 7:
    return {"rack": (d[4] >> 1) & 7, "err": d[4] >> 4, "meas": ((d[5] << 6) | (d[6] >> 2)) * 0.1 - 819.2}
  return {}


rows = []   # (t, bus, addr, fields)
wall = None
enabled = []  # (t, op engaged)
for path in sys.argv[1:]:
  for e in read(path, keep={"can", "carControl", "clocks"}):
    t = e.logMonoTime / 1e9
    w = e.which()
    if w == "clocks" and e.clocks.wallTimeNanos > 0 and wall is None:
      wall = e.clocks.wallTimeNanos / 1e9 - t
    elif w == "carControl":
      enabled.append((t, bool(e.carControl.enabled)))
    elif w == "can":
      for c in e.can:
        if c.address in WATCH and c.src in (0, 2, 4, 6):
          rows.append((t, c.src, c.address, decode(c.address, bytes(c.dat))))


def local(t):
  if wall is None:
    return f"{t:.1f}"
  return (datetime.datetime.fromtimestamp(t + wall, datetime.UTC) + datetime.timedelta(hours=UTC_OFFSET_H)).strftime("%H:%M:%S")


def series(bus, addr, key):
  sel = [(t, f[key]) for t, b, a, f in rows if b == bus and a == addr and key in f]
  return (np.array([s[0] for s in sel]), np.array([s[1] for s in sel])) if sel else (np.array([]), np.array([]))


# Highway Assist episodes from primary's ACM side (bus 2)
t_feat, feat = series(2, 0x100, "feat")
print(f"{len(rows)} frames; primary 0x100 on bus 2: {len(t_feat)}; front-object 0x100 on bus 6: {len(series(6, 0x100, 'feat')[0])}, bus 4: {len(series(4, 0x100, 'feat')[0])}")
eps = []
start = None
for t, f in zip(t_feat, feat, strict=True):
  if f == 2 and start is None:
    start = t
  elif f != 2 and start is not None:
    eps.append((start, t))
    start = None
if start is not None:
  eps.append((start, t_feat[-1]))
eps = [e for e in eps if e[1] - e[0] > 1.0]
print(f"Highway Assist episodes (ACM_FeatureStatus 2 on primary, > 1 s): {len(eps)}")
vals, cnts = np.unique(feat, return_counts=True)
print("  feature states seen on primary:", dict(zip(vals.tolist(), cnts.tolist(), strict=True)))

t_en = np.array([x[0] for x in enabled]); en = np.array([x[1] for x in enabled])


def share(bus, addr, key, a, b, want):
  t, v = series(bus, addr, key)
  m = (t >= a) & (t <= b)
  return (np.mean(v[m] == want) * 100, m.sum()) if m.any() else (float('nan'), 0)


for a, b in eps:
  op = en[(t_en >= a) & (t_en <= b)]
  print(f"\n{local(a)} - {local(b)}  ({b - a:.0f} s)  openpilot engaged {100 * op.mean() if len(op) else float('nan'):.0f}% of it")
  for bus, name in ((2, "primary ACM side"), (0, "primary EPAS side"), (6, "front-object ACM side"), (4, "front-object EPAS side")):
    f2 = share(bus, 0x100, "feat", a, b, 2)
    e1 = share(bus, 0x110, "eac", a, b, 1)
    print(f"  bus {bus} {name:<23} 0x100 feat=2 {f2[0]:5.1f}% (n {f2[1]:5d})  0x110 eac=1 {e1[0]:5.1f}% (n {e1[1]:5d})")
  for bus, name in ((0, "primary"), (4, "front-object")):
    t, rack = series(bus, 0x390, "rack")
    _, err = series(bus, 0x390, "err")
    m = (t >= a) & (t <= b)
    if m.any():
      rv, rc = np.unique(rack[m], return_counts=True)
      ev = sorted(set(err[m].tolist()))
      print(f"  0x390 on bus {bus} ({name}): rack states {dict(zip(rv.tolist(), rc.tolist(), strict=True))}, error codes {ev}")
  tq, req = series(2, 0x110, "req")
  tm, meas = series(0, 0x390, "meas")
  m = (tq >= a) & (tq <= b)
  if m.any() and len(tm):
    mm = np.interp(tq[m], tm, meas)
    d = np.abs(req[m] - mm)
    print(f"  request {req[m].min():+.1f}..{req[m].max():+.1f} deg; |request - measured| median {np.median(d):.2f}, p95 {np.percentile(d, 95):.2f}, max {d.max():.2f}")

# anything faulty anywhere
for bus in (0, 4):
  t, err = series(bus, 0x390, "err")
  bad = err != 0
  if bad.any():
    first = t[bad][0]
    print(f"\nEPAS_EacErrorCode non-zero on bus {bus}: {bad.sum()} frames, codes {sorted(set(err[bad].tolist()))}, first at {local(first)}")
t, f = series(2, 0x100, "feat")
if (f == 4).any():
  print(f"ACM_FeatureStatus faulted (4) on primary: first at {local(t[f == 4][0])}, {np.sum(f == 4)} frames")
