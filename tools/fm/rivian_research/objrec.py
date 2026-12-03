"""Front-object 0x225-0x22b object records (14 x 26 bytes) paired with Mando radar tracks (HS 0x500-0x51f) by distance.

Decoded (Dec 3 drives, see FM_PILOT_HANDOFF.md), Motorola bit numbers within the 26-byte record (MSB-first stream):
  distance  u11 from bit 7   x 0.0519 - 0.29 m   (vs openpilot's radar lead, slot 0)
  lateral   s9  from bit 25  x 0.05 m, positive right   (r -0.96 vs radar yRel)
  speed     s10 from bit 48  x 0.05 + 2.55 m/s over ground  (r 0.999 vs radar vRel + vEgo; signed: stopped leads read
            raw -48 = 0.15 m/s; found by the Angle Turn Features session, checked here)
  bits 88-99, 102-113, 166-177 track the object's bearing (r -0.84 to -0.88), maybe its edge angles
  lateral velocity s9 from bit 59, ~0.05 m/s per step, zero at raw ~-12, positive right (r 0.80); no heading field

Record distance = u11 Motorola from record bit 7, 0.0519 m/step - 0.29 m (the Dec 3 0.045 was wrong). Each record is paired with the one valid radar track
(LRR or SRR+LRR, as openpilot uses, moving >= 3 m/s over ground) within 1.5 m with no other moving track within
4 m and that stays paired for >= 0.5 s, then every bit field of the record
is correlated with the track's lateral position (yRel, positive left), relative speed and distance.
Usage (from tools/fm): python -I rivian_research/objrec.py [route ...]   (default: the Dec 3 drives 00000123-00000129)
"""
import sys
import glob
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
import numpy as np
import canmap

DIST_SCALE = 0.0519   # m/step, minus DIST_OFFSET: fit of slot 0 vs openpilot's radar lead (Dec 3, 32k samples)
DIST_OFFSET = 0.29


def decode(r):
  """distance m, lateral m (positive right), speed over ground m/s for records r (N x 26)."""
  return (field(r, 7, 11) * DIST_SCALE - DIST_OFFSET, field(r, 25, 9, True) * 0.05, field(r, 48, 10, True) * 0.05 + 2.55)
MOVING = 3.0     # m/s over ground: radar tracks slower than this are roadside clutter for pairing purposes
MIN_RUN = 10     # grid samples (~0.5 s)


def field(mat, idx, n, signed=False):
  bits = np.unpackbits(mat, axis=1, bitorder='big')[:, idx:idx + n].astype(np.int64)
  v = (bits * (1 << np.arange(n - 1, -1, -1))).sum(axis=1)
  return np.where(v >= 2 ** (n - 1), v - 2 ** n, v) if signed else v


def radar(s):
  D, Y, V = [], [], []
  for a in range(0x500, 0x520):
    if (1, a) not in s.msgs:
      continue
    m, ok = canmap.sampled(s, (1, a))
    valid = ok & np.isin(field(m, 24, 3), [1, 2, 3, 4, 7]) & np.isin(field(m, 48, 2), [2, 3])
    az = np.radians(field(m, 27, 10, True) * 0.1)
    dist = field(m, 37, 11) * 0.1
    D.append(np.where(valid, np.cos(az) * dist, np.nan))
    Y.append(np.where(valid, -np.sin(az) * dist, np.nan))
    V.append(np.where(valid, field(m, 50, 14, True) * 0.01, np.nan))
  return np.array(D), np.array(Y), np.array(V)


def records(s):
  """(slot, record bytes N x 26, ok) for each of the 14 slots."""
  for a in range(0x225, 0x22c):
    if (4, a) not in s.msgs:
      continue
    m, ok = canmap.sampled(s, (4, a))
    for k, off in enumerate((12, 38)):
      yield (a - 0x225) * 2 + k, m[:, off:off + 26], ok


def paired(segs):
  R, refs, slots = [], {"trackY": [], "trackV": [], "trackD": [], "absY": []}, []
  for s in segs:
    if (1, 0x500) not in s.msgs or (4, 0x225) not in s.msgs:
      continue
    D, Y, V = radar(s)
    for slot, r, ok in records(s):
      d = field(r, 7, 11) * DIST_SCALE - DIST_OFFSET
      keep = ok & (d > 1)
      vego = np.nan_to_num(s.ref["vEgo"])
      diff = np.abs(D - d[None, :])
      diff[~np.isfinite(diff) | ~(np.abs(V + vego[None, :]) > MOVING)] = np.inf   # moving tracks only
      j = np.argmin(diff, axis=0)
      cols = np.arange(D.shape[1])
      good = keep & (diff[j, cols] < 1.5) & ((diff < 4.0).sum(axis=0) == 1)
      # keep only pairings that hold (same slot, same track) for MIN_RUN consecutive samples
      lab = np.where(good, j, -1)
      run_id = np.concatenate([[0], np.cumsum(lab[1:] != lab[:-1])])
      run_len = np.bincount(run_id)[run_id]
      good &= run_len >= MIN_RUN
      c = np.nonzero(good)[0]
      R.append(r[c])
      refs["trackY"].append(Y[j[c], c]); refs["trackV"].append(V[j[c], c]); refs["trackD"].append(D[j[c], c])
      refs["absY"].append(np.abs(Y[j[c], c]))
      slots.append(np.full(len(c), slot))
  return np.vstack(R), {k: np.concatenate(v) for k, v in refs.items()}, np.concatenate(slots)


def main():
  routes = sys.argv[1:] or [f"0000012{c}" for c in "3456789"]
  segs = canmap.load(sorted(sum((glob.glob(f'{LOGS}/{r}--*/rlog.zst') for r in routes), [])))
  R, refs, slots = paired(segs)
  print(f"{len(R)} record samples paired; per slot {np.bincount(slots, minlength=14).tolist()}")
  print(f"track |y| median {np.median(refs['absY']):.2f} m, p90 {np.percentile(refs['absY'], 90):.2f}; "
        f"vRel median {np.median(refs['trackV']):.2f}, p10/p90 {np.percentile(refs['trackV'], 10):.2f}/{np.percentile(refs['trackV'], 90):.2f}")
  _, found = canmap.bitsearch_one(((4, 0), R, np.ones(len(R), bool), refs, 3))
  best = {}
  for a, r, name, order, sign, start, w, n in found:
    best.setdefault(name, []).append((round(r, 3), f"{sign}{w}", order[:3], start))
  for k, v in best.items():
    v.sort(key=lambda x: -abs(x[0]))
    print(k, v[:6])


if __name__ == '__main__':
  main()
