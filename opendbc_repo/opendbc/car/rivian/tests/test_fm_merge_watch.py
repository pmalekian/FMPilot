"""FM Pilot Merge Watch (fm_merge_watch.py): a car close ahead drifting into the lane, from the camera object list."""
import unittest

from opendbc.car.rivian.fm_merge_watch import MergeWatch, HOLD, RELEASE

DT = 0.05
# route 00000138--9821070a6f --34 +16.0..+21.0 s (Dec 3, 17:01:04-09), the merging car, decoded per 0.25 s:
# (distance m, lateral m positive right, speed m/s, lateral speed m/s positive right)
MERGE = [(3.6, -3.35, 6.2, 0.15), (3.9, -3.3, 5.8, 0.15), (4.0, -3.2, 5.3, 0.15), (4.0, -3.15, 4.8, 0.15),
         (4.0, -3.05, 4.5, 0.2), (3.9, -3.0, 4.2, 0.25), (3.9, -2.95, 4.1, 0.3), (3.8, -2.9, 4.0, 0.3),
         (3.7, -2.85, 4.0, 0.3), (3.5, -2.8, 3.8, 0.25), (3.3, -2.7, 3.8, 0.25), (3.1, -2.65, 3.6, 0.25),
         (2.9, -2.6, 3.6, 0.25), (2.7, -2.55, 3.6, 0.25), (2.6, -2.5, 3.6, 0.2), (2.3, -2.4, 3.6, 0.3),
         (2.3, -2.35, 3.8, 0.25), (2.1, -2.3, 3.8, 0.3)]
LEAD = (10.5, -0.4, 4.5, 0.0)  # the car ahead in the lane


def run(mw, frames, v_ego=4.4, steer=0.0):
  out = []
  for objs in frames:
    for _ in range(5):  # 0.25 s per sample at 20 Hz
      out.append(mw.update(objs, v_ego, steer, DT))
  return out


class TestMergeWatch(unittest.TestCase):
  def test_the_dec3_merge_fires_before_the_brake(self):
    out = run(MergeWatch(), [[LEAD, o] for o in MERGE])
    first = out.index(True) * DT
    # Frankie braked at +20.0 s, 4.0 s into these samples; the drift is >= 0.2 m/s from +17.0 s (1.0 s in)
    self.assertLess(first, 3.5)
    self.assertGreaterEqual(first, 1.0 + HOLD - 0.06)

  def test_parked_cars_posts_and_turns_never(self):
    parked = [[LEAD, (d, y, 0.0, vy)] for d, y, _, vy in MERGE]
    self.assertFalse(any(run(MergeWatch(), parked)))
    self.assertFalse(any(run(MergeWatch(), [[LEAD, o] for o in MERGE], steer=45.0)))

  def test_not_above_20_mph_nor_drifting_away_nor_in_lane(self):
    self.assertFalse(any(run(MergeWatch(), [[LEAD, o] for o in MERGE], v_ego=9.5)))  # 21 mph
    away = [[LEAD, (d, y, v, -vy)] for d, y, v, vy in MERGE]
    self.assertFalse(any(run(MergeWatch(), away)))
    self.assertFalse(any(run(MergeWatch(), [[LEAD]] * 20)))

  def test_brief_drift_does_not_fire_and_it_lets_go(self):
    brief = [[LEAD, (3.5, -2.8, 4.0, 0.3)]] * 3 + [[LEAD, (3.5, -2.8, 4.0, 0.0)]] * 10
    self.assertFalse(any(run(MergeWatch(), brief)))
    mw = MergeWatch()
    run(mw, [[LEAD, (3.5, -2.8, 4.0, 0.3)]] * 8)
    self.assertTrue(mw.active)
    self.assertEqual(mw.side, -1)
    out = run(mw, [[LEAD]] * 4)
    self.assertFalse(out[-1])
    self.assertTrue(any(out[:int(RELEASE / DT) - 1]))  # held for RELEASE first


if __name__ == "__main__":
  unittest.main()
