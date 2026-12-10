"""FM Pilot Borrow a Missing Lane Line (fm_lane_borrow.py) with Blendful."""
from types import SimpleNamespace

import numpy as np

from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.modeld_v2 import fm_lane_borrow as flb
from openpilot.sunnypilot.modeld_v2.blendful import Blendful
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants

X = np.array(ModelConstants.X_IDXS)
WIDTH = 3.0          # the comma's lane
RIVIAN_SCALE = 1.125  # Rivian's lanes read ~12.5 % wider
RIVIAN_SHIFT = -0.25  # and its frame sits ~0.25 m left
V = 15.0


def frame(probs=(0.9, 0.9), center=0.0, k=0.0, width=WIDTH, stds=(0.1, 0.1)):
  road = k * X ** 2 / 2
  lines = np.zeros((1, 4, 33, 2))
  lane_stds = np.ones((1, 4, 33, 2))
  for i, off in enumerate((-1.5 * width, -width / 2, width / 2, 1.5 * width)):
    lines[0, i, :, 0] = road + center + off
  lane_stds[0, 1, :, 0], lane_stds[0, 2, :, 0] = stds
  lane_probs = np.zeros((1, 8))
  lane_probs[0, 3], lane_probs[0, 5] = probs
  path = np.zeros((1, 33, 3))
  path[0, :, 0] = X
  path[0, :, 1] = road
  return {'lane_lines': lines, 'lane_lines_stds': lane_stds, 'lane_lines_prob': lane_probs, 'plan': path}


def rivian(center=0.0, width=WIDTH * RIVIAN_SCALE, seen=(True, True), fresh=True, rng=50.0):
  c = center + RIVIAN_SHIFT
  return SimpleNamespace(rivianLanesFresh=fresh, rivianLeftSeen=seen[0], rivianRightSeen=seen[1],
                         rivianLeftOffset=c - width / 2, rivianRightOffset=c + width / 2,
                         rivianLeftRange=rng, rivianRightRange=rng)


def run(fb, seconds, mo=None, fm=None, v=V, suppress=False, fresh=True, enabled=True):
  out = None
  for _ in range(int(round(seconds / DT_MDL))):
    out = fb.update(mo if mo is not None else frame(), fm if fm is not None else rivian(), fresh, v, suppress, enabled)
  return out


def learned():
  fb = flb.FmLaneBorrow()
  run(fb, 3.0)
  return fb


class TestFmLaneBorrow:
  def test_learns_scale_and_offsets(self):
    fb = learned()
    assert abs(fb.width.x - WIDTH) < 1e-6
    assert abs(fb.ratio.x - 1 / RIVIAN_SCALE) < 1e-3
    assert fb.reason == flb.BOTH_SEEN and fb.weight == 0.0

  def test_borrowed_line_follows_the_shared_stripe_at_the_comma_width(self):
    fb = learned()
    k = 0.004  # a curve: the borrowed line takes the comma line's shape
    mo = frame(probs=(0.9, 0.1), k=k)
    out = run(fb, 2.0, mo=mo)
    assert fb.side == 1 and fb.reason == flb.BORROWING and fb.weight == 1.0
    right = out['lane_lines'][0, 2, :, 0]
    np.testing.assert_allclose(right, mo['lane_lines'][0, 1, :, 0] + WIDTH, atol=1e-3)
    assert abs(out['lane_lines_prob'][0, 5] - flb.BORROW_PROB) < 1e-6
    # the model's own output is never changed, and Blendful's gone tracker gets the model's probabilities
    assert mo['lane_lines_prob'][0, 5] == 0.1
    assert out['fm_raw_lane_lines_prob'] is mo['lane_lines_prob']

  def test_left_side_too(self):
    fb = learned()
    mo = frame(probs=(0.1, 0.9), center=0.3)
    out = run(fb, 2.0, mo=mo, fm=rivian(center=0.3))
    assert fb.side == -1 and fb.weight == 1.0
    np.testing.assert_allclose(out['lane_lines'][0, 1, :, 0], mo['lane_lines'][0, 2, :, 0] - WIDTH, atol=1e-3)

  def test_width_gate_rejects_a_farther_stripe(self):
    fb = learned()
    mo = frame(probs=(0.9, 0.1))
    out = run(fb, 2.0, mo=mo, fm=rivian(width=(WIDTH + 1.5) * RIVIAN_SCALE))  # Rivian took the next stripe out
    assert fb.reason == flb.WIDTH and fb.weight == 0.0 and out is mo
    fb = learned()
    out = run(fb, 2.0, mo=mo, fm=rivian(width=(WIDTH + flb.WIDTH_TOL - 0.05) * RIVIAN_SCALE))
    assert fb.weight == 1.0  # inside the tolerance

  def test_width_moving_is_a_split(self):
    fb = learned()
    mo = frame(probs=(0.9, 0.1))
    run(fb, 1.0, mo=mo)
    assert fb.weight > 0
    w = WIDTH
    for _ in range(10):  # the right stripe peels away 0.05 m a frame
      w += 0.05
      fb.update(mo, rivian(width=w * RIVIAN_SCALE), True, V, False)
    assert fb.reason in (flb.JUMP, flb.WIDTH)

  def test_shared_stripe_mismatch(self):
    fb = learned()
    fm = rivian()
    fm.rivianLeftOffset -= 0.5  # Rivian's left line is not where it usually is against the comma's left line
    fm.rivianRightOffset -= 0.5
    run(fb, 2.0, mo=frame(probs=(0.9, 0.1)), fm=fm)
    assert fb.reason == flb.SHIFT and fb.weight == 0.0

  def test_stale_or_missing_rivian(self):
    for kw, reason in (({'fresh': False}, flb.STALE), ({}, flb.RIVIAN_LINES)):
      fb = learned()
      fm = rivian(fresh=not kw) if kw else rivian(seen=(True, False))
      run(fb, 2.0, mo=frame(probs=(0.9, 0.1)), fm=fm)
      assert fb.reason == reason and fb.weight == 0.0
    fb = learned()
    run(fb, 2.0, mo=frame(probs=(0.9, 0.1)), fresh=False)  # fmCarState not alive
    assert fb.reason == flb.STALE
    fb = learned()
    run(fb, 2.0, mo=frame(probs=(0.9, 0.1)), fm=rivian(rng=10.0))  # the borrowed side seen too short
    assert fb.reason == flb.RIVIAN_LINES

  def test_no_recent_width(self):
    fb = learned()
    run(fb, flb.RECENT_S + 0.5, mo=frame(probs=(0.65, 0.65)))  # both lines only so-so: nothing learned
    run(fb, 1.0, mo=frame(probs=(0.9, 0.1)))
    assert fb.reason == flb.NO_RECENT and fb.weight == 0.0

  def test_both_comma_lines_gone(self):
    fb = learned()
    out = run(fb, 2.0, mo=(mo := frame(probs=(0.2, 0.1))))
    assert fb.reason == flb.NO_LINES and out is mo
    fb = learned()
    run(fb, 2.0, mo=frame(probs=(0.9, 0.1), stds=(0.6, 0.1)))  # the line it sees is too uncertain
    assert fb.reason == flb.NO_LINES

  def test_slow(self):
    fb = learned()
    run(fb, 2.0, mo=frame(probs=(0.9, 0.1)), v=flb.MIN_SPEED - 0.5)
    assert fb.reason == flb.SLOW and fb.weight == 0.0

  def test_fades_in_and_out_smoothly_and_is_brief(self):
    fb = learned()
    mo = frame(probs=(0.9, 0.1))
    ws = []
    for _ in range(int((flb.MAX_BORROW_S + flb.FADE_OUT_S + 1.0) / DT_MDL)):
      fb.update(mo, rivian(), True, V, False)
      ws.append(fb.weight)
    ws = np.array(ws)
    n_in = int(round(flb.FADE_IN_S / DT_MDL))
    assert np.all(np.diff(ws[:n_in]) >= 0) and ws[n_in - 1] == 1.0
    assert np.abs(np.diff(ws)).max() <= 1.5 * DT_MDL / flb.FADE_IN_S + 1e-9  # smoothstep peak slope 1.5
    assert ws[0] < 0.01  # starts gently
    on = np.where(ws > 0)[0]
    assert (on[-1] - on[0] + 1) * DT_MDL <= flb.MAX_BORROW_S + flb.FADE_OUT_S + 0.11
    assert ws[-1] == 0.0 and fb.reason == flb.CAPPED
    run(fb, 2.0, mo=mo)
    assert fb.weight == 0.0  # no second borrow in the same dropout
    run(fb, 0.5)  # the comma sees both lines again
    run(fb, 1.5, mo=mo)
    assert fb.weight > 0  # a new dropout borrows again

  def test_line_back_ends_it(self):
    fb = learned()
    run(fb, 1.5, mo=frame(probs=(0.9, 0.1)))
    assert fb.weight == 1.0
    run(fb, 0.1, mo=frame(probs=(0.9, 0.8)))
    assert fb.reason == flb.BOTH_SEEN and fb.weight < 1.0
    run(fb, flb.FADE_OUT_S, mo=frame(probs=(0.9, 0.8)))
    assert fb.weight == 0.0 and fb.side == 0

  def test_suppressed_at_once_and_held_off(self):
    fb = learned()
    mo = frame(probs=(0.9, 0.1))
    run(fb, 1.5, mo=mo)
    assert fb.weight == 1.0
    out = run(fb, DT_MDL, mo=mo, suppress=True)
    assert fb.weight == 0.0 and fb.reason == flb.SUPPRESSED and out is mo
    run(fb, flb.SUPPRESS_HOLD_S - 0.2, mo=mo)
    assert fb.weight == 0.0 and fb.reason == flb.SUPPRESSED

  def test_suppression_reads_the_turn_queue_guard_blanks(self):
    TD = custom.ModelDataV2SP.TurnDirection

    def dh(turn=TD.none, hold=False, lcs=log.LaneChangeState.off):
      return SimpleNamespace(fm_queue_hold=hold, lane_change_state=lcs, lane_turn_direction=TD.none,
                             lane_turn_controller=SimpleNamespace(get_turn_direction=lambda: turn))
    cs = SimpleNamespace(leftBlinker=False, rightBlinker=False)
    assert not flb.borrow_suppressed(cs, dh())
    # Queue Guard holding: DH.lane_turn_direction is blanked (none), the controller still has the turn
    assert flb.borrow_suppressed(cs, dh(turn=TD.turnLeft, hold=True))
    assert flb.borrow_suppressed(cs, dh(hold=True))
    assert flb.borrow_suppressed(cs, dh(turn=TD.turnRight))
    assert flb.borrow_suppressed(cs, dh(lcs=log.LaneChangeState.preLaneChange))
    assert flb.borrow_suppressed(SimpleNamespace(leftBlinker=True, rightBlinker=False), dh())

  def test_disabled_is_stock(self):
    fb = learned()
    mo = frame(probs=(0.9, 0.1))
    run(fb, 1.5, mo=mo)
    assert fb.weight > 0
    out = fb.update(mo, rivian(), True, V, False, enabled=False)
    assert out is mo and fb.weight == 0.0 and fb.side == 0


class TestBlendfulWithBorrow:
  def test_no_borrow_is_identical_blendful(self):
    base, other, fb = Blendful(), Blendful(), flb.FmLaneBorrow()
    rng = np.random.default_rng(0)
    for i in range(400):
      mo = frame(probs=(0.9, 0.9 if i < 200 else 0.1), center=0.3 * np.sin(i / 30), k=1e-4 * rng.standard_normal())
      a = base.update(mo, V, True, 0.0)
      b = other.update(fb.update(mo, rivian(center=0.3 * np.sin(i / 30)), True, V, False, enabled=False), V, True, 0.0)
      assert a == b

  def test_keeps_centering_through_a_short_dropout(self):
    base, bor, fb = Blendful(), Blendful(), flb.FmLaneBorrow()
    for i in range(int(8 / DT_MDL)):
      dropout = 5.0 <= i * DT_MDL < 6.5
      mo = frame(probs=(0.9, 0.05 if dropout else 0.9), center=0.4)  # the truck sits 0.4 m left of center
      base.update(mo, V, True, 0.0)
      bor.update(fb.update(mo, rivian(center=0.4), True, V, False), V, True, 0.0)
      if dropout and i * DT_MDL > 6.0:
        assert bor.trust > 0.8 > base.trust
        assert bor.curvature > base.curvature
    assert not np.isnan(bor.curvature)

  def test_long_dropout_hands_over_to_the_lone_line(self):
    bor, fb = Blendful(), flb.FmLaneBorrow()
    for i in range(int(12 / DT_MDL)):
      dropout = i * DT_MDL >= 3.0
      mo = frame(probs=(0.9, 0.05 if dropout else 0.9), center=0.4)
      bor.update(fb.update(mo, rivian(center=0.4), True, V, False), V, True, 0.0)
    # the borrow ended (capped) and Blendful's gone tracker read the model's own probability throughout
    assert fb.weight == 0.0 and fb.reason == flb.CAPPED
    assert bor.line_gone.x[1] > 0.8
    assert bor.trust > 0.3  # centering on the lone line, not laneless
    # the lane width wasn't learned from the borrowed line
    assert abs(bor.lane_width.x - WIDTH) < 0.05


class TestBlendPair:
  def test_alt_failure_never_stops_the_main(self):
    main, ref = Blendful(), Blendful()

    class Broken(Blendful):
      def update(self, *a, **k):
        raise ValueError("boom")
    mo = frame(center=0.4)
    for _ in range(40):
      out = flb.blend_pair(main, Broken(), mo, mo, V, True, True, 0.0)
      assert out == ref.update(mo, V, True, 0.0)

  def test_alt_runs_on_its_own_input(self):
    main, alt, fb = Blendful(), Blendful(), flb.FmLaneBorrow()
    run(fb, 3.0)
    for _ in range(60):
      mo = frame(probs=(0.9, 0.05), center=0.4)
      b = fb.update(mo, rivian(center=0.4), True, V, False)
      flb.blend_pair(main, alt, mo, b, V, True, True, 0.0)
    assert alt.trust > main.trust  # the alt (logged) saw the borrowed line, the main (driving) did not
