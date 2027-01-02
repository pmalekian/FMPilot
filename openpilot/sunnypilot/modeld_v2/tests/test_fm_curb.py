"""FM_BlendfulRightCurb and FM_BlendfulCenterLine: the math on made-up roads, and both through modeld_v2's main loop."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.fm_tests import modeld_bench
from openpilot.sunnypilot.modeld_v2.blendful import Blendful
from openpilot.sunnypilot.modeld_v2.fm_curb import CENTER_LINE_DISTANCE, CURB_DISTANCE, PASSED, SomethingParked, clamp_distance, standing_still
from openpilot.sunnypilot.modeld_v2.tests.test_blendful import X, frame


@pytest.fixture(autouse=True)
def own_params():
  with OpenpilotPrefix():
    yield


def road(curb=2.6, std=0.3, probs=(0.05, 0.05), line=-1.4, plan=0.0, k=0.0, heading=0.0):
  """curb, line: m to the right of the truck now. plan: m to the right the model goes within 10 m. heading: rad to the right of the road."""
  x = frame(probs=probs, plan=plan, k=k)
  bend = k * X ** 2 / 2 - heading * X
  x['lane_lines'][0, 1, :, 0], x['lane_lines'][0, 2, :, 0] = line + bend, line + 3.5 + bend
  edges, stds = np.zeros((1, 2, 33, 2)), np.ones((1, 2, 33, 2))
  edges[0, 1, :, 0], stds[0, 1, :, 0] = curb + bend, std
  return {**x, 'road_edges': edges, 'road_edges_stds': stds}


def make(curb=2.0, line=None, min_speed=0.6):
  b = Blendful(min_speed=min_speed)
  b.set_curb(line, curb)
  return b


def run(b, seconds, v=10.0, active=True, turning=False, k=0.0, **kw):
  f = lambda x, t: x(t) if callable(x) else x  # noqa: E731
  times = np.arange(round(seconds / DT_MDL)) * DT_MDL
  return np.array([b.update(road(k=k, **{a: f(c, t) for a, c in kw.items()}), v, active, k, turning=turning) for t in times]) * max(v, 1.0) ** 2


def jerk(push):
  return np.abs(np.diff(push)).max() / DT_MDL


def test_off_changes_nothing():
  rng = np.random.default_rng(1)
  a, b = Blendful(min_speed=0.6), make(curb=None)
  for _ in range(600):
    x = road(curb=rng.uniform(1, 5), probs=rng.choice([0.05, 0.9], 2), line=rng.uniform(-2, -1), plan=rng.uniform(-.5, .5))
    assert a.update(x, 9.0, True, 0.001) == b.update(x, 9.0, True, 0.001) and a.trust == b.trust


@pytest.mark.parametrize('v', [4.0, 8.0, 12.0])
def test_keeps_right_without_lines(v):
  b = make()
  push = run(b, 12, v)
  assert b.right_curb.trust == 1.0 and push[-1] > 0.05 and push.min() >= 0.0 and jerk(push) <= 0.5 + 1e-6
  assert b.right_curb.now == pytest.approx(2.6)


@pytest.mark.parametrize('case', [{'curb': 2.0}, {'curb': 1.5}, {'std': 1.2}, {'curb': 5.8}, {'curb': 3.8}, {'probs': (0.9, 0.9)}, {'k': 0.05}, {'v': 19.0}])
def test_stays_out(case):
  """At or right of the distance, no sure curb, a curb too far away, the model's right line leaves room for something, lines, a corner, too fast."""
  b, plain = make(), Blendful(min_speed=0.6)
  assert np.abs(run(b, 12, **case) - run(plain, 12, **case)).max() < 1e-3


def in_bend(k, curb, edge_k=None, v=8.0):
  """The model steers k, the curb bends edge_k (None: the same) and is `curb` m away. -> 1/m the curb rule adds"""
  b, plain = make(), Blendful(min_speed=0.6)
  for _ in range(160):
    x = road(k=k if edge_k is None else edge_k, curb=curb, line=curb - 4.0)
    x['plan'][0, :, 1] = k * X ** 2 / 2
    added = b.update(x, v, True, k) - plain.update(x, v, True, k)
  assert b.right_curb.trust == 1.0
  return added


@pytest.mark.parametrize('k', [0.01, 0.02])
def test_right_bends_count(k):
  """The middle of a 6.4 m street, 3.0 m from the curb, the model parallel to it."""
  assert in_bend(k, 3.0) * 8.0 ** 2 > 0.1


@pytest.mark.parametrize('k', [-0.008, -0.014, -0.025])
def test_left_bends_count_from_3_m_and_only_a_little(k):
  assert abs(in_bend(k, 2.9)) < 2e-4
  assert 0.1 * -k < in_bend(k, 3.8) <= 0.15 * -k + 2e-4


def test_a_slight_left_bend_is_a_straight():
  assert in_bend(-0.002, 2.8) == pytest.approx(in_bend(0.0, 2.8), rel=0.25) and in_bend(0.0, 2.8) > 1e-3


@pytest.mark.parametrize('edge_k', [-0.003, 0.0, 0.006])
def test_a_fork(edge_k):
  """Jan 1, 64--2 +20: the model follows the road to the left, the right edge goes off into a cul-de-sac."""
  assert abs(in_bend(-0.018, 3.8, edge_k)) < 3e-4


@pytest.mark.parametrize('bend,curb', [(0.0, 3.0), (-0.01, 3.8)])
def test_never_toward_the_curb_while_the_model_steers_away(bend, curb):
  """The plan turns 4e-3 1/m more to the left than the curb: what goes out is at most parallel to the curb."""
  b, plain, asked = make(), Blendful(min_speed=0.6), bend - 4e-3
  for _ in range(160):
    x = road(k=bend, curb=curb, line=curb - 4.0)
    x['plan'][0, :, 1] = asked * X ** 2 / 2
    added = b.update(x, 8.0, True, asked) - plain.update(x, 8.0, True, asked)  # without what the faint lines do anyway
  assert b.right_curb.trust == 1.0 and 0.0 < added and asked + added <= bend + 2e-4


@pytest.mark.parametrize('v', [5.0, 10.0, 15.0])
@pytest.mark.parametrize('home', [2.4, 2.8])
def test_the_truck_settles_near_the_distance(v, home):
  """A truck whose model steers back to `home` m from the curb, 0.3 s of steering delay. It ends up between there and 2.0, no closer."""
  b, y, heading, k, sent = make(), home, 0.0, 0.0, [0.0] * 6
  path = []
  for _ in range(round(40 / DT_MDL)):
    look = max(1.5 * v, 10.0)
    back = (y - home) * (1 - np.exp(-X / 30))  # the model's plan, m to the right
    plan_k = 2 * (np.interp(look, X, back) - heading * look) / look ** 2
    x = road(curb=y, heading=heading)
    x['plan'][0, :, 1] = back - heading * X
    sent.append(plan_k + b.update(x, v, True, plan_k))
    k += (sent[-6] - k) * 0.3
    heading += v * k * DT_MDL
    y -= v * heading * DT_MDL
    path.append(y)
  path = np.array(path)
  assert path.min() > 1.85 and 1.9 < path[-1] < home - 0.25 * (home - 2.0) and np.ptp(path[-200:]) < 0.05, (path.min(), path[-1])


def drive_past(ahead, y, seconds=12.0, v=8.0, **kw):
  """Something standing `ahead` m in front and `y` m to the right at the start. -> push, and how far it still is, per frame."""
  b = make()
  run(b, 6, v=v, **kw)
  push, distance = [], []
  for i in range(round(seconds / DT_MDL)):
    d = ahead - v * i * DT_MDL
    push.append(b.update(road(**kw), v, True, 0.0, standing=[(d, y)] if d > 2 else []) * v ** 2)
    distance.append(d)
  return np.array(push), np.array(distance), b


def test_no_push_from_35_m_before_a_parked_car_until_it_is_passed():
  push, d, _ = drive_past(50.0, 1.9)
  assert push[d > 36].min() > 0.05  # not seen yet
  # the faint lines' own pull is 0.03. The rest is gone 3 s before the car
  assert push[(d < 24) & (d > -PASSED + 1)].max() < 0.08 and push[(d < 20) & (d > -PASSED + 1)].max() < 0.05
  assert push[d < -PASSED - 2.5 * 8.0].min() > 0.05  # and back soon after
  assert jerk(push) <= 0.7 + 1e-6  # without a jerk


@pytest.mark.parametrize('y', [2.5, 3.5, -1.5], ids=['mailbox', 'garden', 'parked on the left'])
def test_what_stands_elsewhere_does_not_count(y):
  push, _, b = drive_past(50.0, y)
  assert push.min() > 0.05 and not b.right_curb.is_parked


def test_a_car_only_the_model_sees():
  p, x, lead = SomethingParked(), road(), np.zeros((1, 3, 6, 4))
  lead[0, 0, 0, :2] = 30.0, 1.9
  seen = {**x, 'lead': lead, 'lead_prob': np.array([[0.5, 0.0, 0.0]])}
  path, edge = np.zeros(33), x['road_edges'][0, 1, :, 0]
  assert [p.update([], seen, X, 8.0, path, edge) for _ in range(4)][-1]
  lead[0, 0, 0, 1] = 0.3  # one ahead in our own path isn't parked at the curb
  p = SomethingParked()
  assert not any(p.update([], seen, X, 8.0, path, edge) for _ in range(20))


@pytest.mark.parametrize('bend,parked', [(0.0, True), (0.004, True), (-0.004, True), (-0.008, False), (-0.02, False)])
def test_where_the_curb_comes_across_nothing_is_parked(bend, parked):
  """A left bend or a junction: what the radar sees 30 m ahead, short of a curb that has come over 2 m to the left, is not at the curb."""
  p, curb = SomethingParked(), 2.4 + bend * X ** 2 / 2
  for _ in range(5):
    seen = p.update([(30.0, float(np.interp(30.0, X, curb)) - 1.0)], {}, X, 8.0, bend * X ** 2 / 2, curb)
  assert seen == parked
  p = SomethingParked()  # nor with a wide street between the path and the curb
  assert not any(p.update([(25.0, 5.0)], {}, X, 8.0, np.zeros(33), np.full(33, 5.9)) for _ in range(5))


def passing(curb, toward=5e-3, seconds=2.0, v=9.5):
  """Beside something parked, parallel to the curb at `curb` m, the model steers to the curb by `toward`. -> what is added, 1/m"""
  b = make()
  b.lane_width.x = 3.3
  for i in range(round(seconds / DT_MDL)):
    x = road(curb=curb, line=curb - 4.0)
    x['plan'][0, :, 1] = toward * X ** 2 / 2
    added = b.update(x, v, True, toward, standing=[(20.0 - v * i * DT_MDL, curb - 1.0)] if 20.0 - v * i * DT_MDL > 3 else [])
  return added, b


def test_no_early_return_beside_a_parked_car():
  added, b = passing(3.5)
  assert b.right_curb.is_parked and -5e-3 - 2e-4 <= added < -3.5e-3  # about parallel, never away from the curb
  assert passing(3.5, toward=0.0)[0] > -1e-3 and passing(3.5, toward=-3e-3)[0] > -1e-3  # nothing to hold back


def test_well_clear_of_it_the_model_may_come_back():
  assert passing(4.6, toward=2e-3)[0] > -5e-4


def test_standing_still():
  point = lambda d, y, v: SimpleNamespace(dRel=d, yRel=y, vRel=v)  # noqa: E731
  assert standing_still([point(20, -2, -8.0), point(20, 2, -8.0), point(20, -2, 0.0), point(20, -2, -12.0)], 8.0) == [(21.5, 2), (21.5, -2)]


@pytest.mark.parametrize('curb', [1.6, 3.6])
def test_a_curb_that_jumps_is_not_followed(curb):
  """Closer: lets go. Further (a side street): goes on for a second, then fades. Neither adds to the push."""
  b = make()
  before = run(b, 10, v=8.0)[-1]
  during = run(b, 0.9, v=8.0, curb=curb)
  assert during.max() <= before + 1e-3
  assert b.right_curb.trust < 0.2 if curb < 2.6 else b.right_curb.trust == 1.0
  rest = run(b, 4, v=8.0, curb=curb, std=1.5)
  assert rest[-1] < 0.1 * before and jerk(np.r_[before, during, rest]) <= 2.0 + 1e-6


def test_a_curb_that_ends_fades_gently():
  b = make()
  before = run(b, 10)
  gone = run(b, 5, std=2.0)
  hold = round(0.9 / DT_MDL)
  assert np.abs(gone[:hold] - before[-1]).max() < 1e-3 and gone[-1] < 0.1 * before[-1] and jerk(np.r_[before, gone]) <= 0.5 + 1e-6


def test_lines_take_over_gently():
  b = make()
  before = run(b, 10)
  lines = run(b, 10, probs=(0.9, 0.9), line=-1.75)
  assert b.right_curb.trust == 0.0 and b.trust > 0.8 and abs(lines[-1]) < 0.02 and jerk(np.r_[before, lines]) <= 0.5 + 1e-6


@pytest.mark.parametrize('kw', [{'turning': True}, {'active': False}])
def test_a_turn_ends_it_at_once(kw):
  b = make()
  before = run(b, 10)
  run(b, 0.05, **kw)
  assert b.right_curb.trust == 0.0
  assert run(b, 3, **kw)[-1] < 0.1 * before[-1]


# --- the center line
LINE = {'probs': (0.95, 0.02), 'line': -1.4}


def test_center_line_moves_away_up_to_the_curbs_limit():
  # Blendful starts from a 3.6 m lane: 1.8 m is what it does anyway
  wide, plain = make(None, 2.2), Blendful(min_speed=0.6)
  push, before = run(wide, 15, curb=3.4, **LINE), run(plain, 15, curb=3.4, **LINE)
  assert wide.center_line.extra == pytest.approx(2.2 - 1.8, abs=0.01)
  assert push[-1] > before[-1] + 0.05 and jerk(push) <= 0.5 + 1e-6
  # an ordinary lane: 1.4 + 1.9 m, so 1.8 m from the curb is 1.5 m from the line, less than half of Blendful's usual lane
  normal, plain = make(None, 1.8), Blendful(min_speed=0.6)
  assert np.abs(run(normal, 15, curb=1.9, **LINE) - run(plain, 15, curb=1.9, **LINE)).max() < 1e-6


def remembered(line, width=2.8):
  b = make(None, line)
  run(b, 15, probs=(0.95, 0.95), line=-width / 2)
  b.lane_width.x = width
  return b


def test_center_line_after_a_narrow_lane():
  """Dec 30, 57--4: 2.85 m remembered from the last marked lane held the truck 1.4 m from the line, with the curb at 3.5 m."""
  on, off = remembered(1.8, 2.85), remembered(None, 2.85)
  a, b = run(on, 15, curb=3.5, probs=(0.95, 0.02), line=-1.4), run(off, 15, curb=3.5, probs=(0.95, 0.02), line=-1.4)
  assert on.center_line.extra == pytest.approx(1.8 - 2.85 / 2, abs=0.02) and a[-1] > 0.05 and abs(b[-1]) < 0.02
  assert not on.going_around and jerk(a) <= 0.5 + 1e-6


def test_center_line_never_pulls_toward_the_line():
  b = remembered(1.8)
  push = run(b, 15, curb=3.0, probs=(0.95, 0.02), line=-2.2)
  assert push[-40:].min() >= -1e-6


def test_center_line_without_a_curb_is_as_before():
  a, b = remembered(1.8), remembered(None)
  kw = {'std': 2.0, 'probs': (0.95, 0.02), 'line': -1.4}
  assert np.array_equal(run(a, 8, **kw), run(b, 8, **kw))


@pytest.mark.parametrize('stored,limits,used', [(1.0, CURB_DISTANCE, 1.6), (9.0, CURB_DISTANCE, 2.8), (2.2, CURB_DISTANCE, 2.2), ('x', CURB_DISTANCE, 2.0),
                                                (float('nan'), CENTER_LINE_DISTANCE, 1.8), (None, CENTER_LINE_DISTANCE, 1.8), (3.0, CENTER_LINE_DISTANCE, 2.4)])
def test_distances_are_kept_in_range(stored, limits, used):
  assert clamp_distance(stored, limits) == used


# --- through modeld_v2's main loop
ON = {'Blendful': True, 'FM_BlendfulMinSpeed': 0.6, 'FM_AngleCrawlHold': False, 'FM_SmoothingMode': 0, 'FM_BlendfulRightCurb': True,
      'FM_BlendfulCenterLine': True}


def modeld(settings=None, v=10.0, seconds=12, probs=(0.05, 0.05), curb=2.6, **script):
  n = seconds * 20
  x = {'v': np.full(n, v), 'line_probs': np.tile(probs, (n, 1)), 'curb': np.full(n, curb), **{k: np.array([f(i) for i in range(n)]) for k, f in script.items()}}
  return modeld_bench.run(x, {**ON, **(settings or {})})


def test_modeld_follows_the_curb_and_says_so():
  r = modeld()
  assert r.curvature[-1] > 5e-4 and r.sp[-1].fmBlendfulAim == 2 and r.sp[-1].fmCurbDistance == pytest.approx(2.6) and r.sp[-1].fmCurbTrust == 1.0
  for off in ({'FM_BlendfulRightCurb': False}, {'Blendful': False}):
    r = modeld(off)
    assert not r.curvature.any() and r.sp[-1].fmBlendfulAim == 0 and r.sp[-1].fmCurbTrust == 0.0


def test_modeld_lets_go_for_a_signal_without_turn_release():
  r = modeld({'FM_BlendfulTurnRelease': False}, v=7.0, right=lambda i: i >= 200)
  trust = [m.fmCurbTrust for m in r.sp]
  assert trust[199] == 1.0 and trust[200] == 0.0


def test_modeld_center_line():
  r = modeld(probs=(0.95, 0.02), curb=4.0, lane_center=lambda i: 0.2)  # the left line 1.6 m away, half of the 3.6 m it starts from is 1.8
  assert r.sp[-1].fmBlendfulAim == 0
  r = modeld({'FM_BlendfulCenterLineDistance': 2.2}, probs=(0.95, 0.02), curb=4.4, lane_center=lambda i: 0.2)
  assert r.sp[-1].fmBlendfulAim == 1 and r.curvature[-1] > 5e-4
