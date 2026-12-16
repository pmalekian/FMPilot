"""FM Pilot (AdventurePilot port, row 20): Lane Guard alongside the centering (AP Lane Centering or Blendful).

Lane Guard checks the model's planned path, which neither centering moves, so in controlsd it runs after AP Lane Centering
and is told what the centering adds this frame (Blendful's comes from modeld). It checks its lane-LINE gaps on the path
that correction steers to: a centering push away from a line shrinks the line push by as much (line push + centering =
the larger, never the sum); a centering push toward a line inside Lane Guard's margin is held at the margin instead of
fought on top; road-edge and side-sensor pushes are kept in full. Without a centering correction it is EVPilot's Lane
Guard exactly. The closed-loop tests steer a simple truck with AP's real Lane Centering and Lane Guard.
"""
import math
from pathlib import Path

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.lane_guard import EDGE, LINE, TUNES, LaneGuard
from openpilot.selfdrive.controls.lib.ldw import CAMERA_OFFSET
from openpilot.selfdrive.controls.tests.test_lane_guard import make_model
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.lane_centering import LaneCenteringController

REPO = Path(__file__).resolve().parents[4]
RIVIAN = TUNES["rivian"]
V = 20.0
T = np.array(ModelConstants.T_IDXS)
X = np.array(ModelConstants.X_IDXS)
MARGIN_Y = 1.4 - RIVIAN.half_width - RIVIAN.line_margin  # 2.8 m lane: where the body meets the right line's margin


def settle(guard, md, centering=0.0, steps=3000, objects=(None, None)):
  c = 0.0
  for _ in range(steps):
    c = guard.update(V, md, True, objects=objects, centering=centering)
  return c


# straight road at 20 m/s (the Rivian tune guards lines on straights above 15.6 m/s); body 15 cm from the right line of a
# 3.6 m lane (the left line out of reach of the centering pushes used here) or a 2.8 m lane (within reach)
NEAR_RIGHT_LINE = make_model(1.8 - RIVIAN.half_width - 0.15, lane_width=3.6, curve=0.0)
NEAR_RIGHT_LINE_NARROW = make_model(1.4 - RIVIAN.half_width - 0.15, lane_width=2.8, curve=0.0)
CLEAR = make_model(MARGIN_Y - 0.05, lane_width=2.8, curve=0.0)  # 5 cm outside the right line's margin
NEAR_RIGHT_EDGE = make_model(1.4 - RIVIAN.half_width + 0.05, lane_width=2.8, curve=0.0, edge=0.1,
                             left_prob=0.1, right_prob=0.1)  # no lines, the right road edge close


class TestLaneGuardWithCentering:
  def test_without_centering_it_is_evpilots(self):
    # centering=0 (no centering correction) and the argument left out: identical, bit for bit
    rng = np.random.default_rng(0)
    a, b = LaneGuard(RIVIAN), LaneGuard(RIVIAN)
    for _ in range(300):
      md = make_model(rng.uniform(-0.6, 0.6), lane_width=rng.uniform(2.4, 3.6), curve=rng.choice([0.0, 1 / 500]),
                      edge=rng.uniform(0.0, 1.0))
      v = rng.uniform(5, 30)
      assert a.update(v, md, True) == b.update(v, md, True, centering=0.0)
      assert a.status == b.status and b.status.centering_cut == 0.0

  def test_off_adds_nothing(self):
    # Lane Guard off (or openpilot not steering): exactly 0 whatever the centering does
    g = LaneGuard(RIVIAN)
    out = [g.update(V, NEAR_RIGHT_LINE, False, centering=c) for c in np.linspace(-0.002, 0.002, 300)]
    assert all(x == 0.0 for x in out) and g.status.centering_cut == 0.0

  @pytest.mark.parametrize("share", [0.0, 0.3, 0.7, 1.0, 1.5, 2.0])
  def test_same_direction_takes_the_larger_never_the_sum(self, share):
    alone = settle(LaneGuard(RIVIAN), NEAR_RIGHT_LINE)
    assert -RIVIAN.max_lat_accel / V ** 2 < alone < 0.0  # pushing left, not clipped
    centering = share * alone  # the centering pushing left too
    g = LaneGuard(RIVIAN)
    lg = settle(g, NEAR_RIGHT_LINE, centering=centering)
    assert centering + lg == pytest.approx(min(alone, centering), rel=1e-5, abs=1e-12)  # the larger push
    assert g.status.centering_cut == pytest.approx(alone - lg, abs=1e-9) or share == 0.0

  def test_far_line_tempers_a_centering_push_that_would_reach_it(self):
    # in a narrow lane, a centering push left strong enough to carry the path into the LEFT line's margin within the
    # checked 2 s is tempered by Lane Guard: still never more than the larger of the two, never pushed the other way
    alone = settle(LaneGuard(RIVIAN), NEAR_RIGHT_LINE_NARROW)
    for share in (1.0, 1.5, 3.0):
      c = share * alone
      net = c + settle(LaneGuard(RIVIAN), NEAR_RIGHT_LINE_NARROW, centering=c)
      assert min(alone, c) <= net < 0.0
      assert net > c  # tempered

  @pytest.mark.parametrize("share", [0.3, 1.0])
  def test_toward_the_line_inside_the_margin_is_held_not_fought_on_top(self, share):
    # the centering pushing right, into the line Lane Guard pushes away from: the net is Lane Guard's own push
    alone = settle(LaneGuard(RIVIAN), NEAR_RIGHT_LINE)
    centering = -share * alone
    lg = settle(LaneGuard(RIVIAN), NEAR_RIGHT_LINE, centering=centering)
    assert centering + lg == pytest.approx(alone, rel=1e-5, abs=1e-12)

  def test_lane_guard_keeps_its_own_limit(self):
    # Lane Guard's own output stays within EVPilot's limit (0.4 m/s^2 on the Rivian tune) however hard the centering
    # pushes into the line; it then holds back as much as that allows
    limit = RIVIAN.max_lat_accel / V ** 2
    for c in (0.001, 0.002, 0.004):
      lg = settle(LaneGuard(RIVIAN), NEAR_RIGHT_LINE, centering=c)
      assert lg == pytest.approx(-limit)

  def test_toward_the_line_from_outside_the_margin_is_continuous(self):
    # 5 cm outside the margin, Lane Guard alone does nothing; a centering push toward the line passes untouched until
    # its path would enter the margin, then the net eases off to hold it there (no step)
    assert settle(LaneGuard(RIVIAN), CLEAR) == 0.0
    nets = []
    for c in np.linspace(0.0, 0.0008, 41):
      nets.append(c + settle(LaneGuard(RIVIAN), CLEAR, centering=c, steps=1500))
    nets = np.array(nets)
    assert nets[1] == pytest.approx(0.00002, rel=1e-6)  # a small push toward the line: untouched
    assert np.all(np.abs(np.diff(nets)) <= 0.00002 + 1e-9)  # never steps
    assert nets[-1] < 0.0008 and np.all(nets >= -1e-12)  # eased off, never reversed

  @pytest.mark.parametrize("share", [-3.0, -1.0, 0.5, 1.0, 3.0])
  def test_road_edge_push_kept_in_full(self, share):
    alone = settle(LaneGuard(RIVIAN), NEAR_RIGHT_EDGE)
    g = LaneGuard(RIVIAN)
    assert alone < 0.0
    assert settle(g, NEAR_RIGHT_EDGE, centering=share * alone) == alone
    assert g.status.info.source == EDGE and g.status.centering_cut == 0.0

  @pytest.mark.parametrize("centering", [-0.0003, 0.0003])
  def test_side_sensor_push_kept_in_full(self, centering):
    md = make_model(0.0, lane_width=3.6, curve=0.0)  # centered in a wide lane, lines out of reach; something 0.3 m right
    alone = settle(LaneGuard(RIVIAN), md, objects=(None, 0.3))
    assert alone < 0.0
    assert settle(LaneGuard(RIVIAN), md, centering=centering, objects=(None, 0.3)) == alone

  def test_source_is_still_the_line(self):
    g = LaneGuard(RIVIAN)
    settle(g, NEAR_RIGHT_LINE, centering=0.3 * settle(LaneGuard(RIVIAN), NEAR_RIGHT_LINE))
    assert g.status.info.source == LINE and g.status.info.right_line


# ---- closed loop: AP Lane Centering + Lane Guard steering a simple truck on a straight 2.8 m lane at 20 m/s ----

class FakeParams:
  def __init__(self, **values):
    self.values = {"LaneCenteringEnabled": True, "LaneCenteringOffset": 0.0, "LaneCenteringE2EAuthority": 0.0,
                   "LaneCenteringGain": 0.6, "LaneCenteringDeadband": 0.02, "LaneCenteringSingleLine": False,
                   "LaneCenteringSingleLineEdgeDist": 1.5, "LaneCenteringSingleLineLaneDist": 1.5} | values

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key, return_default=False):
    return self.values.get(key)


def car_frame_model(y, psi, lane_width=2.8):
  """modelV2 as the truck sees it at lateral position y (m, + right of the lane center) and heading psi (rad, + right):
  the lane lines, road edges 1 m out, and a model plan that keeps going parallel to the lane where it is (no centering
  of its own)."""
  md = log.ModelDataV2.new_message()
  px = V * T
  md.position.x = px.tolist()
  md.position.y = (CAMERA_OFFSET - psi * px).tolist()
  md.position.yStd = [0.1] * len(T)
  lines = md.init('laneLines', 4)
  for i, ly in enumerate((-1.5 * lane_width, -lane_width / 2, lane_width / 2, 1.5 * lane_width)):
    lines[i].x = X.tolist()
    lines[i].y = (ly - y - psi * X).tolist()
  md.laneLineProbs = [0.5, 0.9, 0.9, 0.5]
  md.laneLineStds = [0.1] * 4
  edges = md.init('roadEdges', 2)
  for i, ey in enumerate((-lane_width / 2 - 1.0, lane_width / 2 + 1.0)):
    edges[i].x = X.tolist()
    edges[i].y = (ey - y - psi * X).tolist()
  md.roadEdgeStds = [0.3, 0.3]
  md.meta.laneChangeState = log.LaneChangeState.off
  return md.as_reader()


def simulate(y0, seconds=30.0, guard_on=True, centering_on=True, told=True, **lc_params):
  """controlsd's order: model -> Lane Centering -> Lane Guard (told the centering's correction). The model only keeps
  the heading parallel to the lane (1 s); the steering follows the request with a 0.2 s lag; a new model every 50 ms.
  told=False: Lane Guard is not told the centering (the two simply add up, as EVPilot's Lane Guard on top would)."""
  lc = LaneCenteringController(FakeParams(LaneCenteringEnabled=centering_on, **lc_params))
  lc.get_params()
  guard = LaneGuard(RIVIAN)
  y, psi, k = y0, 0.0, 0.0
  md = None
  rows = []
  for i in range(int(seconds / DT_CTRL)):
    if i % 5 == 0:
      md = car_frame_model(y, psi)
    model_k = -psi / (V * 1.0)
    req = lc.update(model_k, md, V, False, True, True)
    lg = guard.update(V, md, guard_on, centering=lc.correction if told else 0.0)
    req += lg
    k += (req - k) * DT_CTRL / 0.2
    psi += V * k * DT_CTRL
    y += V * psi * DT_CTRL
    rows.append((y, req, lc.correction, lg))
  return np.array(rows)


def sign_changes(x, eps):
  s = np.sign(np.where(np.abs(x) < eps, 0.0, x))
  s = s[s != 0]
  return int(np.sum(s[1:] != s[:-1]))


def wiggles(y, eps=1e-7):
  d = np.diff(y)
  s = np.sign(np.where(np.abs(d) < eps, 0.0, d))
  s = s[s != 0]
  return int(np.sum(s[1:] != s[:-1]))


class TestClosedLoop:
  def test_opposite_directions_settle_at_the_margin(self):
    # Lane Centering asked to sit 0.3 m right in a 2.8 m lane aims inside Lane Guard's 0.25 m right-line margin: the two
    # push opposite ways. The truck settles where the body meets the margin and stays there
    rows = simulate(0.0, LaneCenteringOffset=0.3)
    y, req, lc, lg = rows.T
    tail = slice(-1000, None)  # last 10 s
    assert np.all(lc[tail] > 0.0) and np.all(lg[tail] < 0.0)  # still opposite at the end
    assert np.ptp(y[tail]) < 0.001 and np.ptp(req[tail]) < 1e-7  # settled, a steady request
    assert y[-1] == pytest.approx(MARGIN_Y, abs=0.01)
    assert wiggles(y[-2000:]) <= 1 and y.max() < MARGIN_Y + 0.03  # no back-and-forth, barely past the margin
    alone = simulate(0.0, guard_on=False, LaneCenteringOffset=0.3)[:, 0]
    assert alone[-1] > MARGIN_Y + 0.1  # centering alone goes further, into the margin

  def test_same_direction_settles(self):
    # starting 5 cm from the right line both push left; the truck goes back toward the center and stays
    rows = simulate(1.4 - RIVIAN.half_width - 0.05)
    y, _, lc, lg = rows.T
    assert np.any((lc < 0.0) & (lg < 0.0))  # both pushed left for a while
    assert abs(y[-1]) < 0.05 and np.ptp(y[-1000:]) < 0.001
    assert wiggles(y[-2000:]) <= 1
    assert y.min() > simulate(1.4 - RIVIAN.half_width - 0.05, guard_on=False)[:, 0].min()  # less overshoot than alone

  @pytest.mark.parametrize("y0, offset", [(1.4 - RIVIAN.half_width - 0.05, 0.0), (0.0, 0.3)])
  def test_adding_up_would_ping_pong(self, y0, offset):
    # the reason for the rule: the same two simply adding up swing across the lane and never settle
    told = simulate(y0, LaneCenteringOffset=offset)[:, 0]
    summed = simulate(y0, told=False, LaneCenteringOffset=offset)[:, 0]
    assert np.ptp(told[-1000:]) < 0.001
    assert np.ptp(summed[-1000:]) > 0.2 and wiggles(summed[-2000:]) >= 4

  def test_guard_alone_and_centering_alone_unchanged(self):
    # each alone behaves as before: centering alone never sees Lane Guard; Lane Guard alone is told 0
    c_only = simulate(0.5, guard_on=False)
    assert np.all(c_only[:, 3] == 0.0)
    g_only = simulate(1.4 - RIVIAN.half_width - 0.05, centering_on=False, seconds=10.0)
    assert np.all(g_only[:, 2] == 0.0) and np.min(g_only[:, 3]) < 0.0
    assert math.isfinite(g_only[-1, 0])


def test_controlsd_wiring():
  src = (REPO / "openpilot" / "selfdrive" / "controls" / "controlsd.py").read_text()
  lc = src.index("self.lane_centering.update(new_desired_curvature")
  lg = src.index("lane_guard_curvature = self.lane_guard.update(")
  evp = src.index("new_desired_curvature = self.lane_turn_gain.update(")
  assert lc < lg < evp  # after AP Lane Centering, before EVPilot's turn follower and off-tracking
  assert "centering = self.lane_centering.correction" in src
  assert "centering += float(self.sm['modelDataV2SP'].blendfulCurvature)" in src
  assert "if lane_guard_curvature != 0.0 and CC.latActive and not self.sm.valid['lateralManeuverPlan']:" in src
  assert "fill_lane_guard_state(CC_SP.laneGuard, self.lane_guard_enabled, self.lane_guard.status)" in src
  keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
  assert '{"LaneGuardEnabled", {PERSISTENT | BACKUP, BOOL, "0"}}' in keys
