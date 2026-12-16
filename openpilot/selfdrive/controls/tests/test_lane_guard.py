# EVPilot's Lane Guard tests (Gerrylum, evpilotgo/openpilot), with FM Pilot's, from FM Pilot c6f282951 unchanged.
import numpy as np

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.cereal import custom
from openpilot.selfdrive.controls.lib.lane_guard import EDGE, LANE_CHANGE_COOLDOWN, LINE, PAUSED_DRIVER, PAUSED_LANE_CHANGE, \
  PAUSED_NONE, PAUSED_SLOW, STOCK, TUNES, LaneGuard, Tune, fill_lane_guard_state
from openpilot.selfdrive.controls.lib.ldw import CAMERA_OFFSET
from openpilot.selfdrive.modeld.constants import ModelConstants

V_EGO = 20.0
CAR_HALF_WIDTH = STOCK.half_width
RIVIAN = TUNES["rivian"]
CURVE = 1 / 500.  # 1/m, lane lines are only guarded in curves
LaneChangeState = log.LaneChangeState


def make_model(car_y=0.0, lane_width=3.0, left_prob=0.9, right_prob=0.9, lane_change=LaneChangeState.off, curve=CURVE, edge=1.0, edge_std=0.2):
  # lane centered on the car with curvature curve (1/m, positive right), planned path held at car_y (car center, m to the right),
  # road edges edge (m) outside the lane lines
  md = log.ModelDataV2.new_message()
  path_x = V_EGO * np.array(ModelConstants.T_IDXS)
  md.position.x = path_x.tolist()
  md.position.y = (car_y + CAMERA_OFFSET + curve / 2 * path_x ** 2).tolist()
  lane_lines = md.init('laneLines', 4)
  line_x = np.array(ModelConstants.X_IDXS)
  for i, y in enumerate((-1.5 * lane_width, -lane_width / 2, lane_width / 2, 1.5 * lane_width)):
    lane_lines[i].x = line_x.tolist()
    lane_lines[i].y = (y + curve / 2 * line_x ** 2).tolist()
  md.laneLineProbs = [0.5, left_prob, right_prob, 0.5]
  md.laneLineStds = [0.1] * 4
  road_edges = md.init('roadEdges', 2)
  for i, y in enumerate((-lane_width / 2 - edge, lane_width / 2 + edge)):
    road_edges[i].x = line_x.tolist()
    road_edges[i].y = (y + curve / 2 * line_x ** 2).tolist()
  md.roadEdgeStds = [edge_std] * 2
  md.meta.laneChangeState = lane_change
  return md


def settle(guard, md, active=True, steps=500, blinker=False, left_hand_traffic=False):
  for _ in range(steps):
    curvature = guard.update(V_EGO, md, active, blinker, left_hand_traffic)
  return curvature


class TestLaneGuard(OpenpilotTestCase):
  def test_centered_does_nothing(self):
    assert settle(LaneGuard(), make_model()) == 0.0

  def test_pushes_away_from_close_line(self):
    # left body edge 5 cm over the left line, positive curvature steers right
    car_y = -(1.3 - CAR_HALF_WIDTH + 0.05)
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6)) > 0.0
    assert settle(LaneGuard(), make_model(-car_y, lane_width=2.6)) < 0.0

  def test_crossing_pushes_harder_than_close(self):
    close = settle(LaneGuard(), make_model(1.3 - CAR_HALF_WIDTH - 0.05, lane_width=2.6))
    over = settle(LaneGuard(), make_model(1.3 - CAR_HALF_WIDTH + 0.10, lane_width=2.6))
    assert 0.0 > close > over

  def test_left_line_unguarded_on_unmarked_road(self):
    # only the left line is seen, likely the imagined middle of the road
    car_y = -(1.3 - CAR_HALF_WIDTH + 0.10)
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, right_prob=0.3)) == 0.0

  def test_lines_unguarded_on_straights(self):
    # the model leaves the lane on purpose there, e.g. into a bike lane to make room for oncoming traffic
    car_y = 1.3 - CAR_HALF_WIDTH + 0.3
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, curve=0.0)) == 0.0
    assert settle(LaneGuard(), make_model(-car_y, lane_width=2.6, curve=0.0)) == 0.0
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, curve=-CURVE)) < 0.0
    assert settle(LaneGuard(), make_model(-car_y, lane_width=2.6, curve=-CURVE)) > 0.0

  def test_road_edge_always_guarded(self):
    # body 5 cm over the road edge, on a straight and without trusted lane lines
    car_y = 1.3 + 0.1 - CAR_HALF_WIDTH + 0.05
    for curve, prob in ((0.0, 0.9), (CURVE, 0.1)):
      assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, curve=curve, edge=0.1, left_prob=prob, right_prob=prob)) < 0.0
      assert settle(LaneGuard(), make_model(-car_y, lane_width=2.6, curve=curve, edge=0.1, left_prob=prob, right_prob=prob)) > 0.0

  def test_road_edge_guarded_with_blinker_and_lane_change(self):
    car_y = 1.3 + 0.1 - CAR_HALF_WIDTH + 0.05
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, edge=0.1), blinker=True) < 0.0
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, edge=0.1, lane_change=LaneChangeState.laneChangeStarting)) < 0.0

  def test_road_edge_ignores_far_crossing(self):
    # a turn whose plan only crosses the edge 2 s ahead, where the edge often runs straight on past the junction
    md = make_model(lane_width=2.6, curve=0.0, edge=0.5)
    path_x = np.array(md.position.x)
    md.position.y = (np.array(md.position.y) + 0.0006 * path_x ** 2).tolist()
    assert settle(LaneGuard(), md) == 0.0

  def test_ignores_unsure_road_edge(self):
    car_y = 1.3 + 0.1 - CAR_HALF_WIDTH + 0.05
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, curve=0.0, edge=0.1, edge_std=1.5)) == 0.0

  def test_narrow_lane_centered(self):
    # both margins overlap, the pushes from both lines cancel when centered
    # up to interpolating the curved path and lines on their different grids
    assert abs(settle(LaneGuard(), make_model(lane_width=2.1))) < 0.02 / V_EGO ** 2
    assert settle(LaneGuard(), make_model(-0.05, lane_width=2.1)) > 0.0

  def test_ignores_unsure_line(self):
    car_y = -(1.3 - CAR_HALF_WIDTH + 0.05)
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, left_prob=0.3)) == 0.0

  def test_line_hysteresis(self):
    car_y = -(1.3 - CAR_HALF_WIDTH + 0.05)
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, left_prob=0.65)) == 0.0
    guard = LaneGuard()
    settle(guard, make_model(car_y, lane_width=2.6, left_prob=0.8))
    assert settle(guard, make_model(car_y, lane_width=2.6, left_prob=0.65)) > 0.0
    assert settle(guard, make_model(car_y, lane_width=2.6, left_prob=0.55)) == 0.0

  def test_ignores_too_narrow_lane(self):
    assert settle(LaneGuard(), make_model(-0.3, lane_width=1.9)) == 0.0

  def test_wide_lane_guards_right_line_only(self):
    # no center line, the left line is the far road edge
    assert settle(LaneGuard(), make_model(-(2.5 - CAR_HALF_WIDTH + 0.05), lane_width=5.0)) == 0.0
    assert settle(LaneGuard(), make_model(2.5 - CAR_HALF_WIDTH + 0.05, lane_width=5.0)) < 0.0

  def test_left_hand_traffic_mirrors_curb_line(self):
    # the curb line is on the left: a lone right line is the imagined middle of the road, a lone left line is guarded
    car_y = 1.3 - CAR_HALF_WIDTH + 0.10
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, left_prob=0.3), left_hand_traffic=True) == 0.0
    assert settle(LaneGuard(), make_model(-car_y, lane_width=2.6, right_prob=0.3), left_hand_traffic=True) > 0.0
    # a wide lane guards only the left line
    assert settle(LaneGuard(), make_model(2.5 - CAR_HALF_WIDTH + 0.05, lane_width=5.0), left_hand_traffic=True) == 0.0
    assert settle(LaneGuard(), make_model(-(2.5 - CAR_HALF_WIDTH + 0.05), lane_width=5.0), left_hand_traffic=True) > 0.0
    # a normal lane still guards both lines
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6), left_hand_traffic=True) < 0.0

  def test_off_during_and_after_lane_change(self):
    guard = LaneGuard()
    car_y = -(1.3 - CAR_HALF_WIDTH + 0.05)
    assert settle(guard, make_model(car_y, lane_width=2.6, lane_change=LaneChangeState.laneChangeStarting)) == 0.0
    steps = int(LANE_CHANGE_COOLDOWN / guard.dt) - 1
    assert settle(guard, make_model(car_y, lane_width=2.6), steps=steps) == 0.0
    assert settle(guard, make_model(car_y, lane_width=2.6)) > 0.0

  def test_off_with_blinker_and_after(self):
    # the blinker alone pauses it, e.g. below the lane change speed where laneChangeState stays off
    guard = LaneGuard()
    car_y = -(1.3 - CAR_HALF_WIDTH + 0.05)
    assert settle(guard, make_model(car_y, lane_width=2.6), blinker=True) == 0.0
    steps = int(LANE_CHANGE_COOLDOWN / guard.dt) - 1
    assert settle(guard, make_model(car_y, lane_width=2.6), steps=steps) == 0.0
    assert settle(guard, make_model(car_y, lane_width=2.6)) > 0.0

  def test_limits(self):
    guard = LaneGuard()
    md = make_model(1.0, lane_width=2.6)
    first = guard.update(V_EGO, md, True)
    assert 0.0 > first >= -STOCK.max_lat_jerk / V_EGO ** 2 * guard.dt - 1e-12
    assert settle(guard, md) >= -STOCK.max_lat_accel / V_EGO ** 2 - 1e-12

  def test_ramps_out_when_inactive(self):
    guard = LaneGuard()
    md = make_model(-1.0, lane_width=2.6)
    settle(guard, md)
    assert settle(guard, md, active=False) == 0.0

  def test_wider_body_pushes_earlier(self):
    # a Model Y body 18 cm clear of the left line is outside MARGIN, the 9 cm wider Rivian body is inside it
    car_y = -(1.3 - CAR_HALF_WIDTH - 0.18)
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6)) == 0.0
    assert settle(LaneGuard(Tune(half_width=RIVIAN.half_width)), make_model(car_y, lane_width=2.6)) > 0.0

  def test_rivian_tune_is_gentler(self):
    # same push, the Rivian tune caps lower and ramps slower
    md = make_model(-(1.3 - CAR_HALF_WIDTH + 0.10), lane_width=2.6)
    stock, rivian = LaneGuard(), LaneGuard(RIVIAN)
    stock_c, rivian_c = [], []
    for _ in range(300):
      stock_c.append(stock.update(V_EGO, md, True))
      rivian_c.append(rivian.update(V_EGO, md, True))
    assert 0.0 < max(rivian_c) <= RIVIAN.max_lat_accel / V_EGO ** 2 + 1e-9
    assert max(rivian_c) < max(stock_c)
    # slower start: after 0.2 s the stock guard is further along
    assert rivian_c[20] < stock_c[20]
    assert max(np.diff(rivian_c)) <= RIVIAN.max_lat_jerk / V_EGO ** 2 * 0.01 + 1e-9

  def test_short_blip_is_filtered(self):
    # a 0.2 s target blip barely reaches the wheel with the Rivian low-pass
    md_push, md_clear = make_model(-(1.3 - CAR_HALF_WIDTH + 0.10), lane_width=2.6), make_model()
    stock, rivian = LaneGuard(), LaneGuard(RIVIAN)
    seq = [md_clear] * 50 + [md_push] * 20 + [md_clear] * 100
    stock_peak = max(abs(stock.update(V_EGO, md, True)) for md in seq)
    rivian_peak = max(abs(rivian.update(V_EGO, md, True)) for md in seq)
    assert rivian_peak < 0.5 * stock_peak

  def test_rivian_guards_straights_at_speed(self):
    # straight road, body 10 cm from the right line: stock leaves it, the Rivian tune pushes left above 35 mph only
    car_y = 1.4 - RIVIAN.half_width - 0.10
    md = make_model(car_y, lane_width=2.8, curve=0.0)
    assert settle(LaneGuard(), md) == 0.0
    assert settle(LaneGuard(RIVIAN), md) < 0.0
    slow = LaneGuard(RIVIAN)
    for _ in range(500):
      c = slow.update(12.0, md, True)
    assert c == 0.0

  def test_rivian_line_margin(self):
    # straight, 20 cm clear of the right line: inside the 25 cm line margin, pushes left
    car_y = 1.4 - RIVIAN.half_width - 0.20
    assert settle(LaneGuard(RIVIAN), make_model(car_y, lane_width=2.8, curve=0.0)) < 0.0
    # 30 cm clear: leaves it alone
    car_y = 1.4 - RIVIAN.half_width - 0.30
    assert settle(LaneGuard(RIVIAN), make_model(car_y, lane_width=2.8, curve=0.0)) == 0.0


class TestLaneGuardStatus(OpenpilotTestCase):
  # what the opview app is told: carControlSP.laneGuard

  def test_armed_when_centered(self):
    guard = LaneGuard()
    settle(guard, make_model(lane_width=2.6))
    st = guard.status
    assert st.active and st.paused == PAUSED_NONE and st.curvature == 0.0 and st.info.source is None
    assert st.info.left_line and st.info.right_line and st.info.left_edge and st.info.right_edge
    # centred in a 2.6 m lane: the same gap each side, the body to each line
    assert abs(st.info.left_gap - st.info.right_gap) < 0.01
    assert abs(st.info.left_gap - (1.3 - CAR_HALF_WIDTH)) < 0.01

  def test_pushing_away_from_a_line(self):
    guard = LaneGuard()
    settle(guard, make_model(-(1.3 - CAR_HALF_WIDTH + 0.05), lane_width=2.6))
    st = guard.status
    assert st.curvature > 0.0 and st.info.source == LINE  # away from the left line, to the right
    assert st.info.left_gap < 0.0  # over it

  def test_pushing_away_from_a_road_edge(self):
    # an unmarked road: no lines, the right road edge close
    guard = LaneGuard()
    settle(guard, make_model(1.3 - CAR_HALF_WIDTH + 0.05, lane_width=2.6, edge=0.1, left_prob=0.3, right_prob=0.3))
    st = guard.status
    assert st.curvature < 0.0 and st.info.source == EDGE
    assert not st.info.left_line and not st.info.right_line and st.info.right_edge

  def test_source_kept_while_the_push_ramps_out(self):
    guard = LaneGuard(RIVIAN)
    settle(guard, make_model(-(1.3 - RIVIAN.half_width + 0.05), lane_width=2.6))
    guard.update(V_EGO, make_model(lane_width=2.6), True)
    assert guard.status.curvature > 0.0 and guard.status.info.source == LINE
    settle(guard, make_model(lane_width=2.6), steps=1000)
    assert guard.status.curvature == 0.0 and guard.status.info.source is None

  def test_paused_reasons(self):
    md = make_model(lane_width=2.6)
    guard = LaneGuard()
    guard.update(V_EGO, md, True, driver_steering=True)
    assert not guard.status.active and guard.status.paused == PAUSED_DRIVER
    guard.update(V_EGO, md, True, blinker=True)
    assert guard.status.active and guard.status.paused == PAUSED_LANE_CHANGE
    assert not guard.status.info.left_line and guard.status.info.left_edge  # only the road edges
    guard = LaneGuard()
    guard.update(5.0, md, True)
    assert not guard.status.active and guard.status.paused == PAUSED_SLOW
    guard.update(V_EGO, md, False)  # openpilot not steering: nothing to say
    assert not guard.status.active and guard.status.paused == PAUSED_NONE

  def test_driver_steering_stops_the_push_like_inactive(self):
    md = make_model(-(1.3 - CAR_HALF_WIDTH + 0.05), lane_width=2.6)
    guard = LaneGuard()
    settle(guard, md)
    assert settle(guard, md, steps=500) > 0.0
    for _ in range(500):
      c = guard.update(V_EGO, md, True, driver_steering=True)
    assert c == 0.0

  def test_fills_the_message(self):
    guard = LaneGuard()
    settle(guard, make_model(-(1.3 - CAR_HALF_WIDTH + 0.05), lane_width=2.6))
    cc = custom.CarControlSP.new_message()
    fill_lane_guard_state(cc.laneGuard, True, guard.status)
    lg = cc.laneGuard
    assert lg.enabled and lg.active and str(lg.pausedReason) == "none" and str(lg.source) == "laneLine"
    assert lg.curvature > 0.0 and lg.leftLineGuarded and lg.rightEdgeGuarded and lg.leftGap < 0.0
    fill_lane_guard_state(cc.laneGuard, False, LaneGuard().status)
    assert not cc.laneGuard.enabled and str(cc.laneGuard.source) == "none"
