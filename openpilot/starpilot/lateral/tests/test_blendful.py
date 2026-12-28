"""FM Pilot: Blendful's math in the StarPilot port. The first tests are sunnypilot's own (James Vecellio-Grant, MIT)."""
import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.lateral.blendful import BUILD_JERK, MIN_SPEED, MIN_SPEED_LOWEST, RELEASE_JERK, X_IDXS as X, Blendful, LaneView, lane_view


def frame(center=0.0, plan=0.0, k=0.0, probs=(0.9, 0.9), stds=(0.1, 0.1), width=3.5):
  road = k * X ** 2 / 2
  return LaneView(np.array([road + center - width / 2, road + center + width / 2]), np.tile(np.array(stds)[:, None], (1, len(X))),
                  np.array(probs), X.copy(), road + plan * np.clip(X / 10, 0, 1))


def drive(bf, seconds, v=20.0, k=0.0, **kw):
  out = [bf.update(frame(k=k, **kw), v, True, k) for _ in range(round(seconds / DT_MDL))]
  return np.array(out) * v ** 2  # m/s^2


def test_centered_adds_nothing():
  bf = Blendful()
  assert np.abs(drive(bf, 5.0)).max() < 1e-3 and bf.trust > 0.9


@pytest.mark.parametrize("side", [1, -1])
def test_pulls_toward_lane_center(side):
  bf = Blendful()
  push = drive(bf, 5.0, center=0.5 * side)
  assert push[-1] * side > 0.02  # + is right, like the lane center's y
  assert bf.trust > 0.9
  assert np.all(np.diff(push * side) <= BUILD_JERK * DT_MDL + 1e-9)


def test_flipping_sides_builds_slowly():
  bf, k = Blendful(), 0.002  # 0.8 m/s^2 at 20 m/s
  drive(bf, 5.0, k=k, center=0.5)
  push = drive(bf, 5.0, k=k, center=-0.5)
  rate = np.diff(push) / DT_MDL
  assert push[-1] < 0 and np.all(rate >= -RELEASE_JERK - 1e-6)
  assert np.all(rate[push[:-1] <= 0] >= -BUILD_JERK - 1e-6)  # once past zero it builds


def test_weak_lines_drive_laneless():
  clear = drive(Blendful(), 5.0, center=0.5)[-1]
  faint = Blendful()
  assert abs(drive(faint, 5.0, center=0.5, probs=(0.1, 0.1))[-1]) < 0.25 * clear and faint.trust < 0.25
  blurry = Blendful()
  assert np.abs(drive(blurry, 5.0, center=0.5, stds=(0.8, 0.8))).max() < 1e-6 and blurry.trust == 0.0


def test_lone_line_holds_through_a_blink_in_a_curve():
  bf, k, v = Blendful(), 1 / 20, 6.0
  drive(bf, 6.0, v=v, k=k, plan=0.4, probs=(0.9, 0.05))
  before = bf.trust
  drive(bf, 0.25, v=v, k=k, plan=0.4, probs=(0.1, 0.05), stds=(1.0, 0.1))
  bottom = bf.trust
  drive(bf, 2.0, v=v, k=k, plan=0.4, probs=(0.9, 0.05))
  assert before > 0.5 and bottom > 0.5 * before and bf.trust > 0.85 * before


def test_yields_when_the_model_goes_around():
  bf = Blendful()
  drive(bf, 6.0)
  push = drive(bf, 3.0, plan=0.8)
  assert bf.going_around and bf.trust < 0.05 and abs(push[-1]) < 0.01


def test_fades_below_min_speed():
  bf = Blendful()
  drive(bf, 5.0, v=10.0, center=0.5)
  start = bf.curvature
  out = [bf.update(frame(center=0.5), 4.0, True, 0.0) for _ in range(100)]
  assert bf.trust == 0.0 and abs(out[0]) < abs(start) and abs(out[-1]) < 1e-6


def test_lets_go_smoothly_without_lines_or_permission():
  for view, active in ((None, True), (frame(center=0.5), False)):
    bf = Blendful()
    drive(bf, 5.0, center=0.5)
    push = np.array([bf.curvature] + [bf.update(view, 20.0, active, 0.0) for _ in range(100)]) * 400
    assert push[0] > 0.02 and np.all(np.diff(push) <= 0) and np.all(np.diff(push) >= -0.5 * DT_MDL - 1e-9)
    assert push[-1] < 1e-3 and bf.trust == 0.0


def test_reset_keeps_the_minimum_speed():
  bf = Blendful(min_speed=MIN_SPEED_LOWEST)
  drive(bf, 5.0, v=10.0, center=0.5)
  bf.reset()
  assert bf.curvature == bf.trust == 0.0 and bf.min_speed == MIN_SPEED_LOWEST


@pytest.mark.parametrize("v", [1.0, 2.0, 4.0])  # about 2, 4.5 and 9 mph
def test_lowest_setting_works_in_slow_traffic(v):
  stock, low = Blendful(), Blendful(min_speed=MIN_SPEED_LOWEST)
  assert Blendful().min_speed == MIN_SPEED == 5.0
  assert np.all(drive(stock, 5.0, v=v, center=0.5) == 0.0) and stock.trust == 0.0
  assert drive(low, 5.0, v=v, center=0.5)[-1] > 0.0 and low.trust > 0.9


def test_output_stays_bounded_whatever_the_lines_say():
  # The fit clips the error at 1 m, so the pull is about 2 * 1 m / (1.5 s)^2 at most, whatever the speed
  rng, peak = np.random.default_rng(3), 0.0
  for _ in range(40):
    bf, v = Blendful(MIN_SPEED_LOWEST), rng.uniform(0.0, 40.0)
    side = rng.choice([-1, 1])
    for _ in range(200):
      out = bf.update(frame(center=side * rng.uniform(1, 50), plan=rng.uniform(-20, 20), probs=rng.uniform(0.5, 1, 2),
                            stds=rng.uniform(0.0, 0.3, 2), width=rng.uniform(0, 9)), v, True, 0.0)
      assert np.isfinite(out)
      peak = max(peak, abs(out) * v ** 2)
  assert peak < 1.0


def message(view):
  model = log.ModelDataV2.new_message()
  lines = model.init("laneLines", 4)
  for index in (0, 1):
    line = lines[index + 1]
    line.x, line.y, line.yStd = X.tolist(), view.lines[index].tolist(), view.stds[index].tolist()
  model.laneLineProbs = [0.2, *view.probs.tolist(), 0.3]
  model.position.x, model.position.y = view.plan_x.tolist(), view.plan_y.tolist()
  return model


def test_lane_view_reads_the_current_lane_from_modelv2():
  sent = frame(center=0.4, plan=0.2, k=0.001, probs=(0.8, 0.6), stds=(0.05, 0.2))
  for got, want in zip(lane_view(message(sent).as_reader()), sent, strict=True):
    assert got == pytest.approx(want, rel=1e-6, abs=1e-6)


@pytest.mark.parametrize("damage", ["no_std", "nan", "short", "no_probs", "no_path", "empty"])
def test_lane_view_refuses_incomplete_input(damage):
  model = message(frame())
  if damage == "no_std":  # a log from before the port
    model.laneLines[1].yStd = []
  elif damage == "nan":
    model.laneLines[2].y = [float("nan")] * 33
  elif damage == "short":
    model.laneLines[1].y = [0.0] * 32
  elif damage == "no_probs":
    model.laneLineProbs = []
  elif damage == "no_path":
    model.position.x = []
  else:
    model = log.ModelDataV2.new_message()
  assert lane_view(model.as_reader()) is None
