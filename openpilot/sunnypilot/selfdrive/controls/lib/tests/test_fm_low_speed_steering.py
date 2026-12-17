"""FM Pilot: Slow-Speed Steering Smoothing (FM_AngleLowSpeedSmoothing) and Crawl Hold While the Path Is Straight
(FM_AngleCrawlHold) can be changed while driving (fm_low_speed_steering.py, used by both modelds)."""
import math
from itertools import pairwise
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import (CRAWL_BLEND_BEND_S, CRAWL_BLEND_OFF_S, CRAWL_BLEND_S, CrawlHold,
                                                            get_lat_smooth_seconds, smooth_value)
from openpilot.sunnypilot.selfdrive.controls.lib.fm_low_speed_steering import (
  CRAWL_HOLDING, CRAWL_NOT_REPORTED, CRAWL_OFF, CRAWL_ON, CRAWL_PARAM, CRAWL_RELEASING, READ_PERIOD_FRAMES, SMOOTH_PARAM,
  FmLowSpeedSteering, read_toggle, smooth_scale_from_model)

CRAWL_RELEASE_FRAMES = round(CRAWL_BLEND_OFF_S / DT_MDL)  # the 1 s fade after the hold is switched off while holding
CP = SimpleNamespace(lateralSmoothSeconds=0.4000000059604645, lateralCrawlHoldSpeed=3.0)  # AP's (float32) values
STRAIGHT = (np.linspace(0.0, 15.0, 33), np.zeros(33))
BENDING = (np.linspace(0.0, 15.0, 33), np.linspace(0.0, 15.0, 33) ** 2 / 20.0)


class FakeParams:
  def __init__(self, values=None):
    self.values = values if values is not None else {}
    self.reads = 0

  def get(self, key, return_default=False):
    self.reads += 1
    return self.values.get(key, True if return_default else None)


def _frame(i):
  """a scripted crawl / slow drive: speed, raw model request, plan, lateral active"""
  t = i * DT_MDL
  v = max(0.0, 1.5 + 2.5 * math.sin(t / 4.0) + t / 20.0)
  raw = 0.04 * math.sin(t * 1.7) + (0.05 if 12 < t < 15 else 0.0)
  plan = BENDING if 12 < t < 15 else STRAIGHT
  return v, raw, plan, not (30 < t < 31)


def _old_loop(smooth_seconds, hold_speed, frames=900):
  """the code before: CarParams carry the setting (0 = off), read once"""
  hold, prev, out = CrawlHold(), 0.0, []
  for i in range(frames):
    v, raw, plan, lat = _frame(i)
    c = smooth_value(raw, prev, get_lat_smooth_seconds(v, smooth_seconds))
    c = hold.update(c, prev, v, plan[0], plan[1], hold_speed, lat)
    out.append(c)
    prev = c
  return out


def _new_loop(params, frames=900, changes=None, log=None):
  ls = FmLowSpeedSteering(CP, params)
  prev, out = 0.0, []
  for i in range(frames):
    if changes and i in changes:
      params.values.update(changes[i])
    ls.update()
    v, raw, plan, lat = _frame(i)
    c = smooth_value(raw, prev, ls.lat_smooth_seconds(v))
    c = ls.crawl(c, prev, v, plan[0], plan[1], lat)
    out.append(c)
    if log is not None:
      log.append((ls.smooth_scale, ls.crawl_state, ls.lat_smooth_seconds(v)))
    prev = c
  return out, ls


@pytest.mark.parametrize("smooth, hold", [(True, True), (False, True), (True, False), (False, False)])
def test_unchanged_settings_identical_to_the_carparams_version(smooth, hold):
  # every frame identical to the old code with the same setting fixed for the drive (0 in CarParams = off)
  params = FakeParams({SMOOTH_PARAM: smooth, CRAWL_PARAM: hold})
  new, _ = _new_loop(params)
  old = _old_loop(CP.lateralSmoothSeconds if smooth else 0.0, CP.lateralCrawlHoldSpeed if hold else 0.0)
  assert new == old


def test_cars_without_the_aids_unchanged():
  params = FakeParams({})
  ls = FmLowSpeedSteering(SimpleNamespace(lateralSmoothSeconds=0.0, lateralCrawlHoldSpeed=0.0), params)
  for v in (0.0, 1.0, 5.0, 20.0):
    ls.update()
    assert ls.lat_smooth_seconds(v) == 0.0
    assert ls.crawl(0.03, 0.0, v, *STRAIGHT, True) == 0.03
  assert ls.crawl_state == CRAWL_OFF


def test_reads_the_settings_once_a_second_not_every_frame():
  params = FakeParams({SMOOTH_PARAM: True, CRAWL_PARAM: True})
  ls = FmLowSpeedSteering(CP, params)
  reads0 = params.reads
  for _ in range(READ_PERIOD_FRAMES * 3):
    ls.update()
  assert params.reads - reads0 == 2 * 3  # two keys, three times in 3 s
  params.values[SMOOTH_PARAM] = False
  frames = 0
  while ls.smooth_on and frames < 100:
    ls.update()
    frames += 1
  assert frames <= READ_PERIOD_FRAMES  # within a second


def test_unset_or_unreadable_setting_means_on():
  assert read_toggle(FakeParams({}), SMOOTH_PARAM)

  class Broken:
    def get(self, key, return_default=False):
      raise RuntimeError
  assert read_toggle(Broken(), CRAWL_PARAM)


@pytest.mark.parametrize("v_ego", [1.0, 2.0, 4.0])
def test_smoothing_off_mid_crawl_eases_out_without_a_step(v_ego):
  # the smoothed request well behind a steady model request (the gap an instant switch would close in one frame):
  # turned off, the filter's time constant shrinks over 1 s, so each frame closes only part of the gap
  params = FakeParams({SMOOTH_PARAM: True, CRAWL_PARAM: False})
  ls = FmLowSpeedSteering(CP, params)
  prev, target = 0.0, 0.05
  for _ in range(3):  # 0.15 s into a step of the request: far from settled
    ls.update()
    prev = smooth_value(target, prev, ls.lat_smooth_seconds(v_ego))
  gap = target - prev
  assert gap > 0.02
  params.values[SMOOTH_PARAM] = False
  ls.frame = 0  # read on the next frame
  out, scales = [prev], []
  for _ in range(40):
    ls.update()
    scales.append(ls.smooth_scale)
    out.append(smooth_value(target, out[-1], ls.lat_smooth_seconds(v_ego)))
  # the share ramps 1 -> 0 over 20 model frames (1 s)
  assert scales[:20] == pytest.approx([1.0 - (k + 1) / 20 for k in range(20)])
  assert all(s == 0.0 for s in scales[20:])
  steps = [b - a for a, b in pairwise(out)]
  assert all(s >= 0 for s in steps) and all(o <= target for o in out)  # no overshoot
  assert max(steps) <= 0.3 * gap  # an instant switch steps the whole gap
  assert out[-1] == target


def test_smoothing_on_mid_crawl_never_steps():
  # turned on, the filter starts from the last output and its time constant grows over 1 s: no step at all
  params = FakeParams({SMOOTH_PARAM: False, CRAWL_PARAM: False})
  new, ls = _new_loop(params, frames=400, changes={100: {SMOOTH_PARAM: True}})
  ref, _ = _new_loop(FakeParams({SMOOTH_PARAM: False, CRAWL_PARAM: False}), frames=400)
  # smoothing only ever moves the output less than the unsmoothed request moves
  raw_steps = [abs(b - a) for a, b in pairwise(ref)]
  new_steps = [abs(b - a) for a, b in pairwise(new)]
  assert max(new_steps[100:]) <= max(raw_steps[100:]) + 1e-12
  assert ls.smooth_scale == 1.0


def test_lat_delay_compensation_follows_the_same_ramp():
  log = []
  _new_loop(FakeParams({SMOOTH_PARAM: True, CRAWL_PARAM: True}), frames=200, changes={50: {SMOOTH_PARAM: False}}, log=log)
  delays = [d for _, _, d in log]
  assert max(abs(b - a) for a, b in pairwise(delays)) <= get_lat_smooth_seconds(0.0, CP.lateralSmoothSeconds) / 20 + 0.01


def _hold_then(change_frame, frames=80, v=1.5, request=0.06, lat=True):
  """crawl on a straight plan with the hold on, the request swinging to `request`; the hold turned off at change_frame"""
  params = FakeParams({SMOOTH_PARAM: False, CRAWL_PARAM: True})
  ls = FmLowSpeedSteering(CP, params)
  prev, out, states = 0.0, [], []
  for i in range(frames):
    if i == change_frame:
      params.values[CRAWL_PARAM] = False
      ls.frame = 0  # read on this frame
    ls.update()
    c = ls.crawl(request, prev, v, *STRAIGHT, lat)
    out.append(c)
    states.append(ls.crawl_state)
    prev = c
  return out, states


def test_crawl_hold_off_while_holding_fades_out_over_a_second():
  out, states = _hold_then(change_frame=20)
  assert out[:20] == [0.0] * 20 and states[:20] == [CRAWL_HOLDING] * 20  # holding the 0 it had
  fade = out[19:20 + CRAWL_RELEASE_FRAMES]
  steps = [b - a for a, b in pairwise(fade)]
  assert all(s > 0 for s in steps)
  assert max(steps) <= 0.06 / CRAWL_RELEASE_FRAMES + 1e-12  # 1/20 of the gap a frame: no jump to the request
  assert out[20 + CRAWL_RELEASE_FRAMES - 1] == pytest.approx(0.06) and out[-1] == 0.06
  assert set(states[20:20 + CRAWL_RELEASE_FRAMES - 1]) == {CRAWL_RELEASING}
  assert states[-1] == CRAWL_OFF


def test_crawl_hold_off_when_not_holding_changes_nothing():
  # above the hold speed the hold does nothing; turning it off there changes no frame
  on, _ = _hold_then(change_frame=10**6, v=5.0)
  off, _ = _hold_then(change_frame=20, v=5.0)
  assert on == off


@pytest.mark.parametrize("v_ego", [0.2, 1.5], ids=["standstill", "moving"])
def test_crawl_hold_on_mid_crawl_starts_from_the_current_output(v_ego):
  params = FakeParams({SMOOTH_PARAM: False, CRAWL_PARAM: False})
  ls = FmLowSpeedSteering(CP, params)
  prev, out = 0.0, []
  for i in range(160):
    if i == 30:
      params.values[CRAWL_PARAM] = True
      ls.frame = 0
    ls.update()
    request = 0.002 * min(i, 40)
    c = ls.crawl(request, prev, v_ego, *STRAIGHT, True)
    if i < 30:
      assert c == request and not ls.held and ls.crawl_state == CRAWL_OFF
    else:
      assert ls.held and ls.crawl_state == CRAWL_HOLDING
    out.append(c)
    prev = c
  start = 0.002 * 29
  if v_ego < 0.3:  # standing: holds the last output
    assert out[30:] == pytest.approx([start] * 130)
  else:  # moving on a long straight plan: from the last output it eases (2 s) to the path's curvature (0), no step
    steps = [b - a for a, b in pairwise(out[29:])]
    assert all(-0.03 * start <= st <= 0 for st in steps)
    assert out[30] == pytest.approx(start, rel=0.03) and abs(out[-1]) < 0.05 * start


def test_crawl_hold_back_on_during_the_fade_holds_where_the_fade_was():
  params = FakeParams({SMOOTH_PARAM: False, CRAWL_PARAM: True})
  ls = FmLowSpeedSteering(CP, params)
  prev, out = 0.0, []
  for i in range(40):
    if i in (10, 15):
      params.values[CRAWL_PARAM] = i == 15  # off at 10, back on at 15
      ls.frame = 0
    ls.update()
    prev = ls.crawl(0.06, prev, 0.2, *STRAIGHT, True)  # standing, so the hold does not follow the path
    out.append(prev)
  assert 0.0 < out[14] < 0.06
  assert out[15:] == [out[14]] * 25  # holds where the fade had got to: no step either way


def _hold_then_leave(leave, frames=80, request=0.06):
  """hold at a crawl with the setting on, then from frame 20 leave the hold AdventurePilot's way: `leave` gives
  (speed, plan) for the rest. Returns outputs, states and Turn Boost's `held` per frame."""
  ls = FmLowSpeedSteering(CP, FakeParams({SMOOTH_PARAM: False, CRAWL_PARAM: True}))
  prev, out, states, held = 0.0, [], [], []
  for i in range(frames):
    v, plan = (1.5, STRAIGHT) if i < 20 else leave
    ls.update()
    prev = ls.crawl(request, prev, v, *plan, True)
    assert type(prev) is float
    out.append(prev)
    states.append(ls.crawl_state)
    held.append(ls.held)
  return out, states, held


@pytest.mark.parametrize("leave, seconds", [((3.5, STRAIGHT), CRAWL_BLEND_S), ((1.5, BENDING), CRAWL_BLEND_BEND_S)],
                         ids=["speed above the hold speed", "path bends"])
def test_leaving_a_hold_crossfades_and_is_reported_as_fading_out(leave, seconds):
  # AdventurePilot d2bfa70f2: the hold no longer steps to the request when it ends; the setting stays on
  n = round(seconds / DT_MDL)
  out, states, held = _hold_then_leave(leave)
  assert out[:20] == [0.0] * 20 and states[:20] == [CRAWL_HOLDING] * 20 and all(held[:20])
  steps = [b - a for a, b in pairwise(out[19:])]
  assert all(st >= 0 for st in steps) and max(steps) <= 0.06 / n + 1e-12  # no jump to the request
  assert set(states[20:20 + n - 1]) == {CRAWL_RELEASING}
  # `held` (Turn Boost leaves its boost out) for as long as any of the held value is in the output, and no longer
  assert all(held[20:20 + n - 1])
  assert all(h == (o != 0.06) for h, o in zip(held[20 + n:], out[20 + n:], strict=True))
  assert out[-1] == 0.06 and states[-1] == CRAWL_ON and not held[-1]


def test_setting_off_never_holds_with_the_reworked_hold():
  # approach from above the hold speed, crawl, stand, pull away: with the setting off every frame is the request
  ls = FmLowSpeedSteering(CP, FakeParams({SMOOTH_PARAM: False, CRAWL_PARAM: False}))
  prev = 0.0
  for i in range(400):
    v = max(0.0, 5.0 - 0.05 * i) if i < 200 else 0.03 * (i - 200)
    request = 0.03 * math.sin(i * 0.4)
    ls.update()
    prev = ls.crawl(request, prev, v, *STRAIGHT, True)
    assert prev == request and not ls.held and ls.crawl_state == CRAWL_OFF


def test_fill_and_controlsd_reader():
  params = FakeParams({SMOOTH_PARAM: True, CRAWL_PARAM: True})
  ls = FmLowSpeedSteering(CP, params)
  ls.update()
  md = SimpleNamespace(fmLatSmoothScale=0.0, fmCrawlHold=CRAWL_NOT_REPORTED)
  # before modeld reports: the setting read at start
  assert smooth_scale_from_model(md, False, 0.0) == 0.0
  assert smooth_scale_from_model(md, True, 1.0) == 1.0  # a modelDataV2SP without the field (old modeld / replay)
  ls.fill(md)
  assert md.fmCrawlHold == CRAWL_ON and md.fmLatSmoothScale == 1.0
  assert smooth_scale_from_model(md, True, 0.0) == 1.0
  ls.crawl(0.05, 0.0, 1.5, *STRAIGHT, True)
  ls.fill(md)
  assert md.fmCrawlHold == CRAWL_HOLDING
