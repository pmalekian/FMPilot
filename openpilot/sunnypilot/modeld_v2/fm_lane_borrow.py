"""
FM Pilot: Borrow a Missing Lane Line (FM_BlendfulBorrowLine, Rivian, off by default, Dec 2026).

When the comma's model loses one near lane line but still sees the other confidently, Blendful (blendful.py) first
treats the fading line as "dropping" and lets go of the lines (the model drives laneless), and only once the line has
been gone ~3 s does it center on the lone line at half trust on a straight. Dec 1-9 logs: 472 such dropouts with no
blinker, turn or lane change, median 0.9 s, 90 % under 4.2 s; Rivian's windshield camera saw both near lines through
351 of them (fmCarState, the red panda's front-object tap).

This hands Blendful, in a copy of the model output, a stand-in for the missing line, so it keeps centering through a
short dropout. What Rivian does and doesn't do here:
- Rivian confirms the missing line and gives the width. It must be detecting both near lines now (FO_Lane*Detected 3;
  2 is a coasting, predicted line: its range is frozen in 97 % of frames, median 16 m vs 47 m), at a width that, scaled
  to the comma's (Rivian's lanes read ~11 % wider; the scale is learned per drive), is within WIDTH_TOL of the width the
  comma saw recently, inside Blendful's own lane width clip, and not moving (WIDTH_JUMP over JUMP_S). Its line on the
  shared stripe must sit where it usually does against the comma's (the per-side offset learned while both saw both
  lines, within SHIFT_TOL), so a Rivian line that is a different stripe doesn't count. And Rivian's two lines must be
  parallel (headings within HEADING_DIV): where they aren't (a split, a taper, a merge, a turn lane opening), the
  borrow stays off.
- The drawn line is the comma's own confident line shifted sideways by that scaled width: always parallel to the shared
  line, with the comma line's shape ahead (preserving the recent lane width, as asked). Rivian's heading and curvature
  only gate it; they don't shape it. Rivian's frame offset (~0.25 m) cancels in the width.
- What it learns (the comma's width, the scale, the per-side offsets) comes only from frames where both comma lines
  stayed sure and steady for the next LEARN_DELAY_S (so the frames just before a dropout, when a fading line can pull the
  comma's width in, are never learned), and an input far from what was learned is skipped unless REANCHOR_N of them in a
  row agree (a new road).
- Fresh data only: fmCarState alive and Rivian's frames fresh, the borrowed side seen at least MIN_RANGE ahead.
- Brief: the conditions must hold ENTRY_S before it fades in (fewer flickers), and at most MAX_BORROW_S of real time per
  dropout from when it starts, then it fades out and waits until the comma sees the line again.
- Fades in over FADE_IN_S and out over FADE_OUT_S (smoothstep of a linear ramp): the line, its probability and its std
  are blended from the model's own by the weight, so weight 0 is exactly the model's output.
- Never during a signaled turn (either blinker, the lane turn controller's direction even while Queue Guard withholds
  the turn desire, a Queue Guard hold), a lane change, or for SUPPRESS_HOLD_S after (it drops out at once, Blendful's own
  rate limits smooth that); never below MIN_SPEED; never with both comma lines gone (intersections).
Blendful's own "line gone" tracker keeps reading the model's real probabilities (the copy carries them above RAW_MARK_W),
so a long dropout still hands over to Blendful's lone-line mode at the usual time and the fade-out lands there.

modelV2 is never changed. modeld runs a second Blendful on the other input (without the borrow while it drives, with it
while the toggle is off) and logs its curvature, so every drive shows both. Logged in modelDataV2SP.fmBorrow*.
FM Pilot's own; Rivian's lane decode: FM_PILOT_HANDOFF.md (Dec 2-9 research).

AdventurePilot port (fm-ap-dev-src, row 19): ported unchanged from FM Pilot c6f282951 for Blendful. It also serves
AdventurePilot's Lane Centering (lane_centering.py, in controlsd): modeld runs the borrow while either centering is on,
and with the toggle on controlsd hands Lane Centering a view of modelV2 with the same blend (borrowed_model_v2, from the
logged fmBorrowSide / Weight / Width), so Lane Centering sees two lines and its One-Line Mode has nothing to do.
"""
from collections import deque

import numpy as np

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.fm_rivian_lanes import ShadowLanes
from openpilot.sunnypilot.modeld_v2.blendful import LANE_WIDTH_CLIP, Blendful

PARAM = "FM_BlendfulBorrowLine"

LOST_PROB = 0.5        # the comma's line is missing below this
BACK_PROB = 0.6        # and has it back above this
CONF_PROB = 0.6        # the line it still sees, at least this sure
CONF_STD = 0.4         # m, and its std at most this (Blendful's line std scale is 0.2-0.6)
BOTH_PROB = 0.7        # both comma lines this sure: learn the width, scale and offsets
BOTH_STD = 0.3
MIN_SPEED = 4.5        # m/s (10 mph)
DETECTED = 3           # Rivian's FO_Lane*Detected for a line it sees now (2: coasting, a predicted line; 0: none)
RIVIAN_SEEN_S = 0.5    # Rivian detecting both near lines this long
MIN_RANGE = 15.0       # m, Rivian sees the borrowed line at least this far ahead (p1 17 m on Dec 1-9)
HEADING_DIV = 0.01     # rad, Rivian's right minus left heading: parallel lines. 0.01 rad over 30 m (1.5 s ahead at 20 m/s)
#                        is WIDTH_TOL. Dec 1-9, both detected: 5.8 % of frames are over it, and Rivian's width then
#                        changes > 0.3 m within 1.5 s in 10-79 % of them (1.3 % under 0.005 rad)
RECENT_S = 3.0         # the comma saw both lines surely within this when the borrow starts
WIDTH_AGE_S = 10.0     # and the width it learned (LEARN_DELAY_S behind) was seen within this
WIDTH_TOL = 0.3        # m, borrowed width vs the recent comma width
WIDTH_JUMP = 0.2       # m, Rivian's (scaled) width moving more than this over JUMP_S is a split or a new stripe
JUMP_S = 0.5
SHIFT_TOL = 0.3        # m, Rivian's line on the shared stripe vs where it usually sits against the comma's
LEARN_WIDTH = (2.6, 4.5)  # m, comma widths it learns from
BORROW_WIDTH = LANE_WIDTH_CLIP  # m, Blendful's own lane width clip: never borrow a width outside it
RATIO_INIT = 0.888     # comma width / Rivian width, Dec 1-9 median (per-route medians 0.81-0.91)
RATIO_CLIP = (0.8, 0.98)  # a sample outside this is skipped
RATIO_MIN_N = 20       # scale samples learned this drive before it borrows
LEARN_DELAY_S = 0.5    # learn a frame only once both comma lines have stayed sure this long after it (Dec 1-9: with
#                        both lines sure, the comma's width in the last second before a dropout is within 0.1 m of 3 s
#                        earlier, median +0.01, p10 -0.09; 1.0 s lost a quarter of the borrows, learned no better values)
LEARN_STEADY = 0.15    # m, and its comma width is within this of the median over that time
RATIO_GATE = 0.05      # skip a sample this far from the learned value (scale)
SHIFT_GATE = 0.25      # m (per-side offset)
WIDTH_GATE = 0.3       # m (the comma's width)
REANCHOR_N = 40        # unless this many skipped samples in a row all sit on one side of it: move there (a new road)
ENTRY_S = 0.15         # the conditions hold this long before it fades in (Dec 1-9 replay: halves the weight runs that
#                        fade out before reaching 0.5, 441 -> 223, for 125 -> 99 borrows; 0.3 s: 156 but 67 borrows, and
#                        the fade must be well up by ~0.5 s into a dropout, when Blendful's own "dropping" check lets go)
MAX_BORROW_S = 3.0     # real time from when it starts, per dropout
FADE_IN_S = 1.0
FADE_OUT_S = 1.0
SUPPRESS_HOLD_S = 2.0
BORROW_PROB = 0.8      # the borrowed line's probability (at most the comma's other line's)
BORROW_STD_MIN = 0.15  # m
RAW_MARK_W = 0.1       # above this weight the copy carries the model's own probabilities for Blendful

# fmBorrowReason
(BORROWING, OFF, BOTH_SEEN, NO_LINES, SUPPRESSED, SLOW, STALE, RIVIAN_LINES, NO_RECENT, WIDTH, SHIFT, JUMP, CAPPED,
 HEADING, ENTRY) = range(15)
REASONS = ("borrowing", "off", "both seen", "no confident line", "suppressed", "slow", "Rivian stale", "Rivian lines",
           "no recent width", "width", "shared stripe", "width moving", "capped", "lines diverge", "settling")


def smoothstep(x: float) -> float:
  x = min(max(x, 0.0), 1.0)
  return x * x * (3.0 - 2.0 * x)


class Learned:
  """A first-order filter that skips an input more than `gate` from its state; REANCHOR_N skipped inputs in a row that
  all sit on one side of it move it to their median (a new road or lane width, not an outlier)."""
  def __init__(self, x0: float, rc: float, gate: float, initialized: bool):
    self.f = FirstOrderFilter(x0, rc, DT_MDL, initialized=initialized)
    self.gate = gate
    self.n = 0  # samples taken
    self.skipped: deque[float] = deque(maxlen=REANCHOR_N)

  @property
  def x(self) -> float:
    return self.f.x

  @property
  def initialized(self) -> bool:
    return self.f.initialized

  def update(self, v: float) -> bool:
    if self.f.initialized and abs(v - self.f.x) > self.gate:
      self.skipped.append(v)
      if len(self.skipped) == REANCHOR_N and (min(self.skipped) > self.f.x or max(self.skipped) < self.f.x):
        self.f.x = float(np.median(self.skipped))
        self.skipped.clear()
        self.n += 1
        return True
      return False
    self.skipped.clear()
    self.f.update(v)
    self.n += 1
    return True


class FmLaneBorrow:
  def __init__(self):
    self.ratio = Learned(RATIO_INIT, 5.0, RATIO_GATE, initialized=True)
    self.width = Learned(3.0, 2.0, WIDTH_GATE, initialized=False)  # the comma's own lane width, both lines sure
    self.shift = [Learned(0.0, 3.0, SHIFT_GATE, initialized=False) for _ in range(2)]  # comma - Rivian, left/right
    self.pending: deque[tuple] = deque()  # samples waiting LEARN_DELAY_S
    self.width_age = 1e3        # s since the newest learned comma width was seen
    self.since_both = 1e3       # s since the comma last saw both lines surely
    self.rivian_seen_s = 0.0
    self.suppress_s = 1e3       # s since the last suppressing condition
    self.width_hist: list[float] = []
    self.ok_s = 0.0             # s the conditions have held (entry debounce)
    self.ramp = 0.0             # linear fade 0-1
    self.weight = 0.0           # smoothstep(ramp)
    self.side = 0               # -1 left, +1 right: the line being borrowed (kept while that side stays missing)
    self.borrow_s = 0.0         # real time since the side was set
    self.capped = False
    self.reason = OFF
    self.borrow_width = 0.0
    self.shift_now = float('nan')  # m, comma minus Rivian on the shared stripe this frame (NaN: not measured)
    self.heading_div = 0.0      # rad, Rivian's right minus left heading
    self.heading_hist: list[float] = []

  def reset(self) -> None:
    self.__init__()

  def update(self, model_output: dict, fm, fm_fresh: bool, v_ego: float, suppress: bool, enabled: bool = True) -> dict:
    """model_output: modeld's raw output (not changed). fm: fmCarState; fm_fresh: it is alive. suppress: a signaled turn,
    Queue Guard hold or lane change. Returns the model output Blendful should use: the same dict while the weight is 0,
    else a copy with the borrowed line blended in."""
    if not enabled:
      if self.weight or self.side or self.width.initialized:
        self.reset()
      return model_output

    probs = model_output['lane_lines_prob'][0, 1::2]
    lines = model_output['lane_lines'][0, :, :, 0]
    stds = model_output['lane_lines_stds'][0, :, :, 0]
    p_l, p_r = float(probs[1]), float(probs[2])
    sd_l, sd_r = float(stds[1, 0]), float(stds[2, 0])

    self.suppress_s = 0.0 if suppress else self.suppress_s + DT_MDL
    fresh = bool(fm_fresh and fm is not None and fm.rivianLanesFresh)
    r_left = fresh and fm.rivianLeftDetected == DETECTED
    r_right = fresh and fm.rivianRightDetected == DETECTED
    r_both = r_left and r_right
    self.rivian_seen_s = self.rivian_seen_s + DT_MDL if r_both else 0.0
    r_width = float(fm.rivianRightOffset - fm.rivianLeftOffset) if r_both else float('nan')
    self.heading_div = float(fm.rivianRightHeading - fm.rivianLeftHeading) if r_both else 0.0
    self.heading_hist.append(abs(self.heading_div))
    del self.heading_hist[:-int(round(JUMP_S / DT_MDL)) - 1]

    self._learn(lines, p_l, p_r, sd_l, sd_r, v_ego, fm, r_both, r_width)

    scaled = self.ratio.x * r_width if r_both else float('nan')
    self.width_hist.append(scaled)
    del self.width_hist[:-int(round(JUMP_S / DT_MDL)) - 1]

    # which side is missing
    if p_r < LOST_PROB and p_l >= CONF_PROB and sd_l <= CONF_STD:
      missing = 1
    elif p_l < LOST_PROB and p_r >= CONF_PROB and sd_r <= CONF_STD:
      missing = -1
    else:
      missing = 0
    if missing and self.side and missing != self.side:
      missing = 0  # the other line went: no flip mid-borrow
    back = self.side != 0 and (p_l if self.side < 0 else p_r) > BACK_PROB

    # the shared stripe, comma minus Rivian there: measured (and logged) every frame it can be, before any check
    s_side = self.side or missing
    if s_side and (r_right if s_side < 0 else r_left):
      self.shift_now = float(lines[2, 0] - fm.rivianRightOffset) if s_side < 0 else float(lines[1, 0] - fm.rivianLeftOffset)
    else:
      self.shift_now = float('nan')

    reason = self._check(missing, back, fresh, r_both, v_ego, scaled, fm, p_l, p_r)
    if reason == BORROWING:
      self.ok_s += DT_MDL
      if self.ok_s < ENTRY_S - 1e-6:
        reason = ENTRY  # the entry debounce
    else:
      self.ok_s = 0.0
    if reason == BORROWING and not self.side:
      self.side, self.borrow_s, self.capped = missing, 0.0, False
    if self.side:
      self.borrow_s += DT_MDL  # real time, through any fade-out and back
      if self.borrow_s >= MAX_BORROW_S - 1e-6:
        self.capped = True
      if self.capped and reason == BORROWING:
        reason = CAPPED
    target = 1.0 if (reason == BORROWING and self.side) else 0.0
    if reason == SUPPRESSED:
      self.ramp = 0.0  # a signaled turn, Queue Guard hold or lane change: off at once (Blendful's own limits smooth it)
    elif target > self.ramp:
      self.ramp = min(self.ramp + DT_MDL / FADE_IN_S, 1.0)
    elif target < self.ramp:  # (at target: hold; it used to step down and back up every other frame at full weight)
      self.ramp = max(self.ramp - DT_MDL / FADE_OUT_S, 0.0)
    if reason == BORROWING and self.side:
      self.borrow_width = float(np.clip(scaled, *BORROW_WIDTH))  # frozen through the fade-out
    self.weight = smoothstep(self.ramp)
    self.reason = reason
    if self.weight <= 0.0:
      if self.side and missing != self.side:  # the dropout is over: the next one gets its own MAX_BORROW_S
        self.side, self.borrow_s, self.capped = 0, 0.0, False
      return model_output
    return self._blend(model_output, lines, stds, probs)

  def _learn(self, lines, p_l: float, p_r: float, sd_l: float, sd_r: float, v_ego: float, fm, r_both: bool,
             r_width: float) -> None:
    """Queue this frame's comma width (and Rivian's scale and per-side offsets) while both comma lines are sure; learn a
    frame only after LEARN_DELAY_S more of them, and only if its width matches their median."""
    c_width = float(lines[2, 0] - lines[1, 0])
    sure = (p_l > BOTH_PROB and p_r > BOTH_PROB and sd_l < BOTH_STD and sd_r < BOTH_STD and v_ego >= MIN_SPEED and
            self.suppress_s >= SUPPRESS_HOLD_S and LEARN_WIDTH[0] < c_width < LEARN_WIDTH[1])
    self.width_age += DT_MDL
    self.since_both = 0.0 if sure else self.since_both + DT_MDL
    if not sure:
      self.pending.clear()  # a frame just before a dropout (or a turn) is never learned
      return
    r_ok = (r_both and self.rivian_seen_s >= RIVIAN_SEEN_S and LEARN_WIDTH[0] < r_width < 5.5 and
            abs(self.heading_div) <= HEADING_DIV)
    self.pending.append((c_width, r_width if r_ok else float('nan'),
                         float(lines[1, 0] - fm.rivianLeftOffset) if r_ok else 0.0,
                         float(lines[2, 0] - fm.rivianRightOffset) if r_ok else 0.0))
    if len(self.pending) <= int(round(LEARN_DELAY_S / DT_MDL)):
      return
    c_w, r_w, s_l, s_r = self.pending.popleft()
    if abs(c_w - float(np.median([s[0] for s in self.pending]))) > LEARN_STEADY:
      return
    if self.width.update(c_w):
      self.width_age = LEARN_DELAY_S
    if np.isfinite(r_w):
      ratio = c_w / r_w
      if RATIO_CLIP[0] <= ratio <= RATIO_CLIP[1]:
        self.ratio.update(ratio)
      self.shift[0].update(s_l)
      self.shift[1].update(s_r)

  def _check(self, missing: int, back: bool, fresh: bool, r_both: bool, v_ego: float, scaled: float, fm,
             p_l: float, p_r: float) -> int:
    if self.suppress_s < SUPPRESS_HOLD_S:
      return SUPPRESSED
    if self.capped:
      return CAPPED
    if back:
      return BOTH_SEEN
    if missing == 0:
      return NO_LINES if min(p_l, p_r) < LOST_PROB else BOTH_SEEN
    if v_ego < MIN_SPEED:
      return SLOW
    if not fresh:
      return STALE
    side_range = fm.rivianLeftRange if missing < 0 else fm.rivianRightRange
    if not r_both or self.rivian_seen_s < RIVIAN_SEEN_S or side_range < MIN_RANGE:
      return RIVIAN_LINES
    if not self.width.initialized or self.ratio.n < RATIO_MIN_N or \
       (self.side == 0 and (self.since_both > RECENT_S or self.width_age > WIDTH_AGE_S)):
      return NO_RECENT
    if not (BORROW_WIDTH[0] <= scaled <= BORROW_WIDTH[1]) or abs(scaled - self.width.x) > WIDTH_TOL:
      return WIDTH
    hist = [w for w in self.width_hist if np.isfinite(w)]
    if len(hist) < len(self.width_hist) or max(hist) - min(hist) > WIDTH_JUMP:
      return JUMP
    if max(self.heading_hist) > HEADING_DIV:  # held JUMP_S, so a heading near the limit doesn't toggle it
      return HEADING
    # the shared stripe: Rivian's line there sits where it usually does against the comma's (else it is another stripe)
    shared = 1 if missing < 0 else 0  # self.shift index: the right line is shared when the left is missing
    if not self.shift[shared].initialized or not np.isfinite(self.shift_now) or \
       abs(self.shift_now - self.shift[shared].x) > SHIFT_TOL:
      return SHIFT
    return BORROWING

  def _blend(self, model_output: dict, lines, stds, probs) -> dict:
    m, o = (1, 2) if self.side < 0 else (2, 1)
    w = self.weight
    out = dict(model_output)
    new_lines = model_output['lane_lines'].copy()
    new_stds = model_output['lane_lines_stds'].copy()
    new_probs = model_output['lane_lines_prob'].copy()
    borrowed = lines[o] + (-self.borrow_width if m == 1 else self.borrow_width)  # parallel to the shared line
    new_lines[0, m, :, 0] = (1 - w) * lines[m] + w * borrowed
    new_stds[0, m, :, 0] = (1 - w) * stds[m] + w * np.maximum(stds[o], BORROW_STD_MIN)
    p_b = min(float(probs[o]), BORROW_PROB)
    new_probs[0, 2 * m + 1] = (1 - w) * float(probs[m]) + w * p_b
    out['lane_lines'], out['lane_lines_stds'], out['lane_lines_prob'] = new_lines, new_stds, new_probs
    if w >= RAW_MARK_W:  # Blendful's "line gone" tracker reads the model's own; below this it learns its width as usual
      out['fm_raw_lane_lines_prob'] = model_output['lane_lines_prob']
    return out


def borrow_suppressed(carstate, dh) -> bool:
  """A signaled turn or lane change: either blinker, the lane turn controller's direction (not DH.lane_turn_direction,
  which Queue Guard blanks during a hold), a Queue Guard hold, or a lane change under way. modeld calls this before
  DH.update, so the DesireHelper parts are the previous frame's (50 ms old); the blinkers are this frame's carState."""
  from openpilot.cereal import custom, log
  return bool(carstate.leftBlinker or carstate.rightBlinker or dh.fm_queue_hold or
              dh.lane_turn_controller.get_turn_direction() != custom.ModelDataV2SP.TurnDirection.none or
              dh.lane_change_state != log.LaneChangeState.off)


def borrow_inputs(borrow: FmLaneBorrow, model_output: dict, fm, fm_fresh: bool, v_ego: float, suppress_fn,
                  enabled: bool, on: bool) -> tuple[dict, dict]:
  """modeld's glue: (the driving Blendful's input, the alternate's). The borrow runs every frame Blendful is on; with the
  toggle on its copy drives, else it is only logged. Any error in it (or in suppress_fn) resets it and both get
  model_output, so Blendful drives exactly as with the toggle off."""
  try:
    borrow_input = borrow.update(model_output, fm, fm_fresh, v_ego, suppress_fn(), enabled=enabled)
  except Exception:
    from openpilot.common.swaglog import cloudlog
    cloudlog.exception("FM Pilot lane borrow failed")
    borrow.reset()
    borrow_input = model_output
  return (borrow_input, model_output) if on else (model_output, borrow_input)


def blend_pair(main, alt, main_input: dict, alt_input: dict, raw_input: dict, v_ego: float, active: bool, enabled: bool,
               model_curvature: float) -> float:
  """Blendful `main` on main_input (its correction drives) and `alt` on alt_input (only logged: a failure there resets
  it and never stops modeld). If `main` fails on a borrowed input, it runs again on the model's own (raw_input)."""
  from openpilot.common.swaglog import cloudlog
  try:
    alt.update(alt_input, v_ego, active, model_curvature, enabled=enabled)
  except Exception:
    cloudlog.exception("FM Pilot lane borrow: the alternate Blendful failed")
    alt.__init__(alt.min_speed)  # (AdventurePilot port: keeps Blendful Minimum Speed)
  if main_input is raw_input:
    return main.update(raw_input, v_ego, active, model_curvature, enabled=enabled)
  try:
    return main.update(main_input, v_ego, active, model_curvature, enabled=enabled)
  except Exception:
    cloudlog.exception("FM Pilot lane borrow: Blendful on the borrowed line failed, using the model's own")
    return main.update(raw_input, v_ego, active, model_curvature, enabled=enabled)


TRIAL_KEYS = ('lane_lines', 'lane_lines_stds', 'lane_lines_prob', 'plan')  # all the trial's Borrow and Blendful read
TRIAL_CORES = {0, 1, 2, 3}  # off modeld's core 7 (and card/selfdrived's 4, ui's 5, controlsd/camerad's 6)


class BorrowTrialCore:
  """Independent full-heading comparison. No output from this class goes to either centering controller."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.borrow = FmLaneBorrow()
    self.blend = Blendful()
    self.running = False

  def step(self, model_output: dict, lanes, available: bool, v_ego: float, suppressed: bool, active: bool,
           blendful_enabled: bool, model_curvature: float, min_speed: float) -> dict | None:
    """One frame of the comparison; None when it has nothing to log this frame."""
    if not available and not self.running:
      return None
    self.running = True
    # Advance the dropout and fade timers even if the source disappears.
    trial = self.borrow.update(model_output, lanes, available, v_ego, suppressed)
    self.blend.min_speed = min_speed
    k = self.blend.update(trial, v_ego, active, model_curvature, enabled=blendful_enabled)
    return {'side': int(self.borrow.side), 'weight': float(self.borrow.weight), 'width': float(self.borrow.borrow_width),
            'reason': int(self.borrow.reason), 'curvature': float(k), 'blendful': bool(blendful_enabled),
            'headingDelta': int(lanes.heading_delta) if lanes is not None else 0, 'scaleSamples': int(self.borrow.ratio.n),
            'geometryAvailable': bool(available)}


LANE_FIELDS = ('rivianLanesFresh', 'rivianLeftDetected', 'rivianRightDetected', 'rivianLeftSeen', 'rivianRightSeen',
               'rivianLeftRange', 'rivianRightRange', 'rivianLeftOffset', 'rivianRightOffset', 'heading_delta',
               'rivianLeftHeading', 'rivianRightHeading', 'rivianLeftCurvature', 'rivianRightCurvature')
OUT_FIELDS = ('side', 'weight', 'width', 'reason', 'curvature', 'blendful', 'headingDelta', 'scaleSamples', 'geometryAvailable')
# plan: x and y only (Blendful reads columns 0-1)
_SHAPES = (('lane_lines', (1, 4, 33, 1)), ('lane_lines_stds', (1, 4, 33, 1)), ('lane_lines_prob', (1, 8)), ('plan', (1, 33, 2)))
_ARRAYS = sum(int(np.prod(shape)) for _, shape in _SHAPES)
# one slot: [kind (1 job, 2 reset), arrays..., lanes present, lane fields..., available, v, suppressed, active, blendful, k, min speed]
SLOT = 1 + _ARRAYS + 1 + len(LANE_FIELDS) + 7
RING = 16          # frames the worker may fall behind before it starts over
POLL_S = 0.005     # the worker looks for new frames every 5 ms (a log, never read by controls)


def _pack(slot: np.ndarray, job) -> None:
  if job is None:
    slot[0] = 2
    return
  model_output, lanes, available, v_ego, suppressed, active, blendful_enabled, model_curvature, min_speed = job
  slot[0], o = 1, 1
  for key, shape in _SHAPES:
    a = model_output[key]
    a = a[..., :1] if a.ndim == 4 else a[..., :2] if key == 'plan' else a
    n = int(np.prod(shape))
    slot[o:o + n] = np.asarray(a, dtype=np.float64).reshape(-1)[:n]
    o += n
  slot[o] = lanes is not None
  o += 1
  if lanes is not None:
    slot[o:o + len(LANE_FIELDS)] = [float(getattr(lanes, f)) for f in LANE_FIELDS]
  o += len(LANE_FIELDS)
  slot[o:o + 7] = (available, v_ego, suppressed, active, blendful_enabled, model_curvature, min_speed)


def _unpack(slot: np.ndarray):
  from types import SimpleNamespace
  if slot[0] == 2:
    return None
  o, model_output = 1, {}
  for key, shape in _SHAPES:
    n = int(np.prod(shape))
    model_output[key] = slot[o:o + n].astype(np.float32).reshape(shape)
    o += n
  present = bool(slot[o])
  o += 1
  lanes = SimpleNamespace(**dict(zip(LANE_FIELDS, slot[o:o + len(LANE_FIELDS)].tolist(), strict=True))) if present else None
  if lanes is not None:
    lanes.rivianLanesFresh = bool(lanes.rivianLanesFresh)
    lanes.rivianLeftSeen, lanes.rivianRightSeen = bool(lanes.rivianLeftSeen), bool(lanes.rivianRightSeen)
    lanes.heading_delta = int(lanes.heading_delta)
  o += len(LANE_FIELDS)
  a, v, sup, act, blend, k, mins = slot[o:o + 7].tolist()
  return model_output, lanes, bool(a), v, bool(sup), bool(act), bool(blend), k, mins


_HDR = 3 + len(OUT_FIELDS)  # [frames written, frames done, has result, result fields...] then the ring


def _views(buf):
  arr = np.ndarray((_HDR + RING * SLOT,), dtype=np.float64, buffer=buf)
  return arr, arr[_HDR:].reshape(RING, SLOT)


def worker_main(name: str) -> None:
  """FM Pilot: the comparison in its own small process (python -m openpilot.sunnypilot.modeld_v2.fm_lane_borrow <shm>)
  on cores 0-3, so its ~0.7 ms of Python per frame (two Blendful passes' worth of numpy on a comma 4) stays off modeld's
  core and out of modeld's GIL (tinygrad's GPU wait spins in Python). modeld only copies the frame's numbers into
  shared memory; this process works through every frame in order."""
  import ctypes
  import os
  import signal
  import time
  from multiprocessing import resource_tracker, shared_memory
  try:
    ctypes.CDLL(None).prctl(1, signal.SIGKILL)  # PR_SET_PDEATHSIG: go when modeld goes
    os.sched_setaffinity(0, TRIAL_CORES)
    os.nice(10)
  except (OSError, AttributeError):
    pass
  shm = shared_memory.SharedMemory(name=name)
  try:
    resource_tracker.unregister(shm._name, 'shared_memory')  # modeld owns the segment; don't unlink it when we exit
  except Exception:
    pass
  hdr, ring = _views(shm.buf)
  core, done = BorrowTrialCore(), int(hdr[1])
  while True:
    written = int(hdr[0])
    if written - done > RING:  # fell behind: start over from the newest frame
      core.reset()
      done = written - 1
    while done < written:
      slot = ring[done % RING].copy()
      done += 1
      try:
        job = _unpack(slot)
        r = None if job is None else core.step(*job)
        if job is None:
          core.reset()
      except Exception:
        core.reset()
        r = None
      hdr[2] = 0.0 if r is None else 1.0
      if r is not None:
        hdr[3:3 + len(OUT_FIELDS)] = [float(r[f]) for f in OUT_FIELDS]
      hdr[1] = done  # last: the result for frame `done` is complete
    time.sleep(POLL_S)


def _typed(field: str, x: float):
  if field in ('blendful', 'geometryAvailable'):
    return bool(x)
  return int(x) if field in ('side', 'reason', 'headingDelta', 'scaleSamples') else float(x)


class BorrowTrial:
  """modeld's side of the comparison: copies each frame's inputs into shared memory for the worker process and logs the
  newest finished result in modelDataV2SP.fmBorrowTrial (normally one or two frames, 50-100 ms, behind the rest of the
  message). Without a worker (it failed to start or died) the comparison logs nothing (valid false); driving is never
  affected."""

  WORKER_MODULE = 'openpilot.sunnypilot.modeld_v2.fm_lane_borrow'

  def __init__(self, in_process: bool = False):
    self.in_process = in_process
    self.core = BorrowTrialCore() if in_process else None
    self.proc = None
    self.latest = None
    self.enabled = False
    self.written = 0
    if not in_process:
      self._start()

  def _start(self) -> None:
    import atexit
    import subprocess
    import sys
    from multiprocessing import shared_memory
    try:
      self.shm = shared_memory.SharedMemory(create=True, size=(_HDR + RING * SLOT) * 8)
      self.hdr, self.ring = _views(self.shm.buf)
      self.hdr[:] = 0.0
      self.proc = subprocess.Popen([sys.executable, '-m', self.WORKER_MODULE, self.shm.name])
      atexit.register(self._stop)
    except Exception:
      from openpilot.common.swaglog import cloudlog
      cloudlog.exception("FM Pilot lane borrow comparison: worker did not start")
      self.proc = None

  def _stop(self) -> None:
    try:
      if self.proc is not None:
        self.proc.kill()
      self.shm.close()
      self.shm.unlink()
    except Exception:
      pass

  def _alive(self) -> bool:
    return self.proc is not None and self.proc.poll() is None

  def _read(self) -> None:
    done = int(self.hdr[1])
    if done <= 0:
      return
    vals = self.hdr[2:3 + len(OUT_FIELDS)].copy()
    if int(self.hdr[1]) != done:  # the worker wrote while we read: keep the previous result this frame
      return
    if vals[0] == 0.0:
      self.latest = None
    else:
      self.latest = {f: _typed(f, x) for f, x in zip(OUT_FIELDS, vals[1:], strict=True)}

  def log(self, msg, model_output: dict, fm, fresh: bool, v_ego: float, car_state, dh, active: bool,
          blendful_enabled: bool, lane_centering_enabled: bool, model_curvature: float, min_speed: float) -> None:
    try:
      if not (blendful_enabled or lane_centering_enabled):
        if self.enabled:
          self.enabled, self.latest = False, None
          self._submit(None)
        return
      self.enabled = True
      available = bool(fresh and fm.rivianLanesFresh and fm.rivianGeometryValid)
      lanes = ShadowLanes(fm) if available else None
      self._submit((model_output, lanes, available, float(v_ego), borrow_suppressed(car_state, dh), bool(active),
                    bool(blendful_enabled), float(model_curvature), float(min_speed)))
      if self.latest is not None:
        out = msg.fmBorrowTrial
        for name, value in self.latest.items():
          setattr(out, name, value)
        out.valid = True
    except Exception:
      from openpilot.common.swaglog import cloudlog
      self.latest = None
      cloudlog.exception("FM Pilot lane borrow comparison failed")

  def _submit(self, job) -> None:
    if self.in_process:
      if job is None:
        self.core.reset()
        return
      try:
        self.latest = self.core.step(*job)
      except Exception:
        self.core.reset()
        self.latest = None
      return
    if not self._alive():
      self.latest = None
      return
    self._read()
    _pack(self.ring[self.written % RING], job)
    self.written += 1
    self.hdr[0] = self.written  # last: the slot is complete


class _Line:
  __slots__ = ('x', 'y')

  def __init__(self, x, y):
    self.x, self.y = x, y


class BorrowedModelV2:
  """AdventurePilot Lane Centering's view of modelV2 with the borrowed line: laneLines / laneLineProbs / laneLineStds
  carry the same blend as _blend (modelV2's lane line y are the model's lane_lines at X_IDXS; its stds are the first
  point's); everything else is modelV2's own."""

  def __init__(self, model_v2, side: int, weight: float, width: float):
    self._m = model_v2
    m, o = (1, 2) if side < 0 else (2, 1)
    w = float(weight)
    lines = [_Line(list(ll.x), list(ll.y)) for ll in model_v2.laneLines]
    probs = [float(p) for p in model_v2.laneLineProbs]
    stds = [float(s) for s in model_v2.laneLineStds]
    y_m, y_o = np.asarray(lines[m].y, dtype=float), np.asarray(lines[o].y, dtype=float)
    borrowed = y_o + (-width if m == 1 else width)
    lines[m] = _Line(lines[m].x, ((1 - w) * y_m + w * borrowed).tolist())
    stds[m] = (1 - w) * stds[m] + w * max(stds[o], BORROW_STD_MIN)
    probs[m] = (1 - w) * probs[m] + w * min(probs[o], BORROW_PROB)
    self.laneLines, self.laneLineProbs, self.laneLineStds = lines, probs, stds

  def __getattr__(self, name):
    return getattr(self._m, name)


def borrowed_model_v2(model_v2, mdv2sp, mdv2sp_ok: bool):
  """controlsd's glue for AdventurePilot Lane Centering: model_v2 itself unless the borrow toggle is on (modeld's
  fmBorrowOn) and a line is being borrowed (fmBorrowSide, weight above 0); then the borrowed view. Any error -> model_v2."""
  try:
    if not (mdv2sp_ok and mdv2sp.fmBorrowOn and mdv2sp.fmBorrowSide != 0 and mdv2sp.fmBorrowWeight > 0.0):
      return model_v2
    if len(model_v2.laneLines) < 3 or len(model_v2.laneLineProbs) < 3 or len(model_v2.laneLineStds) < 3:
      return model_v2
    width = float(mdv2sp.fmBorrowWidth)  # Float32 in the log: Blendful's clip ends (2.8, 4.5) come back a hair off
    if not (np.isfinite(width) and BORROW_WIDTH[0] - 0.01 <= width <= BORROW_WIDTH[1] + 0.01):
      return model_v2
    width = float(np.clip(width, *BORROW_WIDTH))
    return BorrowedModelV2(model_v2, int(mdv2sp.fmBorrowSide), min(float(mdv2sp.fmBorrowWeight), 1.0), width)
  except Exception:
    from openpilot.common.swaglog import cloudlog
    cloudlog.exception("FM Pilot lane borrow: Lane Centering's borrowed view failed, using modelV2")
    return model_v2


if __name__ == "__main__":
  import sys
  worker_main(sys.argv[1])
