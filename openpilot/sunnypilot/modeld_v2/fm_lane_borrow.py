"""
FM Pilot: Borrow a Missing Lane Line (FM_BlendfulBorrowLine, Rivian, off by default, Dec 2026).

When the comma's model loses one near lane line but still sees the other confidently, Blendful (blendful.py) first
treats the fading line as "dropping" and lets go of the lines (the model drives laneless), and only once the line has
been gone ~3 s does it center on the lone line at half trust on a straight. Dec 1-9 logs: 472 such dropouts with no
blinker, turn or lane change, median 0.9 s, 90 % under 4.2 s; Rivian's windshield camera saw both near lines through
351 of them (fmCarState, the red panda's front-object tap).

This builds the missing line from the line the comma still sees and Rivian's lane width, and hands it to Blendful in a
copy of the model output, so Blendful keeps centering through a short dropout:
- Alignment on the shared stripe: the borrowed line is the comma's own confident line moved sideways by Rivian's lane
  width (offset right minus offset left), scaled to the comma's (Rivian's lanes read ~11 % wider: median ratio 0.888
  over 104k frames, learned per drive). Rivian's frame offset (~0.25 m) cancels in the width; the shape ahead is the
  comma line's. Rivian's own line on the shared stripe must sit where it usually does against the comma's (the
  per-side offset learned while both saw both lines, within SHIFT_TOL), so a Rivian line that is a different stripe
  doesn't count.
- Lane width gate: the borrowed width must be within WIDTH_TOL of the width the comma last saw with both lines (within
  RECENT_S), and Rivian's width must not be moving (WIDTH_JUMP over JUMP_S): a farther stripe (a lane over, ~4.4-5 m)
  or a lane opening up is rejected.
- Fresh data only: fmCarState alive and Rivian's frames fresh, Rivian seeing both near lines for RIVIAN_SEEN_S, the
  borrowed side seen at least MIN_RANGE ahead.
- Brief: at most MAX_BORROW_S per dropout, then it fades out and waits until the comma sees both lines again.
- Fades in over FADE_IN_S and out over FADE_OUT_S (smoothstep of a linear ramp): the line, its probability and its
  std are blended from the model's own by the weight, so weight 0 is exactly the model's output.
- Never during a signaled turn (either blinker, the lane turn controller's direction even while Queue Guard withholds
  the turn desire, a Queue Guard hold), a lane change, or for SUPPRESS_HOLD_S after (it drops out at once, Blendful's own
  rate limits smooth that); never below MIN_SPEED; never with both comma lines gone (intersections).
Blendful's own "line gone" tracker keeps reading the model's real probabilities (the copy carries them), so a long
dropout still hands over to Blendful's lone-line mode at the usual time and the fade-out lands there.

modelV2 is never changed. modeld runs a second Blendful on the other input (without the borrow while it drives, with it
while the toggle is off) and logs its curvature, so every drive shows both. Logged in modelDataV2SP.fmBorrow*.
FM Pilot's own; Rivian's lane decode: FM_PILOT_HANDOFF.md (Dec 2-9 research).
"""
import numpy as np

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL

PARAM = "FM_BlendfulBorrowLine"

LOST_PROB = 0.5        # the comma's line is missing below this
BACK_PROB = 0.6        # and has it back above this
CONF_PROB = 0.6        # the line it still sees, at least this sure
CONF_STD = 0.4         # m, and its std at most this (Blendful's line std scale is 0.2-0.6)
BOTH_PROB = 0.7        # both comma lines this sure: learn the width, ratio and offsets
BOTH_STD = 0.3
MIN_SPEED = 4.5        # m/s (10 mph)
RIVIAN_SEEN_S = 0.5    # Rivian's both near lines seen this long
MIN_RANGE = 15.0       # m, Rivian sees the borrowed line at least this far ahead (p1 17 m on Dec 1-9)
RECENT_S = 3.0         # the comma saw both lines within this when the borrow starts
WIDTH_TOL = 0.3        # m, borrowed width vs the recent comma width
WIDTH_JUMP = 0.2       # m, Rivian's (scaled) width moving more than this over JUMP_S is a split or a new stripe
JUMP_S = 0.5
SHIFT_TOL = 0.3        # m, Rivian's line on the shared stripe vs where it usually sits against the comma's
WIDTH_CLIP = (2.6, 4.5)
RATIO_INIT = 0.888     # comma width / Rivian width, Dec 1-9 median (p5-p95 0.83-0.93)
RATIO_CLIP = (0.8, 0.98)
MAX_BORROW_S = 3.0
FADE_IN_S = 1.0
FADE_OUT_S = 1.0
SUPPRESS_HOLD_S = 2.0
BORROW_PROB = 0.8      # the borrowed line's probability (at most the comma's other line's)
BORROW_STD_MIN = 0.15  # m

# fmBorrowReason
BORROWING, OFF, BOTH_SEEN, NO_LINES, SUPPRESSED, SLOW, STALE, RIVIAN_LINES, NO_RECENT, WIDTH, SHIFT, JUMP, CAPPED = range(13)
REASONS = ("borrowing", "off", "both seen", "no confident line", "suppressed", "slow", "Rivian stale", "Rivian lines",
           "no recent width", "width", "shared stripe", "width moving", "capped")


def smoothstep(x: float) -> float:
  x = min(max(x, 0.0), 1.0)
  return x * x * (3.0 - 2.0 * x)


class FmLaneBorrow:
  def __init__(self):
    self.ratio = FirstOrderFilter(RATIO_INIT, 5.0, DT_MDL, initialized=False)
    self.width = FirstOrderFilter(3.0, 2.0, DT_MDL, initialized=False)  # the comma's own lane width, both lines sure
    self.shift = [FirstOrderFilter(0.0, 3.0, DT_MDL, initialized=False) for _ in range(2)]  # comma - Rivian, left/right
    self.since_both = 1e3       # s since the comma last saw both lines surely
    self.rivian_seen_s = 0.0
    self.suppress_s = 1e3       # s since the last suppressing condition
    self.width_hist: list[float] = []
    self.ramp = 0.0             # linear fade 0-1
    self.weight = 0.0           # smoothstep(ramp)
    self.side = 0               # -1 left, +1 right: the line being borrowed (kept through the fade-out)
    self.borrow_s = 0.0
    self.capped = False
    self.reason = OFF
    self.borrow_width = 0.0
    self.shift_now = 0.0

  def reset(self) -> None:
    self.__init__()

  def update(self, model_output: dict, fm, fm_fresh: bool, v_ego: float, suppress: bool, enabled: bool = True) -> dict:
    """model_output: modeld's raw output (not changed). fm: fmCarState; fm_fresh: it is alive. suppress: a signaled turn,
    Queue Guard hold or lane change. Returns the model output Blendful should use: the same dict while the weight is 0,
    else a copy with the borrowed line blended in."""
    if not enabled:
      if self.weight or self.side or self.since_both < 1e3:
        self.reset()
      return model_output

    probs = model_output['lane_lines_prob'][0, 1::2]
    lines = model_output['lane_lines'][0, :, :, 0]
    stds = model_output['lane_lines_stds'][0, :, :, 0]
    p_l, p_r = float(probs[1]), float(probs[2])
    sd_l, sd_r = float(stds[1, 0]), float(stds[2, 0])

    self.suppress_s = 0.0 if suppress else self.suppress_s + DT_MDL
    fresh = bool(fm_fresh and fm is not None and fm.rivianLanesFresh)
    r_both = fresh and fm.rivianLeftSeen and fm.rivianRightSeen
    self.rivian_seen_s = self.rivian_seen_s + DT_MDL if r_both else 0.0
    r_width = float(fm.rivianRightOffset - fm.rivianLeftOffset) if r_both else float('nan')

    # learn the comma's width, the scale and the offsets while both see both lines surely
    comma_both = p_l > BOTH_PROB and p_r > BOTH_PROB and sd_l < BOTH_STD and sd_r < BOTH_STD
    if comma_both and v_ego >= MIN_SPEED and self.suppress_s >= SUPPRESS_HOLD_S:
      c_width = float(lines[2, 0] - lines[1, 0])
      if WIDTH_CLIP[0] < c_width < WIDTH_CLIP[1]:
        self.width.update(c_width)
        self.since_both = 0.0
        if r_both and self.rivian_seen_s >= RIVIAN_SEEN_S and WIDTH_CLIP[0] < r_width < 5.5:
          self.ratio.update(float(np.clip(c_width / r_width, *RATIO_CLIP)))
          self.shift[0].update(float(lines[1, 0] - fm.rivianLeftOffset))
          self.shift[1].update(float(lines[2, 0] - fm.rivianRightOffset))
      else:
        self.since_both += DT_MDL
    else:
      self.since_both += DT_MDL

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

    reason = self._check(missing, back, fresh, r_both, v_ego, scaled, fm, lines, p_l, p_r)
    if reason == BORROWING and not self.side:
      self.side, self.borrow_s, self.capped = missing, 0.0, False
    if self.side and reason == BORROWING:
      self.borrow_s += DT_MDL
      if self.borrow_s >= MAX_BORROW_S:
        self.capped, reason = True, CAPPED
    target = 1.0 if (reason == BORROWING and self.side) else 0.0
    if reason == SUPPRESSED:
      self.ramp = 0.0  # a signaled turn, Queue Guard hold or lane change: off at once (Blendful's own limits smooth it)
    elif target > self.ramp:
      self.ramp = min(self.ramp + DT_MDL / FADE_IN_S, 1.0)
    else:
      self.ramp = max(self.ramp - DT_MDL / FADE_OUT_S, 0.0)
    if reason == BORROWING and self.side:
      self.borrow_width = float(np.clip(scaled, *WIDTH_CLIP))  # frozen through the fade-out
    self.weight = smoothstep(self.ramp)
    self.reason = reason
    if self.weight <= 0.0:
      if self.side and not (self.capped and missing == self.side):
        self.side = 0
      if self.side == 0:
        self.capped = False
      return model_output
    return self._blend(model_output, lines, stds, probs)

  def _check(self, missing: int, back: bool, fresh: bool, r_both: bool, v_ego: float, scaled: float, fm, lines,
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
    if not self.width.initialized or not self.ratio.initialized or (self.side == 0 and self.since_both > RECENT_S):
      return NO_RECENT
    if not (WIDTH_CLIP[0] < scaled < WIDTH_CLIP[1]) or abs(scaled - self.width.x) > WIDTH_TOL:
      return WIDTH
    hist = [w for w in self.width_hist if np.isfinite(w)]
    if len(hist) < len(self.width_hist) or max(hist) - min(hist) > WIDTH_JUMP:
      return JUMP
    # the shared stripe: Rivian's line there sits where it usually does against the comma's (else it is another stripe)
    shared = 1 if missing < 0 else 0  # self.shift index: the right line is shared when the left is missing
    self.shift_now = float(lines[2, 0] - fm.rivianRightOffset) if shared else float(lines[1, 0] - fm.rivianLeftOffset)
    if not self.shift[shared].initialized or abs(self.shift_now - self.shift[shared].x) > SHIFT_TOL:
      return SHIFT
    return BORROWING

  def _blend(self, model_output: dict, lines, stds, probs) -> dict:
    m, o = (1, 2) if self.side < 0 else (2, 1)
    w = self.weight
    out = dict(model_output)
    new_lines = model_output['lane_lines'].copy()
    new_stds = model_output['lane_lines_stds'].copy()
    new_probs = model_output['lane_lines_prob'].copy()
    borrowed = lines[o] + (-self.borrow_width if m == 1 else self.borrow_width)
    new_lines[0, m, :, 0] = (1 - w) * lines[m] + w * borrowed
    new_stds[0, m, :, 0] = (1 - w) * stds[m] + w * np.maximum(stds[o], BORROW_STD_MIN)
    p_b = min(float(probs[o]), BORROW_PROB)
    new_probs[0, 2 * m + 1] = (1 - w) * float(probs[m]) + w * p_b
    out['lane_lines'], out['lane_lines_stds'], out['lane_lines_prob'] = new_lines, new_stds, new_probs
    out['fm_raw_lane_lines_prob'] = model_output['lane_lines_prob']  # Blendful's "line gone" tracker reads the model's own
    return out


def borrow_suppressed(carstate, dh) -> bool:
  """A signaled turn or lane change: either blinker, the lane turn controller's direction (not DH.lane_turn_direction,
  which Queue Guard blanks during a hold), a Queue Guard hold, or a lane change under way."""
  from openpilot.cereal import custom, log
  return bool(carstate.leftBlinker or carstate.rightBlinker or dh.fm_queue_hold or
              dh.lane_turn_controller.get_turn_direction() != custom.ModelDataV2SP.TurnDirection.none or
              dh.lane_change_state != log.LaneChangeState.off)


def blend_pair(main, alt, main_input: dict, alt_input: dict, v_ego: float, active: bool, enabled: bool,
               model_curvature: float) -> float:
  """Blendful `main` on main_input (its correction drives) and `alt` on alt_input (only logged: a failure there resets
  it and never stops modeld)."""
  try:
    alt.update(alt_input, v_ego, active, model_curvature, enabled=enabled)
  except Exception:
    from openpilot.common.swaglog import cloudlog
    cloudlog.exception("FM Pilot lane borrow: the alternate Blendful failed")
    alt.__init__()
  return main.update(main_input, v_ego, active, model_curvature, enabled=enabled)
