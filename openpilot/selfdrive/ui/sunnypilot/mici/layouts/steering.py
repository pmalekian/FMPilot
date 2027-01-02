"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

FM Pilot: Rivian steering settings for the comma 4. Settings opens this panel for Rivians only (is_rivian).
"""
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.rivian import steer_tune
from opendbc.car.rivian.fm_softness import DEFAULT_LEVEL, PARAM_LEVEL, PARAM_MODE, SmoothingMode
from opendbc.car.rivian.values import RivianFlags
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, GreyBigButton
from openpilot.selfdrive.ui.sunnypilot.mici.widgets.param_rows import NumberRow, ParamChoiceRow, ParamToggleRow, PercentRow
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot import value_table
from openpilot.sunnypilot.selfdrive.controls.lib.fm_turn.prefs import RepeatDesires, TurnDesire, TurnMode
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller


def is_rivian() -> bool:
  return ui_state.CP is not None and ui_state.CP.brand == "rivian"


def has_angle_harness() -> bool:
  return ui_state.CP is not None and is_rivian() and bool(ui_state.CP.flags & RivianFlags.ANGLE_HARNESS)


def _tune_param(key: str):
  return ui_state.params.get(key, return_default=True)


def tune_summary() -> str:
  """The selected torque tune in numbers: torque at low and highway speed, step up (below / above 25 mph) and down per 10 ms."""
  tune = steer_tune.resolve(_tune_param)
  low, high = steer_tune.LOOKUP_BP[0], steer_tune.LOOKUP_BP[-1]
  up = "/".join(str(step) for step in dict.fromkeys((tune.steer_delta_up(low), tune.steer_delta_up(high))))
  summary = f"{tune.steer_scale(low)} " + tr("to") + f" {tune.steer_scale(high)}, " + tr("up") + f" {up}, " + tr("down") + f" {tune.delta_down}"
  if tune.fm_max:
    summary += "\n" + tr("headroom to") + f" {tune.steer_cap(low)}"
  return summary


def custom_torque(points: tuple[int, int]) -> str:
  """What the Custom tune's sliders give at two of the torque curve's speeds (steer_tune.LOW_POINTS or HIGH_POINTS)."""
  tune = steer_tune.custom(_tune_param)
  speeds = [steer_tune.LOOKUP_BP[i] for i in points]
  return " / ".join(str(tune.steer_cap(v)) for v in speeds) + " " + tr("at") + " " + " / ".join(f"{v * CV.MS_TO_MPH:.0f}" for v in speeds) + " mph"


class SteerValuesLayoutMici(NavScroller):
  """The 30 saved steering values, under a card for each group: labels are only unique within a group."""

  def __init__(self):
    super().__init__()
    for group in value_table.GROUPS:
      self._scroller.add_widget(GreyBigButton(tr(group).lower(), tr("0 % = no change.\nSwipe for the values.")))
      for value in value_table.VALUES:
        if value.group == group:
          self._scroller.add_widget(self._row(value))

  @staticmethod
  def _row(value: value_table.SteerValue) -> PercentRow:
    label = tr(value.label).lower()
    low, high = value.percent_range
    row = PercentRow(label, value.param_key, (low, high), value_table.STEP_PERCENT, value.default_percent,
                     title=f"{tr(value.group).lower()}\n{label}",
                     description=f"{tr(value.group)}: {label}.\n" +
                                 f"{low:.2f} % to {high:.2f} %. " + tr("Default") + f" {value.default_percent:.2f} %." +
                                 (f"\n{tr(value.note)}" if value.note else ""))
    return row


class SteeringLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()

    steering_mode = ParamChoiceRow(tr("steering mode"), "RivianEnableAngleSteering",
                                   ((True, tr("angle (AdventurePilot)")), (False, tr("torque only"))), True,
                                   description=tr("Angle: AdventurePilot steers by wheel angle and falls back to torque.\n" +
                                                  "Torque only: angle steering is never used.\n" +
                                                  "Can be changed while driving."))
    steering_mode.set_visible(has_angle_harness)

    handover_mode = ParamChoiceRow(tr("handover mode"), "FM_HandoverMode",
                                   ((0, tr("stock AdventurePilot")), (1, tr("DD-Angle")), (2, tr("EVPilot"))), 0,
                                   description=tr("How steering passes between angle and torque.\n" +
                                                  "Stock: torque takes over when it senses your hand and you push. Angle returns " +
                                                  "after 1 second hands off.\n" +
                                                  "DD-Angle: a steady push or a firm pull takes over; a resting hand only does below " +
                                                  "9 mph (15 km/h). Angle returns when you stop pushing, and eases in.\n" +
                                                  "EVPilot: like stock, but only your own force counts, not the wheel's shake. Angle " +
                                                  "returns after 0.75 seconds hands off, never while the wheel moves or is pushed.\n" +
                                                  "Can be changed while driving. Applies once the car has not steered for half a second."))
    overlap = ParamToggleRow(tr("angle-torque overlap"), "FM_AngleTorqueOverlap",
                             description=tr("Torque takes over sooner when you push on the wheel and gets a small head start, and " +
                                            "the return to angle is softer.\n" +
                                            "Adds its own push test to the handover mode's. Above 20 mph (32 km/h) a push toward " +
                                            "your turn signal does not count for it.\n" +
                                            "Can be changed while driving. Applies once the car has not steered for half a second."))
    for row in (handover_mode, overlap):
      row.set_visible(has_angle_harness)

    assist_yield = ParamToggleRow(tr("assist yield"), "FM_AssistYield",
                                  description=tr("When you steer tighter into a turn than the car wants, its steering torque stops " +
                                                 "pulling back.\n" +
                                                 "Acts below about 20 mph (32 km/h), with the wheel past 30 degrees and torque steering, " +
                                                 "in every handover mode.\n" +
                                                 "Can be changed while driving."))

    smooth_exit = ParamToggleRow(tr("smooth exit"), "FM_SmoothExit",
                                 description=tr("After you steer tighter into a turn and let go, steering torque comes off before the wheel " +
                                                "gets back to where the car wants it, so that it does not swing past and back.\n" +
                                                "Acts only while torque steers.\n" +
                                                "Can be changed while driving."))
    give_way = ParamToggleRow(tr("give way to your hand"), "FM_GiveWay",
                              description=tr("When you push the steering wheel against the car's steering torque, the car gives way the harder " +
                                             "you push.\n" +
                                             "Acts while torque steers, up to about 30 mph (47 km/h).\n" +
                                             "Can be changed while driving."))
    hold_wheel = ParamToggleRow(tr("hold wheel at a stop"), "FM_HoldWheelAtStop",
                                description=tr("When you move the steering wheel while stopped, it stays where you leave it until the car " +
                                               "moves again.\n" +
                                               "Can be changed while driving."))

    self._torque_tune = ParamChoiceRow(tr("torque tune"), steer_tune.PARAM_PRESET,
                                       ((steer_tune.PRESET_STOCK, tr("stock")), (steer_tune.PRESET_HIGHWAY, tr("highway")),
                                        (steer_tune.PRESET_AGGRESSIVE, tr("aggressive")), (steer_tune.PRESET_CUSTOM, tr("custom")),
                                        (steer_tune.PRESET_FM_MAX, tr("FM Max")), (steer_tune.PRESET_FM_MAX_V2, tr("FM Max v2"))),
                                       steer_tune.PRESET_STOCK, detail=tune_summary,
                                       description=tr("How much steering torque is allowed. Tap to step.\n" +
                                                      "Highway: more at highway speed.\n" +
                                                      "Aggressive: more at every speed, and quicker.\n" +
                                                      "Custom: your own, set in the four rows after this one.\n" +
                                                      "FM Max: stock, with much more torque at low speed.\n" +
                                                      "FM Max v2: aggressive, with much more torque at low speed.\n" +
                                                      "Small numbers: torque at low speed to highway speed.\n" +
                                                      "Up and down: how much it may change every 10 ms.\n" +
                                                      "Up 5/4: 5 below 25 mph, 4 above.\n" +
                                                      "Takes effect on the next drive."))
    self._torque_tune.set_enabled(ui_state.is_offroad)
    custom_rows = self._custom_tune_rows()
    smoothing_not_limit = ParamToggleRow(tr("smoothing isn't a limit"), "FM_TorqueSmoothingNotLimit",
                                         description=tr("Highway, aggressive, custom and FM Max v2 smooth steering torque below 45 mph (72 km/h).\n" +
                                                        "Off: the controller takes that smoothing for a limit, and pauses its steady correction and your " +
                                                        "saved values while the request changes.\n" +
                                                        "On: only real limits count.\n" +
                                                        "No effect on stock and FM Max.\n" +
                                                        "Can be changed while driving."))

    smoothing = ParamChoiceRow(tr("low-speed smoothing"), PARAM_MODE,
                               ((int(SmoothingMode.OFF), tr("Off")), (int(SmoothingMode.ADVENTUREPILOT), tr("AdventurePilot Smoothing")),
                                (int(SmoothingMode.DD_SOFTNESS), tr("DD Softness (Angle Only)"))), int(SmoothingMode.ADVENTUREPILOT),
                               description=tr("Calms the steering below about 18 mph (29 km/h).\n" +
                                              "AdventurePilot Smoothing: stock, for angle and torque steering.\n" +
                                              "DD Softness: calm near center, crisp in turns.\n" +
                                              "With DD Softness, torque steering is not smoothed.\n" +
                                              "Can be changed while driving."))
    softness = ParamChoiceRow(tr("softness"), PARAM_LEVEL, ((1, tr("Light")), (2, tr("Medium")), (3, tr("Heavy"))), DEFAULT_LEVEL,
                              description=tr("How strongly DD Softness smooths.\nCan be changed while driving."))
    crawl_hold = ParamToggleRow(tr("crawl hold"), "FM_AngleCrawlHold",
                                description=tr("AdventurePilot's crawl hold below 7 mph (11 km/h). On is stock.\n" +
                                               "Blendful cannot act below 7 mph while this is on.\n" +
                                               "Can be changed while driving."))
    for row in (smoothing, softness, crawl_hold):
      row.set_visible(has_angle_harness)
    softness.set_visible(lambda: has_angle_harness() and smoothing.choice == SmoothingMode.DD_SOFTNESS)

    controller = ParamChoiceRow(tr("steering controller"), "FM_SteerController",
                                ((0, tr("stock AdventurePilot")), (1, tr("StarPilot tuned"))), 0,
                                description=tr("What computes the steering torque.\n" +
                                               "NNLC, jerk-aware and the V0 tune do not act with StarPilot tuned.\n" +
                                               "Can be changed while driving. Applies once the car has not steered for half a second."))

    wobble_damping = ParamToggleRow(tr("wobble damping"), "FM_WobbleDamping",
                                    description=tr("From DD-Angle. Calms a wheel that weaves on straights and gentle curves.\n" +
                                                   "Acts on torque steering from 10 to 45 mph (17 to 72 km/h).\n" +
                                                   "A turn past about 20 degrees of wheel switches it off.\n" +
                                                   "Stock controller only: not with NNLC or the jerk-aware option.\n" +
                                                   "Can be changed while driving."))
    wobble_damping.set_visible(lambda: controller.choice == 0)

    self._apply_values = ParamToggleRow(tr("apply saved values"), "FM_SteerValuesApply",
                                        description=tr("Applies your saved steering values to either steering controller.\n" +
                                                       "Stock skips them with its V0 tune, NNLC or the jerk-aware option.\n" +
                                                       "None apply if one turn side's strength values total over 25 %.\n" +
                                                       "The drive log records whether they were applied, refused or not supported.\n" +
                                                       "Can be changed while driving."))
    values_panel = SteerValuesLayoutMici()
    values_button = BigButton(tr("saved values"), tr("view or edit"))
    values_button.set_click_callback(lambda: gui_app.push_widget(values_panel))
    values_button.set_visible(lambda: self._apply_values.checked)

    turn_desire = ParamChoiceRow(tr("turn desire"), "FM_TurnDesire",
                                 ((int(TurnDesire.OFF), tr("Off")), (int(TurnDesire.LANE_TURN), tr("Lane Turn Desire")),
                                  (int(TurnDesire.AUTOMATIC), tr("Automatic Turn Initiation"))), int(TurnDesire.OFF),
                                 description=tr("Your turn signal tells the driving model that you are turning.\n" +
                                                "Lane Turn Desire: AdventurePilot's. At once, below a speed you set.\n" +
                                                "Automatic Turn Initiation: StarPilot's. Checks first, and not at a stop.\n" +
                                                "Can be changed while driving. Applies once no turn signal is on."))
    lane_turn_speed = NumberRow(tr("lane turn speed"), "LaneTurnValue", (0.0, 20.0), 1.0, 19.0, title=tr("lane turn speed"),
                                show=lambda mph: f"{round(mph * CV.MPH_TO_KPH)} km/h" if ui_state.is_metric else f"{mph:.0f} mph",
                                description=tr("Lane Turn Desire only works below this speed."))
    lane_turn_speed.set_visible(lambda: turn_desire.choice == TurnDesire.LANE_TURN)
    on_signal = ParamToggleRow(tr("signal picks the side"), "FM_TurnHintOnSignal",
                               description=tr("Below 20 mph (32 km/h), your turn signal alone picks the turn direction."))
    on_signal.set_visible(lambda: turn_desire.choice == TurnDesire.AUTOMATIC)
    repeat_desires = ParamChoiceRow(tr("repeat desires"), "FM_RepeatDesires",
                                    ((int(RepeatDesires.OFF), tr("Off")), (int(RepeatDesires.STOCK), tr("Stock")),
                                     (int(RepeatDesires.EVP), tr("EVPilot"))), int(RepeatDesires.STOCK),
                                    description=tr("Sends the turn desire again while your signal stays on.\n" +
                                                   "Off: once per signal.\n" +
                                                   "Stock, Lane Turn Desire: about every 5 seconds, also in the turn.\n" +
                                                   "Stock, Automatic Turn Initiation: every 3 s until the turn starts.\n" +
                                                   "EVPilot: every 3 s until the turn starts.\n" +
                                                   "Same side within 2 s after a turn: waits for the 2 s."))
    stop_check = ParamToggleRow(tr("turn stop check"), "FM_TurnStopCheck",
                                description=tr("Holds Lane Turn Desire and EVP Follow Path off while you are stopped.\n" +
                                               "They start again as you move off.\n" +
                                               "Automatic Turn Initiation always has this."))
    repeat_desires.set_visible(lambda: turn_desire.choice != TurnDesire.OFF)
    stop_check.set_visible(lambda: turn_desire.choice == TurnDesire.LANE_TURN)
    turn_mode = ParamChoiceRow(tr("turn mode"), "FM_TurnMode",
                               ((int(TurnMode.OFF), tr("Off")), (int(TurnMode.STARPILOT), tr("StarPilot Turn Assist")),
                                (int(TurnMode.EVP_FOLLOW_PATH), tr("EVP Follow Path"))), int(TurnMode.OFF),
                               description=tr("Steering help in low-speed turns you signal for.\n" +
                                              "StarPilot Turn Assist: extra steering torque.\n" +
                                              "With a turn desire on, it also eases into and out of the turn.\n" +
                                              "EVP Follow Path: steers along the model's planned path.\n" +
                                              "Fully up to 12 mph, not at all from 18 mph. It needs turn desire on.\n" +
                                              "EVPilot uses it with Lane Turn Desire and EVPilot repeat.\n" +
                                              "It has no stop check: with the signal on it can hint and steer\n" +
                                              "while waiting at a red light, unless turn stop check is on.\n" +
                                              "Can be changed while driving. Applies once no turn signal is on."))
    smooth_end = ParamToggleRow(tr("smooth end of follow path"), "FM_FollowPathSmoothEnd",
                                description=tr("EVP Follow Path lets go over the rest of the turn.\n" +
                                               "The steering wheel unwinds more gently.\n" +
                                               "Applies once no turn signal is on."))
    finish_turn = ParamToggleRow(tr("finish the turn"), "FM_FinishTurn",
                                 description=tr("Right turns with EVP Follow Path. When the driving model gives a\n" +
                                                "turn up early on, the car carries on turning by itself.\n" +
                                                "Push the wheel the other way or brake to end it. It cannot tell\n" +
                                                "if something is in the way, so watch the road.\n" +
                                                "Applies once no turn signal is on."))
    for row in (smooth_end, finish_turn):
      row.set_visible(lambda: turn_mode.choice == TurnMode.EVP_FOLLOW_PATH)

    low_speed_curvature = ParamToggleRow(tr("StarPilot low-speed curvature"), "FM_StarPilotLowSpeedCurvature",
                                         description=tr("Below 5.6 mph (9 km/h) the car asks for less steering, as StarPilot does, " +
                                                        "and adds some back in a turn the driving model has planned.\n" +
                                                        "Off is stock AdventurePilot.\nDoes nothing with the Default model."))

    self._scroller.add_widgets([
      steering_mode,
      handover_mode,
      overlap,
      assist_yield,
      smooth_exit,
      give_way,
      hold_wheel,
      self._torque_tune,
      *custom_rows,
      smoothing_not_limit,
      smoothing,
      softness,
      crawl_hold,
      controller,
      wobble_damping,
      self._apply_values,
      values_button,
      turn_desire,
      lane_turn_speed,
      on_signal,
      repeat_desires,
      stop_check,
      turn_mode,
      smooth_end,
      finish_turn,
      low_speed_curvature,
    ])

  def _custom_tune_rows(self) -> list[NumberRow]:
    """The Custom tune's sliders, only while it is selected. Its smoothing setting is in Sunnylink: the angle harness ignores it."""
    def row(text, param, limits, step, default, show, description, detail=None):
      custom_row = NumberRow(text, param, limits, step, default, title=text, show=show, detail=detail, on_change=self._torque_tune.refresh,
                             description=description + "\n" + tr("Takes effect on the next drive."))
      custom_row.set_visible(lambda: self._torque_tune.choice == steer_tune.PRESET_CUSTOM)
      custom_row.set_enabled(ui_state.is_offroad)
      return custom_row

    def per_frame(stock: int):
      return lambda step: f"{step} " + tr("per 10 ms") + (" " + tr("(stock)") if step == stock else "")

    boost, up, down = (0, 100), steer_tune.DELTA_UP_RANGE, steer_tune.DELTA_DOWN_RANGE
    return [
      row(tr("low-speed torque"), steer_tune.PARAM_LOW_BOOST, boost, 10, 0, lambda percent: f"{percent} %",
          tr("Custom tune: torque below about 30 mph, from stock (0 %) to aggressive (100 %)."), lambda: custom_torque(steer_tune.LOW_POINTS)),
      row(tr("highway torque"), steer_tune.PARAM_HIGH_BOOST, boost, 10, 0, lambda percent: f"{percent} %",
          tr("Custom tune: torque above about 55 mph, from stock (0 %) to aggressive (100 %)."), lambda: custom_torque(steer_tune.HIGH_POINTS)),
      row(tr("torque ramp up"), steer_tune.PARAM_DELTA_UP, up, 1, up[0], per_frame(up[0]),
          tr("Custom tune: how much steering torque may build every 10 ms.")),
      row(tr("torque ramp down"), steer_tune.PARAM_DELTA_DOWN, down, 1, down[0], per_frame(down[0]),
          tr("Custom tune: how much steering torque may drop every 10 ms.")),
    ]
