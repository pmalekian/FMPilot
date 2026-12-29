"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

FM Pilot: Rivian steering settings for the comma 4. Settings opens this panel for Rivians only (is_rivian).
"""
from opendbc.car.rivian.values import RivianFlags
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, GreyBigButton
from openpilot.selfdrive.ui.sunnypilot.mici.widgets.param_rows import ParamChoiceRow, ParamToggleRow, PercentRow
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot import value_table
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller


def is_rivian() -> bool:
  return ui_state.CP is not None and ui_state.CP.brand == "rivian"


def has_angle_harness() -> bool:
  return ui_state.CP is not None and is_rivian() and bool(ui_state.CP.flags & RivianFlags.ANGLE_HARNESS)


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
    row.set_enabled(ui_state.is_offroad)
    return row


class SteeringLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()

    steering_mode = ParamChoiceRow(tr("steering mode"), "RivianEnableAngleSteering",
                                   ((True, tr("angle (AdventurePilot)")), (False, tr("torque only"))), True,
                                   description=tr("Angle: AdventurePilot steers by wheel angle and falls back to torque.\n" +
                                                  "Torque only: angle steering is never used.\n" +
                                                  "Change it while parked. Takes effect on the next drive."))
    steering_mode.set_visible(has_angle_harness)
    steering_mode.set_enabled(ui_state.is_offroad)

    handover_mode = ParamChoiceRow(tr("handover mode"), "FM_HandoverMode",
                                   ((0, tr("stock AdventurePilot")), (1, tr("DD-Angle")), (2, tr("EVPilot"))), 0,
                                   description=tr("How steering passes between angle and torque.\n" +
                                                  "DD-Angle: the handover logic of DeliciousDairy's DD-Angle-Fix fork.\n" +
                                                  "EVPilot: its hands-on detection and shorter return to angle, but no return " +
                                                  "while the wheel is moving or being pushed.\n" +
                                                  "Takes effect on the next drive."))
    overlap = ParamToggleRow(tr("angle-torque overlap"), "FM_AngleTorqueOverlap",
                             description=tr("Angle and torque overlap during a handover instead of a hard switch.\n" +
                                            "Works with any handover mode.\n" +
                                            "Takes effect on the next drive."))
    for row in (handover_mode, overlap):
      row.set_visible(has_angle_harness)
      row.set_enabled(ui_state.is_offroad)

    assist_yield = ParamToggleRow(tr("assist yield"), "FM_AssistYield",
                                  description=tr("Below about 20 mph (32 km/h), when you steer tighter into a turn than the car wants, " +
                                                 "its steering torque stops pulling back.\n" +
                                                 "Takes effect on the next drive."))
    assist_yield.set_enabled(ui_state.is_offroad)

    torque_tune = ParamChoiceRow(tr("torque tune"), "RivianSteerTune",
                                 ((0, tr("stock")), (1, tr("highway")), (2, tr("aggressive")), (3, tr("custom")), (4, tr("FM Max"))), 0,
                                 description=tr("How much steering torque is allowed. Tap to step.\n" +
                                                "Highway: more at highway speed.\n" +
                                                "Aggressive: more at every speed, and quicker.\n" +
                                                "Custom: set its sliders in Sunnylink.\n" +
                                                "FM Max: the most torque at low speed, stock on the highway.\n" +
                                                "Takes effect on the next drive."))
    torque_tune.set_visible(lambda: not has_angle_harness())
    # the angle harness drives a stored highway or custom as stock (steer_tune.ANGLE_HARNESS_EXCLUDED), and this row shows it so
    torque_tune_angle = ParamChoiceRow(tr("torque tune"), "RivianSteerTune",
                                       ((0, tr("stock")), (2, tr("aggressive")), (4, tr("FM Max"))), 0,
                                       description=tr("How much steering torque is allowed. Tap to step.\n" +
                                                      "Aggressive: more at every speed, and quicker.\n" +
                                                      "FM Max: the most torque at low speed, stock on the highway.\n" +
                                                      "Takes effect on the next drive."))
    torque_tune_angle.set_visible(has_angle_harness)
    for row in (torque_tune, torque_tune_angle):
      row.set_enabled(ui_state.is_offroad)

    smoothing = ParamToggleRow(tr("low-speed smoothing"), "FM_AngleLowSpeedSmoothing",
                               description=tr("AdventurePilot's steering smoothing below about 18 mph (29 km/h). On is stock.\n" +
                                              "Off removes it in every steering path, angle and torque.\n" +
                                              "Takes effect on the next drive."))
    crawl_hold = ParamToggleRow(tr("crawl hold"), "FM_AngleCrawlHold",
                                description=tr("AdventurePilot's crawl hold below 7 mph (11 km/h). On is stock.\n" +
                                               "Blendful cannot act below 7 mph while this is on.\n" +
                                               "Takes effect on the next drive."))
    for row in (smoothing, crawl_hold):
      row.set_visible(has_angle_harness)
      row.set_enabled(ui_state.is_offroad)

    controller = ParamChoiceRow(tr("steering controller"), "FM_SteerController",
                                ((0, tr("stock AdventurePilot")), (1, tr("StarPilot tuned"))), 0,
                                description=tr("What computes the steering torque.\n" +
                                               "NNLC, jerk-aware and the V0 tune do not act with StarPilot tuned.\n" +
                                               "Takes effect on the next drive."))
    controller.set_enabled(ui_state.is_offroad)

    self._apply_values = ParamToggleRow(tr("apply saved values"), "FM_SteerValuesApply",
                                        description=tr("Applies your saved steering values to either steering controller.\n" +
                                                       "Stock skips them with its V0 tune, NNLC or the jerk-aware option.\n" +
                                                       "None apply if one turn side's strength values total over 25 %.\n" +
                                                       "Takes effect on the next drive."))
    self._apply_values.set_enabled(ui_state.is_offroad)
    values_panel = SteerValuesLayoutMici()
    values_button = BigButton(tr("saved values"), tr("view or edit"))
    values_button.set_click_callback(lambda: gui_app.push_widget(values_panel))
    values_button.set_visible(lambda: self._apply_values.checked)

    turn_assist = ParamToggleRow(tr("turn assist"), "FM_TurnAssist",
                                 description=tr("Extra steering help in low-speed turns you signal for.\nWorks best with automatic turn initiation on."))
    self._turn_hint = ParamToggleRow(tr("automatic turn initiation"), "FM_TurnHint",
                                     description=tr("Tells the driving model you are turning when you signal.\n" +
                                                    "Turning this on turns off lane turn desires."))
    on_signal = ParamToggleRow(tr("signal picks the side"), "FM_TurnHintOnSignal",
                               description=tr("Below 20 mph (32 km/h), your turn signal alone picks the turn direction."))
    repeat = ParamToggleRow(tr("repeat turn hint"), "FM_TurnHintRepeat",
                            description=tr("Sends the turn hint again while you keep signaling."))
    for row in (on_signal, repeat):
      row.set_visible(lambda: self._turn_hint.checked)

    low_speed_curvature = ParamToggleRow(tr("StarPilot low-speed curvature"), "FM_StarPilotLowSpeedCurvature",
                                         description=tr("Below 5.6 mph (9 km/h) the car asks for less steering, as StarPilot does, " +
                                                        "and adds some back in a turn the driving model has planned.\n" +
                                                        "Off is stock AdventurePilot.\nDoes nothing with the Default model."))

    self._scroller.add_widgets([
      steering_mode,
      handover_mode,
      overlap,
      assist_yield,
      torque_tune,
      torque_tune_angle,
      smoothing,
      crawl_hold,
      controller,
      self._apply_values,
      values_button,
      turn_assist,
      self._turn_hint,
      on_signal,
      repeat,
      low_speed_curvature,
    ])
