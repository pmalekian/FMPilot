"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car.structs import car
from enum import IntEnum

from opendbc.car.rivian.values import RivianFlags
from opendbc.sunnypilot.car.rivian.values import angle_min_speed_max, migrate_angle_min_speed
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import multiple_button_item_sp, toggle_item_sp, simple_button_item_sp, option_item_sp, LineSeparatorSP
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.widgets import Widget
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts.fm_steer_values_settings import FMSteerValuesSettingsLayout
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts.lane_centering_settings import LaneCenteringSettingsLayout
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts.lane_change_settings import LaneChangeSettingsLayout
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts.mads_settings import MadsSettingsLayout
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts.rivian_steer_tune_settings import RivianSteerTuneSettingsLayout
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts.torque_settings import TorqueSettingsLayout


STEERING_MODE_DESC = "{main} {note}".format(
  main=tr("Angle (AdventurePilot): the angle-steering harness steers, and torque takes over when angle is not available. " +
          "Torque only: steering is exclusively using torque."),
  note=tr("Takes effect after changing from OffRoad to OnRoad."),
)
ANGLE_STEERING_OFFROAD_ONLY = tr("Turn the vehicle off to change this setting.")
NEXT_DRIVE_NOTE = tr("Turn the vehicle off to change this setting. It takes effect on the next drive.")
SIGNAL_OFF_NOTE = tr("Can be changed while driving; a change applies once no turn signal is on.")

LANE_CENTERING_DESC = "{main} {note}".format(
  main=tr("Keep the car in the middle of the painted lane instead of wherever the driving model chooses to sit. " +
          "Only acts when both lane lines are clearly visible, and steps aside for lane changes and turn signals."),
  note=tr("Corrections are small and gentle; a confident model that deliberately moves well off center is left alone. " +
          "Turning this on turns off Blendful."),
)


class PanelType(IntEnum):
  STEERING = 0
  MADS = 1
  LANE_CHANGE = 2
  TORQUE_CONTROL = 3
  LANE_CENTERING = 4
  RIVIAN_STEER_TUNE = 5
  FM_STEER_VALUES = 6


class SteeringLayout(Widget):
  def __init__(self):
    super().__init__()

    self._current_panel = PanelType.STEERING
    self._lane_change_settings_layout = LaneChangeSettingsLayout(lambda: self._set_current_panel(PanelType.STEERING))
    self._mads_settings_layout = MadsSettingsLayout(lambda: self._set_current_panel(PanelType.STEERING))
    self._torque_control_layout = TorqueSettingsLayout(lambda: self._set_current_panel(PanelType.STEERING))
    self._lane_centering_layout = LaneCenteringSettingsLayout(lambda: self._set_current_panel(PanelType.STEERING))
    self._rivian_steer_tune_layout = RivianSteerTuneSettingsLayout(lambda: self._set_current_panel(PanelType.STEERING))
    self._fm_steer_values_layout = FMSteerValuesSettingsLayout(lambda: self._set_current_panel(PanelType.STEERING))

    items = self._initialize_items()
    self._scroller = Scroller(items, line_separator=False, spacing=0)

  def _initialize_items(self):
    self._mads_base_desc = tr("Enable the beloved MADS feature. " +
                              "Disable toggle to revert back to stock sunnypilot engagement/disengagement.")
    self._mads_limited_desc = tr("This platform supports limited MADS settings.")
    self._mads_full_desc = tr("This platform supports all MADS settings.")
    self._mads_check_compat_desc = tr("Start the vehicle to check vehicle compatibility.")

    self._mads_toggle = toggle_item_sp(
      param="Mads",
      title=lambda: tr("Modular Assistive Driving System (MADS)"),
      description=self._mads_base_desc,
    )
    self._mads_settings_button = simple_button_item_sp(
      button_text=lambda: tr("Customize MADS"),
      button_width=800,
      callback=lambda: self._set_current_panel(PanelType.MADS)
    )
    # a bool param, so the buttons (0 angle, 1 torque only) are stored by the callback, not by the widget
    self._steering_mode = multiple_button_item_sp(
      title=lambda: tr("Rivian: Steering Mode"),
      description=STEERING_MODE_DESC,
      buttons=[lambda: tr("Angle (AdventurePilot)"), lambda: tr("Torque only")],
      button_width=500,
      callback=lambda index: ui_state.params.put_bool("RivianEnableAngleSteering", index == 0),
    )
    self._read_steering_mode()
    self._angle_min_speed = option_item_sp(
      param="RivianAngleSteerMinSpeed",
      title=lambda: tr("Rivian: Always-Torque Below Speed"),
      min_value=0,
      max_value=angle_min_speed_max(ui_state.is_metric),
      value_change_step=1,
      description=lambda: (tr("Below this speed, steering always uses torque even when angle steering is enabled. 0 = no minimum. ")
                           + (tr("This is true vehicle speed; the dash may read about 2 km/h higher. ") if ui_state.is_metric else
                              tr("This is true vehicle speed; the dash may read about 1 mph higher. "))
                           + (tr("Steering returns to angle mode only once about 5 km/h above this speed. ") if ui_state.is_metric else
                              tr("Steering returns to angle mode only once about 3 mph above this speed. "))
                           + tr("Takes effect after changing from OffRoad to OnRoad.")),
      label_callback=lambda speed: ("Off" if speed == 0 else f'{speed} km/h' if ui_state.is_metric else f'{speed} mph'),
    )
    self._handover_mode = multiple_button_item_sp(
      param="FM_HandoverMode",
      title=lambda: tr("Rivian: Handover Mode"),
      description=lambda: tr("How steering passes between angle and torque, for example when you take the wheel. Stock AdventurePilot: the standard " +
                             "handover. DD-Angle: the handover logic of DeliciousDairy's DD-Angle-Fix fork. EVPilot: EVPilot's handover " +
                             "logic, with its own hands-on detection, a shorter return to angle, and no return to angle while the wheel is moving " +
                             "or being pushed. ") + NEXT_DRIVE_NOTE,
      buttons=[lambda: tr("Stock AdventurePilot"), lambda: tr("DD-Angle"), lambda: tr("EVPilot")],
      button_width=450,
    )
    self._angle_torque_overlap = toggle_item_sp(
      param="FM_AngleTorqueOverlap",
      title=lambda: tr("Rivian: Angle-Torque Overlap"),
      description=lambda: tr("Angle and torque steering overlap during a handover instead of a hard switch. Works with any Handover Mode. ") +
                          NEXT_DRIVE_NOTE,
    )
    self._assist_yield = toggle_item_sp(
      param="FM_AssistYield",
      title=lambda: tr("Rivian: Assist Yield"),
      description=lambda: tr("Below about 20 mph (32 km/h), when you steer tighter into a turn than the car wants, its steering torque stops " +
                             "pulling back. ") + NEXT_DRIVE_NOTE,
    )
    self._rivian_steer_tune_button = simple_button_item_sp(
      button_text=lambda: tr("Rivian: Torque Tune"),
      button_width=800,
      callback=lambda: self._set_current_panel(PanelType.RIVIAN_STEER_TUNE)
    )
    self._angle_low_speed_smoothing = toggle_item_sp(
      param="FM_AngleLowSpeedSmoothing",
      title=lambda: tr("Rivian: Low-Speed Steering Smoothing"),
      description=lambda: tr("AdventurePilot's low-speed steering smoothing (below about 18 mph). Off removes it for the whole drive in every " +
                             "steering path: torque only, torque fallback, Always-Torque Below Speed and angle steering. AdventurePilot added " +
                             "it to calm a low-speed wobble in angle mode. ") + NEXT_DRIVE_NOTE,
    )
    self._angle_crawl_hold = toggle_item_sp(
      param="FM_AngleCrawlHold",
      title=lambda: tr("Rivian: Crawl Hold"),
      description=lambda: tr("AdventurePilot's crawl hold below 7 mph (3 m/s). Off removes it for the whole drive. Blendful cannot act below " +
                             "7 mph while this is on. ") + NEXT_DRIVE_NOTE,
    )
    self._steer_controller = multiple_button_item_sp(
      param="FM_SteerController",
      title=lambda: tr("Rivian: Steering Controller"),
      description=lambda: tr("How steering torque is calculated. Stock AdventurePilot: the standard torque controller. StarPilot Tuned: " +
                             "StarPilot's torque controller for Rivian. The stock controller's extras (Neural Network Lateral Control, the " +
                             "torque override and custom torque tuning) do not act while StarPilot Tuned is selected. ") + NEXT_DRIVE_NOTE,
      buttons=[lambda: tr("Stock AdventurePilot"), lambda: tr("StarPilot Tuned")],
      button_width=500,
    )
    self._steer_values_apply = toggle_item_sp(
      param="FM_SteerValuesApply",
      title=lambda: tr("Rivian: Apply Saved Steering Values"),
      description=lambda: tr("Applies the saved steering values to the selected steering controller. With the stock controller they are not " +
                             "applied while the older v0.0 Torque Control Tune Version, Neural Network Lateral Control or the Lateral Jerk " +
                             "Torque Controller is in use. ") + NEXT_DRIVE_NOTE,
    )
    self._steer_values_button = simple_button_item_sp(
      button_text=lambda: tr("Edit Steering Values"),
      button_width=800,
      callback=lambda: self._set_current_panel(PanelType.FM_STEER_VALUES)
    )
    # Turn Assist is read while driving, so its rows stay usable onroad
    self._turn_assist = toggle_item_sp(
      param="FM_TurnAssist",
      title=lambda: tr("Rivian: Turn Assist"),
      description=lambda: tr("Extra steering help at low speed in turns you signal for. Its steering ramps into and out of the turn also need " +
                             "Automatic Turn Initiation. ") + SIGNAL_OFF_NOTE,
    )
    self._turn_hint = toggle_item_sp(
      param="FM_TurnHint",
      title=lambda: tr("Rivian: Automatic Turn Initiation"),
      description=lambda: tr("Tells the driving model that a turn is coming when your turn signal is on. ") + SIGNAL_OFF_NOTE +
                          " " + tr("Turning it off applies at once."),
    )
    self._turn_hint_on_signal = toggle_item_sp(
      param="FM_TurnHintOnSignal",
      title=lambda: tr("Below 20 mph the Signal Alone Picks the Side"),
      description=lambda: tr("Below 20 mph the hint is sent for the side you signal without waiting for the driving model to expect a turn. ") +
                          SIGNAL_OFF_NOTE,
    )
    self._turn_hint_repeat = toggle_item_sp(
      param="FM_TurnHintRepeat",
      title=lambda: tr("Repeat the Turn Hint"),
      description=lambda: tr("Below 20 mph, sends the hint again every few seconds until the turn starts, instead of once per signal. ") + SIGNAL_OFF_NOTE,
    )
    self._fm_toggles = [self._angle_torque_overlap, self._assist_yield, self._angle_low_speed_smoothing, self._angle_crawl_hold,
                        self._steer_values_apply, self._turn_assist, self._turn_hint, self._turn_hint_on_signal, self._turn_hint_repeat]
    self._turn_assist_separator = LineSeparatorSP(40)
    self._lane_centering_toggle = toggle_item_sp(
      param="LaneCenteringEnabled",
      title=lambda: tr("Lane Centering"),
      description=LANE_CENTERING_DESC,
    )
    self._lane_centering_settings_button = simple_button_item_sp(
      button_text=lambda: tr("Customize Lane Centering"),
      button_width=800,
      callback=lambda: self._set_current_panel(PanelType.LANE_CENTERING)
    )
    self._lane_change_settings_button = simple_button_item_sp(
      button_text=lambda: tr("Customize Lane Change"),
      button_width=800,
      callback=lambda: self._set_current_panel(PanelType.LANE_CHANGE)
    )
    self._blinker_control_toggle = toggle_item_sp(
      param="BlinkerPauseLateralControl",
      description=lambda: tr("Pause lateral control with blinker when traveling below the desired speed selected."),
      title=lambda: tr("Pause Lateral Control with Blinker"),
    )
    self._blinker_control_options = option_item_sp(
      param="BlinkerMinLateralControlSpeed",
      title=lambda: tr("Minimum Speed to Pause Lateral Control"),
      min_value=0,
      max_value=255,
      value_change_step=5,
      description="",
      label_callback=lambda speed: f'{speed} {"km/h" if ui_state.is_metric else "mph"}',
    )
    self._blinker_reengage_delay = option_item_sp(
      param="BlinkerLateralReengageDelay",
      title=lambda: tr("Post-Blinker Delay"),
      min_value=0,
      max_value=10,
      value_change_step=1,
      description=lambda: tr("Delay before lateral control resumes after the turn signal ends."),
      label_callback=lambda delay: f'{delay} {"s"}'
    )
    self._torque_control_toggle = toggle_item_sp(
      param="EnforceTorqueControl",
      title=lambda: tr("Enforce Torque Lateral Control"),
      description=lambda: tr("Enable this to enforce sunnypilot to steer with Torque lateral control."),
    )
    self._torque_customization_button = simple_button_item_sp(
      button_text=lambda: tr("Customize Torque Params"),
      button_width=850,
      callback=lambda: self._set_current_panel(PanelType.TORQUE_CONTROL)
    )
    self._nnlc_toggle = toggle_item_sp(
      param="NeuralNetworkLateralControl",
      title=lambda: tr("Neural Network Lateral Control (NNLC)"),
      description=""
    )

    items = [
      self._mads_toggle,
      self._mads_settings_button,
      self._steering_mode,
      self._angle_min_speed,
      self._handover_mode,
      self._angle_torque_overlap,
      self._assist_yield,
      self._rivian_steer_tune_button,
      self._angle_low_speed_smoothing,
      self._angle_crawl_hold,
      self._steer_controller,
      self._steer_values_apply,
      self._steer_values_button,
      self._turn_assist_separator,
      self._turn_assist,
      self._turn_hint,
      self._turn_hint_on_signal,
      self._turn_hint_repeat,
      LineSeparatorSP(40),
      self._lane_centering_toggle,
      self._lane_centering_settings_button,
      LineSeparatorSP(40),
      self._lane_change_settings_button,
      LineSeparatorSP(40),
      self._blinker_control_toggle,
      self._blinker_control_options,
      self._blinker_reengage_delay,
      LineSeparatorSP(40),
      self._torque_control_toggle,
      self._torque_customization_button,
      LineSeparatorSP(40),
      self._nnlc_toggle,
    ]
    return items

  def _set_current_panel(self, panel: PanelType):
    self._current_panel = panel
    # re-read the settings when the page opens, Sunnylink may have changed them
    if panel == PanelType.RIVIAN_STEER_TUNE:
      self._rivian_steer_tune_layout.show_event()
    elif panel == PanelType.FM_STEER_VALUES:
      self._fm_steer_values_layout.show_event()

  def _read_steering_mode(self):
    angle = ui_state.params.get("RivianEnableAngleSteering", return_default=True)
    self._steering_mode.action_item.set_selected_button(0 if angle else 1)

  def _update_rivian_rows(self):
    rivian = ui_state.CP is not None and ui_state.CP.brand == "rivian"
    # flags are persisted in CarParamsPersistent, so readable offroad
    angle_harness = rivian and bool(ui_state.CP.flags & RivianFlags.ANGLE_HARNESS)
    offroad = ui_state.is_offroad()

    self._steering_mode.set_visible(angle_harness)
    if angle_harness:
      self._steering_mode.action_item.set_enabled(offroad)
      self._steering_mode.set_description(STEERING_MODE_DESC if offroad else "<b>" + ANGLE_STEERING_OFFROAD_ONLY + "</b><br>" + STEERING_MODE_DESC)
    # "always torque below speed" is only relevant when angle steering is available and enabled
    self._angle_min_speed.set_visible(angle_harness and self._steering_mode.action_item.selected_button == 0)
    for item in (self._handover_mode, self._angle_torque_overlap, self._angle_low_speed_smoothing, self._angle_crawl_hold):
      item.set_visible(angle_harness)
      item.action_item.set_enabled(offroad)

    for item in (self._assist_yield, self._rivian_steer_tune_button, self._steer_controller, self._steer_values_apply,
                 self._turn_assist_separator, self._turn_assist, self._turn_hint):
      item.set_visible(rivian)
    if rivian:
      # follow the params: Sunnylink can change them, and get_bool would miss the ones that default to on
      for item in self._fm_toggles:
        item.action_item.set_state(bool(ui_state.params.get(item.action_item.toggle.param_key, return_default=True)))
    self._assist_yield.action_item.set_enabled(offroad)
    self._steer_controller.action_item.set_enabled(offroad)
    for item in (self._handover_mode, self._steer_controller):
      if not 0 <= item.action_item.selected_button < len(item.action_item.buttons):
        item.action_item.selected_button = 0  # an unknown value drives as Stock
    self._steer_values_apply.action_item.set_enabled(offroad)
    self._steer_values_button.set_visible(rivian and self._steer_values_apply.action_item.get_state())
    turn_hint = rivian and self._turn_hint.action_item.get_state()
    self._turn_hint_on_signal.set_visible(turn_hint)
    self._turn_hint_repeat.set_visible(turn_hint)

  def _update_state(self):
    super()._update_state()

    torque_allowed = ui_state.CP is not None and ui_state.CP.steerControlType == car.CarParams.SteerControlType.torque
    if ui_state.CP is not None:
      mads_main_desc = self._mads_limited_desc if self._mads_settings_layout._mads_limited_settings() else self._mads_full_desc
      self._mads_toggle.set_description(f"<b>{mads_main_desc}</b><br><br>{self._mads_base_desc}")
    else:
      self._mads_toggle.set_description(f"<b>{self._mads_check_compat_desc}</b><br><br>{self._mads_base_desc}")

    self._mads_toggle.action_item.set_enabled(ui_state.is_offroad())
    self._mads_settings_button.action_item.set_enabled(ui_state.is_offroad() and self._mads_toggle.action_item.get_state())

    self._update_rivian_rows()
    # Blendful (Models menu or Sunnylink) can switch this off, so follow the param
    self._lane_centering_toggle.action_item.set_state(ui_state.params.get_bool("LaneCenteringEnabled"))
    self._lane_centering_settings_button.action_item.set_enabled(self._lane_centering_toggle.action_item.get_state())
    self._blinker_control_options.set_visible(self._blinker_control_toggle.action_item.get_state())
    self._blinker_reengage_delay.set_visible(self._blinker_control_toggle.action_item.get_state())

    enforce_torque_enabled = self._torque_control_toggle.action_item.get_state()
    nnlc_enabled = self._nnlc_toggle.action_item.get_state()
    if enforce_torque_enabled and nnlc_enabled:
      self._torque_control_toggle.action_item.set_state(False)
      self._nnlc_toggle.action_item.set_state(False)
      enforce_torque_enabled = False
      nnlc_enabled = False
    jerk_aware_enabled = ui_state.params.get_bool("LateralJerkTorqueController")
    self._nnlc_toggle.action_item.set_enabled(ui_state.is_offroad() and torque_allowed and not enforce_torque_enabled and not jerk_aware_enabled)
    self._torque_control_toggle.action_item.set_enabled(ui_state.is_offroad() and torque_allowed and not nnlc_enabled)
    self._torque_customization_button.action_item.set_enabled(self._torque_control_toggle.action_item.get_state())

  def _render(self, rect):
    if self._current_panel == PanelType.LANE_CENTERING:
      self._lane_centering_layout.render(rect)
    elif self._current_panel == PanelType.RIVIAN_STEER_TUNE:
      self._rivian_steer_tune_layout.render(rect)
    elif self._current_panel == PanelType.FM_STEER_VALUES:
      self._fm_steer_values_layout.render(rect)
    elif self._current_panel == PanelType.LANE_CHANGE:
      self._lane_change_settings_layout.render(rect)
    elif self._current_panel == PanelType.MADS:
      self._mads_settings_layout.render(rect)
    elif self._current_panel == PanelType.TORQUE_CONTROL:
      self._torque_control_layout.render(rect)
    else:
      self._scroller.render(rect)

  def show_event(self):
    self._set_current_panel(PanelType.STEERING)
    # Always-Torque Below Speed is kept in the display units: convert an older mph value, or one from before a units
    # switch, before the control reads it (the car side does the same at the start of a drive)
    if ui_state.is_offroad() and ui_state.CP is not None and ui_state.CP.brand == "rivian":
      migrate_angle_min_speed(ui_state.params)
    self._angle_min_speed.action_item.max_value = angle_min_speed_max(ui_state.is_metric)
    self._scroller.show_event()
    self._read_steering_mode()
