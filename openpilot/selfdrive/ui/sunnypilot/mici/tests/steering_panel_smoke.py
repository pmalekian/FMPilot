"""Run by test_fm_steering_panel.py in its own process: the comma 4 steering panel in a hidden window, `angle` or `torque`
harness. Prints OK at the end. Expected torque numbers are written out here, not taken from steer_tune.py."""
import os
import sys
from pathlib import Path

import raylib_nb as rl

rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)

from opendbc.car.rivian.values import RivianFlags
from opendbc.car.structs import car
from openpilot.common.params import Params

HARNESS = sys.argv[1]
params = Params()
assert params.get_param_path().startswith(os.environ['PARAMS_ROOT'])
CP = car.CarParams.new_message(brand='rivian', steerControlType='torque', flags=int(RivianFlags.ANGLE_HARNESS) if HARNESS == 'angle' else 0)
params.put('CarParamsPersistent', CP.to_bytes(), block=True)

from openpilot.selfdrive.ui.sunnypilot.mici.layouts import models, steering
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.fm_starpilot import value_table
from openpilot.system.ui.lib.application import gui_app

gui_app.init_window('smoke', fps=60)
ui_state.update_params()
render = gui_app.render()
print('window up', flush=True)


def frames(n=4):
  for _ in range(n):
    next(render)
    ui_state.update()


def store(key, text):
  """Whatever could be in the file, right type or not."""
  Path(params.get_param_path(key)).write_text(text)


def reopened(panel):
  panel.show_event()
  frames()
  return {row.text: row for row in panel._scroller._items}


panel = steering.SteeringLayoutMici()
gui_app.push_widget(panel)
frames(20)
rows = reopened(panel)
harness_only = ('steering mode', 'handover mode', 'angle-torque overlap', 'low-speed smoothing', 'crawl hold')
assert all(rows[name].is_visible == (HARNESS == 'angle') for name in harness_only)
assert all(rows[name].is_visible for name in ('torque tune', 'steering controller', 'assist yield', 'turn desire', 'turn mode', 'wobble damping'))
# what only counts with a choice is only there with it
for desire, shown in ((0, ()), (1, ('repeat desires', 'turn stop check')), (2, ('repeat desires', 'signal picks the side'))):
  params.put('FM_TurnDesire', desire, block=True)
  rows = reopened(panel)
  assert {name for name in ('repeat desires', 'turn stop check', 'signal picks the side') if rows[name].is_visible} == set(shown), desire
params.remove('FM_TurnDesire')
rows = reopened(panel)

# six tunes, one tap each, and what the small text says about them
tune, sliders = rows['torque tune'], [rows[name] for name in ('low-speed torque', 'highway torque', 'torque ramp up', 'torque ramp down')]
TUNES = [('stock', '385 to 275, up 3, down 5'), ('highway', '385 to 305, up 3, down 5'), ('aggressive', '440 to 305, up 4, down 7'),
         ('custom', '385 to 275, up 3, down 5'), ('FM Max', '385 to 275, up 5/3, down 5\nheadroom to 580'),
         ('FM Max v2', '440 to 305, up 5/4, down 7\nheadroom to 580')]
for preset, (name, summary) in enumerate(TUNES):
  assert (tune.value, tune.row_detail) == (name, summary), (tune.value, tune.row_detail)
  assert params.get('RivianSteerTune', return_default=True) == preset
  frames(2)
  assert all(slider.is_visible == (name == 'custom') for slider in sliders), name
  tune._handle_mouse_release(None)
  frames(2)
assert tune.value == 'stock' and params.get('RivianSteerTune') == 0

# Custom: every slider shows the torque it gives, live, and moves the summary
params.put('RivianSteerTune', 3, block=True)
reopened(panel)
low, highway, up, down = sliders
LOW = ['385 / 350', '391 / 357', '396 / 364', '401 / 371', '407 / 378', '413 / 385', '418 / 392', '423 / 399', '429 / 406', '435 / 413', '440 / 420']
HIGHWAY = ['295 / 275', '298 / 278', '301 / 281', '304 / 284', '307 / 287', '310 / 290', '313 / 293', '316 / 296', '319 / 299', '322 / 302', '325 / 305']
for slider, key, numbers, speeds in ((low, 'RivianSteerLowBoost', LOW, '20 / 29'), (highway, 'RivianSteerHighBoost', HIGHWAY, '56 / 60')):
  for step, torque in enumerate(numbers):
    assert (slider.value, slider.row_detail) == (f'{step * 10} %', f'{torque} at {speeds} mph'), (step, slider.value, slider.row_detail)
    assert params.get(key, return_default=True) == step * 10 and type(params.get(key, return_default=True)) is int
    if step < 10:
      slider.adjust(1)
  assert not slider.can_step(1)
assert tune.row_detail == '440 to 305, up 3, down 5'
up.adjust(1)
down.adjust(1)
down.adjust(1)
assert tune.row_detail == '440 to 305, up 4, down 7' and not up.can_step(1) and not down.can_step(1)

# anything stored: never raises, and shows something it can stand behind
INTS = ('RivianSteerTune', 'RivianSteerLowBoost', 'RivianSteerHighBoost', 'RivianSteerDeltaUp', 'RivianSteerDeltaDown', 'FM_HandoverMode', 'FM_SteerController',
        'FM_TurnDesire', 'FM_TurnMode', 'FM_RepeatDesires', 'FM_SmoothingMode', 'FM_SoftnessLevel')
for junk in ('99', '-7', '2147483647', '3.5', 'abc', '', 'nan', '\x00\xff'):
  for key in INTS:
    store(key, junk)
  rows = reopened(panel)
  assert tune.value in dict(TUNES) and rows['handover mode'].value and rows['steering controller'].value, junk
for key in INTS:
  params.remove(key)
reopened(panel)
assert (tune.value, rows['handover mode'].value, rows['steering controller'].value) == ('stock', 'stock AdventurePilot', 'stock AdventurePilot')

# the 30 saved values
values = steering.SteerValuesLayoutMici()
gui_app.push_widget(values)
frames(10)
steppers = [row for row in values._scroller._items if hasattr(row, 'adjust')]
assert len(steppers) == len(value_table.VALUES) == 30
for stepper, value in zip(steppers, sorted(value_table.VALUES, key=lambda v: value_table.GROUPS.index(v.group)), strict=True):
  before = params.get(value.param_key, return_default=True)
  stepper.adjust(1)
  after = params.get(value.param_key)
  assert type(after) is float and after == before + 0.25, (value.name, before, after)
for junk in ('nan', 'inf', '-1e9', 'abc', ''):
  for key in value_table.PARAM_KEYS:
    store(key, junk)
  values.show_event()
  frames(1)
gui_app.pop_widget()
frames()

# Blendful's rows live with the models; a float choice, junk included
model_rows = models.ModelsLayoutMici() if hasattr(models, 'ModelsLayoutMici') else None
if model_rows is not None:
  for junk in ('0.6', '5.0', '2.7', 'nan', 'abc'):
    store('FM_BlendfulMinSpeed', junk)
    model_rows.show_event()
    frames(1)

# nothing that changes the drive can be touched while driving
rows = reopened(panel)
ui_state.started = True
locked = ('torque tune', 'low-speed torque', 'highway torque', 'torque ramp up', 'torque ramp down')  # the panda has the tune's limits for the drive
live = ('steering controller', 'apply saved values', 'steering mode', 'handover mode', 'angle-torque overlap', 'assist yield', 'low-speed smoothing',
        'softness', 'crawl hold')
assert not any(rows[name].enabled for name in locked)
assert all(rows[name].enabled for name in live)
ui_state.started = False
assert all(rows[name].enabled for name in locked)
print('OK', flush=True)
os._exit(0)
