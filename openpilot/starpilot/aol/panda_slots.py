"""Which pandas gate actuation, for the checks that compare pandaStates or AOL's native inventory with CarParams.

selfdrived's rule: every panda matches its safety config, and a panda outside the config list is silent or noOutput.
FM Pilot, for the Rivian dual-intercept harness's external red panda (pandas[1], buses 4-6):
- in stock torque mode CarParams has one safety config, so the red panda is outside the list. It is passive (silent,
  then noOutput, relay off) and doesn't keep the internal panda from engaging or owning AOL.
- in the angle modes its config is rivian with exactly SECONDARY_TX, never in slot 0. It must match CarParams like any
  config, but it only mirrors the angle/status copies and never grants controls, so it isn't an authority slot: its
  controls-allowed state is never required, in either direction.
pandad's C++ side of the same rule: mirror_safety_slot() in selfdrive/pandad/pandad.h. The idea follows FM Pilot /
AdventurePilot daec5fa27 (is_mirror_panda).
"""
from opendbc.car.structs import car

PASSIVE_SAFETY_MODELS = ('silent', 'noOutput')
PASSIVE_SAFETY_MODEL_IDS = (int(car.CarParams.SafetyModel.silent), int(car.CarParams.SafetyModel.noOutput))
RIVIAN_SECONDARY_TX = 2  # opendbc RivianSafetyFlags.SECONDARY_TX, FLAG_RIVIAN_SECONDARY_TX in rivian.h


def passive_model(model) -> bool:
  """silent or noOutput, from a CarParams/PandaState enum or an inventory slot's raw id."""
  if isinstance(model, int):
    return model in PASSIVE_SAFETY_MODEL_IDS
  return str(model) in PASSIVE_SAFETY_MODELS


def mirror_config(cp, index: int) -> bool:
  """The red panda's mirror-only config: rivian with exactly SECONDARY_TX, in a slot after the first."""
  try:
    if index < 1 or index >= len(cp.safetyConfigs):
      return False
    config = cp.safetyConfigs[index]
    return str(config.safetyModel) == 'rivian' and int(config.safetyParam) == RIVIAN_SECONDARY_TX
  except (AttributeError, TypeError, ValueError, IndexError):
    return False


def authority_config(cp, index: int) -> bool:
  """A configured slot whose panda must grant controls while engaged: not silent/noOutput and not a mirror."""
  return 0 <= index < len(cp.safetyConfigs) and not passive_model(cp.safetyConfigs[index].safetyModel) and \
    not mirror_config(cp, index)


def configured_pandas(cp, pandas):
  """[(index, panda, config)] for the configured slots, or None when the pandas don't fit the configs: fewer pandas
  than configs, or a panda beyond the list that isn't passive (silent/noOutput, param 0, no controls allowed)."""
  configs = cp.safetyConfigs
  pandas = list(pandas)
  if len(configs) == 0 or len(pandas) < len(configs):
    return None
  for panda in pandas[len(configs):]:
    if not passive_model(panda.safetyModel) or int(panda.safetyParam) != 0 or panda.controlsAllowed:
      return None
  return [(index, pandas[index], configs[index]) for index in range(len(configs))]
