"""FM Pilot: pandad.py's external panda handling (the dual-intercept harness's red panda) never keeps pandad from
starting for the internal panda."""
import openpilot.selfdrive.pandad.pandad as pandad


def test_params_it_reads_exist():
  """every param pandad.py reads must be declared: an unknown key raises, and that kept pandad from starting (Dec 1)"""
  import re
  from pathlib import Path
  root = Path(pandad.__file__).resolve().parents[3]
  declared = set(re.findall(r'\{"(\w+)",', (root / "openpilot/common/params_keys.h").read_text()))
  used = set(re.findall(r'(?:get_bool|get|put_bool|put|remove)\("(\w+)"', Path(pandad.__file__).read_text()))
  assert used, "no params found"
  assert used <= declared, used - declared


def test_external_handling_never_raises(monkeypatch):
  def boom(*a, **kw):
    raise RuntimeError("anything")
  monkeypatch.setattr(pandad, "_manage_external_pandas", boom)
  assert pandad.manage_external_pandas(["x"], "y") == ([], [])
