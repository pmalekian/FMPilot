"""FM Pilot: every `ui_state.<name>` the UI reads must exist on UIState.

Upstream renames (openpilot #39385 made `started_frame` private) otherwise only show up as an AttributeError that kills
the UI on the first onroad frame, which the headless suites never render.
"""
import ast
from pathlib import Path

UI_DIR = Path(__file__).resolve().parents[1]
STATE_FILES = (UI_DIR / "ui_state.py", UI_DIR / "sunnypilot" / "ui_state.py")


def _defined_names() -> set[str]:
  names: set[str] = set()
  for path in STATE_FILES:
    tree = ast.parse(path.read_text())
    for node in ast.walk(tree):
      if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
        names.add(node.name)
      elif isinstance(node, ast.Attribute) and isinstance(node.ctx, ast.Store) and \
          isinstance(node.value, ast.Name) and node.value.id == "self":
        names.add(node.attr)
      elif isinstance(node, ast.ClassDef):
        for item in node.body:
          targets = item.targets if isinstance(item, ast.Assign) else [item.target] if isinstance(item, ast.AnnAssign) else []
          names.update(t.id for t in targets if isinstance(t, ast.Name))
  return names


def _used_names() -> dict[str, set[str]]:
  used: dict[str, set[str]] = {}
  for path in UI_DIR.rglob("*.py"):
    if "tests" in path.relative_to(UI_DIR).parts:
      continue
    for node in ast.walk(ast.parse(path.read_text())):
      if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and node.value.id == "ui_state":
        used.setdefault(node.attr, set()).add(str(path.relative_to(UI_DIR)))
  return used


def test_ui_state_attributes_exist():
  defined = _defined_names()
  missing = {name: sorted(files) for name, files in _used_names().items() if name not in defined}
  assert not missing, f"UI reads ui_state attributes UIState doesn't define: {missing}"
