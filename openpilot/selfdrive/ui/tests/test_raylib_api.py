"""FM Pilot: every `rl.<name>` the UI calls must exist in the installed raylib binding.

openpilot #39193 moved the UI to the nanobind binding `raylib_nb`, which leaves out some pyray functions (no
`draw_triangle`: use `draw_triangle_fan(points, 3, color)`). A missing name only fails when that line draws, which for
onroad widgets means the first drive, so check the whole UI statically instead.
FM original (Frankie Malekian, fm-dev-sync-a), ported unchanged from FM Pilot c6f282951 (addc8b8331).
"""
import ast
from pathlib import Path

import pytest

rl = pytest.importorskip("raylib_nb")

ROOT = Path(__file__).resolve().parents[3]  # openpilot/
UI_DIRS = (ROOT / "selfdrive" / "ui", ROOT / "system" / "ui", ROOT / "common")


def _rl_files():
  for base in UI_DIRS:
    for path in base.rglob("*.py"):
      text = path.read_text()
      if "import raylib_nb as rl" in text:
        yield path, text


def test_rl_names_exist():
  available = set(dir(rl))
  missing: dict[str, list[str]] = {}
  for path, text in _rl_files():
    for node in ast.walk(ast.parse(text)):
      if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and node.value.id == "rl":
        # application.py stores the originals it wraps as rl._orig_* at runtime
        if not node.attr.startswith("_") and node.attr not in available:
          missing.setdefault(node.attr, []).append(f"{path.relative_to(ROOT)}:{node.lineno}")
  assert not missing, f"raylib_nb lacks: {missing}"
