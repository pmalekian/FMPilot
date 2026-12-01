"""backup.py helpers (no network).

run: cd tools/fm && python -m pytest tests
"""
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import backup


def test_gh_json_joins_pages(monkeypatch):
  monkeypatch.setattr(backup, "run", lambda *a, **k: '[{"n": 1}, {"n": 2}]\n[{"n": 3}]\n')
  assert [x["n"] for x in backup.gh_json("x")] == [1, 2, 3]
  monkeypatch.setattr(backup, "run", lambda *a, **k: '[]')
  assert backup.gh_json("x") == []
  monkeypatch.setattr(backup, "run", lambda *a, **k: '{"name": "FMPilot"}')
  assert backup.gh_json("x") == {"name": "FMPilot"}


def test_readme_redirects_both_url_forms(tmp_path):
  mirrors = {"sunnypilot/msgq": "/b/repos/sunnypilot__msgq.git", "commaai/teleoprtc": "/b/repos/commaai__teleoprtc.git"}
  backup.write_readme(str(tmp_path), mirrors, 3)
  text = (tmp_path / "README.md").read_text()
  cmds = [ln.split() for ln in text.splitlines() if ln.startswith("git config --global --add url.")]
  assert len(cmds) == 4
  # git picks the longest matching insteadOf, so a ".git" URL maps to the mirror itself, not "<mirror>.git.git"
  cfg = tmp_path / "gitconfig"
  for c in cmds:
    subprocess.run(["git", "config", "-f", str(cfg), "--add", c[4].replace('"', ""), c[5]], check=True)
  env = dict(os.environ, GIT_CONFIG_GLOBAL=str(cfg), GIT_CONFIG_NOSYSTEM="1")
  for url, want in (("https://github.com/sunnypilot/msgq.git", "file:///b/repos/sunnypilot__msgq.git"),
                    ("https://github.com/commaai/teleoprtc", "file:///b/repos/commaai__teleoprtc.git")):
    out = subprocess.run(["git", "ls-remote", "--get-url", url], env=env, capture_output=True, text=True, cwd=tmp_path)
    assert out.stdout.strip() == want


def test_submodule_repos_cover_gitmodules():
  repos = backup.submodule_repos()
  assert "commaai/teleoprtc" in repos and "zoompilot/jetlink" in repos
  assert all(r.count("/") == 1 and not r.endswith(".git") for r in repos)
