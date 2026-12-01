#!/usr/bin/env python3
"""Keep a local backup of everything needed to rebuild FM Pilot if GitHub (or an upstream) disappears.

  python tools/fm/backup.py                                   # update ~/fm-backup
  python tools/fm/backup.py --copy-to /mnt/c/Users/frank/fm-backup   # and copy it (plus ~/fm-logs) to Windows

Safe to re-run; each run updates in place. What it keeps, under --dest (default ~/fm-backup):

  repos/<owner>__<name>.git   full mirror clones (every branch, tag and PR head) of FM's own repos, the upstreams it
                              syncs from and every submodule. Updates never delete a branch or prune old commits.
  bundles/                    dated single-file `git bundle`s of FM's own repos (last --keep per repo)
  github/<repo>/              repo info, branches, tags, releases and every PR with its comments and reviews
                              (JSON plus readable Markdown); GitHub-only data a git clone doesn't carry
  lfs/objects/                the Git LFS files (models, assets, updater) from the working clone; the LFS server is
                              sunnypilot's on huggingface, not GitHub
  local/                      the working clone's state (branch, uncommitted diff, unpushed commits as a bundle),
                              Claude Code memory, skills and session transcripts, ~/.ssh/config, ~/fm-scratch
  README.md, MANIFEST.txt     how to restore, and what was captured when

Needs `gh` signed in (for the private jetlink-fm and the PR export), git-lfs and rsync.
"""
import argparse
import datetime as dt
import json
import os
import re
import shutil
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
HOME = os.path.expanduser("~")

OWN = ["pmalekian/FMPilot", "pmalekian/jetlink-fm"]
UPSTREAM = ["AdventurePilotDev/AdventurePilot", "zoompilot/zoompilot", "zoompilot/jetlink"]
GH_RE = re.compile(r"github\.com[:/]([^/]+)/([^/]+?)(?:\.git)?/?$")


def log(msg):
  print(msg, flush=True)


def run(cmd, cwd=None, check=True, capture=False, env=None):
  e = dict(os.environ, GIT_TERMINAL_PROMPT="0", **(env or {}))
  r = subprocess.run(cmd, cwd=cwd, env=e, text=True, stdout=subprocess.PIPE if capture else None,
                     stderr=subprocess.PIPE if capture else None)
  if check and r.returncode != 0:
    raise RuntimeError(f"{' '.join(cmd)} failed ({r.returncode}): {(r.stderr or '').strip()[-500:]}")
  return r.stdout if capture else r.returncode


def gh_json(path):
  # `gh api --paginate` prints one JSON document per page back to back (no --slurp before gh 2.48)
  out = run(["gh", "api", "--paginate", path], capture=True)
  dec, i, pages = json.JSONDecoder(), 0, []
  while i < len(out):
    if out[i].isspace():
      i += 1
      continue
    obj, i = dec.raw_decode(out, i)
    pages.append(obj)
  if all(isinstance(p, list) for p in pages):
    return [x for p in pages for x in p]
  return pages[0]


def submodule_repos():
  out = run(["git", "config", "-f", ".gitmodules", "--get-regexp", r"submodule\..*\.url"], cwd=REPO, capture=True)
  repos = []
  for line in out.splitlines():
    m = GH_RE.search(line.split()[-1])
    if m:
      repos.append(f"{m.group(1)}/{m.group(2)}")
  return repos


def mirror_dir(dest, repo):
  return os.path.join(dest, "repos", repo.replace("/", "__") + ".git")


def update_mirror(dest, repo):
  d = mirror_dir(dest, repo)
  url = f"https://github.com/{repo}.git"
  if not os.path.isdir(d):
    log(f"  clone {repo}")
    run(["git", "clone", "--mirror", "--quiet", url, d])
    # a backup should never lose history: no auto gc pruning of commits a force-push left behind
    run(["git", "config", "gc.auto", "0"], cwd=d)
    run(["git", "config", "gc.pruneExpire", "never"], cwd=d)
  else:
    log(f"  fetch {repo}")
    # mirror refspec without --prune: branches deleted on GitHub stay in the backup
    run(["git", "fetch", "--quiet", "origin"], cwd=d)
  return d


def bundle(dest, repo, d, keep, today):
  bdir = os.path.join(dest, "bundles")
  os.makedirs(bdir, exist_ok=True)
  name = repo.replace("/", "__")
  path = os.path.join(bdir, f"{name}-{today}.bundle")
  tmp = path + ".tmp"
  run(["git", "bundle", "create", "--quiet", tmp, "--branches", "--tags"], cwd=d)
  os.replace(tmp, path)
  old = sorted(f for f in os.listdir(bdir) if f.startswith(name + "-") and f.endswith(".bundle"))
  for f in old[:-keep]:
    os.remove(os.path.join(bdir, f))
  return path


def md_comment(c, kind=""):
  who = (c.get("user") or {}).get("login", "?")
  when = c.get("submitted_at") or c.get("created_at") or ""
  where = f" `{c['path']}:{c.get('line') or c.get('original_line') or ''}`" if c.get("path") else ""
  state = f" **{c['state']}**" if c.get("state") else ""
  return f"### {kind}{who} {when}{state}{where}\n\n{(c.get('body') or '').strip()}\n"


def export_github(dest, repo):
  out = os.path.join(dest, "github", repo.replace("/", "__"))
  prdir = os.path.join(out, "prs")
  os.makedirs(prdir, exist_ok=True)

  def save(name, data):
    with open(os.path.join(out, name), "w") as f:
      json.dump(data, f, indent=1)

  save("repo.json", gh_json(f"repos/{repo}"))
  save("branches.json", gh_json(f"repos/{repo}/branches?per_page=100"))
  save("tags.json", gh_json(f"repos/{repo}/tags?per_page=100"))
  save("releases.json", gh_json(f"repos/{repo}/releases?per_page=100"))
  prs = gh_json(f"repos/{repo}/pulls?state=all&per_page=100")
  index = [f"# Pull requests of {repo}\n", "| # | state | head -> base | title |", "|---|---|---|---|"]
  for p in sorted(prs, key=lambda p: p["number"]):
    n = p["number"]
    full = {
      "pr": gh_json(f"repos/{repo}/pulls/{n}"),
      "comments": gh_json(f"repos/{repo}/issues/{n}/comments?per_page=100"),
      "reviews": gh_json(f"repos/{repo}/pulls/{n}/reviews?per_page=100"),
      "review_comments": gh_json(f"repos/{repo}/pulls/{n}/comments?per_page=100"),
      "commits": gh_json(f"repos/{repo}/pulls/{n}/commits?per_page=100"),
    }
    with open(os.path.join(prdir, f"{n:04d}.json"), "w") as f:
      json.dump(full, f, indent=1)
    pr = full["pr"]
    state = "merged" if pr.get("merged_at") else pr["state"]
    lines = [f"# #{n} {pr['title']}\n",
             f"- state: {state}  (created {pr['created_at']}, merged {pr.get('merged_at')}, closed {pr.get('closed_at')})",
             (f"- {pr['head']['ref']} `{pr['head']['sha'][:10]}` -> {pr['base']['ref']}"
              f"{'  merge commit `' + pr['merge_commit_sha'][:10] + '`' if pr.get('merged_at') else ''}"),
             f"- author: {pr['user']['login']}\n", (pr.get("body") or "").strip() + "\n", "## Commits\n"]
    lines += [f"- `{c['sha'][:10]}` {c['commit']['message'].splitlines()[0]}" for c in full["commits"]]
    lines.append("\n## Conversation\n")
    lines += [md_comment(c) for c in full["comments"]]
    lines += [md_comment(c, "review: ") for c in full["reviews"] if c.get("body") or c.get("state") != "COMMENTED"]
    lines += [md_comment(c, "code comment: ") for c in full["review_comments"]]
    with open(os.path.join(prdir, f"{n:04d}.md"), "w") as f:
      f.write("\n".join(lines))
    index.append(f"| [{n}](prs/{n:04d}.md) | {state} | {pr['head']['ref']} -> {pr['base']['ref']} | {pr['title']} |")
  with open(os.path.join(out, "PULL_REQUESTS.md"), "w") as f:
    f.write("\n".join(index) + "\n")
  return len(prs)


def backup_lfs(dest):
  # make sure the checked-out branch's LFS files are all local, then copy the object store
  r = subprocess.run(["git", "lfs", "fetch"], cwd=REPO, capture_output=True, text=True)
  if r.returncode != 0:
    log(f"  warning: git lfs fetch failed, copying what is already local: {r.stderr.strip()[-300:]}")
  src = os.path.join(REPO, ".git", "lfs", "objects")
  if os.path.isdir(src):
    out = os.path.join(dest, "lfs", "objects")
    os.makedirs(out, exist_ok=True)
    run(["rsync", "-a", src + "/", out + "/"])


def backup_local(dest):
  out = os.path.join(dest, "local")
  os.makedirs(out, exist_ok=True)

  def g(*a, cwd=REPO):
    return run(["git", *a], cwd=cwd, capture=True, check=False)

  with open(os.path.join(out, "worktree_state.txt"), "w") as f:
    f.write(f"captured {dt.datetime.now().isoformat(timespec='seconds')}\n\n")
    f.write("## fmpilot\n" + g("status", "-sb") + "\n" + g("log", "--oneline", "-5") + "\n")
    f.write("## submodules\n" + g("submodule", "status") + "\n")
    f.write("## unpushed commits (local branches not on any remote)\n"
            + g("log", "--oneline", "--branches", "--not", "--remotes") + "\n")
    jl = os.path.join(REPO, "jetlink_repo")
    if os.path.isdir(os.path.join(jl, ".git")) or os.path.isfile(os.path.join(jl, ".git")):
      f.write("## jetlink_repo\n" + g("status", "-sb", cwd=jl) + "\n" + g("remote", "-v", cwd=jl)
              + "\n## jetlink_repo unpushed\n" + g("log", "--oneline", "--branches", "--not", "--remotes", cwd=jl))
  with open(os.path.join(out, "uncommitted.diff"), "w") as f:
    f.write(g("diff", "HEAD", "--submodule=log"))
  # unpushed local work as a bundle (empty -> no file)
  for name, cwd in (("fmpilot", REPO), ("jetlink_repo", os.path.join(REPO, "jetlink_repo"))):
    path = os.path.join(out, f"{name}-unpushed.bundle")
    if os.path.exists(path):
      os.remove(path)
    if g("log", "--oneline", "--branches", "--not", "--remotes", cwd=cwd).strip():
      run(["git", "bundle", "create", "--quiet", path, "--branches", "--not", "--remotes"], cwd=cwd, check=False)
  claude = os.path.join(HOME, ".claude", "projects", "-home-frank-fmpilot")
  for src, name in ((claude, "claude-project"), (os.path.join(HOME, "fm-scratch"), "fm-scratch")):
    if os.path.isdir(src):
      run(["rsync", "-a", "--exclude", "*.lock", src + "/", os.path.join(out, name) + "/"])
  ssh = os.path.join(HOME, ".ssh", "config")  # config only, never keys
  if os.path.isfile(ssh):
    shutil.copy2(ssh, os.path.join(out, "ssh_config"))


def write_readme(dest, mirrors, n_prs):
  # both forms: git takes the longest matching prefix, so ".git" URLs don't end up as "<mirror>.git.git"
  inst = "\n".join(f'git config --global --add url."file://{d}".insteadOf https://github.com/{r}{sfx}'
                   for r, d in mirrors.items() for sfx in (".git", ""))
  fm = mirror_dir(dest, "pmalekian/FMPilot")
  text = f"""# FM Pilot backup

Made by `tools/fm/backup.py` (re-run it to update). See MANIFEST.txt for what was captured and when.

## Work from the backup (no GitHub)

Ubuntu (WSL). Point git at the local mirrors (undo later with `git config --global --remove-section url.<...>`):
```
{inst}
```
Then clone and fill in LFS files from the backup:
```
GIT_LFS_SKIP_SMUDGE=1 git clone -b fm-dev-sync https://github.com/pmalekian/FMPilot.git ~/fmpilot-restore
cd ~/fmpilot-restore && git submodule update --init
mkdir -p .git/lfs && rsync -a {dest}/lfs/objects/ .git/lfs/objects/ && git lfs checkout
```
Or straight from a bundle file: `git clone -b fm-dev-sync {dest}/bundles/pmalekian__FMPilot-<date>.bundle fmpilot`.

## Re-create a GitHub repo

Create an empty repo on GitHub (or another host), then push branches and tags (GitHub refuses `refs/pull/*`, so not
`--mirror`):
```
cd {fm}
git push https://github.com/<owner>/<new-repo>.git 'refs/heads/*:refs/heads/*' 'refs/tags/*:refs/tags/*'
```
PR history ({n_prs} PRs) can't be re-imported as PRs; it is kept readable in `github/*/PULL_REQUESTS.md` and
`github/*/prs/`. Every PR head is also in the mirror as `refs/pull/<n>/head` (`git log refs/pull/37/head`).

## Local state

`local/worktree_state.txt` and `local/uncommitted.diff` record the working clone; `local/*-unpushed.bundle` (if any)
holds commits not on GitHub. `local/claude-project/memory/` is Claude Code's memory for this repo: copy it back to
`~/.claude/projects/-home-frank-fmpilot/memory/`. SSH keys and the comma connect token are not backed up.
"""
  with open(os.path.join(dest, "README.md"), "w") as f:
    f.write(text)


def write_manifest(dest, mirrors, n_prs, errors):
  lines = [f"captured {dt.datetime.now().isoformat(timespec='seconds')}", ""]
  for r, d in mirrors.items():
    if not os.path.isdir(d):
      continue
    heads = run(["git", "for-each-ref", "--count=8", "--sort=-committerdate",
                 "--format=  %(refname:short) %(objectname:short) %(committerdate:short) %(subject)", "refs/heads"],
                cwd=d, capture=True, check=False)
    nb = run(["git", "for-each-ref", "--format=x", "refs/heads"], cwd=d, capture=True, check=False).count("x")
    size = run(["du", "-sh", d], capture=True, check=False).split("\t")[0]
    lines += [f"{r}: {nb} branches, {size}", heads]
  lines += [f"PRs exported: {n_prs}", f"errors: {len(errors)}"] + [f"  {e}" for e in errors]
  with open(os.path.join(dest, "MANIFEST.txt"), "w") as f:
    f.write("\n".join(lines) + "\n")


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--dest", default=os.path.join(HOME, "fm-backup"))
  ap.add_argument("--copy-to", help="also rsync the backup and ~/fm-logs here (e.g. /mnt/c/Users/<you>/fm-backup)")
  ap.add_argument("--no-upstream", action="store_true", help="skip upstream and submodule mirrors (own repos only)")
  ap.add_argument("--no-logs", action="store_true", help="don't copy ~/fm-logs with --copy-to")
  ap.add_argument("--keep", type=int, default=10, help="dated bundles to keep per own repo")
  args = ap.parse_args()

  dest = os.path.abspath(os.path.expanduser(args.dest))
  os.makedirs(dest, exist_ok=True)
  today = dt.date.today().isoformat()
  repos = OWN + ([] if args.no_upstream else UPSTREAM + submodule_repos())
  repos = list(dict.fromkeys(repos))
  errors, mirrors, n_prs = [], {}, 0

  log(f"mirrors -> {dest}/repos")
  for r in repos:
    try:
      mirrors[r] = update_mirror(dest, r)
    except Exception as e:  # keep going: an upstream being gone is exactly when the rest matters
      errors.append(f"mirror {r}: {e}")
      log(f"  ERROR {e}")
      if os.path.isdir(mirror_dir(dest, r)):
        mirrors[r] = mirror_dir(dest, r)

  log("bundles + GitHub data")
  for r in OWN:
    try:
      if r in mirrors:
        log(f"  {os.path.basename(bundle(dest, r, mirrors[r], args.keep, today))}")
      n = export_github(dest, r)
      n_prs += n
      log(f"  {r}: {n} PRs")
    except Exception as e:
      errors.append(f"github {r}: {e}")
      log(f"  ERROR {e}")

  for name, fn in (("LFS objects", lambda: backup_lfs(dest)), ("local state", lambda: backup_local(dest))):
    log(name)
    try:
      fn()
    except Exception as e:
      errors.append(f"{name}: {e}")
      log(f"  ERROR {e}")

  write_readme(dest, mirrors, n_prs)
  write_manifest(dest, mirrors, n_prs, errors)

  if args.copy_to:
    target = os.path.abspath(os.path.expanduser(args.copy_to))
    log(f"copy -> {target}")
    os.makedirs(target, exist_ok=True)
    run(["rsync", "-rt", "--modify-window=2", dest + "/", target + "/"])
    logs = os.path.join(HOME, "fm-logs")
    if not args.no_logs and os.path.isdir(logs):
      run(["rsync", "-rt", "--modify-window=2", "--exclude", "venv/", "--exclude", "__pycache__/",
           logs + "/", os.path.join(target, "fm-logs") + "/"])

  size = run(["du", "-sh", dest], capture=True, check=False).split("\t")[0]
  log(f"done: {dest} ({size}), {len(errors)} error(s)")
  for e in errors:
    log(f"  {e}")
  return 1 if errors else 0


if __name__ == "__main__":
  sys.exit(main())
