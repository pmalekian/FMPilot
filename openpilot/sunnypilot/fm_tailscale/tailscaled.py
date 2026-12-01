#!/usr/bin/env python3
"""
FM Pilot Tailscale process: becomes tailscaled (see __init__.py) at the lowest priority on the small cores.

Its output goes to /data/tailscale/tailscaled.log, started fresh each time it starts. The manager stops it with SIGINT,
which tailscaled handles by shutting down cleanly.
"""
import os

from openpilot.sunnypilot.fm_tailscale import ROOT, argv

SMALL_CORES = (0, 1, 2, 3)


def main(root: str = ROOT) -> None:
  try:
    os.sched_setaffinity(0, SMALL_CORES)
    os.nice(19)
  except (AttributeError, OSError):
    pass

  log = os.open(os.path.join(root, "tailscaled.log"), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o644)
  devnull = os.open(os.devnull, os.O_RDONLY)
  os.dup2(devnull, 0)
  os.dup2(log, 1)
  os.dup2(log, 2)
  args = argv(root)
  os.execv(args[0], args)


if __name__ == "__main__":
  main()
