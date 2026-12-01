"""
FM Pilot Tailscale: SSH into the comma from anywhere, through the owner's private Tailscale network (tailnet).

Runs Tailscale's own tailscaled from /data/tailscale. It is not shipped in this repo: tools/fm/tailscale.sh downloads a
pinned release, checks its SHA-256 and copies it there. Userspace networking: no network interface, no routes, no
firewall rules on the comma, and no root. Devices on the owner's tailnet reach the comma's own sshd through it, so the
GitHub SSH keys entered on the comma still decide who logs in. Nothing else of openpilot's traffic goes through it.

FM_Tailscale (Developer settings): 0 Off (default), 1 While parked, 2 Always. Without tailscaled installed it never
starts. It runs at the lowest priority on the small cores.
"""
import os

ROOT = "/data/tailscale"
OFF, PARKED, ALWAYS = 0, 1, 2
PARAM = "FM_Tailscale"


def mode(params) -> int:
  try:
    value = params.get(PARAM)
  except Exception:
    return OFF
  return value if value in (PARKED, ALWAYS) else OFF


def daemon(root: str = ROOT) -> str:
  return os.path.join(root, "tailscaled")


def installed(root: str = ROOT) -> bool:
  return os.path.isfile(daemon(root)) and os.access(daemon(root), os.X_OK)


def should_run(started: bool, params, CP=None, root: str = ROOT) -> bool:
  m = mode(params)
  if m == OFF or not installed(root):
    return False
  return m == ALWAYS or not started


def argv(root: str = ROOT) -> list[str]:
  return [
    daemon(root),
    "--tun=userspace-networking",
    f"--statedir={os.path.join(root, 'state')}",
    f"--socket={os.path.join(root, 'tailscaled.sock')}",
    # keep tailscaled's own logs on the comma, not uploaded to Tailscale's log server
    "--no-logs-no-support",
  ]
