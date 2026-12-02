#!/usr/bin/env bash
# FM Pilot: Tailscale Remote SSH to the comma, PC side. Run in Ubuntu (WSL) from the repo root. No sudo, no comma prime.
#
#   tools/fm/tailscale.sh pc       # once: install Tailscale for this user, print this PC's login link, write `Host comma-ts`
#   tools/fm/tailscale.sh status   # this PC's and the comma's Tailscale state, and whether `ssh comma-ts` answers
#   tools/fm/tailscale.sh comma    # the comma's state and login link through comma connect (connect.py tailscale)
#   tools/fm/tailscale.sh alias    # (re)write `Host comma-ts` in ~/.ssh/config
#   tools/fm/tailscale.sh nc H P   # used by ssh's ProxyCommand: starts tailscaled if needed, connects to H:P
#
# The comma installs and runs its own Tailscale while Sunnylink > Developer > Tailscale Remote SSH (FM_Tailscale) is
# on (openpilot/sunnypilot/fm_tailscale/tailscaled.py). This PC runs tailscaled as your user in userspace networking
# (files in ~/.local/share/fm-tailscale); `ssh comma-ts` reaches the comma through it, from anywhere it has internet.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DIR="${FM_TS_DIR:-$HOME/.local/share/fm-tailscale}"
SOCK="$DIR/tailscaled.sock"
ALIAS="${COMMA_TS_ALIAS:-comma-ts}"
COMMA_NAME="${COMMA_TS_HOSTNAME:-fm-comma}"
PC_NAME="${PC_TS_HOSTNAME:-fm-pc}"
# Pinned, as on the comma. sha256 from https://pkgs.tailscale.com/stable/tailscale_<v>_amd64.tgz.sha256
VERSION=1.104.7
SHA256=e56693ff74a64f2591b7e819c280635a100aae1ddfb0ef058fcd052b7cd8d16c

die() { echo "error: $*" >&2; exit 1; }
ts() { "$DIR/tailscale" --socket="$SOCK" "$@"; }

install_pc() {
  if [ -x "$DIR/tailscaled" ] && [ "$(cat "$DIR/VERSION" 2>/dev/null)" = "$VERSION" ]; then return; fi
  local tmp
  tmp=$(mktemp -d)
  echo "Downloading Tailscale $VERSION"
  curl -fsSL -o "$tmp/t.tgz" "https://pkgs.tailscale.com/stable/tailscale_${VERSION}_amd64.tgz"
  echo "$SHA256  $tmp/t.tgz" | sha256sum -c - >/dev/null || { rm -rf "$tmp"; die "sha256 mismatch"; }
  tar -xzf "$tmp/t.tgz" -C "$tmp"
  mkdir -p "$DIR/state"
  chmod 700 "$DIR/state"
  install -m 755 "$tmp"/tailscale_*/tailscale "$tmp"/tailscale_*/tailscaled "$DIR/"
  echo "$VERSION" > "$DIR/VERSION"
  rm -rf "$tmp"
}

daemon_up() { [ -S "$SOCK" ] && ts status --json >/dev/null 2>&1; }

ensure_daemon() {
  [ -x "$DIR/tailscaled" ] || die "Tailscale isn't set up on this PC: run tools/fm/tailscale.sh pc"
  daemon_up && return 0
  # a ts status that fails with "NeedsLogin" still means the daemon answers
  if [ -S "$SOCK" ] && ts status 2>&1 | grep -qi "logged out\|log in"; then return 0; fi
  rm -f "$SOCK"
  setsid nohup "$DIR/tailscaled" --tun=userspace-networking --statedir="$DIR/state" --socket="$SOCK" \
    --port=0 --no-logs-no-support >>"$DIR/tailscaled.log" 2>&1 < /dev/null &
  for _ in $(seq 1 40); do
    [ -S "$SOCK" ] && ts status --json >/dev/null 2>&1 && return 0
    [ -S "$SOCK" ] && ts status 2>&1 | grep -qi "logged out\|log in" && return 0
    sleep 0.25
  done
  die "tailscaled didn't start; see $DIR/tailscaled.log"
}

state() { ts status --json 2>/dev/null | python3 -c "import json,sys; d=json.load(sys.stdin); print(d.get('BackendState',''), d.get('AuthURL',''))" || true; }

cmd_pc() {
  install_pc
  ensure_daemon
  read -r st url <<<"$(state)"
  if [ "$st" != "Running" ]; then
    setsid nohup "$DIR/tailscale" --socket="$SOCK" up --hostname="$PC_NAME" --accept-dns=false >>"$DIR/up.log" 2>&1 < /dev/null &
    for _ in $(seq 1 40); do
      read -r st url <<<"$(state)"
      [ -n "$url" ] || [ "$st" = "Running" ] && break
      sleep 0.5
    done
  fi
  if [ "$st" = "Running" ]; then
    echo "This PC is on the tailnet as $PC_NAME."
  elif [ -n "$url" ]; then
    echo "PC login link: $url"
    echo "Open it on your phone, sign in to Tailscale (any account; a free one is enough) and approve $PC_NAME."
  else
    die "no login link yet; see $DIR/tailscaled.log"
  fi
  cmd_alias
}

cmd_alias() {
  local cfg=~/.ssh/config user keys
  mkdir -p ~/.ssh
  touch "$cfg"
  user=$(ssh -G comma 2>/dev/null | awk '$1=="user"{print $2; exit}')
  keys=$(awk '
    tolower($1)=="host" {inblk=0; for (i=2;i<=NF;i++) if ($i=="comma") inblk=1; next}
    inblk && tolower($1)=="identityfile" {print "  IdentityFile " $2}' "$cfg")
  cp "$cfg" "$cfg.bak"
  awk -v h="$ALIAS" '
    tolower($1)=="host" {skip=0; for (i=2;i<=NF;i++) if ($i==h) skip=1}
    !skip' "$cfg.bak" > "$cfg"
  {
    echo ""
    echo "Host $ALIAS"
    echo "  HostName $COMMA_NAME"
    echo "  User ${user:-comma}"
    [ -n "$keys" ] && echo "$keys"
    echo "  ProxyCommand $REPO/tools/fm/tailscale.sh nc %h %p"
    echo "  HostKeyAlias $ALIAS"
    echo "  StrictHostKeyChecking accept-new"
    echo "  ConnectTimeout 30"
    echo "  ServerAliveInterval 15"
  } >> "$cfg"
  chmod 600 "$cfg"
  echo "Wrote 'Host $ALIAS' in $cfg (old file: $cfg.bak)"
}

cmd_nc() {
  ensure_daemon >&2
  exec "$DIR/tailscale" --socket="$SOCK" nc "$1" "$2"
}

cmd_comma() {
  (cd "$REPO" && python3 tools/fm/connect.py tailscale)
}

cmd_status() {
  if [ -x "$DIR/tailscaled" ]; then
    ensure_daemon
    read -r st url <<<"$(state)"
    echo "PC: ${st:-unknown}${url:+ (login link: $url)}"
    ts status 2>/dev/null | grep -w "$COMMA_NAME" || echo "$COMMA_NAME: not in this PC's tailnet yet"
  else
    echo "PC: Tailscale not set up (tools/fm/tailscale.sh pc)"
  fi
  if ssh -o BatchMode=yes -o ConnectTimeout=20 "$ALIAS" true 2>/dev/null; then echo "ssh $ALIAS: OK"; else echo "ssh $ALIAS: no answer"; fi
}

case "${1:-}" in
  pc) cmd_pc ;;
  alias) cmd_alias ;;
  status) cmd_status ;;
  comma) cmd_comma ;;
  nc) [ $# -eq 3 ] || die "usage: nc HOST PORT"; cmd_nc "$2" "$3" ;;
  *) sed -n '2,12p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
