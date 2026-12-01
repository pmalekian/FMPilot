#!/usr/bin/env bash
# FM Pilot: Tailscale for SSH into the comma from anywhere (see openpilot/sunnypilot/fm_tailscale/__init__.py).
#
# Run on the PC (WSL). Talks to the comma over `ssh comma` (home Wi-Fi) for install/login/uninstall.
#   tools/fm/tailscale.sh install      download the pinned release, check its SHA-256, copy it to comma:/data/tailscale
#   tools/fm/tailscale.sh login        sign the comma into your tailnet (prints a link to open); FM_Tailscale must be on
#   tools/fm/tailscale.sh status       the comma's Tailscale status
#   tools/fm/tailscale.sh uninstall    turn FM_Tailscale off, sign the comma out, delete /data/tailscale
#   tools/fm/tailscale.sh pc-start     run Tailscale on this PC in userspace (no sudo), state in ~/opt/tailscale
#   tools/fm/tailscale.sh pc-login     sign this PC into your tailnet (prints a link to open)
#   tools/fm/tailscale.sh pc-stop      stop it on this PC
# Then `ssh comma-ts` reaches the comma through the tailnet (the ssh config entry this prints on pc-start).
set -euo pipefail

VERSION=1.104.7
declare -A SHA256=(
  [arm64]=d6bed2720310b328b861f943d7b4016c5358a9bad60575eb51e8143b79068484
  [amd64]=e56693ff74a64f2591b7e819c280635a100aae1ddfb0ef058fcd052b7cd8d16c
)
COMMA_ROOT=/data/tailscale
COMMA_HOSTNAME=fm-comma
PC_ROOT=$HOME/opt/tailscale
CACHE=$HOME/opt/tailscale-dl

fetch() {  # fetch <arch>: verified binaries in $CACHE/<arch>
  local arch=$1 tgz=tailscale_${VERSION}_$1.tgz
  mkdir -p "$CACHE"
  if [[ ! -f $CACHE/$tgz ]]; then
    curl -fsSL --max-time 300 -o "$CACHE/$tgz.part" "https://pkgs.tailscale.com/stable/$tgz"
    mv "$CACHE/$tgz.part" "$CACHE/$tgz"
  fi
  if ! echo "${SHA256[$arch]}  $CACHE/$tgz" | sha256sum -c --quiet -; then
    rm -f "$CACHE/$tgz"
    echo "checksum mismatch for $tgz: deleted, not installed" >&2
    exit 1
  fi
  rm -rf "$CACHE/$arch" && mkdir -p "$CACHE/$arch"
  tar xzf "$CACHE/$tgz" -C "$CACHE/$arch" --strip-components=1 "tailscale_${VERSION}_$arch/tailscale" "tailscale_${VERSION}_$arch/tailscaled"
}

comma_cli() { echo "$COMMA_ROOT/tailscale --socket=$COMMA_ROOT/tailscaled.sock"; }
pc_cli() { echo "$PC_ROOT/tailscale --socket=$PC_ROOT/tailscaled.sock"; }

case ${1:-} in
  install)
    fetch arm64
    ssh comma "mkdir -p $COMMA_ROOT/state && chmod 700 $COMMA_ROOT/state"
    scp -O "$CACHE/arm64/tailscale" "$CACHE/arm64/tailscaled" "comma:$COMMA_ROOT/"
    ssh comma "chmod 755 $COMMA_ROOT/tailscale $COMMA_ROOT/tailscaled && $COMMA_ROOT/tailscaled --version | head -1"
    echo "installed $VERSION. Turn it on: Settings > Developer > tailscale ssh, then: $0 login"
    ;;
  login)
    ssh comma "test -S $COMMA_ROOT/tailscaled.sock" || { echo "tailscaled is not running on the comma: is FM_Tailscale on?" >&2; exit 1; }
    ssh comma "$(comma_cli) up --hostname=$COMMA_HOSTNAME --accept-dns=false --accept-routes=false --timeout=10m"
    ;;
  status)
    ssh comma "$(comma_cli) status"
    ;;
  uninstall)
    ssh comma "printf 0 > /data/params/d/FM_Tailscale; $(comma_cli) logout 2>/dev/null || true; \
      for i in \$(seq 20); do pgrep -f $COMMA_ROOT/tailscaled >/dev/null || break; sleep 0.5; done; rm -rf $COMMA_ROOT"
    echo "removed from the comma; remove $COMMA_HOSTNAME from https://login.tailscale.com/admin/machines too"
    ;;
  pc-start)
    fetch amd64
    mkdir -p "$PC_ROOT/state"
    cp "$CACHE/amd64/tailscale" "$CACHE/amd64/tailscaled" "$PC_ROOT/"
    if ! $(pc_cli) status >/dev/null 2>&1 && ! pgrep -f "$PC_ROOT/tailscaled" >/dev/null; then
      nohup "$PC_ROOT/tailscaled" --tun=userspace-networking --statedir="$PC_ROOT/state" \
        --socket="$PC_ROOT/tailscaled.sock" --no-logs-no-support >"$PC_ROOT/tailscaled.log" 2>&1 &
      sleep 2
    fi
    echo "running. Add to ~/.ssh/config (once):"
    cat <<EOF
Host comma-ts
  HostName $COMMA_HOSTNAME
  User comma
  ProxyCommand $(pc_cli) nc %h %p
EOF
    ;;
  pc-login)
    $(pc_cli) up --hostname=fm-pc --accept-dns=false --timeout=10m
    ;;
  pc-stop)
    pkill -f "$PC_ROOT/tailscaled" || true
    ;;
  *)
    sed -n 2,14p "$0"
    exit 1
    ;;
esac
