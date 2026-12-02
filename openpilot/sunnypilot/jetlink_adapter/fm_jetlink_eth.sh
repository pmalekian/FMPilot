#!/usr/bin/env bash
#
# FM Pilot: Jetlink over Ethernet, the comma's end of the cable, as root.
#
# Adapted from jetlink's jetlink/comma/jetlink-root.sh `net` (Copyright (c) 2026-, Zeph Leggett, MIT), which does the
# same for an iPhone's USB network cable: a fixed address on the netdev, NetworkManager kept off it, its receive work
# on core 6, no connection tracking, and dnsmasq handing the far end an address. Here the netdev is a USB Ethernet
# adapter on the side port's hub (the red panda can share the hub: the port stays host), and the far end (a Mac, an
# iPad or an Android phone on a USB Ethernet dock) always gets HOST_ADDR, which modeld dials.
#
# jetlinkd runs it through sudo (openpilot/sunnypilot/jetlink_adapter/ethernet.py):
#
#   sudo fm_jetlink_eth.sh up <dev>      # address, steering, no tracking, DHCP for the far end
#   sudo fm_jetlink_eth.sh reset <dev>   # the far end unplugged: DHCP stopped and its lease forgotten
#   sudo fm_jetlink_eth.sh down [<dev>]  # all of it undone, the netdev handed back to NetworkManager
#
# Every command is idempotent; up and reset exit non-zero on a failure, which jetlinkd retries later.
set -u

COMMA_ADDR=192.168.61.1
COMMA_PREFIX=24
HOST_ADDR=192.168.61.2
# One address, so the far end is always HOST_ADDR. Short leases; reset forgets the lease when the cable comes out, so
# a different device can take the address at once.
DHCP_RANGE=$HOST_ADDR,$HOST_ADDR,2m
STATE=${FM_JETLINK_ETH_STATE:-/dev/shm}
STATUS_FILE=$STATE/fm-jetlink-eth
DNSMASQ_PID=$STATE/fm-jetlink-eth-dnsmasq.pid
DNSMASQ_IF=$STATE/fm-jetlink-eth-dnsmasq.if
DNSMASQ_LEASES=$STATE/fm-jetlink-eth.leases
SYS_NET=${FM_JETLINK_ETH_SYS_NET:-/sys/class/net}
# core 6, as jetlink steers its own cable (jetlink-root.sh RPS_CPUS explains the choice)
RPS_CPUS=40
IPTABLES=${FM_JETLINK_ETH_IPTABLES:-iptables-legacy}
TRACK_TAG=fm-jetlink-eth

status() {
  { echo "$1" > "$STATUS_FILE" && chmod 0644 "$STATUS_FILE"; } 2>/dev/null || true
}

fail() {
  echo "fm_jetlink_eth: $1" >&2
  status "error: $1"
  exit 1
}

valid_dev() {
  [[ "$1" =~ ^[A-Za-z0-9_.-]+$ ]] && [[ -d "$SYS_NET/$1" ]]
}

dnsmasq_alive() {
  local pid
  pid=$(cat "$DNSMASQ_PID" 2>/dev/null || true)
  [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null
}

dnsmasq_stop() {
  local pid
  pid=$(cat "$DNSMASQ_PID" 2>/dev/null || true)
  if [[ -n "$pid" ]]; then
    kill "$pid" 2>/dev/null || true
    sleep 0.2
  fi
  rm -f "$DNSMASQ_PID" "$DNSMASQ_IF" "$DNSMASQ_LEASES" 2>/dev/null || true
}

# best effort: with the big cores parked (offroad) the mask reads back 00; jetlinkd runs up again onroad
steer() {
  local mask="$SYS_NET/$1/queues/rx-0/rps_cpus"
  [[ -w "$mask" ]] && { echo "$RPS_CPUS" > "$mask"; } 2>/dev/null || true
}

retrack() {
  local rule
  command -v "$IPTABLES" >/dev/null 2>&1 || return 0
  while read -r rule; do
    [[ -n "$rule" ]] || continue
    # shellcheck disable=SC2086
    "$IPTABLES" -w -t raw $rule 2>/dev/null || true
  done < <("$IPTABLES" -w -t raw -S 2>/dev/null | sed -n "/--comment $TRACK_TAG /s/^-A /-D /p")
}

untrack() {
  retrack
  command -v "$IPTABLES" >/dev/null 2>&1 || return 0
  "$IPTABLES" -w -t raw -I PREROUTING -i "$1" -m comment --comment "$TRACK_TAG" -j CT --notrack 2>/dev/null || true
  "$IPTABLES" -w -t raw -I OUTPUT -o "$1" -m comment --comment "$TRACK_TAG" -j CT --notrack 2>/dev/null || true
}

up() {
  local dev=$1
  valid_dev "$dev" || fail "no netdev $dev"
  # NetworkManager manages every device on AGNOS and would run DHCP on it itself
  nmcli dev set "$dev" managed no >/dev/null 2>&1 || true
  ip addr replace "$COMMA_ADDR/$COMMA_PREFIX" dev "$dev" 2>/dev/null || fail "could not set $COMMA_ADDR on $dev"
  ip link set "$dev" up 2>/dev/null || fail "could not bring $dev up"
  steer "$dev"
  untrack "$dev"
  # DHCP only: no router (option 3) and no DNS (option 6), so the far end keeps its own default route; no DNS service.
  # dnsmasq binds the interface by name, so one left on another netdev (a replug) is replaced.
  if dnsmasq_alive && [[ "$(cat "$DNSMASQ_IF" 2>/dev/null || true)" != "$dev" ]]; then
    dnsmasq_stop
  fi
  if ! dnsmasq_alive; then
    rm -f "$DNSMASQ_PID" 2>/dev/null || true
    dnsmasq --conf-file=/dev/null --bind-interfaces --interface="$dev" --except-interface=lo --port=0 \
      --dhcp-range="$DHCP_RANGE" --dhcp-authoritative --dhcp-option=3 --dhcp-option=6 \
      --dhcp-leasefile="$DNSMASQ_LEASES" --pid-file="$DNSMASQ_PID" 2>/dev/null || fail "dnsmasq would not start on $dev"
    echo "$dev" > "$DNSMASQ_IF"
  fi
  status "ok $COMMA_ADDR $dev"
  echo "$dev at $COMMA_ADDR/$COMMA_PREFIX, the far end gets $HOST_ADDR"
}

reset() {
  dnsmasq_stop
  status "unplugged ${1:-}"
}

down() {
  local dev=${1:-}
  dnsmasq_stop
  retrack
  if [[ -n "$dev" ]] && valid_dev "$dev"; then
    ip addr del "$COMMA_ADDR/$COMMA_PREFIX" dev "$dev" 2>/dev/null || true
    nmcli dev set "$dev" managed yes >/dev/null 2>&1 || true
  fi
  rm -f "$STATUS_FILE" 2>/dev/null || true
}

case "${1:-}" in
  up) [[ -n "${2:-}" ]] || fail "up needs a netdev"; up "$2" ;;
  reset) reset "${2:-}" ;;
  down) down "${2:-}" ;;
  *) echo "usage: $0 up <dev> | reset <dev> | down [<dev>]" >&2; exit 2 ;;
esac
