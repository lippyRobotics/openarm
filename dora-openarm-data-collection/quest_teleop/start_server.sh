#!/bin/bash
# Bring up CAN, open the firewall for the headset, and run the Quest teleop dataflow.
# Usage: quest_teleop/start_server.sh [--quest-ip IP]
set -euo pipefail

DIR="$(cd "$(dirname "$0")" && pwd)"
REPO="$(dirname "$DIR")"
IFACE=can0  # the dataflow's arm node is also set to can0
QUEST_IP=""  # headset IP to allow through the firewall; set with --quest-ip
while [ $# -gt 0 ]; do
  case "$1" in
    --quest-ip)
      [ $# -ge 2 ] || { echo "--quest-ip needs the headset IP" >&2; exit 2; }
      QUEST_IP="$2"; shift 2 ;;
    -h|--help) sed -n 2,3p "$0"; exit 0 ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done

export PATH="$HOME/.local/bin:$PATH"
export LD_LIBRARY_PATH="$HOME/.local/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

[ -x "$REPO/.venv/bin/python" ] || { echo "Run 'uv sync --locked' in $REPO first." >&2; exit 1; }
[ -d "/sys/class/net/$IFACE" ] || { echo "$IFACE not found." >&2; exit 1; }
# The headset browser only opens the page over HTTPS; prepare_tls.sh writes these files
CERT="$REPO/nodes/dora-openarm-webxr/example/server.crt"
[ -f "$CERT" ] && [ -f "${CERT%.crt}.key" ] || {
  echo "TLS certificate missing. Run: ./nodes/dora-openarm-webxr/example/prepare_tls.sh \"\$(uname -n).local\"" >&2
  exit 1
}

# Set up the CAN FD link (1 Mbit/s nominal, 5 Mbit/s data) unless it is already configured.
if ! ip -details link show "$IFACE" | grep -q "dbitrate 5000000"; then
  sudo ip link set "$IFACE" down
  sudo ip link set "$IFACE" type can bitrate 1000000 dbitrate 5000000 fd on restart-ms 100
  sudo ip link set "$IFACE" up
fi

# Allow the page (TCP 8443) and all traffic from the headset IP.
if systemctl is-active --quiet firewalld 2>/dev/null; then
  firewall-cmd --query-port=8443/tcp >/dev/null || sudo firewall-cmd --add-port=8443/tcp
  [ -z "$QUEST_IP" ] || firewall-cmd --zone=trusted --query-source="$QUEST_IP" >/dev/null \
    || sudo firewall-cmd --zone=trusted --add-source="$QUEST_IP"
elif command -v ufw >/dev/null 2>&1 && sudo ufw status | grep -q "Status: active"; then
  sudo ufw allow 8443/tcp
  [ -z "$QUEST_IP" ] || sudo ufw allow from "$QUEST_IP"
fi

# Show the address to open on the Quest. The headset must be able to reach this PC.
# Use the address of the default route, or else the first non-loopback IPv4 address.
IP="$(ip route get 1.1.1.1 2>/dev/null | sed -n 's/.* src \([0-9.]*\).*/\1/p' | head -1)"
[ -n "$IP" ] || IP="$(ip -4 -o addr show scope global | awk '{sub("/.*", "", $4); print $4; exit}')"
echo "Quest browser: https://${IP:-<IP of this PC>}:8443/"

cd "$REPO"
source .venv/bin/activate
exec dora run "${DATAFLOW:-dataflow-v1-right.yaml}" --uv
