#!/usr/bin/env bash
# Starts the robot stack chosen by MODE, MAP and ESP_HOST (from /etc/hoverboard/stack.env).
# Run by hoverboard-stack.service at boot, in a container named hoverboard-stack, without RViz.
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"
MODE="${MODE:-navigation}"
ESP_HOST="${ESP_HOST:-192.168.7.1}"
WIFI_IF="${WIFI_IF:-wlan0}"

wifi_up() {
    ip -4 -o addr show dev "$WIFI_IF" 2> /dev/null | grep -q inet
}

# Fast DDS picks its interfaces when a node starts: without WiFi the PC cannot see the stack.
for _ in $(seq 60); do
    wifi_up && break
    sleep 1
done
if ! wifi_up; then
    echo "No address on $WIFI_IF after 60 s: starting anyway, the stack is not visible from the PC" >&2
fi

export RVIZ=false CONTAINER_NAME=hoverboard-stack
case "$MODE" in
    navigation)
        exec "$REPO_ROOT/scripts/start_navigation.sh" "${MAP:?MAP is not set in /etc/hoverboard/stack.env}" "$ESP_HOST" ;;
    mapping)
        exec "$REPO_ROOT/scripts/start_mapping.sh" "$ESP_HOST" ;;
    *)
        echo "Unknown MODE '$MODE' in /etc/hoverboard/stack.env: use navigation or mapping" >&2
        exit 1 ;;
esac
