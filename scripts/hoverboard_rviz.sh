#!/usr/bin/env bash
# Opens RViz on this PC, in the tools/docker-pc container, on the stack running on the robot or on this PC.
# Link it once as a command: ln -s "$PWD/scripts/hoverboard_rviz.sh" ~/.local/bin/hoverboard_rviz
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"

if [[ -z "${DISPLAY:-}" ]]; then
    echo "hoverboard_rviz needs a display" >&2
    exit 1
fi
xhost +local: > /dev/null
exec "$REPO_ROOT/tools/docker-pc/run.sh" \
    rviz2 -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz "$@"
