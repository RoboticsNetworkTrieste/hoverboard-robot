#!/usr/bin/env bash
# Opens a shell, or runs the given command, in the ROS2 Humble container.
# --build rebuilds the image first (needed after editing the Dockerfile).
# CONTAINER_NAME, if set, names the container (the phone autostart service uses it).
set -euo pipefail
cd "$(dirname "$0")"
export HOST_UID="$(id -u)" HOST_GID="$(id -g)"
if [[ "${1:-}" == "--build" ]]; then
    shift
    docker compose build
fi
run_args=(--rm)
if [[ -n "${CONTAINER_NAME:-}" ]]; then
    run_args+=(--name "$CONTAINER_NAME")
fi
if [[ ! -t 0 ]]; then
    run_args+=(-T)   # No terminal on stdin, e.g. under systemd
fi
exec docker compose run "${run_args[@]}" humble "$@"
