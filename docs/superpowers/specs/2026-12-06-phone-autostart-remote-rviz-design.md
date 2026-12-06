# Phone autostart and remote RViz: design

Date: 2026-12-06. Applies to `docs/superpowers/plans/2026-11-02-pocophone-onboard-computer.md`, between Gate 4 and Gate 5.

## Goal

1. When the phone boots, the navigation stack starts by itself on a default map, with no SSH session.
2. The development PC can still run the whole stack alone (no phone), as it does today.
3. One command, `hoverboard_rviz`, opens RViz on the PC and shows the stack running on the phone over the home WiFi.
4. A functional test on the robot checks all of this. Gate 5 runs only if it passes, shortened to 5 minutes.

## Current state

- Docker starts at boot on the phone (`systemctl enable --now docker`, phone README step 9). No container starts.
- `scripts/start_mapping.sh` and `scripts/start_navigation.sh` build the workspace and run a `hoverboard_bringup`
  stack launch file in the container chosen by `scripts/common.sh`: `tools/docker-phone` on arm64, `tools/docker-pc`
  otherwise. RViz starts only when `DISPLAY` is set, so it never starts on the phone.
- Maps are git-ignored (`ros2/hoverboard_bringup/maps/`): `home_map` exists only on the PC.
- `tools/docker-*/run.sh` runs `docker compose run --rm humble "$@"`, and the compose files set `tty: true`.
- The bridge catches `OSError` on send, and the LIDAR driver is respawned, so the stack tolerates an ESP that is
  connected after start.

## 1. Autostart on the phone

A systemd system service, `hoverboard-stack.service`, runs the existing start scripts.

| File (repo) | Installed as | Content |
|---|---|---|
| `tools/phone/hoverboard-stack.service` | `/etc/systemd/system/hoverboard-stack.service` | The unit |
| `tools/phone/hoverboard-stack.env` | `/etc/hoverboard/stack.env` | `MODE=navigation`, `MAP=home_map`, `ESP_HOST=192.168.7.1` |
| `tools/phone/hoverboard_stack.sh` | run from the repo clone | Waits for WiFi, then runs the start script for `MODE` |

Unit:
- `User=robot`, `WorkingDirectory=/home/robot/hoverboard-robot`, `EnvironmentFile=/etc/hoverboard/stack.env`.
- `After=docker.service network-online.target`, `Requires=docker.service`, `Wants=network-online.target`,
  `WantedBy=multi-user.target`.
- `ExecStartPre=-/usr/bin/docker rm -f hoverboard-stack` removes a container left by a crash.
- `ExecStop=/usr/bin/docker stop hoverboard-stack`.
- `Restart=on-failure`, `RestartSec=10`, with a start limit so a permanent error (missing map) stops the retries.

`hoverboard_stack.sh`:
- Waits up to 60 s for an IPv4 address on `wlan0` (`WIFI_IF` overrides it, for tests on the PC), then starts anyway. Fast DDS chooses its interfaces when a
  node starts, so a stack started before the WiFi stays invisible to the PC until it restarts. A robot with no WiFi
  still drives, but it cannot be monitored.
- `MODE=navigation`: `RVIZ=false exec scripts/start_navigation.sh "$MAP" "$ESP_HOST"`.
  `MODE=mapping`: `RVIZ=false exec scripts/start_mapping.sh "$ESP_HOST"`. Any other value exits with an error.
- A missing map makes `start_navigation.sh` exit with its own error message, which ends up in the journal.

Container changes, in both `tools/docker-pc/run.sh` and `tools/docker-phone/run.sh`, so that the two stay twins:
- `CONTAINER_NAME`, when set, becomes `--name "$CONTAINER_NAME"`. The service sets it to `hoverboard-stack`.
- With no terminal on stdin, `run` gets `-T` (no pseudo-terminal). Under systemd there is none.

Operation:
- Logs: `journalctl -u hoverboard-stack -f`.
- Stop before `link_probe` and before any test that needs the ESP for itself (the ESP talks to one peer):
  `sudo systemctl stop hoverboard-stack`. `sudo systemctl start hoverboard-stack` restarts it.
- After `git pull`: `sudo systemctl restart hoverboard-stack`. The workspace is rebuilt at each start (about 6 s).
- Change mode or map: edit `/etc/hoverboard/stack.env`, then restart the service.
- Maps: copy them from the PC once with `rsync`. Maps built on the phone are saved there with
  `ssh robot@<PHONE> hoverboard-robot/scripts/save_map.sh <name>` while the mapping stack runs.
  `save_map.sh` run on the PC saves the map on the PC.
- `scripts/teleop.sh` over SSH on the phone works next to the service: a new container on the same host network.

Nav2 moves the robot only on a goal, and AMCL needs an initial pose, so the autostarted stack keeps the robot still
until someone acts from RViz.

## 2. `hoverboard_rviz` on the PC

- `tools/docker-pc/hoverboard_rviz`: an executable copied to `/usr/local/bin` of the PC image (needs
  `tools/docker-pc/run.sh --build` once). It runs
  `rviz2 -d <nav2_bringup share>/rviz/nav2_default_view.rviz "$@"`, the same view as the stack launch files, with
  "2D Pose Estimate" and "Nav2 Goal". Typed in a container shell, it opens RViz.
- `scripts/hoverboard_rviz.sh`: runs `xhost +local:`, then `hoverboard_rviz` in the PC container. It resolves its
  own path with `readlink -f`, so it also works through a link. The README tells how to link it once as
  `~/.local/bin/hoverboard_rviz`.
- The PC uses `tools/docker-pc` even on an arm64 PC: the script does not go through `scripts/common.sh`, because
  the phone image has no RViz.

Running the stack on the PC with no phone stays as today (`scripts/start_*.sh`, RViz included). The PC stack and the
phone stack must not run at the same time on the same network: both use `ROS_DOMAIN_ID` 0 and would mix topics.
The READMEs say so.

## 3. DDS between phone and PC

Default Fast DDS discovery (multicast), with no configuration. The functional test checks it with
`ros2 topic list` on the PC. If the phone topics do not appear, a Fast DDS profile with a unicast initial peer
(the reserved phone address) is added on both sides; it is not written before it is needed.

## 4. Functional test on the robot

Run after the files above are installed, with the robot on the floor in the mapped area, ESP on the phone (setup P),
hand near the hoverboard power button.

1. `sudo reboot` the phone with the ESP connected. Within 3 minutes: `systemctl is-active hoverboard-stack` is
   `active`; in `docker exec hoverboard-stack` the rates of `/scan`, `/odom` and `/imu/data` match Gate 4
   (7.0 / 50 / 50 Hz).
2. On the PC: `ros2 topic list` in `tools/docker-pc/run.sh` shows the phone topics (`/scan`, `/map`, `/odom`).
3. `hoverboard_rviz`: the map and the scan appear. "2D Pose Estimate", then a "Nav2 Goal" about 1 m away: the robot
   reaches it.
4. `sudo systemctl stop hoverboard-stack`: the container is gone (`docker ps`). `start`: the stack comes back.
5. Boot with the ESP disconnected, connect it after 1 minute: the topics start without restarting the service.

Pass: all five. On a failure, stop and report; Gate 5 does not run.

## 5. Gate 5, shortened

- 5 minutes instead of 30. The load is the autostarted navigation stack plus `stress-ng --cpu 4`: the stress load
  no longer stands in for SLAM and Nav2, it adds to them as a worst case.
- During the 5 minutes, RViz on the PC is open: the WiFi traffic of a monitoring session is part of the load.
- Pass conditions as before, except the duration: `/scan` within 0.5 Hz of Gate 4, no reboot, no thermal shutdown,
  `cpu4` frequency at the end at least 70% of its maximum, estimated autonomy at least 1 hour.
- Autonomy: from the mean of `current_ua` and `voltage_uv` logged by `log_health.sh`, against the nominal battery
  energy (Poco F1: 4000 mAh, 3.85 V). The `capacity` drop is reported as a cross-check only: with 1% steps,
  5 minutes are too short for it.
- The datagram loss check with `link_probe` stays 5 minutes under `stress-ng`, with the service stopped.

## Out of scope

- Powering the phone from the robot, mounting, cooling.
- Mapping from the PC while the stack runs on the phone (the map would be saved on the PC).
- Fast DDS discovery server or unicast profile, unless the multicast check fails.
- Selecting the mode or map from the PC.
