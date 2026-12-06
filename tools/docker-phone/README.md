# ROS2 Humble container on the on-board phone

Same workspace and tools as [`tools/docker-pc`](../docker-pc/README.md), built from `ros:humble` for arm64.
It has no GUI tools: run RViz on a PC. Set up the phone first: [`tools/phone/README.md`](../phone/README.md).

From `~/hoverboard-robot` on the phone:
```
tools/docker-phone/run.sh --build     # first time, or after editing the Dockerfile
tools/docker-phone/run.sh             # interactive shell
tools/docker-phone/run.sh <command>   # one command, e.g. ros2 topic list
```
Build the workspace once in the container: `cd /ws && colcon build --symlink-install`.
The scripts in [`scripts/`](../../scripts/) choose this container by themselves on an arm64 host.
Start long runs from a shell that stays open: SSH logout stops them.
