# Phone Touch UI Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the black login screen of the on-board phone with a touch page that shows robot and phone status, drives the robot with a virtual joystick, and starts, stops and restarts the ROS2 stack; the same page also works from any browser on the WiFi network.

**Architecture:** The ROS2 stack runs as a systemd service (`hoverboard-stack.service`) in the `tools/docker-phone` container, with a velocity multiplexer (`twist_mux`) in front of the bridge and a `rosbridge` WebSocket server. A small supervisor on the phone host (`tools/robot-ui`, Python standard library only) serves the web page, reads phone health from sysfs and starts or stops the stack service. The page reads ROS topics and publishes velocity commands through rosbridge; on the phone it is shown full screen by the `cage` kiosk compositor running Firefox ESR on `tty1`.

**Tech Stack:** ROS2 Humble (`twist_mux`, `rosbridge_server`, `diagnostic_msgs`), Python 3 standard library (`http.server`), plain HTML/CSS/JavaScript ES modules with no external libraries, `node:test` in a `node:22-alpine` container for the JavaScript tests, systemd, sudo-rs, `cage` 0.3, Firefox ESR, postmarketOS edge.

This plan follows `2026-11-02-pocophone-onboard-computer.md`, Gates 1 to 4 passed. It does not depend on Gate 5. Gate 5 is still needed to know the autonomy; Task 11 measures how much the screen adds.

---

## Feasibility checks

Checked on 2026-12-06 on the phone, read only, uptime 1 h, battery 54%:

| Check | Result | Consequence |
|---|---|---|
| Touch controller | `nt36672a-ts` (module `novatek_nvt_ts`) at `/dev/input/event3`, multitouch type B (`ABS_MT_SLOT`, `ABS_MT_POSITION_X/Y`, `ABS_MT_TRACKING_ID`, `BTN_TOUCH`), `INPUT_PROP_DIRECT` | Touch is supported by the kernel. Events were not read: `robot` is not in the `input` group and reading needs a finger on the screen. Task 10 checks real touches |
| Display | `card0-DSI-1` connected, enabled, 1080x2246 (portrait); `msm` DRM 1.13 bound; `fb0` is `msmdrmfb`; the login prompt is the `getty@tty1` text console | A Wayland compositor can drive the panel through DRM/KMS |
| Display log | `DSI PLL(0) lock failed` once at probe, then the panel works | Matches the boot hangs at display init listed in the device wiki. The UI must stay optional: the robot runs without it |
| GPU | `adreno` driver present; `a630_sqe.fw` and `a630_gmu.bin` loaded; `/dev/dri/renderD128` present; Mesa 26.3.1 (`mesa-dri-gallium`, `mesa-egl`, `mesa-gbm`, `mesa-gles`) already installed | GPU acceleration is expected to work but was not exercised: the GMU starts on first use (`sync_state() pending due to 506a000.gmu`) |
| Backlight | `/sys/class/backlight/backlight`, brightness 2048 of 4095 | The screen can be switched off from sysfs; needs a udev rule for write access |
| Session | systemd, `seat0`, logind sessions for SSH (`pam_systemd` in `/etc/pam.d/sshd`); no `/etc/pam.d/login` | The kiosk service needs its own PAM file to get a logind session on `tty1` |
| sudo | `sudo-rs 0.2.15`, `/etc/sudoers.d` present, password required | A sudoers drop-in allows the stack commands only |
| Paths | `/usr/sbin/systemctl`, `/usr/sbin/sudo`, Python 3.14.10 | Used in the service and sudoers files |
| WiFi info | `/proc/net/wireless` missing; `iw dev wlan0 link` works as `robot` (SSID, signal -65 dBm) | The supervisor parses `iw` output |
| Packages (`apk add --simulate`, index of 2026-12-06 15:27) | `cage`: 12 new packages; `cage firefox-esr`: 75 new, about 370 MiB; `cage chromium`: 163 new, about 640 MiB. **0 upgraded, 0 replaced**, no kernel, `device-*`, firmware or `musl` package; existing Mesa kept (adds `mesa-vulkan-freedreno`, `mesa-gl`) | Installing the kiosk does not undo host mode or VBUS. Edge moves daily: repeat the simulation right before installing (Task 10 Step 1) |
| Resources | RAM 5.5 GB, 4.6 GB available; rootfs 97 GB free; Gate 4 load average 0.85 on 8 cores | Firefox (about 300-500 MB) fits |
| Repository on the phone | `~/hoverboard-robot`, sparse checkout `ros2 scripts tools` | `tools/robot-ui` and `tools/phone` reach the phone with `git pull` or `rsync` |

Firefox ESR is chosen over Chromium because it is smaller. If touch or rendering fails in Firefox, Chromium is the fallback (Task 10 Step 1 shows how).

## Global Constraints

- All code comments, logs and identifiers in English. Comments short and useful; no historical "changed from" comments.
- Version control is handled by the user: tasks contain no git steps and executors run no git write operations.
- Ask the user for confirmation before every `apk add` on the phone, before enabling a service at boot, and before any command that moves the wheels.
- During hardware checks, do not edit code on your own initiative: run the check, report what was seen, propose the next step and wait.
- **No `apk upgrade` on the phone**, ever (it undoes USB host mode and VBUS). `apk add` only after a clean `--simulate` (0 upgraded, no kernel package).
- `sudo` on the phone asks for a password: steps marked "(phone, user)" are typed by the user over `ssh -t`. Agents report and wait.
- Package metadata (author, maintainer): "Lorenzo D'Auria" <lorenzodauria97@gmail.com>.
- Speed limits from the touch page: 0.3 m/s and 1.0 rad/s, as in Nav2 (`velocity_smoother`) and in the floor tests. Wheels lifted for every first test of a moving command; a hand near the hoverboard power button.
- The supervisor uses the Python standard library only (no `pip`, no `apk add` of Python packages) and must run on Python 3.10 to 3.14.
- The web page uses no external libraries and no network resources: the robot may have no internet.
- The touch page is not a safety device. The hoverboard power button stays the emergency stop.

### Where each step runs

| Name | Machine |
|---|---|
| (PC) | Development PC, from the repo root, host Python 3.12 with `pytest` 7.4 |
| (PC container) | `tools/docker-pc/run.sh`, from `/ws/src/hoverboard_bridge` unless stated |
| (PC node) | `docker run --rm -v "$PWD/tools/robot-ui:/ui:ro" -w /ui node:22-alpine node --test`, from the repo root |
| (phone) | Phone over SSH as `robot`, `<PHONE>` is its WiFi address (`192.168.1.98` on 2026-12-06) |
| (phone, user) | As (phone), but typed by the user because `sudo` asks for the password |

Copy changes to the phone (PC, repo root) whenever a phone task needs files that are not committed yet:
`rsync -a --exclude build --exclude install --exclude log --exclude __pycache__ ros2 tools scripts robot@<PHONE>:hoverboard-robot/`

### Ports and topics

| Item | Value |
|---|---|
| Supervisor HTTP (page and `/api/*`) | `8080`, all interfaces |
| rosbridge WebSocket | `9090`, all interfaces |
| Teleop input (page, `scripts/teleop.sh`) | `/cmd_vel_teleop`, `geometry_msgs/Twist`, priority 100, timeout 0.5 s |
| Nav2 input (`velocity_smoother` output) | `/cmd_vel`, priority 10, timeout 0.5 s |
| Stop lock | `/e_stop`, `std_msgs/Bool`, priority 255, no timeout (stays until `false`) |
| Multiplexer output, bridge input | `/cmd_vel_mux` |
| Link state | `/diagnostics`, status name `hoverboard_bridge: ESP link`, values `link_up`, `hover_ok`, `imu_ok` (`true`/`false`) |

Security: anyone on the WiFi network can open the page, drive the robot and restart the stack. This is the same exposure as today, because ROS2 on the host network already accepts `/cmd_vel` from any machine on the network. Use a dedicated network for the robot. `--address 127.0.0.1` makes the supervisor local only (rosbridge stays open).

## File Structure

```
ros2/hoverboard_bridge/hoverboard_bridge/bridge_node.py   modify: publish /diagnostics with the link state
ros2/hoverboard_bridge/test/test_bridge_node.py          modify: diagnostics tests
ros2/hoverboard_bridge/package.xml                       modify: diagnostic_msgs
ros2/hoverboard_bringup/config/twist_mux.yaml            create: multiplexer inputs and stop lock
ros2/hoverboard_bringup/launch/robot.launch.py           modify: twist_mux, bridge on /cmd_vel_mux, rosbridge
ros2/hoverboard_bringup/package.xml                      modify: twist_mux, rosbridge_server
tools/docker-pc/Dockerfile                               modify: twist_mux, rosbridge
tools/docker-phone/Dockerfile                            modify: twist_mux, rosbridge
scripts/teleop.sh                                        modify: publish on /cmd_vel_teleop
tools/robot-ui/supervisor.py                             create: entry point
tools/robot-ui/robot_ui/__init__.py                      create: empty
tools/robot-ui/robot_ui/system_info.py                   create: phone health from sysfs, procfs, iw
tools/robot-ui/robot_ui/stack_control.py                 create: stack mode file and systemctl
tools/robot-ui/robot_ui/screen.py                        create: backlight on/off
tools/robot-ui/robot_ui/server.py                        create: HTTP server, static files and JSON API
tools/robot-ui/test/conftest.py                          create: import path
tools/robot-ui/test/test_system_info.py                  create
tools/robot-ui/test/test_stack_control.py                create
tools/robot-ui/test/test_server.py                       create
tools/robot-ui/www/index.html                            create: page
tools/robot-ui/www/style.css                             create
tools/robot-ui/www/app.mjs                               create: page wiring
tools/robot-ui/www/rosbridge.mjs                         create: minimal rosbridge client
tools/robot-ui/www/joystick.mjs                          create: joystick to Twist
tools/robot-ui/www/scan_view.mjs                         create: LIDAR view (Task 13, optional)
tools/robot-ui/test/rosbridge.test.mjs                   create
tools/robot-ui/test/joystick.test.mjs                    create
tools/robot-ui/test/scan_view.test.mjs                   create (Task 13, optional)
tools/robot-ui/README.md                                 create: what it is, how to run it on a PC
tools/phone/hoverboard-stack.sh                          create: runs the stack for the service
tools/phone/hoverboard-stack.service                     create
tools/phone/robot-ui.service                             create
tools/phone/robot-ui.sudoers                             create
tools/phone/robot-kiosk.service                          create
tools/phone/robot-kiosk.pam                              create
tools/phone/kiosk-user.js                                create: Firefox kiosk preferences
tools/phone/90-robot-ui-backlight.rules                  create
tools/phone/README.md                                    modify: section "10. Touch UI"
ros2/README.md                                           modify: teleop topic, stack service
```

---

### Task 1: Link state on `/diagnostics` (bridge)

The bridge knows whether the ESP answers and whether the hoverboard and IMU data are OK, but only logs it. The page needs it as a topic.

**Files:**
- Modify: `ros2/hoverboard_bridge/hoverboard_bridge/bridge_node.py`
- Modify: `ros2/hoverboard_bridge/package.xml`
- Test: `ros2/hoverboard_bridge/test/test_bridge_node.py`

- [ ] **Step 1: Write the failing tests**

In `ros2/hoverboard_bridge/test/test_bridge_node.py`, add to the imports after `from rclpy.executors import SingleThreadedExecutor  # noqa: E402`:
```python
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus  # noqa: E402
```
Append at the end of the file:
```python
def diagnostic_values(msg):
    return {kv.key: kv.value for kv in msg.status[0].values}


def test_diagnostics_report_link_down_without_telemetry(bridge):
    helper, executor = bridge
    diags = []
    helper.create_subscription(DiagnosticArray, 'diagnostics', diags.append, 10)
    assert spin_until(executor, lambda: diags)
    assert diags[-1].status[0].name == 'hoverboard_bridge: ESP link'
    assert diags[-1].status[0].level == DiagnosticStatus.ERROR
    assert diagnostic_values(diags[-1]) == {'link_up': 'false', 'hover_ok': 'false', 'imu_ok': 'false'}


def test_diagnostics_report_link_up_and_hoverboard_ok(bridge, esp):
    helper, executor = bridge
    diags = []
    helper.create_subscription(DiagnosticArray, 'diagnostics', diags.append, 10)
    senders = []
    assert spin_until(executor, lambda: senders.extend(s for _, s in receive_commands(esp)) or senders)
    stamp = [1000]

    def link_reported_up():
        stamp[0] += 20
        esp.sendto(wheel_state(stamp[0], 0, 0), senders[0])
        return diags and diagnostic_values(diags[-1])['link_up'] == 'true'

    assert spin_until(executor, link_reported_up)
    assert diagnostic_values(diags[-1]) == {'link_up': 'true', 'hover_ok': 'true', 'imu_ok': 'false'}
    assert diags[-1].status[0].level == DiagnosticStatus.WARN  # No IMU data in this test
```

- [ ] **Step 2: Run the tests to verify they fail**

Run (PC container): `python3 -m pytest test/test_bridge_node.py -q -k diagnostics`
Expected: 2 failed (no message on `diagnostics` within the timeout).

- [ ] **Step 3: Implement**

In `bridge_node.py`, add after `from geometry_msgs.msg import TransformStamped, Twist`:
```python
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
```
Add after `LIDAR_TX_CHUNK = 512`:
```python
LINK_STATUS_NAME = 'hoverboard_bridge: ESP link'
```
In `__init__`, after `self.temp_pub = ...`:
```python
        self.diag_pub = self.create_publisher(DiagnosticArray, 'diagnostics', 10)
```
Replace `check_link` with:
```python
    def check_link(self):
        now = self.steady_clock.now()
        if self.last_rx_time is None:
            if not self.no_rx_warned and (now - self.start_time).nanoseconds >= self.link_timeout_ns:
                self.no_rx_warned = True
                self.get_logger().warn(f'No telemetry from ESP at {self.esp_addr[0]}:{self.esp_addr[1]}')
        else:
            up = (now - self.last_rx_time).nanoseconds < self.link_timeout_ns
            if up != self.link_up:
                if up:
                    self.get_logger().info('ESP telemetry received')
                else:
                    self.get_logger().warn(f'No telemetry from ESP at {self.esp_addr[0]}:{self.esp_addr[1]}')
                self.link_up = up
        self.publish_diagnostics()

    def publish_diagnostics(self):
        hover_ok = self.link_up and bool((self.last_status or 0) & lp.STATUS_HOVER_OK)
        imu_ok = self.link_up and self.imu_ok
        status = DiagnosticStatus(name=LINK_STATUS_NAME, hardware_id='esp32s3')
        if not self.link_up:
            status.level, status.message = DiagnosticStatus.ERROR, 'No telemetry from the ESP'
        elif not (hover_ok and imu_ok):
            status.level, status.message = DiagnosticStatus.WARN, 'Hoverboard or IMU data missing'
        else:
            status.level, status.message = DiagnosticStatus.OK, 'OK'
        status.values = [KeyValue(key=key, value='true' if value else 'false')
                         for key, value in (('link_up', self.link_up), ('hover_ok', hover_ok), ('imu_ok', imu_ok))]
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [status]
        self.diag_pub.publish(msg)
```
In `ros2/hoverboard_bridge/package.xml`, after `<exec_depend>sensor_msgs</exec_depend>`:
```xml
  <exec_depend>diagnostic_msgs</exec_depend>
```

- [ ] **Step 4: Run the tests to verify they pass**

Run (PC container): `python3 -m pytest test -q`
Expected: all tests pass, including the 2 new ones.

---

### Task 2: Velocity multiplexer and rosbridge in the stack

Nav2 and the touch joystick must not write the same topic. `twist_mux` forwards the highest-priority live input to the bridge, and the `/e_stop` lock blocks all inputs. rosbridge gives the page access to ROS topics.

**Files:**
- Create: `ros2/hoverboard_bringup/config/twist_mux.yaml`
- Modify: `ros2/hoverboard_bringup/launch/robot.launch.py`, `ros2/hoverboard_bringup/package.xml`
- Modify: `tools/docker-pc/Dockerfile`, `tools/docker-phone/Dockerfile`
- Modify: `scripts/teleop.sh`

- [ ] **Step 1: Check the packages exist for both architectures (PC)**

Run (PC, amd64): `docker run --rm ros:humble bash -c 'apt-get update >/dev/null && apt-cache policy ros-humble-twist-mux ros-humble-rosbridge-server | grep -E "^ros|Candidate"'`
Run (phone, arm64): `docker run --rm ros:humble bash -c 'apt-get update >/dev/null && apt-cache policy ros-humble-twist-mux ros-humble-rosbridge-server | grep -E "^ros|Candidate"'`
Expected: a candidate version for both packages on both machines. If one is missing, stop and report.

- [ ] **Step 2: Add the packages to both images**

In `tools/docker-pc/Dockerfile` and `tools/docker-phone/Dockerfile`, replace the line
```
        ros-humble-robot-localization ros-humble-teleop-twist-keyboard \
```
with
```
        ros-humble-robot-localization ros-humble-teleop-twist-keyboard \
        ros-humble-twist-mux ros-humble-rosbridge-server \
```

- [ ] **Step 3: Write the multiplexer configuration**

Create `ros2/hoverboard_bringup/config/twist_mux.yaml`:
```yaml
# Velocity sources for the bridge. The live source with the highest priority wins;
# an active lock blocks every source with a lower priority.
twist_mux:
  ros__parameters:
    topics:
      navigation:
        topic: cmd_vel          # Nav2 velocity_smoother output
        timeout: 0.5
        priority: 10
      teleop:
        topic: cmd_vel_teleop   # Touch page and scripts/teleop.sh
        timeout: 0.5
        priority: 100
    locks:
      e_stop:
        topic: e_stop           # std_msgs/Bool; true blocks all sources until false
        timeout: 0.0            # No timeout: the last value holds
        priority: 255
```

- [ ] **Step 4: Change the robot launch file**

In `ros2/hoverboard_bringup/launch/robot.launch.py`:

Replace the docstring line with:
```python
"""Everything that runs next to the ESP link: bridge, velocity multiplexer, robot description, LIDAR driver, EKF
and the rosbridge server for the touch page."""
```
Replace the imports from `launch.actions` and `launch_ros.actions` with:
```python
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
```
```python
from launch_ros.actions import Node, SetRemap
```
After `DeclareLaunchArgument('use_ekf', ...)`, add:
```python
        DeclareLaunchArgument('ui', default_value='true',
                              description='Start the rosbridge WebSocket server (port 9090) for the touch page'),
```
Replace the `IncludeLaunchDescription(... bridge_launch ...)` block with:
```python
        # The bridge listens to the multiplexer output, not to /cmd_vel
        GroupAction([
            SetRemap(src='cmd_vel', dst='cmd_vel_mux'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(bridge_launch),
                launch_arguments={
                    'esp_host': LaunchConfiguration('esp_host'),
                    # Only one node may publish odom -> base_link
                    'publish_tf': PythonExpression(["'false' if '", use_ekf, "' == 'true' else 'true'"]),
                }.items()),
        ]),
        Node(package='twist_mux', executable='twist_mux',
             parameters=[os.path.join(bringup, 'config', 'twist_mux.yaml')],
             remappings=[('cmd_vel_out', 'cmd_vel_mux')]),
        Node(package='rosbridge_server', executable='rosbridge_websocket', name='rosbridge_websocket',
             parameters=[{'port': 9090}], condition=IfCondition(LaunchConfiguration('ui'))),
```
In `ros2/hoverboard_bringup/package.xml`, after `<exec_depend>robot_localization</exec_depend>`:
```xml
  <exec_depend>twist_mux</exec_depend>
  <exec_depend>rosbridge_server</exec_depend>
```

- [ ] **Step 5: Keyboard teleop on the teleop input**

In `scripts/teleop.sh`, replace the comment and the last line with:
```bash
# Keyboard driving on /cmd_vel_teleop, with the stack already running. It overrides Nav2 while keys are pressed.
# The robot stops about 0.5 s after the last key press.
```
```bash
exec "$RUN" ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_teleop -p speed:=0.2 -p turn:=0.6
```

- [ ] **Step 6: Rebuild the PC image and the workspace (PC)**

Run: `tools/docker-pc/run.sh --build bash -c 'cd /ws && colcon build --symlink-install'`
Expected: `Finished <<< hoverboard_bridge` and `Finished <<< hoverboard_bringup`.

- [ ] **Step 7: Check the chain without the robot (PC, three shells)**

Shell 1: `tools/docker-pc/run.sh bash -c 'cd /ws && source install/setup.bash && ros2 launch hoverboard_bringup robot.launch.py esp_host:=127.0.0.1 use_ekf:=false'`
Expected: `Bridging to ESP at 127.0.0.1`, a `twist_mux` node, `Rosbridge WebSocket server started on port 9090`. LIDAR driver errors and respawns are expected without the robot.

Shell 2: `tools/docker-pc/run.sh` then in it:
```bash
ros2 topic info /cmd_vel_mux                          # Type: geometry_msgs/msg/Twist, 1 publisher, 1 subscriber
ros2 topic echo /diagnostics --once                   # link_up false, level ERROR (no ESP)
ros2 topic pub -r 10 /cmd_vel_teleop geometry_msgs/msg/Twist '{linear: {x: 0.1}}'
```
Shell 3: `tools/docker-pc/run.sh` then in it:
```bash
ros2 topic echo /cmd_vel_mux --once                   # linear.x 0.1
ros2 topic pub --once /e_stop std_msgs/msg/Bool '{data: true}'
timeout 5 ros2 topic hz /cmd_vel_mux                  # no new messages while the lock is on
ros2 topic pub --once /e_stop std_msgs/msg/Bool '{data: false}'
timeout 5 ros2 topic hz /cmd_vel_mux                  # about 10 Hz again
```
If `/cmd_vel_mux` has type `TwistStamped`, add `use_stamped: false` under `ros__parameters` in `twist_mux.yaml`, rebuild and repeat. Stop all shells with Ctrl-C.

- [ ] **Step 8: Check with the robot, wheels lifted (PC, ask the user first)**

Connect the robot by USB as in `ros2/README.md`, wheels lifted. Shell 1: `RVIZ=false scripts/start_mapping.sh`. Shell 2: `scripts/teleop.sh`, press `i` a few times.
Expected: the wheels turn forward and stop about 0.5 s after the last key. Then in a third shell (`tools/docker-pc/run.sh`): `ros2 topic pub --once /e_stop std_msgs/msg/Bool '{data: true}'`, press `i` again: the wheels do not move. Release with `'{data: false}'`. Report the result.

---

### Task 3: Supervisor, phone health

**Files:**
- Create: `tools/robot-ui/robot_ui/__init__.py` (empty), `tools/robot-ui/robot_ui/system_info.py`
- Create: `tools/robot-ui/test/conftest.py`, `tools/robot-ui/test/test_system_info.py`

- [ ] **Step 1: Write the failing tests**

Create `tools/robot-ui/robot_ui/__init__.py` empty.

Create `tools/robot-ui/test/conftest.py`:
```python
"""Makes the robot_ui package importable from the tests."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
```
Create `tools/robot-ui/test/test_system_info.py`:
```python
from robot_ui import system_info

IW_CONNECTED = """Connected to 14:08:05:00:00:01 (on wlan0)
\tSSID: robot-lab
\tfreq: 2472.0
\tsignal: -65 dBm
\trx bitrate: 130.0 MBit/s MCS 14 short GI
"""


def write(root, relative, text):
    path = root / relative
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)


def test_battery_is_the_supply_of_type_battery(tmp_path):
    write(tmp_path, 'sys/class/power_supply/pmi8998-charger/type', 'USB\n')
    write(tmp_path, 'sys/class/power_supply/qcom-battery/type', 'Battery\n')
    write(tmp_path, 'sys/class/power_supply/qcom-battery/capacity', '54\n')
    write(tmp_path, 'sys/class/power_supply/qcom-battery/voltage_now', '3912000\n')
    assert system_info.battery(tmp_path) == {'capacity_pct': 54, 'voltage_v': 3.91}


def test_max_temperature_over_all_zones(tmp_path):
    write(tmp_path, 'sys/class/thermal/thermal_zone0/temp', '35000\n')
    write(tmp_path, 'sys/class/thermal/thermal_zone1/temp', '35400\n')
    assert system_info.max_temperature_c(tmp_path) == 35.4


def test_proc_values(tmp_path):
    write(tmp_path, 'proc/loadavg', '0.85 0.70 0.60 1/300 1234\n')
    write(tmp_path, 'proc/meminfo', 'MemTotal:        5674000 kB\nMemAvailable:    4732928 kB\n')
    write(tmp_path, 'proc/uptime', '3600.42 7000.00\n')
    assert system_info.load_average(tmp_path) == 0.85
    assert system_info.memory_available_mb(tmp_path) == 4622
    assert system_info.uptime_s(tmp_path) == 3600


def test_missing_sources_give_none(tmp_path):
    assert system_info.battery(tmp_path) is None
    assert system_info.max_temperature_c(tmp_path) is None
    assert system_info.load_average(tmp_path) is None
    assert system_info.memory_available_mb(tmp_path) is None
    assert system_info.uptime_s(tmp_path) is None


def test_parse_iw_link_connected():
    assert system_info.parse_iw_link(IW_CONNECTED) == {'ssid': 'robot-lab', 'signal_dbm': -65}


def test_parse_iw_link_not_connected():
    assert system_info.parse_iw_link('Not connected.\n') is None
    assert system_info.parse_iw_link('') is None


def test_snapshot_has_every_field(tmp_path):
    snapshot = system_info.snapshot(tmp_path)
    assert set(snapshot) == {'battery', 'max_temperature_c', 'load1', 'memory_available_mb', 'uptime_s',
                             'wifi', 'addresses'}
    assert isinstance(snapshot['addresses'], dict)
```

- [ ] **Step 2: Run the tests to verify they fail**

Run (PC): `python3 -m pytest tools/robot-ui/test/test_system_info.py -q`
Expected: errors, `cannot import name 'system_info'`.

- [ ] **Step 3: Implement**

Create `tools/robot-ui/robot_ui/system_info.py`:
```python
"""Phone health read from sysfs, procfs and iw. Every reader returns None when its source is missing."""
import fcntl
import socket
import struct
import subprocess
from pathlib import Path

SIOCGIFADDR = 0x8915


def read_text(path):
    try:
        return Path(path).read_text().strip()
    except OSError:
        return None


def read_int(path):
    try:
        return int(read_text(path))
    except (TypeError, ValueError):
        return None


def battery(root):
    """Capacity and voltage of the first supply of type Battery. Its charging status is unreliable on this phone."""
    for supply in sorted((root / 'sys/class/power_supply').glob('*')):
        if read_text(supply / 'type') == 'Battery':
            voltage = read_int(supply / 'voltage_now')
            return {'capacity_pct': read_int(supply / 'capacity'),
                    'voltage_v': None if voltage is None else round(voltage / 1e6, 2)}
    return None


def max_temperature_c(root):
    temps = [read_int(zone / 'temp') for zone in (root / 'sys/class/thermal').glob('thermal_zone*')]
    temps = [t for t in temps if t is not None]
    return round(max(temps) / 1000, 1) if temps else None


def load_average(root):
    text = read_text(root / 'proc/loadavg')
    return float(text.split()[0]) if text else None


def memory_available_mb(root):
    for line in (read_text(root / 'proc/meminfo') or '').splitlines():
        if line.startswith('MemAvailable:'):
            return int(line.split()[1]) // 1024
    return None


def uptime_s(root):
    text = read_text(root / 'proc/uptime')
    return int(float(text.split()[0])) if text else None


def parse_iw_link(text):
    """Parses `iw dev <interface> link`; None when not connected."""
    if not text or not text.startswith('Connected'):
        return None
    info = {'ssid': None, 'signal_dbm': None}
    for line in text.splitlines():
        key, _, value = line.strip().partition(':')
        if key == 'SSID':
            info['ssid'] = value.strip()
        elif key == 'signal':
            info['signal_dbm'] = int(value.split()[0])
    return info


def wifi(interface='wlan0'):
    try:
        result = subprocess.run(['iw', 'dev', interface, 'link'], capture_output=True, text=True, timeout=2)
    except (OSError, subprocess.TimeoutExpired):
        return None
    return parse_iw_link(result.stdout)


def interface_ipv4(name):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        try:
            packed = fcntl.ioctl(sock.fileno(), SIOCGIFADDR, struct.pack('256s', name[:15].encode()))
        except OSError:
            return None
    return socket.inet_ntoa(packed[20:24])


def addresses():
    """IPv4 address of each interface that has one; loopback and container bridges left out."""
    result = {}
    for _, name in socket.if_nameindex():
        if name == 'lo' or name.startswith(('docker', 'br-', 'veth')):
            continue
        address = interface_ipv4(name)
        if address:
            result[name] = address
    return result


def snapshot(root=Path('/')):
    return {
        'battery': battery(root),
        'max_temperature_c': max_temperature_c(root),
        'load1': load_average(root),
        'memory_available_mb': memory_available_mb(root),
        'uptime_s': uptime_s(root),
        'wifi': wifi(),
        'addresses': addresses(),
    }
```

- [ ] **Step 4: Run the tests to verify they pass**

Run (PC): `python3 -m pytest tools/robot-ui/test/test_system_info.py -q`
Expected: 7 passed.

---

### Task 4: Supervisor, stack control

The stack service reads its mode from `~/.config/hoverboard/stack.env`. The supervisor writes that file and calls `systemctl` through `sudo`, allowed for these commands only (Task 8).

**Files:**
- Create: `tools/robot-ui/robot_ui/stack_control.py`
- Test: `tools/robot-ui/test/test_stack_control.py`

- [ ] **Step 1: Write the failing tests**

Create `tools/robot-ui/test/test_stack_control.py`:
```python
import pytest

from robot_ui.stack_control import StackControl, StackError


class FakeRunner:

    def __init__(self, result=(0, 'active')):
        self.calls = []
        self.result = result

    def __call__(self, args):
        self.calls.append(args)
        return self.result


def make_control(tmp_path, result=(0, 'active')):
    maps = tmp_path / 'maps'
    maps.mkdir()
    (maps / 'office.yaml').write_text('image: office.pgm\n')
    runner = FakeRunner(result)
    return StackControl(tmp_path / 'config' / 'stack.env', maps, runner), runner


def test_default_mode_is_robot(tmp_path):
    control, _ = make_control(tmp_path)
    assert control.read_mode() == {'mode': 'robot', 'map': None}


def test_status(tmp_path):
    control, runner = make_control(tmp_path)
    assert control.status() == {'state': 'active', 'mode': 'robot', 'map': None, 'maps': ['office']}
    assert runner.calls == [['/usr/sbin/systemctl', 'show', '--property=ActiveState', '--value',
                             'hoverboard-stack.service']]


def test_restart_in_navigation_writes_the_mode_then_restarts(tmp_path):
    control, runner = make_control(tmp_path)
    control.restart('navigation', 'office')
    assert control.env_file.read_text() == 'STACK_MODE=navigation\nSTACK_MAP=office\n'
    assert control.read_mode() == {'mode': 'navigation', 'map': 'office'}
    assert runner.calls == [['sudo', '-n', '/usr/sbin/systemctl', 'restart', 'hoverboard-stack.service']]


def test_map_is_dropped_outside_navigation(tmp_path):
    control, _ = make_control(tmp_path)
    control.restart('mapping', 'office')
    assert control.env_file.read_text() == 'STACK_MODE=mapping\n'


@pytest.mark.parametrize('mode, map_name', [
    ('dance', None), ('navigation', None), ('navigation', 'missing'), ('navigation', '../office')])
def test_invalid_requests_change_nothing(tmp_path, mode, map_name):
    control, runner = make_control(tmp_path)
    with pytest.raises(StackError):
        control.restart(mode, map_name)
    assert not control.env_file.exists()
    assert runner.calls == []


def test_stop(tmp_path):
    control, runner = make_control(tmp_path)
    control.stop()
    assert runner.calls == [['sudo', '-n', '/usr/sbin/systemctl', 'stop', 'hoverboard-stack.service']]


def test_failed_command_raises_with_its_output(tmp_path):
    control, _ = make_control(tmp_path, result=(1, 'sudo: a password is required'))
    with pytest.raises(RuntimeError, match='password'):
        control.stop()


def test_unknown_state_when_systemctl_fails(tmp_path):
    control, _ = make_control(tmp_path, result=(1, ''))
    assert control.status()['state'] == 'unknown'
```

- [ ] **Step 2: Run the tests to verify they fail**

Run (PC): `python3 -m pytest tools/robot-ui/test/test_stack_control.py -q`
Expected: error, `No module named 'robot_ui.stack_control'`.

- [ ] **Step 3: Implement**

Create `tools/robot-ui/robot_ui/stack_control.py`:
```python
"""Mode file and systemd control of hoverboard-stack.service."""
import re
import subprocess
from pathlib import Path

SERVICE = 'hoverboard-stack.service'
SYSTEMCTL = '/usr/sbin/systemctl'  # Must match tools/phone/robot-ui.sudoers
MODES = ('robot', 'mapping', 'navigation')
MAP_NAME = re.compile(r'[A-Za-z0-9_-]+')


class StackError(ValueError):
    """A request that is refused before anything changes."""


def run_command(args):
    result = subprocess.run(args, capture_output=True, text=True, timeout=30)
    return result.returncode, (result.stdout + result.stderr).strip()


class StackControl:

    def __init__(self, env_file, maps_dir, runner=run_command):
        self.env_file = Path(env_file)
        self.maps_dir = Path(maps_dir)
        self.runner = runner

    def maps(self):
        return sorted(path.stem for path in self.maps_dir.glob('*.yaml'))

    def read_mode(self):
        values = {}
        try:
            for line in self.env_file.read_text().splitlines():
                key, sep, value = line.partition('=')
                if sep:
                    values[key.strip()] = value.strip()
        except OSError:
            pass
        mode = values.get('STACK_MODE', 'robot')
        return {'mode': mode if mode in MODES else 'robot', 'map': values.get('STACK_MAP') or None}

    def write_mode(self, mode, map_name=None):
        if mode not in MODES:
            raise StackError(f'Unknown mode: {mode}')
        if mode != 'navigation':
            map_name = None
        elif not map_name or not MAP_NAME.fullmatch(map_name) or map_name not in self.maps():
            raise StackError(f'Unknown map: {map_name}')
        lines = [f'STACK_MODE={mode}'] + ([f'STACK_MAP={map_name}'] if map_name else [])
        self.env_file.parent.mkdir(parents=True, exist_ok=True)
        self.env_file.write_text('\n'.join(lines) + '\n')

    def status(self):
        code, output = self.runner([SYSTEMCTL, 'show', '--property=ActiveState', '--value', SERVICE])
        state = output if code == 0 and output else 'unknown'
        return {'state': state, **self.read_mode(), 'maps': self.maps()}

    def restart(self, mode, map_name=None):
        self.write_mode(mode, map_name)
        self._systemctl('restart')

    def stop(self):
        self._systemctl('stop')

    def _systemctl(self, action):
        code, output = self.runner(['sudo', '-n', SYSTEMCTL, action, SERVICE])
        if code != 0:
            raise RuntimeError(output or f'systemctl {action} failed')
```

- [ ] **Step 4: Run the tests to verify they pass**

Run (PC): `python3 -m pytest tools/robot-ui/test/test_stack_control.py -q`
Expected: 11 passed.

---

### Task 5: Supervisor, HTTP server and entry point

**Files:**
- Create: `tools/robot-ui/robot_ui/screen.py`, `tools/robot-ui/robot_ui/server.py`, `tools/robot-ui/supervisor.py`
- Test: `tools/robot-ui/test/test_server.py`

- [ ] **Step 1: Write the failing tests**

Create `tools/robot-ui/test/test_server.py`:
```python
import json
import threading
import urllib.error
import urllib.request

import pytest

from robot_ui.server import make_server
from robot_ui.stack_control import StackError


class FakeStack:

    def __init__(self):
        self.calls = []

    def status(self):
        return {'state': 'active', 'mode': 'robot', 'map': None, 'maps': []}

    def restart(self, mode, map_name=None):
        if mode == 'dance':
            raise StackError('Unknown mode: dance')
        self.calls.append(('restart', mode, map_name))

    def stop(self):
        self.calls.append(('stop',))


class FakeScreen:

    def __init__(self):
        self.on = True

    def is_on(self):
        return self.on

    def set_on(self, on):
        self.on = on


@pytest.fixture
def server(tmp_path):
    www = tmp_path / 'www'
    www.mkdir()
    (www / 'index.html').write_text('<h1>robot</h1>')
    stack, screen = FakeStack(), FakeScreen()
    httpd = make_server('127.0.0.1', 0, www, lambda: {'load1': 0.5}, stack, screen)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    yield f'http://127.0.0.1:{httpd.server_address[1]}', stack, screen
    httpd.shutdown()
    httpd.server_close()


def request(url, data=None, content_type='application/json'):
    body = None if data is None else json.dumps(data).encode()
    headers = {} if body is None else {'Content-Type': content_type}
    try:
        with urllib.request.urlopen(urllib.request.Request(url, data=body, headers=headers), timeout=5) as response:
            return response.status, response.read()
    except urllib.error.HTTPError as err:
        return err.code, err.read()


def test_serves_the_page(server):
    url, _, _ = server
    assert request(url + '/') == (200, b'<h1>robot</h1>')


def test_system_and_stack(server):
    url, _, _ = server
    assert json.loads(request(url + '/api/system')[1]) == {'load1': 0.5}
    assert json.loads(request(url + '/api/stack')[1])['state'] == 'active'


def test_restart_and_stop(server):
    url, stack, _ = server
    status, _ = request(url + '/api/stack/restart', {'mode': 'navigation', 'map': 'office'})
    assert status == 200
    status, _ = request(url + '/api/stack/stop', {})
    assert status == 200
    assert stack.calls == [('restart', 'navigation', 'office'), ('stop',)]


def test_refused_request_is_400(server):
    url, stack, _ = server
    status, body = request(url + '/api/stack/restart', {'mode': 'dance'})
    assert status == 400
    assert json.loads(body) == {'error': 'Unknown mode: dance'}


def test_post_without_json_content_type_is_refused(server):
    url, stack, _ = server
    status, _ = request(url + '/api/stack/stop', {}, content_type='text/plain')
    assert status == 400
    assert stack.calls == []


def test_screen_from_loopback(server):
    url, _, screen = server
    status, body = request(url + '/api/screen', {'on': False})
    assert status == 200
    assert json.loads(body) == {'on': False}
    assert screen.on is False


def test_unknown_api_path_is_404(server):
    url, _, _ = server
    assert request(url + '/api/nothing')[0] == 404
    assert request(url + '/api/nothing', {})[0] == 404
```

- [ ] **Step 2: Run the tests to verify they fail**

Run (PC): `python3 -m pytest tools/robot-ui/test/test_server.py -q`
Expected: error, `No module named 'robot_ui.server'`.

- [ ] **Step 3: Implement the backlight control**

Create `tools/robot-ui/robot_ui/screen.py`:
```python
"""Phone backlight on/off through sysfs. Write access comes from tools/phone/90-robot-ui-backlight.rules."""
from pathlib import Path


class Backlight:

    def __init__(self, root=Path('/')):
        devices = sorted((root / 'sys/class/backlight').glob('*'))
        if not devices:
            raise FileNotFoundError('No backlight in /sys/class/backlight')
        self.brightness = devices[0] / 'brightness'
        self.on_level = int((devices[0] / 'max_brightness').read_text()) // 2  # Used if the screen was already off
        self.on_level = self._level() or self.on_level

    def _level(self):
        return int(self.brightness.read_text())

    def is_on(self):
        return self._level() > 0

    def set_on(self, on):
        if on and not self.is_on():
            self.brightness.write_text(str(self.on_level))
        elif not on and self.is_on():
            self.on_level = self._level()
            self.brightness.write_text('0')


class NoBacklight:
    """Used on a PC: the page never switches the screen off."""

    def is_on(self):
        return True

    def set_on(self, on):
        pass
```

- [ ] **Step 4: Implement the server**

Create `tools/robot-ui/robot_ui/server.py`:
```python
"""HTTP server: the web page from www/ and a small JSON API."""
import json
from functools import partial
from http import HTTPStatus
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

LOOPBACK = ('127.0.0.1', '::1')
MAX_BODY = 4096


class Handler(SimpleHTTPRequestHandler):
    # Set by make_server on a subclass
    system_info = None
    stack = None
    screen = None

    def log_message(self, fmt, *args):
        pass  # The page polls every 2 s; errors are returned to it instead

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        super().end_headers()

    def do_GET(self):
        if self.path == '/api/system':
            self.send_json(self.system_info())
        elif self.path == '/api/stack':
            self.send_json(self.stack.status())
        elif self.path.startswith('/api/'):
            self.send_json({'error': 'not found'}, HTTPStatus.NOT_FOUND)
        else:
            super().do_GET()

    def do_POST(self):
        try:
            body = self.read_json()
            if self.path == '/api/stack/restart':
                self.stack.restart(body.get('mode', 'robot'), body.get('map'))
                self.send_json(self.stack.status())
            elif self.path == '/api/stack/stop':
                self.stack.stop()
                self.send_json(self.stack.status())
            elif self.path == '/api/screen':
                if self.client_address[0] not in LOOPBACK:
                    self.send_json({'error': 'screen control is local only'}, HTTPStatus.FORBIDDEN)
                    return
                self.screen.set_on(bool(body.get('on', True)))
                self.send_json({'on': self.screen.is_on()})
            else:
                self.send_json({'error': 'not found'}, HTTPStatus.NOT_FOUND)
        except ValueError as err:  # Includes StackError and malformed JSON
            self.send_json({'error': str(err)}, HTTPStatus.BAD_REQUEST)
        except (RuntimeError, OSError) as err:
            self.send_json({'error': str(err)}, HTTPStatus.INTERNAL_SERVER_ERROR)

    def read_json(self):
        # A JSON content type forces a CORS preflight, so other web sites cannot post here from a browser
        if self.headers.get_content_type() != 'application/json':
            raise ValueError('expected Content-Type: application/json')
        length = int(self.headers.get('Content-Length') or 0)
        if length > MAX_BODY:
            raise ValueError('request too large')
        data = json.loads(self.rfile.read(length) or b'{}')
        if not isinstance(data, dict):
            raise ValueError('expected a JSON object')
        return data

    def send_json(self, data, status=HTTPStatus.OK):
        payload = json.dumps(data).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)


def make_server(address, port, www_dir, system_info, stack, screen):
    handler = type('BoundHandler', (Handler,), {
        'system_info': staticmethod(system_info), 'stack': stack, 'screen': screen})
    return ThreadingHTTPServer((address, port), partial(handler, directory=str(www_dir)))
```

- [ ] **Step 5: Run the tests to verify they pass**

Run (PC): `python3 -m pytest tools/robot-ui/test -q`
Expected: all passed (7 + 11 + 7).

- [ ] **Step 6: Write the entry point**

Create `tools/robot-ui/supervisor.py`:
```python
#!/usr/bin/env python3
"""Robot UI supervisor: serves the touch page and controls hoverboard-stack.service. Standard library only."""
import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from robot_ui import system_info  # noqa: E402
from robot_ui.screen import Backlight, NoBacklight  # noqa: E402
from robot_ui.server import make_server  # noqa: E402
from robot_ui.stack_control import StackControl  # noqa: E402

REPO_ROOT = HERE.parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--address', default='0.0.0.0', help='127.0.0.1 makes the page reachable from this machine only')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--backlight', action='store_true', help='let the local page switch the screen off (phone)')
    args = parser.parse_args()

    stack = StackControl(Path.home() / '.config/hoverboard/stack.env', REPO_ROOT / 'ros2/hoverboard_bringup/maps')
    screen = Backlight() if args.backlight else NoBacklight()
    server = make_server(args.address, args.port, HERE / 'www', system_info.snapshot, stack, screen)
    print(f'Robot UI on http://{args.address}:{args.port}/', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
```
Run: `chmod +x tools/robot-ui/supervisor.py`

- [ ] **Step 7: Smoke test (PC)**

Run: `mkdir -p tools/robot-ui/www && echo ok > tools/robot-ui/www/index.html` (replaced in Task 7), then
`python3 tools/robot-ui/supervisor.py --address 127.0.0.1 & sleep 1; curl -s 127.0.0.1:8080/api/system; echo; curl -s 127.0.0.1:8080/api/stack; echo; kill %1`
Expected: a JSON object with the PC load, memory and addresses (battery and WiFi can be `null` on the PC); a stack object with `"state": "inactive"` or `"unknown"` (no service on the PC).

---

### Task 6: Web page logic, rosbridge client and joystick

The page talks to rosbridge with its own small client (topics only). A command published while the connection is down is dropped, never queued, so a velocity command can never arrive late.

**Files:**
- Create: `tools/robot-ui/www/rosbridge.mjs`, `tools/robot-ui/www/joystick.mjs`
- Test: `tools/robot-ui/test/rosbridge.test.mjs`, `tools/robot-ui/test/joystick.test.mjs`

- [ ] **Step 1: Write the failing tests**

Create `tools/robot-ui/test/joystick.test.mjs`:
```js
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { joystickToTwist, twistMessage } from '../www/joystick.mjs';

const LIMITS = { linear: 0.3, angular: 1.0 };
const close = (actual, expected) => assert.ok(Math.abs(actual - expected) < 1e-9, `${actual} != ${expected}`);

test('centre gives no motion', () => {
  assert.deepEqual(joystickToTwist(0, 0, 100, LIMITS), { linear: 0, angular: 0 });
});

test('inside the dead zone gives no motion', () => {
  assert.deepEqual(joystickToTwist(5, -9, 100, LIMITS), { linear: 0, angular: 0 });
});

test('full up is full speed forward', () => {
  const twist = joystickToTwist(0, -100, 100, LIMITS);
  close(twist.linear, 0.3);
  close(twist.angular, 0);
});

test('full down is full speed backward', () => {
  close(joystickToTwist(0, 100, 100, LIMITS).linear, -0.3);
});

test('left turns left (positive angular.z)', () => {
  const twist = joystickToTwist(-100, 0, 100, LIMITS);
  close(twist.linear, 0);
  close(twist.angular, 1.0);
});

test('outside the circle is clamped to the limits', () => {
  close(joystickToTwist(0, -500, 100, LIMITS).linear, 0.3);
  const diagonal = joystickToTwist(400, -400, 100, LIMITS);
  assert.ok(Math.abs(diagonal.linear) <= 0.3 && Math.abs(diagonal.angular) <= 1.0);
});

test('twistMessage fills every field', () => {
  assert.deepEqual(twistMessage(0.1, -0.2), { linear: { x: 0.1, y: 0, z: 0 }, angular: { x: 0, y: 0, z: -0.2 } });
});
```
Create `tools/robot-ui/test/rosbridge.test.mjs`:
```js
import assert from 'node:assert/strict';
import { beforeEach, test } from 'node:test';

import { RosBridge } from '../www/rosbridge.mjs';

class FakeSocket {
  static instances = [];

  constructor(url) {
    this.url = url;
    this.sent = [];
    FakeSocket.instances.push(this);
  }

  send(data) { this.sent.push(JSON.parse(data)); }
  close() { this.onclose?.(); }
  open() { this.onopen(); }
  receive(message) { this.onmessage({ data: JSON.stringify(message) }); }
}

let scheduled;
const options = () => ({ WebSocketImpl: FakeSocket, schedule: (fn) => scheduled.push(fn) });

beforeEach(() => {
  FakeSocket.instances = [];
  scheduled = [];
});

test('publish while disconnected is dropped, not queued', () => {
  const ros = new RosBridge('ws://robot:9090', options());
  assert.equal(ros.publish('/cmd_vel_teleop', { linear: {} }), false);
  FakeSocket.instances[0].open();
  assert.deepEqual(FakeSocket.instances[0].sent, []);
});

test('subscriptions and advertisements are sent on open', () => {
  const ros = new RosBridge('ws://robot:9090', options());
  ros.subscribe('/odom', 'nav_msgs/Odometry', () => {}, 200);
  ros.advertise('/e_stop', 'std_msgs/Bool');
  FakeSocket.instances[0].open();
  assert.deepEqual(FakeSocket.instances[0].sent, [
    { op: 'subscribe', topic: '/odom', type: 'nav_msgs/Odometry', throttle_rate: 200, queue_length: 1 },
    { op: 'advertise', topic: '/e_stop', type: 'std_msgs/Bool' },
  ]);
});

test('incoming messages reach every callback of the topic', () => {
  const ros = new RosBridge('ws://robot:9090', options());
  const seen = [];
  ros.subscribe('/e_stop', 'std_msgs/Bool', (msg) => seen.push(['a', msg.data]));
  ros.subscribe('/e_stop', 'std_msgs/Bool', (msg) => seen.push(['b', msg.data]));
  const socket = FakeSocket.instances[0];
  socket.open();
  socket.receive({ op: 'publish', topic: '/e_stop', msg: { data: true } });
  socket.receive({ op: 'publish', topic: '/other', msg: { data: false } });
  assert.deepEqual(seen, [['a', true], ['b', true]]);
  assert.equal(socket.sent.filter((m) => m.op === 'subscribe').length, 1);
});

test('reconnects after a close and replays subscriptions', () => {
  const states = [];
  const ros = new RosBridge('ws://robot:9090', { ...options(), onStatus: (up) => states.push(up) });
  ros.subscribe('/odom', 'nav_msgs/Odometry', () => {});
  ros.advertise('/cmd_vel_teleop', 'geometry_msgs/Twist');
  FakeSocket.instances[0].open();
  FakeSocket.instances[0].close();
  assert.equal(ros.publish('/cmd_vel_teleop', {}), false);
  assert.equal(scheduled.length, 1);
  scheduled[0]();
  const second = FakeSocket.instances[1];
  second.open();
  assert.deepEqual(second.sent.map((m) => m.op), ['subscribe', 'advertise']);
  assert.equal(ros.publish('/cmd_vel_teleop', { linear: { x: 0 } }), true);
  assert.deepEqual(states, [true, false, true]);
});

test('a failed connection retries without reporting a status change', () => {
  const states = [];
  new RosBridge('ws://robot:9090', { ...options(), onStatus: (up) => states.push(up) });
  FakeSocket.instances[0].close();
  assert.equal(scheduled.length, 1);
  assert.deepEqual(states, []);
});
```

- [ ] **Step 2: Run the tests to verify they fail**

Run (PC node): `docker run --rm -v "$PWD/tools/robot-ui:/ui:ro" -w /ui node:22-alpine node --test`
Expected: failures, `Cannot find module '/ui/www/joystick.mjs'` and `'/ui/www/rosbridge.mjs'`.

- [ ] **Step 3: Implement the joystick**

Create `tools/robot-ui/www/joystick.mjs`:
```js
// Virtual joystick for a differential drive robot: up drives forward, left turns left.

export const DEADZONE = 0.1;  // Fraction of the radius with no motion

// dx, dy: finger offset from the joystick centre in pixels (screen y grows downwards).
// Returns {linear, angular} within limits; angular follows ROS (positive turns left).
export function joystickToTwist(dx, dy, radius, limits) {
  let x = dx / radius;
  let y = -dy / radius;
  const norm = Math.hypot(x, y);
  if (norm > 1) {
    x /= norm;
    y /= norm;
  }
  const shape = (v) => (Math.abs(v) < DEADZONE ? 0 : Math.sign(v) * (Math.abs(v) - DEADZONE) / (1 - DEADZONE));
  return { linear: shape(y) * limits.linear || 0, angular: -shape(x) * limits.angular || 0 };
}

export function twistMessage(linear, angular) {
  return { linear: { x: linear, y: 0, z: 0 }, angular: { x: 0, y: 0, z: angular } };
}

// Calls onMove(twist) at rateHz while a finger is on `area`, and onRelease() once when it lifts,
// when the pointer is lost or when the page loses focus.
export class Joystick {
  constructor(area, knob, limits, { onMove, onRelease, rateHz = 10 }) {
    this.area = area;
    this.knob = knob;
    this.limits = limits;
    this.onMove = onMove;
    this.onRelease = onRelease;
    this.periodMs = 1000 / rateHz;
    this.pointerId = null;
    this.timer = null;
    this.twist = { linear: 0, angular: 0 };
    area.addEventListener('pointerdown', (event) => this.start(event));
    area.addEventListener('pointermove', (event) => this.move(event));
    for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      area.addEventListener(type, (event) => this.end(event));
    }
    window.addEventListener('blur', () => this.end());
    document.addEventListener('visibilitychange', () => this.end());
  }

  get active() {
    return this.pointerId !== null;
  }

  start(event) {
    if (this.active) return;
    this.pointerId = event.pointerId;
    this.area.setPointerCapture(event.pointerId);
    this.move(event);
    this.onMove(this.twist);
    this.timer = setInterval(() => this.onMove(this.twist), this.periodMs);
  }

  move(event) {
    if (event.pointerId !== this.pointerId) return;
    const rect = this.area.getBoundingClientRect();
    const radius = rect.width / 2;
    let dx = event.clientX - (rect.left + radius);
    let dy = event.clientY - (rect.top + rect.height / 2);
    this.twist = joystickToTwist(dx, dy, radius, this.limits);
    const norm = Math.hypot(dx, dy);
    if (norm > radius) {
      dx *= radius / norm;
      dy *= radius / norm;
    }
    this.knob.style.transform = `translate(${dx}px, ${dy}px)`;
  }

  end(event) {
    if (!this.active) return;
    if (event?.pointerId !== undefined && event.pointerId !== this.pointerId) return;
    clearInterval(this.timer);
    this.timer = null;
    this.pointerId = null;
    this.twist = { linear: 0, angular: 0 };
    this.knob.style.transform = '';
    this.onRelease();
  }
}
```
The `|| 0` turns `-0` into `0`, so `deepEqual` with `{linear: 0, angular: 0}` holds.

- [ ] **Step 4: Implement the rosbridge client**

Create `tools/robot-ui/www/rosbridge.mjs`:
```js
// Minimal rosbridge v2 client, topics only. Reconnects by itself.
// Messages published while disconnected are dropped, never queued: a velocity command must not arrive late.

export class RosBridge {
  constructor(url, {
    WebSocketImpl = globalThis.WebSocket,
    reconnectMs = 2000,
    schedule = (fn, ms) => setTimeout(fn, ms),
    onStatus = () => {},
  } = {}) {
    this.url = url;
    this.WebSocketImpl = WebSocketImpl;
    this.reconnectMs = reconnectMs;
    this.schedule = schedule;
    this.onStatus = onStatus;
    this.subscriptions = new Map();   // topic -> {type, throttleMs, callbacks}
    this.advertisements = new Map();  // topic -> type
    this.connected = false;
    this.connect();
  }

  connect() {
    const socket = new this.WebSocketImpl(this.url);
    this.socket = socket;
    socket.onopen = () => {
      this.connected = true;
      for (const [topic, sub] of this.subscriptions) this.send(subscribeOp(topic, sub));
      for (const [topic, type] of this.advertisements) this.send({ op: 'advertise', topic, type });
      this.onStatus(true);
    };
    socket.onmessage = (event) => {
      const message = JSON.parse(event.data);
      if (message.op !== 'publish') return;
      const sub = this.subscriptions.get(message.topic);
      if (sub) sub.callbacks.forEach((callback) => callback(message.msg));
    };
    socket.onclose = () => {
      const wasConnected = this.connected;
      this.connected = false;
      if (wasConnected) this.onStatus(false);
      this.schedule(() => this.connect(), this.reconnectMs);
    };
    socket.onerror = () => {};  // onclose follows and schedules the retry
  }

  subscribe(topic, type, callback, throttleMs = 0) {
    let sub = this.subscriptions.get(topic);
    if (!sub) {
      sub = { type, throttleMs, callbacks: [] };
      this.subscriptions.set(topic, sub);
      if (this.connected) this.send(subscribeOp(topic, sub));
    }
    sub.callbacks.push(callback);
  }

  advertise(topic, type) {
    this.advertisements.set(topic, type);
    if (this.connected) this.send({ op: 'advertise', topic, type });
  }

  // Returns false when the message could not be sent.
  publish(topic, msg) {
    if (!this.connected) return false;
    this.send({ op: 'publish', topic, msg });
    return true;
  }

  send(message) {
    this.socket.send(JSON.stringify(message));
  }
}

function subscribeOp(topic, sub) {
  return { op: 'subscribe', topic, type: sub.type, throttle_rate: sub.throttleMs, queue_length: 1 };
}
```

- [ ] **Step 5: Run the tests to verify they pass**

Run (PC node): `docker run --rm -v "$PWD/tools/robot-ui:/ui:ro" -w /ui node:22-alpine node --test`
Expected: `# pass 12`, `# fail 0`.

---

### Task 7: Web page

Three tabs: Status (robot and phone), Drive (joystick and STOP), Stack (mode, restart, stop). On the phone itself the page switches the screen off after 2 minutes without touches; the first touch on the dark screen only wakes it, so it can never start the joystick.

**Files:**
- Create: `tools/robot-ui/www/index.html`, `tools/robot-ui/www/style.css`, `tools/robot-ui/www/app.mjs`

- [ ] **Step 1: Write the page**

Create `tools/robot-ui/www/index.html` (it replaces the placeholder of Task 5 Step 7):
```html
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
  <title>Hoverboard robot</title>
  <link rel="stylesheet" href="style.css">
  <script type="module" src="app.mjs"></script>
</head>
<body>
  <header>
    <span id="ros-state" class="pill bad">ROS offline</span>
    <span id="stack-state" class="pill">Stack ?</span>
  </header>
  <main>
    <section id="tab-status" class="tab active">
      <div class="card">
        <h2>Robot</h2>
        <dl>
          <dt>ESP link</dt><dd id="esp-link">-</dd>
          <dt>Hoverboard</dt><dd id="hover-ok">-</dd>
          <dt>IMU</dt><dd id="imu-ok">-</dd>
          <dt>LIDAR</dt><dd id="lidar">-</dd>
          <dt>Battery</dt><dd id="robot-battery">-</dd>
          <dt>Board temperature</dt><dd id="robot-temp">-</dd>
          <dt>Speed</dt><dd id="robot-speed">-</dd>
        </dl>
      </div>
      <div class="card">
        <h2>Phone</h2>
        <dl>
          <dt>Battery</dt><dd id="phone-battery">-</dd>
          <dt>Temperature</dt><dd id="phone-temp">-</dd>
          <dt>CPU load</dt><dd id="phone-load">-</dd>
          <dt>Free memory</dt><dd id="phone-mem">-</dd>
          <dt>WiFi</dt><dd id="phone-wifi">-</dd>
          <dt>Addresses</dt><dd id="phone-addr">-</dd>
          <dt>Uptime</dt><dd id="phone-uptime">-</dd>
        </dl>
      </div>
    </section>
    <section id="tab-drive" class="tab">
      <div id="drive-speed">0.00 m/s, 0.00 rad/s</div>
      <div id="joystick"><div id="knob"></div></div>
      <button id="estop" class="danger">STOP</button>
    </section>
    <section id="tab-stack" class="tab">
      <div class="card">
        <h2>ROS2 stack</h2>
        <dl>
          <dt>State</dt><dd id="stack-active">-</dd>
          <dt>Mode</dt><dd id="stack-mode">-</dd>
        </dl>
        <label>Mode
          <select id="mode-select">
            <option value="robot">Robot only (drive)</option>
            <option value="mapping">Mapping</option>
            <option value="navigation">Navigation</option>
          </select>
        </label>
        <label id="map-row" hidden>Map <select id="map-select"></select></label>
        <button id="stack-restart">Restart stack</button>
        <button id="stack-stop" class="danger">Stop stack</button>
        <p id="stack-message"></p>
      </div>
    </section>
  </main>
  <nav>
    <button data-tab="tab-status" class="active">Status</button>
    <button data-tab="tab-drive">Drive</button>
    <button data-tab="tab-stack">Stack</button>
  </nav>
  <div id="screen-off" hidden></div>
</body>
</html>
```
Create `tools/robot-ui/www/style.css`:
```css
:root {
  color-scheme: dark;
  --bg: #111; --card: #1d1f23; --text: #e8e8e8; --muted: #9aa0a6;
  --ok: #3fb950; --bad: #f85149; --accent: #2f81f7;
}
* { box-sizing: border-box; }
[hidden] { display: none !important; }
html, body {
  margin: 0; height: 100%; background: var(--bg); color: var(--text);
  font: 18px/1.4 system-ui, sans-serif; user-select: none; overscroll-behavior: none;
}
body { display: flex; flex-direction: column; }
header { display: flex; gap: .5rem; padding: .5rem; }
.pill { padding: .2rem .7rem; border-radius: 1rem; background: var(--card); }
main { flex: 1; overflow-y: auto; padding: .5rem; }
.tab { display: none; }
.tab.active { display: block; }
.card { background: var(--card); border-radius: .8rem; padding: .8rem 1rem; margin-bottom: .8rem; }
.card h2 { margin: 0 0 .5rem; font-size: 1.1rem; color: var(--muted); }
dl { display: grid; grid-template-columns: auto 1fr; gap: .3rem 1rem; margin: 0; }
dt { color: var(--muted); }
dd { margin: 0; text-align: right; }
.ok { color: var(--ok); }
.bad { color: var(--bad); }
button { font: inherit; border: 0; border-radius: .6rem; padding: .9rem 1.2rem; background: var(--accent); color: #fff; }
button.danger { background: var(--bad); }
nav { display: flex; }
nav button { flex: 1; border-radius: 0; background: var(--card); color: var(--muted); }
nav button.active { color: var(--text); box-shadow: inset 0 3px var(--accent); }
#tab-drive.active { display: flex; flex-direction: column; align-items: center; gap: 1rem; }
#drive-speed { font-size: 1.2rem; }
#joystick {
  position: relative; width: min(85vw, 55vh); aspect-ratio: 1; border-radius: 50%;
  background: var(--card); border: 2px solid #333; touch-action: none;
}
#knob {
  position: absolute; left: 35%; top: 35%; width: 30%; height: 30%; border-radius: 50%;
  background: var(--accent); pointer-events: none;
}
#estop { width: 100%; padding: 1.2rem; font-size: 1.4rem; }
#estop.engaged { background: #7a0000; outline: 4px solid var(--bad); }
label { display: flex; justify-content: space-between; align-items: center; margin: .6rem 0; }
select { font: inherit; padding: .5rem; background: #000; color: var(--text); border: 1px solid #444; border-radius: .4rem; }
#tab-stack button { width: 100%; margin-top: .6rem; }
#screen-off { position: fixed; inset: 0; background: #000; z-index: 10; }
```
Create `tools/robot-ui/www/app.mjs`:
```js
import { Joystick, twistMessage } from './joystick.mjs';
import { RosBridge } from './rosbridge.mjs';

const LIMITS = { linear: 0.3, angular: 1.0 };  // Same as Nav2 velocity_smoother and the floor tests
const ROBOT_BATTERY_WARN_V = 35.0;             // 3.5 V per cell on the 10S pack
const STALE_MS = 3000;                         // Older robot data is shown as missing
const POLL_MS = 2000;
const SCREEN_IDLE_MS = 120000;
const LINK_STATUS_NAME = 'hoverboard_bridge: ESP link';
const IS_LOCAL = ['127.0.0.1', 'localhost'].includes(location.hostname);

const $ = (id) => document.getElementById(id);

function show(id, text, ok) {
  const element = $(id);
  element.textContent = text;
  element.classList.toggle('ok', ok === true);
  element.classList.toggle('bad', ok === false);
}

function formatDuration(seconds) {
  const hours = Math.floor(seconds / 3600);
  const minutes = Math.floor((seconds % 3600) / 60);
  return `${hours} h ${String(minutes).padStart(2, '0')} min`;
}

async function api(path, body) {
  const options = body === undefined ? {} : {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
  };
  const response = await fetch(path, options);
  const data = await response.json();
  if (!response.ok) throw new Error(data.error || response.statusText);
  return data;
}

// Tabs
for (const button of document.querySelectorAll('nav button')) {
  button.addEventListener('click', () => {
    for (const element of document.querySelectorAll('nav button, .tab')) element.classList.remove('active');
    button.classList.add('active');
    $(button.dataset.tab).classList.add('active');
  });
}

// Robot status over rosbridge
const lastSeen = {};
const ros = new RosBridge(`ws://${location.hostname}:9090`, {
  onStatus: (up) => show('ros-state', up ? 'ROS online' : 'ROS offline', up),
});

ros.subscribe('/diagnostics', 'diagnostic_msgs/DiagnosticArray', (msg) => {
  const status = msg.status.find((s) => s.name === LINK_STATUS_NAME);
  if (!status) return;  // twist_mux publishes on /diagnostics too
  lastSeen.diagnostics = Date.now();
  const values = Object.fromEntries(status.values.map((kv) => [kv.key, kv.value === 'true']));
  show('esp-link', values.link_up ? 'up' : 'down', values.link_up);
  show('hover-ok', values.hover_ok ? 'OK' : 'no data', values.hover_ok);
  show('imu-ok', values.imu_ok ? 'OK' : 'no data', values.imu_ok);
}, 500);

ros.subscribe('/hoverboard/battery', 'sensor_msgs/BatteryState', (msg) => {
  lastSeen.battery = Date.now();
  show('robot-battery', `${msg.voltage.toFixed(1)} V`, msg.voltage >= ROBOT_BATTERY_WARN_V);
}, 1000);

ros.subscribe('/hoverboard/temperature', 'sensor_msgs/Temperature', (msg) => {
  lastSeen.temperature = Date.now();
  show('robot-temp', `${msg.temperature.toFixed(0)} °C`);
}, 1000);

ros.subscribe('/odom', 'nav_msgs/Odometry', (msg) => {
  lastSeen.odom = Date.now();
  const { linear, angular } = msg.twist.twist;
  show('robot-speed', `${linear.x.toFixed(2)} m/s, ${angular.z.toFixed(2)} rad/s`);
}, 200);

ros.subscribe('/scan', 'sensor_msgs/LaserScan', () => {
  lastSeen.scan = Date.now();
}, 500);

const fresh = (key) => Date.now() - lastSeen[key] < STALE_MS;  // false while never seen

setInterval(() => {
  if (!fresh('diagnostics')) for (const id of ['esp-link', 'hover-ok', 'imu-ok']) show(id, 'no bridge', false);
  if (!fresh('battery')) show('robot-battery', '-');
  if (!fresh('temperature')) show('robot-temp', '-');
  if (!fresh('odom')) show('robot-speed', '-');
  show('lidar', fresh('scan') ? 'receiving' : 'no data', fresh('scan'));
}, 1000);

// Drive
let estop = null;  // Unknown until /e_stop is seen or published
ros.advertise('/cmd_vel_teleop', 'geometry_msgs/Twist');
ros.advertise('/e_stop', 'std_msgs/Bool');
ros.subscribe('/e_stop', 'std_msgs/Bool', (msg) => {
  estop = msg.data;
  showEstop();
});

function showEstop() {
  $('estop').textContent = estop ? 'STOPPED: tap to release' : 'STOP';
  $('estop').classList.toggle('engaged', estop === true);
}

$('estop').addEventListener('click', () => {
  const engage = estop !== true;
  if (!engage && !confirm('Release the stop? The robot can move again.')) return;
  if (ros.publish('/e_stop', { data: engage })) {
    estop = engage;
    showEstop();
  }
});

function sendTwist(twist) {
  const sent = ros.publish('/cmd_vel_teleop', twistMessage(twist.linear, twist.angular));
  $('drive-speed').textContent = sent
    ? `${twist.linear.toFixed(2)} m/s, ${twist.angular.toFixed(2)} rad/s`
    : 'ROS offline: not sent';
}

const joystick = new Joystick($('joystick'), $('knob'), LIMITS, {
  onMove: sendTwist,
  onRelease: () => sendTwist({ linear: 0, angular: 0 }),
});

// Phone status and stack, from the supervisor
async function refreshSystem() {
  try {
    const s = await api('/api/system');
    show('phone-battery', s.battery ? `${s.battery.capacity_pct} %` : '-',
      s.battery ? s.battery.capacity_pct > 20 : undefined);
    show('phone-temp', s.max_temperature_c === null ? '-' : `${s.max_temperature_c} °C`);
    show('phone-load', s.load1 === null ? '-' : s.load1.toFixed(2));
    show('phone-mem', s.memory_available_mb === null ? '-' : `${s.memory_available_mb} MB`);
    show('phone-wifi', s.wifi ? `${s.wifi.ssid} (${s.wifi.signal_dbm} dBm)` : 'not connected', Boolean(s.wifi));
    show('phone-addr', Object.entries(s.addresses).map(([name, address]) => `${name} ${address}`).join(', ') || '-');
    show('phone-uptime', s.uptime_s === null ? '-' : formatDuration(s.uptime_s));
  } catch (err) {
    show('phone-battery', 'supervisor offline', false);
  }
}

let stackShown = false;
async function refreshStack() {
  try {
    const stack = await api('/api/stack');
    show('stack-state', `Stack ${stack.state}`, stack.state === 'active');
    $('stack-active').textContent = stack.state;
    $('stack-mode').textContent = stack.map ? `${stack.mode} (${stack.map})` : stack.mode;
    const select = $('map-select');
    if ([...select.options].map((o) => o.value).join() !== stack.maps.join()) {
      const current = select.value;
      select.replaceChildren(...stack.maps.map((name) => new Option(name, name)));
      select.value = current;
    }
    if (!stackShown) {  // Preselect the running mode once; later polls must not undo the user's choice
      $('mode-select').value = stack.mode;
      if (stack.map) select.value = stack.map;
      updateMapRow();
      stackShown = true;
    }
  } catch (err) {
    show('stack-state', 'Supervisor offline', false);
  }
}

function updateMapRow() {
  $('map-row').hidden = $('mode-select').value !== 'navigation';
}
$('mode-select').addEventListener('change', updateMapRow);

async function stackAction(path, body, question) {
  if (!confirm(question)) return;
  $('stack-message').textContent = 'Working...';
  try {
    await api(path, body);
    $('stack-message').textContent = 'Done';
  } catch (err) {
    $('stack-message').textContent = `Error: ${err.message}`;
  }
  refreshStack();
}

$('stack-restart').addEventListener('click', () => {
  const mode = $('mode-select').value;
  stackAction('/api/stack/restart', { mode, map: $('map-select').value || null },
    `Restart the stack in ${mode} mode? The robot stops while it restarts, and an unsaved map is lost.`);
});
$('stack-stop').addEventListener('click', () => {
  stackAction('/api/stack/stop', {}, 'Stop the stack? The robot stops and cannot be driven until it starts again.');
});

refreshSystem();
refreshStack();
setInterval(refreshSystem, POLL_MS);
setInterval(refreshStack, POLL_MS);

// Screen off after a while, on the phone only. The first touch on the dark screen only wakes it.
if (IS_LOCAL) {
  const overlay = $('screen-off');
  let idleTimer = null;
  const resetIdle = () => {
    clearTimeout(idleTimer);
    idleTimer = setTimeout(sleepScreen, SCREEN_IDLE_MS);
  };

  async function sleepScreen() {
    if (joystick.active) {
      resetIdle();
      return;
    }
    try {
      const result = await api('/api/screen', { on: false });
      overlay.hidden = result.on;
    } catch (err) {
      resetIdle();  // Keep the screen on and try again later
    }
  }

  overlay.addEventListener('pointerdown', async (event) => {
    event.preventDefault();
    event.stopPropagation();
    try {
      await api('/api/screen', { on: true });
    } finally {
      overlay.hidden = true;
      resetIdle();
    }
  });
  document.addEventListener('pointerdown', resetIdle, true);
  resetIdle();
}
```

- [ ] **Step 2: Check the JavaScript tests still pass (PC node)**

Run: `docker run --rm -v "$PWD/tools/robot-ui:/ui:ro" -w /ui node:22-alpine node --test`
Expected: `# fail 0`.

- [ ] **Step 3: Check the page on the PC without the robot**

Shell 1 (PC): `tools/docker-pc/run.sh bash -c 'cd /ws && source install/setup.bash && ros2 launch hoverboard_bringup robot.launch.py esp_host:=127.0.0.1 use_ekf:=false'`
Shell 2 (PC): `python3 tools/robot-ui/supervisor.py --address 127.0.0.1`
Open `http://127.0.0.1:8080/` in Firefox on the PC. In the developer tools, turn on responsive design mode with touch simulation, size 432x898.
Expected:
- Header: `ROS online`; stack `Stack inactive` or `Stack unknown`.
- Status: ESP link `down` (red), Hoverboard and IMU `no data`; phone values from the PC.
- Drive: dragging the knob shows speeds up to 0.30 m/s and 1.00 rad/s; releasing shows `0.00 m/s, 0.00 rad/s`. In a third shell (`tools/docker-pc/run.sh`): `ros2 topic echo /cmd_vel_mux` shows the same values while dragging and stops shortly after release.
- STOP: the button turns to `STOPPED: tap to release`; while stopped, `/cmd_vel_mux` gets nothing when dragging.
- Stack: Restart shows `Error: ...` (no service on the PC); this is expected.
- Stop shell 1: within 3 s the header shows `ROS offline` and the robot values show `no bridge`. Start it again: the page reconnects by itself within about 2 s.

- [ ] **Step 4: Check with the robot, wheels lifted (PC, ask the user first)**

Connect the robot by USB, wheels lifted. Shell 1: `RVIZ=false scripts/start_mapping.sh`. Shell 2: the supervisor as in Step 3.
Expected: ESP link `up`, Hoverboard `OK`, IMU `OK`, LIDAR `receiving`, robot battery voltage. Dragging the joystick turns the wheels in the expected direction (up: both forward; left: robot turns left), releasing stops them within about 0.5 s. STOP blocks the joystick. Report the result.

---

### Task 8: Stack service on the phone

The stack runs as a systemd system service, so an SSH logout does not stop it and the page can restart it. It runs in `robot` mode at boot (bridge, sensors, multiplexer and rosbridge; the robot moves only when told to).

**Files:**
- Create: `tools/phone/hoverboard-stack.sh`, `tools/phone/hoverboard-stack.service`, `tools/phone/robot-ui.sudoers`

- [ ] **Step 1: Write the run script**

Create `tools/phone/hoverboard-stack.sh`:
```bash
#!/usr/bin/env bash
# Runs the ROS2 stack in the foreground for hoverboard-stack.service.
# STACK_MODE: robot (default), mapping or navigation; STACK_MAP: map name for navigation.
# Both come from ~/.config/hoverboard/stack.env, written by the touch page (tools/robot-ui).
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
source "$REPO_ROOT/scripts/common.sh"

mode="${STACK_MODE:-robot}"
case "$mode" in
    robot)
        launch=(robot.launch.py "esp_host:=$DEFAULT_ESP_HOST") ;;
    mapping)
        launch=(stack_mapping.launch.py "esp_host:=$DEFAULT_ESP_HOST" rviz:=false) ;;
    navigation)
        if [[ ! -f "$MAPS_DIR/${STACK_MAP:-}.yaml" ]]; then
            echo "Map '${STACK_MAP:-}' not found in $MAPS_DIR" >&2
            exit 1
        fi
        launch=(stack_navigation.launch.py "map:=$CONTAINER_MAPS_DIR/$STACK_MAP.yaml" "esp_host:=$DEFAULT_ESP_HOST" rviz:=false) ;;
    *)
        echo "Unknown STACK_MODE '$mode'" >&2
        exit 1 ;;
esac

cd "$REPO_ROOT/tools/docker-phone"
export HOST_UID="$(id -u)" HOST_GID="$(id -g)"
# -T: no terminal under systemd; the fixed name lets the service stop the container
exec docker compose run --rm -T --name hoverboard-stack humble bash -c \
    'cd /ws && colcon build --symlink-install && source install/setup.bash && exec ros2 launch hoverboard_bringup "$@"' \
    stack "${launch[@]}"
```
Run: `chmod +x tools/phone/hoverboard-stack.sh`

- [ ] **Step 2: Write the unit**

Create `tools/phone/hoverboard-stack.service`:
```ini
# Install as /etc/systemd/system/hoverboard-stack.service on the phone.
# ROS2 stack in the docker-phone container. Mode and map: /home/robot/.config/hoverboard/stack.env.
[Unit]
Description=Hoverboard robot ROS2 stack
Requires=docker.service
After=docker.service network-online.target poco-vbus-gate.service
Wants=network-online.target

[Service]
User=robot
EnvironmentFile=-/home/robot/.config/hoverboard/stack.env
ExecStartPre=-/usr/bin/docker rm -f hoverboard-stack
ExecStart=/home/robot/hoverboard-robot/tools/phone/hoverboard-stack.sh
# ros2 launch is PID 1 in the container: SIGTERM stops every node, and the bridge sends zero commands
ExecStop=/usr/bin/docker stop -t 15 hoverboard-stack
TimeoutStopSec=30
Restart=on-failure
RestartSec=5

[Install]
WantedBy=multi-user.target
```

- [ ] **Step 3: Write the sudoers drop-in**

Create `tools/phone/robot-ui.sudoers`:
```
# Install as /etc/sudoers.d/robot-ui (mode 0440) on the phone.
# The touch page may start, stop and restart the ROS2 stack, and nothing else.
robot ALL=(root) NOPASSWD: /usr/sbin/systemctl start hoverboard-stack.service, /usr/sbin/systemctl stop hoverboard-stack.service, /usr/sbin/systemctl restart hoverboard-stack.service
```

- [ ] **Step 4: Copy and check the paths (PC, then phone)**

Run (PC): the `rsync` of "Where each step runs".
Run (phone): `command -v docker systemctl; ls -l ~/hoverboard-robot/tools/phone/hoverboard-stack.sh`
Expected: `/usr/bin/docker` and `/usr/sbin/systemctl` (busybox `command -v` may print only the first: then run it once per name), and the script executable. If a path differs, report: the unit and the sudoers file must use the real paths.

- [ ] **Step 5: Rebuild the phone image (phone)**

The Dockerfile changed in Task 2. Run (phone, from `~/hoverboard-robot`, in a shell that stays open): `time tools/docker-phone/run.sh --build bash -c 'cd /ws && colcon build --symlink-install'`
Expected: `Finished <<< hoverboard_bringup`. Note the time.

- [ ] **Step 6: Install (phone, user; ask the user first)**

```bash
ssh -t robot@<PHONE> 'cd ~/hoverboard-robot/tools/phone &&
  sudo install -m 0644 hoverboard-stack.service /etc/systemd/system/ &&
  sudo install -m 0440 robot-ui.sudoers /etc/sudoers.d/robot-ui &&
  sudo systemctl daemon-reload'
```
Check (phone): `sudo -n -l | grep hoverboard-stack`
Expected: the three allowed commands, with no password prompt. If sudo-rs rejects the file, `sudo -n -l` prints an error: report it and remove the file (`sudo rm /etc/sudoers.d/robot-ui`, user).

- [ ] **Step 7: Start and stop by hand (phone; robot connected, wheels lifted)**

```bash
sudo -n /usr/sbin/systemctl start hoverboard-stack.service
sleep 40; systemctl status hoverboard-stack --no-pager | head -5; docker ps --format '{{.Names}} {{.Status}}'
docker exec hoverboard-stack bash -c 'source /opt/hoverboard/ros_env.sh && timeout 10 ros2 topic hz /odom' | tail -2
sudo -n /usr/sbin/systemctl stop hoverboard-stack.service; docker ps -a --format '{{.Names}}' | grep -c hoverboard-stack
```
Expected: `active (running)`, a `hoverboard-stack` container, `/odom` at about 50 Hz; after stop, count `0` and in `journalctl -u hoverboard-stack -n 20` the bridge shutting down without a traceback.

- [ ] **Step 8: Enable at boot (phone, user; ask the user first)**

Run: `ssh -t robot@<PHONE> 'sudo systemctl enable hoverboard-stack.service'`, then `sudo reboot` (user).
Expected after the reboot: `systemctl is-active hoverboard-stack` prints `active` within 2 minutes; `/odom` at about 50 Hz as in Step 7. If WiFi does not come back (known `ath10k` failure), use the power key as in `tools/phone/README.md`, "Known issues".

---

### Task 9: Supervisor service on the phone

**Files:**
- Create: `tools/phone/robot-ui.service`, `tools/phone/90-robot-ui-backlight.rules`

- [ ] **Step 1: Write the unit and the udev rule**

Create `tools/phone/robot-ui.service`:
```ini
# Install as /etc/systemd/system/robot-ui.service on the phone.
# Touch page and stack control on port 8080 (tools/robot-ui).
[Unit]
Description=Robot UI supervisor
After=network.target

[Service]
User=robot
ExecStart=/usr/bin/python3 /home/robot/hoverboard-robot/tools/robot-ui/supervisor.py --backlight
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
```
Create `tools/phone/90-robot-ui-backlight.rules`:
```
# Install in /etc/udev/rules.d/ on the phone. Lets the video group switch the backlight (robot-ui --backlight).
ACTION=="add", SUBSYSTEM=="backlight", RUN+="/bin/chgrp video /sys%p/brightness", RUN+="/bin/chmod g+w /sys%p/brightness"
```

- [ ] **Step 2: Install (phone, user; ask the user first)**

Run (PC): the `rsync` of "Where each step runs".
```bash
ssh -t robot@<PHONE> 'cd ~/hoverboard-robot/tools/phone &&
  sudo install -m 0644 robot-ui.service /etc/systemd/system/ &&
  sudo install -m 0644 90-robot-ui-backlight.rules /etc/udev/rules.d/ &&
  sudo addgroup robot video &&
  sudo udevadm trigger --subsystem-match=backlight --action=add &&
  sudo systemctl daemon-reload && sudo systemctl enable --now robot-ui.service'
```
Check (phone): `ls -l /sys/class/backlight/backlight/brightness; systemctl is-active robot-ui`
Expected: group `video` with write permission; `active`. The service runs as `robot`, whose new `video` group applies to the service at once (it is not a login session).

- [ ] **Step 3: Check from the PC**

Open `http://<PHONE>:8080/` in Firefox on the PC.
Expected: all values as in Task 7 Step 4, phone values from the phone (battery %, temperature, WiFi SSID and signal, `wlan0` and `enu1` addresses). Stack tab: `active`, mode `robot`. Restart in `robot` mode: the state goes through `activating`/`active` and the robot values come back within about 40 s.

- [ ] **Step 4: Backlight from the phone itself (phone)**

```bash
curl -s -X POST -H 'Content-Type: application/json' -d '{"on": false}' 127.0.0.1:8080/api/screen; sleep 3
curl -s -X POST -H 'Content-Type: application/json' -d '{"on": true}' 127.0.0.1:8080/api/screen
```
Expected: `{"on": false}`, the screen goes dark for 3 s, then `{"on": true}` and the login prompt is visible again.

---

### Task 10: Kiosk on the phone screen

**Files:**
- Create: `tools/phone/robot-kiosk.service`, `tools/phone/robot-kiosk.pam`, `tools/phone/kiosk-user.js`

- [ ] **Step 1: Simulate the installation again (phone)**

Run: `apk add --simulate cage firefox-esr 2>&1 | grep -E 'Upgrading|Replacing|Downgrading|linux-|device-|firmware|musl' ; apk add --simulate cage firefox-esr 2>&1 | tail -1`
Expected: no line from the first command, and `OK: ...` from the second. If any line is printed, stop and report: the index has moved and the install could touch the kernel or the base system. (Fallback browser, if Firefox fails later: replace `firefox-esr` with `chromium` here and in the service, with `--kiosk --ozone-platform=wayland --touch-events=enabled --noerrdialogs --no-first-run`.)

- [ ] **Step 2: Install the packages (phone, user; ask the user first)**

Run: `ssh -t robot@<PHONE> 'sudo apk add cage firefox-esr'`
Expected: `OK: ...`, no `Upgrading` line. Then: `command -v cage firefox-esr`, one name at a time. Expected: `/usr/bin/cage`, `/usr/bin/firefox-esr`. Use the real paths in Step 3 if they differ.

- [ ] **Step 3: Write the kiosk files**

Create `tools/phone/robot-kiosk.pam`:
```
# Install as /etc/pam.d/robot-kiosk on the phone. Gives the kiosk a logind session on seat0,
# which lets cage open the display and the touch screen.
account  include   base-account
session  include   base-session
session  required  pam_systemd.so
```
Create `tools/phone/kiosk-user.js`:
```js
// Firefox preferences for the kiosk profile (/home/robot/.local/share/robot-kiosk/profile/user.js).
user_pref("browser.sessionstore.resume_from_crash", false);
user_pref("browser.shell.checkDefaultBrowser", false);
user_pref("browser.startup.homepage_override.mstone", "ignore");
user_pref("browser.aboutwelcome.enabled", false);
user_pref("datareporting.policy.dataSubmissionEnabled", false);
user_pref("toolkit.telemetry.reportingpolicy.firstRun", false);
user_pref("browser.translations.automaticallyPopup", false);
user_pref("dom.w3c_touch_events.enabled", 1);
user_pref("apz.allow_zooming", false);
user_pref("browser.gesture.swipe.left", "");
user_pref("browser.gesture.swipe.right", "");
// 1080 px wide panel: about 430 CSS px, like a phone browser
user_pref("layout.css.devPixelsPerPx", "2.5");
```
Create `tools/phone/robot-kiosk.service`:
```ini
# Install as /etc/systemd/system/robot-kiosk.service on the phone.
# The touch page full screen on tty1 (cage + Firefox), in place of the login prompt.
[Unit]
Description=Robot UI kiosk on the phone screen
After=systemd-user-sessions.service plymouth-quit-wait.service robot-ui.service getty@tty1.service
Wants=robot-ui.service
Conflicts=getty@tty1.service

[Service]
User=robot
PAMName=robot-kiosk
TTYPath=/dev/tty1
TTYReset=yes
TTYVHangup=yes
TTYVTDisallocate=yes
StandardInput=tty-fail
StandardOutput=journal
StandardError=journal
UtmpIdentifier=tty1
UtmpMode=user
Environment=XDG_SESSION_TYPE=wayland MOZ_ENABLE_WAYLAND=1
# Wait up to 30 s for the supervisor, so Firefox does not open an error page
ExecStartPre=/bin/sh -c 'for i in $(seq 30); do wget -q -O /dev/null http://127.0.0.1:8080/ && exit 0; sleep 1; done; exit 0'
ExecStart=/usr/bin/cage -d -- /usr/bin/firefox-esr --kiosk --profile /home/robot/.local/share/robot-kiosk/profile http://127.0.0.1:8080/
Restart=always
RestartSec=5

[Install]
WantedBy=graphical.target
```

- [ ] **Step 4: Install without enabling at boot (phone, user; ask the user first)**

Run (PC): the `rsync` of "Where each step runs".
```bash
ssh -t robot@<PHONE> 'cd ~/hoverboard-robot/tools/phone &&
  sudo install -m 0644 robot-kiosk.pam /etc/pam.d/robot-kiosk &&
  sudo install -m 0644 robot-kiosk.service /etc/systemd/system/ &&
  install -D -m 0644 kiosk-user.js ~/.local/share/robot-kiosk/profile/user.js &&
  sudo systemctl daemon-reload && sudo systemctl start robot-kiosk.service'
```
Expected: within about 20 s the phone screen shows the page. Check (phone): `loginctl list-sessions --no-pager` shows a `robot` session on `seat0`, `tty1`; `journalctl -u robot-kiosk -n 30 --no-pager` has no `Failed to open seat`, `PAM` or `EGL` errors.
If it fails, report the journal lines. SSH is not affected. To get the login prompt back: `sudo systemctl stop robot-kiosk; sudo systemctl start getty@tty1` (user).

- [ ] **Step 5: Touch and screen checks, wheels lifted (ask the user first)**

The user touches the screen. Expected:
- Tabs switch with a tap; nothing zooms or scrolls sideways.
- Drive: the knob follows the finger; the wheels turn as in Task 7 Step 4 and stop within about 0.5 s of release.
- Two fingers: only the first one drives.
- STOP blocks the joystick; release asks for confirmation.
- After 2 minutes without touches the screen goes dark. A touch on the joystick area wakes the screen and the wheels do not move.
- Stack tab: Restart (mode `robot`) works and the robot values come back.
Note anything that is too small or too large to use with a finger.

- [ ] **Step 6: Enable at boot and reboot (phone, user; ask the user first)**

Run: `ssh -t robot@<PHONE> 'sudo systemctl enable robot-kiosk.service && sudo reboot'`
Expected: after the boot the page appears instead of the login prompt, with `ROS online` once the stack is up (about 1 minute). Repeat the reboot 3 times and record how many show the page with no intervention, and whether any boot hung at the logo (compare with the Gate 1 and Gate 2 boot records).

---

### Task 11: Acceptance

**Pass:** all of the checks below as expected, with the robot on the floor in the last one.

- [ ] **Step 1: Link loss while driving, wheels lifted (ask the user first)**

While driving with the touch joystick: `ssh -t robot@<PHONE> 'sudo ip link set enu1 down'` (user), then `up` after 5 s.
Expected: the wheels stop within about 0.5 s; the page shows ESP link `down` within 3 s and `up` again after the link returns. The robot does not move again until the joystick is touched again. (The EKF divergence after a link loss, an open issue of the bring-up plan, may still need a stack restart: use the Stack tab and report if it was needed.)

- [ ] **Step 2: Remote page over WiFi**

Open `http://<PHONE>:8080/` on a second phone or the PC, wheels lifted. Drive with it, then put the second device to sleep with a finger on the joystick (or close the tab while dragging).
Expected: the wheels stop within about 0.5 s (no more commands). Record whether driving feels delayed (Gate 1 WiFi RTT median 142 ms).

- [ ] **Step 3: Screen and battery (phone)**

Battery above 60%, stack running in `robot` mode, robot connected, nobody touching. Note `cat /sys/class/power_supply/qcom-battery/capacity` and wait 30 minutes with the screen off (it switches off after 2 minutes). Then repeat for 30 minutes with the screen on: tap the Status tab once a minute (never the joystick).
Expected: two capacity drops, `drop_off` and `drop_on`. Report `extra_pct_per_hour = 2 * (drop_on - drop_off)`. The user decides whether the screen timeout (`SCREEN_IDLE_MS`) or the brightness must change.

- [ ] **Step 4: Floor run (ask the user first; hand near the hoverboard power button)**

Robot on the floor, stack in `robot` mode, walking next to the robot: drive 2 m forward, turn in place both ways, drive back, using the phone screen and then a second device.
Expected: the robot follows the joystick, stays within 0.3 m/s and 1.0 rad/s (Status tab speed), and stops on release and on STOP. Then switch to `mapping` from the Stack tab and check that the stack comes up in that mode (`ros2 node list` shows `slam_toolbox`). Record the results in "Results" below.

---

### Task 12: Documentation

**Files:**
- Create: `tools/robot-ui/README.md`
- Modify: `tools/phone/README.md`, `ros2/README.md`

- [ ] **Step 1: Write `tools/robot-ui/README.md`**

```markdown
# Robot UI

Touch page for the robot: robot and phone status, driving with a joystick, start, stop and restart of the ROS2
stack. On the robot it runs full screen on the phone (see [`tools/phone/README.md`](../phone/README.md), "10. Touch
UI") and from any browser at `http://<PHONE>:8080/`.

| Part | Runs on | Does |
|---|---|---|
| `supervisor.py` | phone host, Python standard library | serves `www/`, phone health (`/api/system`), stack service control (`/api/stack`), backlight (`/api/screen`, local only) |
| `www/` | browser | talks to ROS2 through rosbridge (port 9090), started by `robot.launch.py` |

The joystick publishes `/cmd_vel_teleop` at 10 Hz while a finger is down, up to 0.3 m/s and 1.0 rad/s; `twist_mux`
gives it priority over Nav2. STOP publishes `/e_stop` `true`, which blocks every velocity source until released.
The robot stops about 0.5 s after the last command, so a lost connection also stops it.

Anyone on the same network can drive the robot and restart the stack: use a dedicated network.

## On a PC
With a stack running (for example `RVIZ=false scripts/start_mapping.sh`):
    python3 tools/robot-ui/supervisor.py --address 127.0.0.1
then open `http://127.0.0.1:8080/`. Stack control needs the phone service and shows an error on a PC.

## Tests
    python3 -m pytest tools/robot-ui/test -q
    docker run --rm -v "$PWD/tools/robot-ui:/ui:ro" -w /ui node:22-alpine node --test
```

- [ ] **Step 2: Add "10. Touch UI" to `tools/phone/README.md`**

Insert before `## Known issues`:
~~~markdown
## 10. Touch UI and stack service
The ROS2 stack runs as `hoverboard-stack.service`; the touch page ([`tools/robot-ui`](../robot-ui/README.md)) is
served by `robot-ui.service` and shown on the screen by `robot-kiosk.service` (cage and Firefox ESR on `tty1`).
Check first that the install changes nothing else: `apk add --simulate cage firefox-esr` must print no `Upgrading`
line and no kernel package.
```bash
ssh -t robot@<PHONE> 'sudo apk add cage firefox-esr'
ssh -t robot@<PHONE> 'cd ~/hoverboard-robot/tools/phone &&
  sudo install -m 0644 hoverboard-stack.service /etc/systemd/system/ &&
  sudo install -m 0644 robot-ui.service /etc/systemd/system/ &&
  sudo install -m 0644 robot-kiosk.service /etc/systemd/system/ &&
  sudo install -m 0440 robot-ui.sudoers /etc/sudoers.d/robot-ui &&
  sudo install -m 0644 robot-kiosk.pam /etc/pam.d/robot-kiosk &&
  sudo install -m 0644 90-robot-ui-backlight.rules /etc/udev/rules.d/ &&
  install -D -m 0644 kiosk-user.js ~/.local/share/robot-kiosk/profile/user.js &&
  sudo addgroup robot video && sudo udevadm trigger --subsystem-match=backlight --action=add &&
  sudo systemctl daemon-reload &&
  sudo systemctl enable --now hoverboard-stack.service robot-ui.service robot-kiosk.service'
```

| Service | Does |
|---|---|
| `hoverboard-stack` | ROS2 stack in the container; mode in `~/.config/hoverboard/stack.env` (`robot`, `mapping`, `navigation`) |
| `robot-ui` | page and API on port 8080 |
| `robot-kiosk` | page full screen; the screen switches off after 2 minutes, the first touch only wakes it |

The stack service and the scripts in `scripts/` must not run at the same time (the ESP answers one peer): stop it
first with `sudo systemctl stop hoverboard-stack` or from the page. Logs: `journalctl -u hoverboard-stack -f`.
Login prompt back on the screen: `sudo systemctl stop robot-kiosk; sudo systemctl start getty@tty1`.
~~~

- [ ] **Step 3: Update `ros2/README.md`**

In "Build a new map", after the `scripts/teleop.sh` line block, add:
```markdown
Keyboard teleop publishes `/cmd_vel_teleop`; `twist_mux` forwards it with priority over Nav2 (`/cmd_vel`) to the
bridge (`/cmd_vel_mux`). `ros2 topic pub --once /e_stop std_msgs/msg/Bool '{data: true}'` blocks all motion until
`false` is published. The touch page ([`tools/robot-ui`](../tools/robot-ui/README.md)) uses the same topics.
```
In the table of launch files, add to the `robot.launch.py` row's arguments: `ui` (default `true`: rosbridge on port 9090).

- [ ] **Step 4: Check the links**

Run (PC): `grep -o '\[[^]]*\]([^)]*)' tools/robot-ui/README.md tools/phone/README.md ros2/README.md | grep -v http`
Expected: each listed relative path exists (`ls` it from the folder of its file).

---

### Task 13 (optional): LIDAR view on the Status tab

A top view of the last scan, refreshed twice a second: a quick check that the LIDAR sees the room.

**Files:**
- Create: `tools/robot-ui/www/scan_view.mjs`, `tools/robot-ui/test/scan_view.test.mjs`
- Modify: `tools/robot-ui/www/index.html`, `tools/robot-ui/www/style.css`, `tools/robot-ui/www/app.mjs`

- [ ] **Step 1: Write the failing test**

Create `tools/robot-ui/test/scan_view.test.mjs`:
```js
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { scanPoints } from '../www/scan_view.mjs';

const close = (actual, expected) => assert.ok(Math.abs(actual - expected) < 1e-6, `${actual} != ${expected}`);

test('beam at angle 0 of the LIDAR points to the robot left', () => {
  const scan = { angle_min: 0, angle_increment: 0.1, range_min: 0.05, range_max: 12, ranges: [1.0] };
  const [point] = scanPoints(scan, 4.0);
  close(point.x, 0.225);  // LIDAR is 0.225 m ahead of base_link
  close(point.y, 1.0);
});

test('invalid and far ranges are skipped', () => {
  const scan = { angle_min: 0, angle_increment: 0.1, range_min: 0.05, range_max: 12,
                 ranges: [null, 0.01, 5.0, 13.0, 2.0] };
  assert.equal(scanPoints(scan, 4.0).length, 1);
});
```
Run (PC node): `docker run --rm -v "$PWD/tools/robot-ui:/ui:ro" -w /ui node:22-alpine node --test`
Expected: failure, `Cannot find module '/ui/www/scan_view.mjs'`.

- [ ] **Step 2: Implement**

Create `tools/robot-ui/www/scan_view.mjs`:
```js
// Top view of a LaserScan in base_link: robot at the centre, forward up.

// laser_joint in ros2/hoverboard_bringup/urdf/hoverboard.urdf
const LASER_X = 0.225;
const LASER_YAW = Math.PI / 2;
export const VIEW_RANGE_M = 4.0;

// Points {x, y} in metres in base_link; rosbridge sends inf and NaN ranges as null.
export function scanPoints(scan, maxRange) {
  const points = [];
  scan.ranges.forEach((range, i) => {
    if (range === null || range < scan.range_min || range > scan.range_max || range > maxRange) return;
    const angle = scan.angle_min + i * scan.angle_increment + LASER_YAW;
    points.push({ x: LASER_X + range * Math.cos(angle), y: range * Math.sin(angle) });
  });
  return points;
}

export function drawScan(canvas, scan, maxRange = VIEW_RANGE_M) {
  const ctx = canvas.getContext('2d');
  const size = canvas.width;
  const scale = size / 2 / maxRange;
  ctx.fillStyle = '#000';
  ctx.fillRect(0, 0, size, size);
  ctx.strokeStyle = '#333';
  for (let r = 1; r <= maxRange; r++) {
    ctx.beginPath();
    ctx.arc(size / 2, size / 2, r * scale, 0, 2 * Math.PI);
    ctx.stroke();
  }
  ctx.fillStyle = '#2f81f7';  // Robot, pointing up
  ctx.beginPath();
  ctx.moveTo(size / 2, size / 2 - 10);
  ctx.lineTo(size / 2 - 7, size / 2 + 7);
  ctx.lineTo(size / 2 + 7, size / 2 + 7);
  ctx.fill();
  ctx.fillStyle = '#3fb950';
  for (const { x, y } of scanPoints(scan, maxRange)) {
    // Forward (+x) is up, left (+y) is left
    ctx.fillRect(size / 2 - y * scale - 1.5, size / 2 - x * scale - 1.5, 3, 3);
  }
}
```
In `index.html`, add inside the Robot card, after `</dl>`:
```html
        <canvas id="scan-view" width="400" height="400"></canvas>
```
In `style.css`, add:
```css
#scan-view { display: block; width: 100%; margin-top: .6rem; border-radius: .6rem; }
```
In `app.mjs`, add `import { drawScan } from './scan_view.mjs';` after the other imports, and replace the `/scan` subscription with:
```js
ros.subscribe('/scan', 'sensor_msgs/LaserScan', (msg) => {
  lastSeen.scan = Date.now();
  if ($('tab-status').classList.contains('active')) drawScan($('scan-view'), msg);
}, 500);
```

- [ ] **Step 3: Run the tests and check the view**

Run (PC node): the `node --test` command. Expected: `# fail 0`.
With the robot connected (Task 7 Step 4 setup), hold a box 1 m in front of the robot, then 1 m to its left.
Expected: the points appear above the robot, then to its left. If they are rotated or mirrored, report: the URDF yaw or `laser_scan_dir` is involved, and the fix must agree with what `slam_toolbox` sees in RViz.

---

## Results

Fill in while running the plan.

| Check | Date | Result | Notes |
|---|---|---|---|
| Task 2 Step 8, mux and STOP with the robot | | | |
| Task 7 Step 4, page on the PC with the robot | | | |
| Task 8 Step 8, stack at boot | | | |
| Task 10 Step 5, touch | | | |
| Task 10 Step 6, boots showing the page | | | boots / with intervention / hung |
| Task 11 Step 1, link loss | | | |
| Task 11 Step 2, remote page | | | |
| Task 11 Step 3, screen battery cost | | | `extra_pct_per_hour` |
| Task 11 Step 4, floor run | | | |

## Open questions for the user

- **Screen orientation.** The page is laid out for portrait (1080x2246). If the phone is mounted in landscape, the output must be rotated (for example with `wlr-randr --output DSI-1 --transform 90`, one more package) and the page needs a two-column layout. To decide when the mounting is known.
- **Mode at boot.** The stack starts in the last mode chosen on the page (`robot` the first time). The alternative is to always boot in `robot` mode: the supervisor would reset `stack.env` at start-up.
- **Saving a map from the page** (`map_saver_cli`) is not in this plan; for now `scripts/save_map.sh` over SSH, with the stack service running, needs `docker exec hoverboard-stack ...` instead of a new container. A small follow-up if mapping from the phone becomes common.

## Out of scope

- Authentication on the page and on rosbridge.
- Nav2 goals from the page (map view with a tap-to-go goal).
- Charging indication: the charger status is unreliable on this phone (see the phone plan).
- Sound or haptic feedback.
