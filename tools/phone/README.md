# On-board phone: Pocophone F1 with postmarketOS

A Xiaomi Pocophone F1 (`beryllium`) runs postmarketOS headless and replaces the PC on the robot. ROS2 runs in the
container of [`tools/docker-phone`](../docker-phone/README.md). The USB-C port works in host mode and powers the
ESP, which is reached by USB tethering at `192.168.7.1`, as from the PC. The phone is reached only over WiFi.

Tested on 2026-12-06 with postmarketOS edge (kernel `7.1.0-rc1-sdm845`, systemd), Tianma panel.
The feasibility tests and their results are in
[`docs/superpowers/plans/2026-11-02-pocophone-onboard-computer.md`](../../docs/superpowers/plans/2026-11-02-pocophone-onboard-computer.md).

## Rules
- **While the VBUS change is active, never connect a charger, power bank or PC to the phone port while the phone is on.**
  The phone feeds 5 V to the port and would drive against the other source.
- **Charge only from powered off**: short press of the power key, wait for the screen to go dark, then connect the
  wall charger. The phone boots in charger mode with the port output off (`poco-vbus-gate.service`).
- **Do not connect the step-down output to the ESP 5V pin** while the ESP is on the phone USB cable.
- **No `apk upgrade`**: a kernel update restores the original device tree and undoes host mode and VBUS. If it
  happens, repeat steps 7 and 8.
- **SSH logout kills every process of the session**, `nohup` included. Keep the session open (or use `tmux`/`screen`)
  for long runs, and run Python with `-u` when its output goes to a file.

## What you need
- The phone, with an unlocked bootloader (Xiaomi Mi Unlock tool, Windows, can take days) and its data saved.
- A PC with Ubuntu, a USB-C cable, a USB-C to USB-A OTG adapter, a USB cable for the ESP, a wall charger.
- An ESP firmware built with USB tethering on: `idf.py menuconfig` > "Hoverboard ROS bridge" > enable USB tethering,
  WiFi mode off (see [`esp32s3/README.md`](../../esp32s3/README.md)).

## 1. PC tools
```bash
sudo apt install fastboot git openssl python3
mkdir -p ~/phone-images ~/.local/bin && cd ~/phone-images
git clone --depth=1 https://gitlab.nura.eco/nura/pmbootstrap.git
ln -s "$PWD/pmbootstrap/pmbootstrap.py" ~/.local/bin/pmbootstrap
pmbootstrap --version          # 3.x; do not use the PyPI package
```
If the phone drops off the bus in fastboot ("press any key to shutdown"), disable USB power management for it
(until the PC reboots): `echo '18d1:d00d:k' | sudo tee /sys/module/usbcore/parameters/quirks`.

## 2. Build and flash postmarketOS (wipes the phone)
`pmbootstrap init`: channel `edge`, vendor `xiaomi`, codename `beryllium`, kernel variant `tianma` (or `ebbg`, see
step 3), user `robot`, user interface `console`, defaults for the rest. The kernel must be
`linux-postmarketos-qcom-sdm845`.
```bash
pmbootstrap install --add bash,docker,docker-cli-compose,dtc,git,i2c-tools,iw,networkmanager,networkmanager-cli,networkmanager-wifi,openssh-client-default,python3,rsync,stress-ng,usbutils
```
Power off the phone, hold Power and Volume Down for the FASTBOOT screen, connect it to the PC:
```bash
fastboot oem device-info       # Device unlocked: true
pmbootstrap flasher flash_rootfs --partition userdata
pmbootstrap flasher flash_kernel
fastboot erase dtbo
fastboot reboot                # never reboot with the power button here
```
The first boot takes 1 to 2 minutes. If it hangs on the logo, hold Power for about 10 s.

## 3. First login over USB, panel and WiFi
```bash
ssh robot@172.16.42.1
sudo i2cget -y 14 0x38 0x00    # an answer means EBBG panel, no answer means Tianma
sudo nmcli --ask device wifi connect "<SSID>"
sudo nmcli connection modify "<SSID>" 802-11-wireless.band bg   # 5 GHz hangs the WiFi firmware
ip -br addr show wlan0         # <PHONE>: reserve it in the router
```
If the panel does not match the kernel variant: `sudo apk add device-xiaomi-beryllium-kernel-ebbg` (or `-tianma`)
and reboot. Then, from the PC: `ssh-copy-id robot@<PHONE>`. From here on use WiFi: host mode removes the USB login.

## 4. Charger mode (before the VBUS change)
Power off the phone, enter fastboot, connect it to the PC:
```bash
fastboot oem enable-charger-screen
fastboot reboot
```
The bootloader has no charging screen of its own: with a charger the phone boots postmarketOS with
`androidboot.mode=charger`, which the next step uses.

## 5. Port and power key configuration (from the repo root)
```bash
scp tools/phone/poco-vbus-gate.conf tools/phone/poco-vbus-gate.service tools/phone/50-poco-powerkey.conf tools/phone/50-hoverboard-keep-ipc.conf robot@<PHONE>:/tmp/
ssh -t robot@<PHONE> 'cd /tmp && sudo install -m 0644 poco-vbus-gate.conf /etc/modprobe.d/ &&
  sudo install -m 0644 poco-vbus-gate.service /etc/systemd/system/ &&
  sudo install -D -m 0644 50-poco-powerkey.conf /etc/systemd/logind.conf.d/50-poco-powerkey.conf &&
  sudo install -m 0644 50-hoverboard-keep-ipc.conf /etc/systemd/logind.conf.d/ &&
  sudo systemctl daemon-reload && sudo systemctl enable poco-vbus-gate.service'
```
| File | Effect |
|---|---|
| `poco-vbus-gate.conf` | Keeps the VBUS driver from loading on its own |
| `poco-vbus-gate.service` | Loads it only on a normal boot with nothing powering the port |
| `50-poco-powerkey.conf` | A short press of the power key powers the phone off cleanly |
| `50-hoverboard-keep-ipc.conf` | Keeps the shared memory of the ROS2 nodes when the last SSH session closes (from the next boot) |

## 6. Save the boot image
```bash
mkdir -p ~/phone-images/boot-backup
scp robot@<PHONE>:/boot/boot.img ~/phone-images/boot-backup/boot-pre-usb.img
```
Way back from fastboot: `fastboot flash boot ~/phone-images/boot-backup/boot-pre-usb.img`. Save a new copy after
each of the next two steps.

## 7. USB host mode
The scripts of [`poco-f1-usb-host`](https://github.com/PiotrTopa/poco-f1-usb-host) edit the device tree in
`/boot/dtbs/qcom` and rebuild the boot image. Use the reviewed commit:
```bash
BASE=https://raw.githubusercontent.com/PiotrTopa/poco-f1-usb-host/3941b98633
curl -fsSO $BASE/poco-usb && curl -fsSO $BASE/poco-vbus
scp poco-usb poco-vbus robot@<PHONE>:/tmp/
ssh -t robot@<PHONE> 'cd /tmp && sudo install -m 0755 poco-usb /usr/local/bin/poco-usb && sudo install -m 0755 poco-vbus /usr/local/bin/poco-vbus'
ssh -t robot@<PHONE> 'sudo /usr/local/bin/poco-usb host --reboot'
```
`/usr/local/bin` is not in the sudo path: always use the full path. After the reboot,
`sudo /usr/local/bin/poco-usb status` shows `host`.

## 8. Phone powers the port (VBUS)
Nothing connected to the port:
```bash
ssh -t robot@<PHONE> 'sudo /usr/local/bin/poco-vbus apply --reboot'
ssh -t robot@<PHONE> 'sudo /usr/local/bin/poco-vbus status'   # DTB node present: yes, state=enabled
```
Connect the ESP through the OTG adapter. Check:
```bash
ssh robot@<PHONE> 'lsusb | grep 303a; ip -br addr | grep 192.168.7; ping -c 5 192.168.7.1'
```
Expected: `303a:4000 Espressif Device`, an interface with `192.168.7.2`, replies. To undo:
`sudo /usr/local/bin/poco-vbus revert --reboot`, with nothing connected to the port.

## 9. Docker and the project
```bash
ssh -t robot@<PHONE> 'sudo systemctl enable --now docker && sudo addgroup robot docker'
```
The repository is private: the phone reads it with its own key. On the phone:
```bash
ssh-keygen -t ed25519 -N "" -C "hoverboard-robot phone deploy key" -f ~/.ssh/hoverboard_deploy
printf 'Host github.com\n    IdentityFile ~/.ssh/hoverboard_deploy\n    IdentitiesOnly yes\n' >> ~/.ssh/config
echo "github.com ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIOMqqnkVzrm0SdG6UOoqKLsabgH5C9okWi0dh2l9GKJl" >> ~/.ssh/known_hosts
cat ~/.ssh/hoverboard_deploy.pub
```
Add the printed key in the GitHub repository under Settings > Deploy keys, without write access (not in your
account keys: that would open all your repositories to the phone). `ssh -T git@github.com` must then greet the
repository, not a user. Clone only the folders the phone uses:
```bash
git clone --filter=blob:none --sparse --branch develop git@github.com:RoboticsNetworkTrieste/hoverboard-robot.git
cd hoverboard-robot && git sparse-checkout set ros2 tools scripts
```
Update with `git pull`. To try uncommitted changes from the PC, copy them over the clone (from the repo root):
`rsync -a --exclude build --exclude install --exclude log --exclude __pycache__ ros2 tools scripts robot@<PHONE>:hoverboard-robot/`;
`git checkout . && git clean -fd` on the phone drops them. Then build and use the container as described in
[`tools/docker-phone/README.md`](../docker-phone/README.md).

## 10. Firewall for ROS2
The default firewall drops incoming DDS traffic, so a PC would not see the phone topics. `60_ros2_dds.nft` accepts
it from `192.168.1.0/24` (edit the subnet if the home network differs). From the repo root:
```bash
scp tools/phone/60_ros2_dds.nft robot@<PHONE>:/tmp/
ssh -t robot@<PHONE> 'sudo install -m 0644 /tmp/60_ros2_dds.nft /etc/nftables.d/ && sudo nft -f /etc/nftables.d/60_ros2_dds.nft'
```
The second command applies the rule at once without reloading the whole firewall (a reload would also drop the
Docker rules); at boot the `nftables` service loads it with the others.

## 11. Start the stack at boot
`hoverboard-stack.service` starts the navigation stack at each boot, without RViz, in a container named
`hoverboard-stack`. It needs `50-hoverboard-keep-ipc.conf` (step 5). Maps are not in git: copy them once, and after
each new map. From the repo root on the PC:
```bash
rsync -a ros2/hoverboard_bringup/maps/ robot@<PHONE>:hoverboard-robot/ros2/hoverboard_bringup/maps/
ssh -t robot@<PHONE> 'cd ~/hoverboard-robot &&
  sudo install -D -m 0644 tools/phone/hoverboard-stack.env /etc/hoverboard/stack.env &&
  sudo install -m 0644 tools/phone/hoverboard-stack.service /etc/systemd/system/ &&
  sudo systemctl daemon-reload && sudo systemctl enable --now hoverboard-stack'
```
`/etc/hoverboard/stack.env` chooses what starts: `MODE` (`navigation` or `mapping`), `MAP` (map name without `.yaml`)
and `ESP_HOST`.

| To | Run on the phone |
|---|---|
| Read the logs | `journalctl -u hoverboard-stack -f` |
| Stop it, e.g. before `link_probe` (the ESP talks to one peer only) | `sudo systemctl stop hoverboard-stack` |
| Apply a `git pull` or a change of `stack.env` | `sudo systemctl restart hoverboard-stack` |
| Not start it at boot | `sudo systemctl disable hoverboard-stack` |
| Open a shell in it | `docker exec -it hoverboard-stack bash`, then `source /opt/hoverboard/ros_env.sh` |

At boot the service waits up to 60 s for the WiFi: a stack started without it drives the robot but stays invisible
to the PC until it restarts.

## Run the robot with RViz on the PC
Navigation on the saved map, with the stack started by the phone at boot. The PC is on the same network.

1. **Home.** Put the robot where mapping started, with the same heading: the stack always starts localized there
   (`initial_pose` in `nav2.yaml`).
2. **Power.** ESP connected to the phone through the OTG adapter. Switch the hoverboard on, then the phone. The 3 low
   beeps stop, the LIDAR spins, and after about 1 minute the stack is ready.
3. **RViz (PC).** `scripts/hoverboard_rviz.sh` from the repo root. To have it as a command in any folder, link it once:
   ```bash
   ln -s "$PWD/scripts/hoverboard_rviz.sh" ~/.local/bin/hoverboard_rviz
   ```
   The scan must line up with the map walls. If it does not, set "2D Pose Estimate" at the real position and heading.
   `libGL ... iris` errors are harmless: RViz falls back to software rendering.
4. **Goals (RViz).** "Nav2 Goal" in free space. Keep a hand near the hoverboard power button. The view lags by a few
   tenths of a second over WiFi.

If something is missing, check from the PC:
```bash
ssh robot@<PHONE> 'lsusb | grep 303a; ping -c 3 192.168.7.1; systemctl is-active hoverboard-stack'
tools/docker-pc/run.sh ros2 topic list --no-daemon --spin-time 15
```
Expected: `303a:4000 Espressif Device`, 3 replies, `active`, and `/scan`, `/map`, `/odom`, `/amcl_pose` among the
topics. Only `/rosout` and `/parameter_events`: step 10 is missing on the phone, or the PC firewall blocks the phone
(`sudo ufw allow from 192.168.1.0/24 to any port 7400:7700 proto udp`).

Never start a second stack, by hand on the phone or on the PC, while the service runs. If the ESP link drops, bring
the robot home and restart the service: the EKF keeps integrating without input and the pose becomes wrong.

## Known issues
| Symptom | What to do |
|---|---|
| No WiFi after a boot (`ath10k_snoc ... could not init core (-110)` in the log), login prompt on screen | Short press of the power key, then power on again |
| Boot stuck on the postmarketOS logo | Wait: the phone reboots by itself; otherwise hold Power for about 10 s |
| Phone not reachable after a flash | FASTBOOT screen (Power and Volume Down), flash the saved boot image |
| Battery `status` says charging when it is not | Trust the `capacity` trend in `/sys/class/power_supply/qcom-battery` |
| `No hoverboard feedback on the ESP` in the stack log, no IMU data, LIDAR still | The hoverboard is off: it powers the IMU and the LIDAR, and switches itself off after about 30 minutes without driving (`INACTIVITY_TIMEOUT`). Switch it on, then restart the stack |
| Nav2 stops by itself (`CRITICAL FAILURE ... IS DOWN`), no `map` frame, `/dev/shm` empty | `50-hoverboard-keep-ipc.conf` is missing (step 5) |
| No USB device seen on the port (no `303a` in `lsusb`, nothing in the kernel log) although `poco-usb status` shows `host`; hoverboard beeps 3 times, LIDAR still (ESP unpowered) | Seen on 2026-12-12 in two boots, then not again. Before rebooting, if possible measure the port voltage with a USB power meter and try a USB stick; then power the phone off and on again |
