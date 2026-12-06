# Pocophone F1 On-board Computer: Feasibility Gates Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Find out, with five pass/fail gates, whether a Pocophone F1 (6 GB RAM) running postmarketOS can be the on-board ROS2 computer linked to the ESP by USB tethering, and decide how to proceed.

**Architecture:** The phone runs a headless postmarketOS. ROS2 runs in the Ubuntu 22.04 container of `tools/docker-phone`, the arm64 twin of the development PC's `tools/docker-pc`, because postmarketOS is based on Alpine (musl) and has no ROS2 Humble packages. Two scripts from `poco-f1-usb-host` switch the USB port to host mode and can make the phone power it.

**Tech Stack:** postmarketOS edge (renamed Nura on 2026-09-27; tools and packages still use the old name), `pmbootstrap`, `poco-f1-usb-host`, Docker, ROS2 Humble (`ros:humble` arm64), `link_probe`.

This plan runs in parallel with `2026-10-25-hoverboard-bringup-and-navigation.md`, whose floor tests continue on the development PC. If a gate fails with no workaround, another on-board computer takes the phone's place and works like the development PC, so that plan does not depend on this one.

---

## Known facts and risks

Checked on 2026-11-02:

| Fact | Source | Consequence |
|---|---|---|
| The mainline device tree leaves the USB port in peripheral mode with no VBUS source; there is no runtime role switch | `poco-f1-usb-host` README | Task 3 applies a device tree change and a reboot |
| `poco-f1-usb-host` has one documented test, a USB pendrive, by its author; never tested with a CDC-NCM device | Its README | Gate 2 is the main risk |
| The VBUS change keeps 5 V on the port permanently; no external source may be connected while it is active | Its README | Safety rule below |
| A kernel update restores the original device tree | Its README | No `apk upgrade` during the gates |
| An archived kernel config (6.11, `gitlab.com` mirror) has `USB_NET_CDC_NCM`, `REGULATOR_QCOM_USB_VBUS`, `OVERLAY_FS`, `VETH`, `BRIDGE`, `NF_NAT`, namespaces and cgroups | pmaports | Good sign; Task 1 rechecks the current kernel before wiping |
| A community guide reports WiFi problems on this phone, with no details | Headless install gist | Gate 1 tests WiFi; host mode leaves it as the only remote access |
| USB OTG is listed as broken with the stock device tree | Device wiki | Expected: `poco-f1-usb-host` is the workaround |
| With kernel 7.1 about 80% of boots hang at display init; some boots come up without modem and WiFi | Device wiki | Gate 1 counts boot attempts; a headless robot needs reliable unattended boots |
| The modem, which also runs WiFi, goes offline at random (minutes to weeks after boot) and only a reboot recovers it | Device wiki | Gate 1 and Gate 5 watch for WiFi drops |
| The charger driver reports charging when the battery is not charging | Device wiki | Charging is judged from the `capacity` trend and the USB power meter, not from `status` |
| The rootfs goes to `userdata` (also the pmbootstrap default for fastboot) | Device wiki, pmbootstrap | Task 2 names the partition explicitly |
| In fastboot the phone can drop off the USB bus and show "press any key to shutdown" | Observed on the development PC | Task 1 Step 6 disables USB LPM for the phone; this fixed it on 2026-12-06 |
| `osrf/ros:humble-desktop` is amd64 only; `ros:humble` is amd64 and arm64 | Docker Hub manifests | Task 5 makes the base image selectable |
| `ros-humble-nav2-bringup`, `slam-toolbox` and `robot-localization` exist for jammy arm64 | packages.ros.org | Navigation packages are available in the container |

Not verified, checked by the steps below: Docker on this kernel, whether the battery charges in host mode, the current the phone can supply, exact `pmbootstrap init` prompts and package names.

The device wiki page (`https://wiki.nura.eco/wiki/Xiaomi_Poco_F1_(xiaomi-beryllium)`) was read on 2026-12-06; a copy is in `docs/Xiaomi POCO F1 (xiaomi-beryllium) - Nura Wiki.pdf`.

## Global Constraints

- All code comments, logs and identifiers in English. Comments short and useful.
- Version control is handled by the user: tasks contain no git steps and executors run no git write operations on this repository.
- Ask the user for confirmation before every flash: `pmbootstrap flasher`, `fastboot flash`, `fastboot erase`, and each `poco-usb` or `poco-vbus` command that changes the configuration, because they rewrite the boot partition. Installing postmarketOS wipes Android and all phone data.
- During hardware checks, do not edit code on your own initiative: run the check, report what was seen, propose the next step and wait.
- This plan does not change the ESP firmware. The ESP must already run a build with `HB_USB_NET` enabled.
- Do not run `apk upgrade` during the gates. If a kernel update happens anyway, repeat Task 3 Step 3.
- Every gate is run and its result written in "Gate results", including failures. On a failed gate, stop and report: later gates depend on earlier ones.

### Electrical safety rules

- **Keep the step-down output disconnected from the ESP 5V pin whenever the USB-C cable is plugged into the ESP.** LIDAR, IMU and level shifter HV stay on the step-down rail.
- **Never connect a power bank, charger, Y-cable power input or PC to the phone port while the VBUS change is active** (`poco-vbus status` shows the node as present). Run `sudo poco-vbus revert --reboot` first.
- **Charging with the VBUS change active: power the phone off first** (`sudo poweroff`, or a short press of the power button once `50-poco-powerkey.conf` is installed: postmarketOS ignores the key by default), then connect the charger. The charger powers the phone on: the bootloader has no charging screen of its own and boots postmarketOS with `androidboot.mode=charger` (enabled by `fastboot oem enable-charger-screen`). `poco-vbus-gate` then keeps the VBUS driver unloaded, so the port stays off and the phone charges. Both are set up in Task 3 Steps 5b and 5c, before the VBUS change.
- Before connecting the phone to the PC for fastboot with the VBUS change active, power the phone off completely, then enter fastboot.
- Do not connect the step-down rail to the phone or to the OTG cable. Task 6 measures the current this would need; the follow-up plan decides.

### Power setups

| Setup | Phone configuration | Cabling |
|---|---|---|
| **E** (external) | `poco-usb host` only | Phone -> Y-cable -> ESP; power bank on the Y-cable power input |
| **P** (phone) | `poco-usb host` and `poco-vbus apply` | Phone -> OTG adapter (or USB-C to USB-C cable) -> ESP; no external source |

Decided on 2026-12-06: only setup P is tested. The phone runs on its battery for short sessions and is charged from a wall charger while powered off; charging during operation is not needed. The ESP is powered by the phone exactly as it was by the development PC, with the same wiring.

### Prerequisite from the bring-up plan

Task 3 Steps 1-5 of `2026-10-25-hoverboard-bringup-and-navigation.md` add the `datagrams:` line to `link_probe`. Gates 3 and 5 need it.

### Hardware needed

| Item | Used for |
|---|---|
| USB-C to USB-A OTG adapter | Setup P |
| USB-C OTG Y-cable with a separate power input, or a powered USB hub behind the OTG adapter | Setup E (not tested) |
| 5V USB power bank, at least 2 A | Setup E (not tested) |
| USB-A to USB-C cable for the ESP | Tethering |
| Multimeter, USB power meter | VBUS and current |

### Where each step runs

| Name | Machine |
|---|---|
| (PC) | Development PC, from the repo root unless stated |
| (phone) | Phone, over SSH as user `robot`; `<PHONE>` is its WiFi address |
| (phone container) | `tools/docker-phone/run.sh` on the phone, from `~/hoverboard-robot` |

Services are managed according to the init system chosen by `pmbootstrap`. Check with `test -d /run/systemd/system && echo systemd || echo openrc`, then enable `<service>` with:
- systemd: `sudo systemctl enable --now <service>`
- OpenRC: `sudo rc-update add <service> default && sudo rc-service <service> start`

Results are recorded in "Gate results" at the end of this file.

## File Structure

```
tools/docker-pc/                    renamed from tools/docker-humble, unchanged
tools/docker-phone/                 create: the same container built from ros:humble, headless
tools/phone/README.md               create: phone setup guide
scripts/common.sh                   modify: use docker-phone on an arm64 host
tools/phone/log_health.sh           create: battery, temperature and CPU log for Gate 5
tools/phone/poco-vbus-gate.conf     create: keeps the VBUS driver from loading on its own
tools/phone/poco-vbus-gate.service  create: loads it only on a boot not started by a charger
tools/phone/50-poco-powerkey.conf   create: a short press of the power key powers off cleanly
```

---

### Task 1: Prepare the PC and check the kernel before wiping

No gate. Android stays usable until the end of this task.

- [x] **Step 1: Read the device wiki page**

Open `https://wiki.nura.eco/wiki/Xiaomi_Poco_F1_(xiaomi-beryllium)` in a browser. Report what it says about USB OTG, WiFi, charging and the panel variants, and anything that contradicts this plan.

- [x] **Step 2: Install the tools (PC)**

```bash
sudo apt install fastboot git openssl python3
mkdir -p ~/phone-images ~/.local/bin && cd ~/phone-images
git clone --depth=1 https://gitlab.nura.eco/nura/pmbootstrap.git
ln -s "$PWD/pmbootstrap/pmbootstrap.py" ~/.local/bin/pmbootstrap
pmbootstrap --version
```
Expected: a `3.x` version. Do not use the `pmbootstrap` package from PyPI (2.1.0, from 2023).

- [x] **Step 3: Configure pmbootstrap (PC)**

Run: `pmbootstrap init`, with these answers:

| Question | Answer |
|---|---|
| Channel | `edge` (`poco-f1-usb-host` requires it) |
| Vendor / codename | `xiaomi` / `beryllium` |
| Kernel variant | `tianma` (corrected in Task 2 if the phone has the other panel) |
| User | `robot` |
| User interface | `console` (`none` lacks NetworkManager, WiFi setup and chrony) |
| Other questions | the default |

Note the init system offered and the kernel package. Expected kernel: `linux-postmarketos-qcom-sdm845`. If it is another package, stop and report: the scripts require this one.

- [x] **Step 4: Check the current kernel options, without touching the phone (PC)**

```bash
pmbootstrap kconfig check -k --categories containers linux-postmarketos-qcom-sdm845
grep -E '^CONFIG_(USB_NET_CDC_NCM|REGULATOR_QCOM_USB_VBUS|OVERLAY_FS|VETH|BRIDGE)=' \
  "$(pmbootstrap config work)"/cache_git/pmaports/device/community/linux-postmarketos-qcom-sdm845/config-*
```
Expected: the check passes and all five options are `y` or `m`. Report the result to the user before going on. If an option is missing, the phone can still be tried, but Gate 2 or Gate 4 is then expected to fail; the user decides.
- [x] **Step 5: Keep a way back to Android** (2026-12-06: phone new and on the latest MIUI; ROM download deferred, it can be fetched later)

Copy away any phone data to keep (none if the phone is new or reset). Install all Android system updates: the wiki recommends the latest MIUI firmware (V12.0.3.0). Download the latest fastboot ROM (`.tgz`) for `beryllium` from Xiaomi and keep it on the PC: Xiaomi's MiFlash tool restores Android with it.

- [x] **Step 6: Check the bootloader (PC)**

If the phone drops off the bus in fastboot ("press any key to shutdown" on its screen, `usb ... disconnect` in `journalctl -k`), disable USB Link Power Management for it before connecting. This is the Linux equivalent of the Windows `usbflags` registry fix and lasts until the PC reboots:
```bash
echo '18d1:d00d:k' | sudo tee /sys/module/usbcore/parameters/quirks
```
If it still drops, try a USB 2.0 hub between the PC and the phone.

Power off the phone, hold Power and Volume Down until the FASTBOOT screen appears, connect it to the PC.
Run: `fastboot getvar product 2>&1 | head -1` and `fastboot oem device-info`
Expected: `product: beryllium` and `Device unlocked: true`.
If it is locked, unlock it with Xiaomi's Mi Unlock tool (Windows, needs a Mi account, can impose a waiting period; it wipes the phone). This can take days: report it to the user.

---

### Task 2: Gate 1, postmarketOS runs and stays reachable over WiFi

**Pass:** the phone boots postmarketOS, joins the WiFi and stays reachable over WiFi SSH for 30 minutes with no reboot, with ping loss under 5% and no long gap. Record how many boot attempts each boot needed: frequent hangs make the phone unfit for a robot even if the gate passes.

- [x] **Step 1: Build the image (PC)**

All packages go in now because no upgrade is allowed after host mode is set.
Run:
```bash
pmbootstrap install --add bash,docker,docker-cli-compose,dtc,i2c-tools,iw,networkmanager,networkmanager-cli,networkmanager-wifi,python3,rsync,stress-ng,usbutils
```
Set the user password when asked. Expected: `install` finishes with no error. If a package name is not found, find the right name with `pmbootstrap chroot -- apk search <name>`, report it and retry.

- [x] **Step 2: Flash (PC, ask the user first: this wipes the phone)** (2026-12-06: first boot came up at the first attempt)

With the phone in fastboot mode:
```bash
pmbootstrap flasher flash_rootfs --partition userdata
pmbootstrap flasher flash_kernel
fastboot erase dtbo
fastboot reboot
```
Always reboot with `fastboot reboot`, never with the power button: data may still be written and the phone may then hang on the logo.
Expected: the phone reboots; the first boot takes 1 to 2 minutes. If `172.16.42.1` does not answer within 3 minutes, the boot hung (see Known facts): hold Power for about 10 s to force a reboot and count the attempts.

- [x] **Step 3: Log in over USB (PC)** (2026-12-06: Nura edge, kernel 7.1.0-rc1-sdm845, systemd)

Keep the phone connected to the PC.
Run: `ping -c 3 172.16.42.1; ssh robot@172.16.42.1 'cat /etc/os-release | head -3; uname -r; test -d /run/systemd/system && echo systemd || echo openrc'`
Expected: replies, then distribution, kernel version and init system. Note them.

- [x] **Step 4: Check the panel variant (phone)** (2026-12-06: Tianma, matches the kernel variant)

Run: `sudo i2cget -y 14 0x38 0x00; tr -d '\0' < /proc/device-tree/model; echo`
An answer from `0x38` means the EBBG variant; no answer means Tianma. If it does not match the kernel variant, run `sudo apk add device-xiaomi-beryllium-kernel-ebbg` (or `-tianma`) and reboot. This needs internet on the phone, so do it after Step 5 if needed. Note the variant.

- [x] **Step 5: Join the WiFi (phone)** (2026-12-06: NetworkManager already enabled by UI `console`; dual-band SSID needed `band bg`, see below)

Enable the `networkmanager` service as in "Where each step runs". Then:
```bash
sudo nmcli --ask device wifi connect "<SSID>"
ip -br addr show wlan0
```
Expected: an address on `wlan0`, which is `<PHONE>`. Reserve it in the router if possible.
If it does not connect, check `sudo dmesg | grep -i vht`: `bad VHT capabilities` or `80 MHz not supported` mean the regulatory region is wrong; check it with `iw reg get` and set the router to 20 MHz channels. If the connection drops when the router moves to 5 GHz, run `sudo nmcli connection modify "<SSID>" 802-11-wireless.band bg`.

- [x] **Step 6: Key login over WiFi (PC)** (2026-12-06: key copied over USB with `ssh-copy-id`, works over WiFi)

Disconnect the USB cable.
Run: `ssh-copy-id robot@<PHONE> && ssh robot@<PHONE> uptime`
Expected: login without a password. If the connection is refused while WiFi is up, the firewall may block it: over USB, check `sudo nft list ruleset` and report.

- [x] **Step 7: Check that WiFi returns after a reboot (phone)** (2026-12-06: 2 of 2 reboots came back unattended, in under 1 min; the user stopped at 2)

Run: `sudo reboot`, then from the PC, after 2 minutes: `ssh robot@<PHONE> uptime`
Expected: reachable with no intervention. Host mode makes this the only remote access, so do not go on if it fails. Repeat the reboot 5 times and record how many come back without a forced reboot.

- [x] **Step 8: Run the gate (PC)** (2026-12-06: stopped by the user after 12.6 min instead of 30)

Run: `ping -i 1 -c 1800 <PHONE> | tail -2; ssh robot@<PHONE> uptime`
Expected: `uptime` longer than 30 minutes, ping loss under 5%. Record the loss, then record Gate 1.

---

### Task 3: Gate 2, the phone is a USB host and sees the ESP network

**Pass:** in setup P (setup E is not tested, see Power setups), the ESP network interface appears on the phone, gets `192.168.7.2` and answers 100 pings with 0% loss; it returns after 5 replugs and after a phone reboot.

Host mode disables the USB login at `172.16.42.1`, so WiFi is the only remote access from here on. The FASTBOOT screen always remains reachable with Power and Volume Down.

- [x] **Step 1: Save the current boot image (PC)** (2026-12-06: `/boot/boot.img` is world-readable, copied with `scp`; same checksum as the image flashed by pmbootstrap)

The backups made by the scripts stay on the phone, where they are useless if it no longer boots.
```bash
mkdir -p ~/phone-images/boot-backup
ssh -t robot@<PHONE> 'sudo cp /boot/boot.img boot-pre-usb.img && sudo chown robot boot-pre-usb.img && sha256sum boot-pre-usb.img'
scp robot@<PHONE>:boot-pre-usb.img ~/phone-images/boot-backup/
sha256sum ~/phone-images/boot-backup/boot-pre-usb.img
```
Expected: both checksums match. If `/boot/boot.img` does not exist, stop and report: there is no way back from fastboot without this image. The way back is `fastboot flash boot ~/phone-images/boot-backup/boot-pre-usb.img`.

- [x] **Step 2: Copy the scripts at the reviewed commit (PC)** (2026-12-06: installed in `/usr/local/bin`; Tianma DTB, `peripheral`, no VBUS node)

The scripts only edit the device tree in `/boot/dtbs/qcom`, run `mkinitfs` and optionally reboot. This was checked at commit `3941b98633`, so use that commit.
```bash
BASE=https://raw.githubusercontent.com/PiotrTopa/poco-f1-usb-host/3941b98633
mkdir -p ~/phone-images/poco-usb-host && cd ~/phone-images/poco-usb-host
curl -fsSO $BASE/poco-usb && curl -fsSO $BASE/poco-vbus
scp poco-usb poco-vbus robot@<PHONE>:
ssh -t robot@<PHONE> 'sudo install -m 0755 poco-usb /usr/local/bin/poco-usb && sudo install -m 0755 poco-vbus /usr/local/bin/poco-vbus && sudo /usr/local/bin/poco-usb status; sudo /usr/local/bin/poco-vbus status'
```
Busybox `install` takes one file at a time. If `sudo poco-usb` is not found, `/usr/local/bin` is not in the sudo path: use the full path in all later commands.
Expected: the printed DTB matches the variant of Task 2 Step 4, `live dr_mode` is `peripheral`, `DTB node present` is `no`. If the DTB is wrong, prefix the commands with `POCO_DTB=/boot/dtbs/qcom/sdm845-xiaomi-beryllium-<variant>.dtb`.

- [x] **Step 3: Switch to host mode (phone, ask the user first)** (2026-12-06: `host` live and in the DTB, xHCI root hubs present. The first boot after the switch had no WiFi: `ath10k_snoc ... could not probe fw (-110)`, the known WiFi start failure, unrelated to USB; a forced reboot fixed it)

Run: `sudo poco-usb host --reboot`
After the reboot, run: `sudo poco-usb status`
Expected: `live dr_mode` and `device-tree dr_mode` are `host`, `USB role (live)` is `HOST`. If the phone does not come back within 3 minutes, flash the saved image as in Step 1.

- [ ] **Step 4: Setup E, external power** (skipped: setup P only)

ESP on the bench, connected to nothing else. Connect the power bank to the Y-cable power input and the Y-cable to the phone. Before connecting the ESP, measure the voltage on the Y-cable USB port: 4.75 V to 5.25 V. Connect the ESP.
Run (phone):
```bash
lsusb
ip -br link
ip -br addr
```
Expected: an Espressif device (vendor `303a`), a new interface with MAC `02:48:42:00:07:02` (`<ESP_IF>`) and the address `192.168.7.2` from the ESP DHCP server. If the interface exists with no address, run `sudo nmcli device connect <ESP_IF>`. If there is no interface, run `sudo modprobe cdc_ncm; dmesg | tail -30` and report.

- [ ] **Step 5: Ping in setup E (phone)** (skipped: setup P only; this slot is used for the charger check below)

- [x] **Step 5b: Charger screen, before enabling VBUS (PC and phone)** (2026-12-06: enabled; with the charger the phone still boots postmarketOS, with `androidboot.mode=charger` on the kernel command line. The bootloader has no charging screen: Step 5c handles it)

With the VBUS change not yet applied, power the phone off (`sudo poweroff`), enter fastboot, connect it to the PC and run `fastboot oem enable-charger-screen; fastboot oem device-info`. Expected: `Charger screen enabled: true`. Run `fastboot reboot` and check that the phone returns over WiFi. Then power it off again, connect a wall charger and check that it shows the charging screen and does not boot postmarketOS (no reply from `<PHONE>` after 3 minutes). Disconnect the charger, power the phone on with the power button.
If the phone still boots postmarketOS on the charger, report it: the charging procedure in the safety rules must then change before Step 6.

- [x] **Step 5c: Keep VBUS off on charger boots (PC and phone, before Step 6)** (2026-12-06: all four checks as expected; charging 43% to 49% in 10 min in charger mode; power key drop-in installed)

The VBUS driver `qcom_usb_vbus-regulator` is a module loaded from the rootfs, not from the initramfs. `poco-vbus-gate.conf` blacklists it; `poco-vbus-gate.service` loads it only when the kernel command line has no `androidboot.mode=charger` and no source powers the port at boot (`pmi8998-charger/online` is `0`). Install (from the repo root):
```bash
scp tools/phone/poco-vbus-gate.conf tools/phone/poco-vbus-gate.service robot@<PHONE>:
ssh -t robot@<PHONE> 'sudo install -m 0644 poco-vbus-gate.conf /etc/modprobe.d/poco-vbus-gate.conf && sudo install -m 0644 poco-vbus-gate.service /etc/systemd/system/poco-vbus-gate.service && sudo systemctl daemon-reload && sudo systemctl enable poco-vbus-gate.service'
```
Check after each boot:
```bash
ssh robot@<PHONE> 'tr " " "\n" < /proc/cmdline | grep androidboot.mode; systemctl show -p ConditionResult -p ActiveState poco-vbus-gate; grep -c qcom_usb_vbus /proc/modules'
```
1. Normal boot (`sudo reboot`). Expected: no `androidboot.mode` line, `ConditionResult=yes`, `ActiveState=active`, module count `1`.
2. Charger boot: `sudo poweroff`, connect the wall charger, wait for the phone to come back over WiFi. Expected: `androidboot.mode=charger`, `ConditionResult=no`, `ActiveState=inactive`, module count `0`. Check that `capacity` in the battery folder of `/sys/class/power_supply` rises over 10 minutes.
3. Normal boot with the charger still connected: `sudo reboot`. Expected: no `androidboot.mode` line, `ActiveState=inactive` (skipped by `ExecCondition`), module count `0`.
Power key (optional): `scp tools/phone/50-poco-powerkey.conf robot@<PHONE>:` then `ssh -t robot@<PHONE> 'sudo install -D -m 0644 50-poco-powerkey.conf /etc/systemd/logind.conf.d/50-poco-powerkey.conf'`; it applies from the next boot.

4. Disconnect the charger and check `cat /sys/class/power_supply/pmi8998-charger/online` is `0` with nothing on the port; then `sudo reboot` and repeat check 1.

Without the VBUS change the module has no device to drive, so these checks are harmless. Do not go to Step 6 unless both give the expected result.

Run: `ping -c 100 -i 0.2 192.168.7.1 | tail -2`
Expected: 0% loss. Note the max RTT (2.3 ms on the development PC). Also note `capacity` in the battery folder of `/sys/class/power_supply`, and again after 10 minutes: a rising value shows the phone charges in this setup. `status` is not reliable on this phone.

- [x] **Step 6: Setup P, phone power (ask the user first)** (2026-12-06: the first boot after `apply` hung at the postmarketOS logo and the phone rebooted by itself, no crash log in `/sys/fs/pstore`; 2 test reboots with nothing on the port were fine, `usb_vbus` `enabled`. The ESP still ran the WiFi AP build without `HB_USB_NET`: rebuilt from the current `sdkconfig` (WiFi off, `HB_USB_NET=y`) and flashed. Voltage not measured: the multimeter could not reach the pins of the OTG adapter; no power meter, ESP current not measured. Phone: `303a:4000`, `cdc_ncm` interface `enu1`, `192.168.7.2` without `nmcli`, 100 pings 0% loss, RTT avg 5.0 ms, max 6.4 ms)

Disconnect the Y-cable and the power bank from the phone. Nothing stays connected to the port.
Run (phone): `sudo poco-vbus apply --reboot`
After the reboot, run: `sudo poco-vbus status`
Expected: `DTB node present: yes`, `regulator ... state=enabled`.
Plug the OTG adapter into the phone and measure on its USB port: 4.75 V to 5.25 V. If the voltage is outside this range, do not connect the ESP, and report.
Connect the ESP through the USB power meter, then repeat the commands of Steps 4 and 5.
Expected: an Espressif device (vendor `303a`), a new interface with MAC `02:48:42:00:07:02` (`<ESP_IF>`) and the address `192.168.7.2`, and 0% loss as described in Steps 4 and 5. Note the ESP current. In this setup the phone runs only on its battery.

- [x] **Step 7: Choose the setup for the next gates** (decided: P; 2026-12-06: `poco-usb` `host` live and in the DTB, `poco-vbus` node present, `usb_vbus` `enabled`)

Use E if it worked, otherwise P. If E is chosen, disconnect the OTG adapter and run `sudo poco-vbus revert --reboot` **before** connecting the Y-cable or anything external.
Run: `sudo poco-usb status; sudo poco-vbus status`
Expected: the state of the chosen setup in "Power setups".

- [x] **Step 8: Run the gate** (2026-12-06: 3 replugs, the user judged them enough; each enumerated in 2-3 s, no kernel errors, ping 5/5 after the last. Reboot with the ESP connected: `enu1` up 1 s after `poco-vbus-gate` with no replug, but WiFi failed with `ath10k_snoc ... could not init core (-110)`; a short press of the power key, then power on, fixed it. Ping 5/5 after the reboot, `poco-usb` still `host`)

Unplug and replug the ESP cable 5 times, each time running `ping -c 5 192.168.7.1`. Then reboot the phone with the ESP connected and repeat.
Expected: all pings answered once the interface is back, and `poco-usb status` still `host` after the reboot. Record Gate 2 with the result of each setup.

---

### Task 4: Gate 3, the link is as good as on the development PC

**Pass:** in 5 minutes with all sensors connected, less than 0.1% of datagrams lost and no `CMD_TIMEOUT` in the status lines; the wheels stop within about 0.5 s when the link is cut.

Reference on the development PC: 0 datagrams lost out of 3000.

- [x] **Step 1: Copy the tools (PC)** (2026-12-06: `link_probe` imports with the phone Python 3.14, no ROS needed)

Run: `rsync -a --exclude build --exclude install --exclude log --exclude __pycache__ ros2 tools robot@<PHONE>:hoverboard-robot/`

- [x] **Step 2: Connect the robot** (2026-12-06: phone battery 69%, robot battery 40.3 V)

Phone on the bench next to the robot, wheels lifted. Step-down output disconnected from the ESP 5V pin; LIDAR, IMU and level shifter on the step-down rail. ESP on the setup chosen in Task 3. Turn the hoverboard on.

- [x] **Step 3: Measure (phone, from `~/hoverboard-robot/ros2/hoverboard_bridge`)** (2026-12-06: 56846 received, 0 lost; 0 `CMD_TIMEOUT`; all 1480 status lines with `HOVER_OK` and `IMU_OK`, `hover_bad` 0; LIDAR 5.1 MB. Keep the SSH session open for the whole run: on logout systemd kills the user's processes, `nohup` included, and a redirected `python3` without `-u` loses its buffered output)

```bash
python3 -m hoverboard_bridge.link_probe --host 192.168.7.1 --duration 300 > ~/g3.log
grep -c CMD_TIMEOUT ~/g3.log
tail -n 3 ~/g3.log
grep -m3 -E 'HOVER_OK|IMU_OK' ~/g3.log
```
Expected: `0` `CMD_TIMEOUT`; a `datagrams:` line with `lost` under 0.1%; status lines with `HOVER_OK` and `IMU_OK`. If there is no telemetry at all while ping works, check the firewall with `sudo nft list ruleset` and report.

- [x] **Step 4: Link cut (wheels lifted, hand near the power button)** (2026-12-06: run by one script, link down after 8 s for 5 s. The wheels stopped at once by eye; the ticks advanced 12 more after the last datagram, about 0.4 s at the 30 ticks/s of command 100. `link_probe` got no network error and kept sending, so the wheels turned again when the link returned: the ESP obeys fresh commands. DHCP gave `192.168.7.2` again, ping 0% loss)

Run (phone, shell 1): `python3 -m hoverboard_bridge.link_probe --host 192.168.7.1 --left 100 --right 100 --duration 30`
While the wheels turn, run (phone, shell 2): `sudo ip link set <ESP_IF> down`
Expected: the wheels stop within about 0.5 s. A network error in shell 1 is acceptable.
Run: `sudo ip link set <ESP_IF> up`, then `ping -c 5 192.168.7.1`. Expected: replies. Record Gate 3.

---

### Task 5: Gate 4, the ROS2 container works on the phone

**Pass:** the project image builds on the phone, and `bridge_node` plus the LIDAR driver publish `/odom` and `/scan` at their usual rates.

**Files:**
- Rename: `tools/docker-humble` to `tools/docker-pc`
- Create: `tools/docker-phone/` (Dockerfile, compose.yaml, run.sh, entrypoint.sh, ros_env.sh, README.md)
- Modify: `scripts/common.sh`, `README.md`, `ros2/README.md`

- [x] **Step 1: Make the base image selectable** (2026-12-06; then replaced by the user's choice of two separate setups: `tools/docker-humble` renamed `tools/docker-pc` and left as it was, `tools/docker-phone` built `FROM ros:humble` with image `hoverboard-robot/humble-phone` and no X11. The text below is the original step)

In `tools/docker-humble/Dockerfile`, replace the `FROM` line with:
```dockerfile
# osrf/ros:humble-desktop is amd64 only; use ros:humble on arm64 (no GUI tools).
ARG BASE_IMAGE=osrf/ros:humble-desktop
FROM ${BASE_IMAGE}
```
In `tools/docker-humble/compose.yaml`, under `build: args:`, add:
```yaml
        BASE_IMAGE: ${ROS_BASE_IMAGE:-osrf/ros:humble-desktop}
```
Append to `tools/docker-humble/README.md`:
```markdown
On arm64 (on-board phone) build from `ros:humble`, which has no GUI tools:
`ROS_BASE_IMAGE=ros:humble tools/docker-humble/run.sh --build`.
```

- [x] **Step 2: Check the new base image (PC)** (2026-12-06: `ros:humble` build 67 s, the five packages, no `rviz2`; development image restored, same image ID)

Run: `ROS_BASE_IMAGE=ros:humble tools/docker-humble/run.sh --build ros2 pkg list | grep -E '^(rclpy|tf2_ros|nav_msgs|sensor_msgs|ldlidar_stl_ros2)$'`
Expected: the five package names.

Restore the development image, because both builds use the same tag:
Run: `tools/docker-humble/run.sh --build ros2 pkg list | grep -c rviz2`
Expected: a count of at least 1.

- [x] **Step 3: Start Docker (phone)** (2026-12-06: Docker 29.10.1, overlayfs, cgroup v2, Compose v5.8.1; no kernel or firewall error; `ros:humble` pull 148 s, 281 MB, 1.1 GB on disk; `ros2` usage text printed)

Enable the `docker` service as in "Where each step runs". Then:
```bash
sudo addgroup robot docker
```
Log out and in again.
Run: `docker compose version; docker run --rm --network host ros:humble ros2 --help | head -3`
Expected: a Compose version and the `ros2` usage text. Note how long the pull takes. If the daemon does not start, read its log (`sudo journalctl -u docker -n 50` or `/var/log/docker.log`) and `sudo nft list ruleset`. Firewall errors may be solved by `postmarketos-config-nftables-docker`, but that package needs `apk add`, which can touch the kernel: report before installing. Record any kernel error: the fix decides between another kernel and running ROS2 outside Docker.

- [x] **Step 4: Build the image and the workspace** (2026-12-06: 691 s in all, image `hoverboard-robot/humble-phone` 3.37 GB; `ldlidar_stl_ros2` 15 s; workspace 6 s, both packages finished)

Run (PC): repeat the `rsync` of Task 4 Step 1.
Run (phone, from `~/hoverboard-robot`): `time tools/docker-phone/run.sh --build bash -c 'cd /ws && colcon build --symlink-install'`
Expected: `Finished <<< hoverboard_bridge`. Note the time.

- [x] **Step 5: Run the bridge (phone container, terminal 1)** (2026-12-06: Steps 5-7 run by one script in one container, with the bridge and the LIDAR driver in the background; `Bridging to ESP at 192.168.7.1`, `Hoverboard feedback OK`, `IMU data OK`, no exception)

Connect the robot as in Task 4 Step 2.
Run: `tools/docker-phone/run.sh`, then in it `ros2 launch hoverboard_bridge bridge.launch.py esp_host:=192.168.7.1`
Expected: `Bridging to ESP at 192.168.7.1`, no exception.

- [x] **Step 6: Run the LIDAR driver in the same container (terminal 2)** (2026-12-06: `LDLiDAR_LD19`, `ldlidar node start is success`)

Run (phone): `docker ps` to get the container name, then `docker exec -it <container> bash` and `source /opt/hoverboard/ros_env.sh`. Use the `product_name` found in Task 1 Step 5 of the bring-up plan, `LDLiDAR_LD19` if that step is not done:
```bash
ros2 run ldlidar_stl_ros2 ldlidar_stl_ros2_node --ros-args \
  -p product_name:=LDLiDAR_LD19 -p topic_name:=scan -p frame_id:=laser_link \
  -p port_name:=/tmp/ttyLIDAR -p port_baudrate:=230400 -p laser_scan_dir:=true
```
Expected: `ldlidar node start is success`.

- [x] **Step 7: Run the gate (terminal 3, same way as terminal 2)** (2026-12-06: `/scan` 7.0 Hz, intervals 0.097-0.203 s; `/odom` 50.0 Hz; `/imu/data` 50.2 Hz; load average 0.85 on 8 cores)

Run: `timeout 20 ros2 topic hz /scan; timeout 20 ros2 topic hz /odom; timeout 20 ros2 topic hz /imu/data`
Expected: `/scan` about 7 Hz, `/odom` steady, `/imu/data` steady, with rates close to those on the development PC. Note them. Record Gate 4.

---

### Task 6: Gate 5, sustained load, temperature and power

**Pass:** 30 minutes with four CPU stress workers running, with: `/scan` within 0.5 Hz of its rate in Gate 4; less than 0.1% of datagrams lost and no `CMD_TIMEOUT`; no reboot; no thermal shutdown; `cpu4` frequency at the end at least 70% of its maximum; estimated autonomy of at least 1 hour.

The 1-hour threshold is a starting value: the user can change it. The stress load only stands in for SLAM and Nav2, which do not exist yet. The real load is checked once Task 11 of the bring-up plan is done.

Run in setup P only (see Power setups): it shows the autonomy on the battery alone.

**Files:**
- Create: `tools/phone/log_health.sh`

- [ ] **Step 1: Write the log script**

Create `tools/phone/log_health.sh`:
```bash
#!/usr/bin/env bash
# Appends battery, temperature, CPU and memory state to a CSV file every 10 s. Stop with Ctrl+C.
# Usage: log_health.sh <output.csv>
set -euo pipefail

output="$1"

read_value() {
    cat "$1" 2>/dev/null || echo "-"
}

battery=""
for dir in /sys/class/power_supply/*; do
    if [[ -r "$dir/capacity" ]]; then
        battery="$dir"
        break
    fi
done

echo "time,capacity_pct,status,voltage_uv,current_ua,max_temp_mdeg,cpu4_khz,mem_available_kb,load1" >> "$output"
while true; do
    max_temp=$(cat /sys/class/thermal/thermal_zone*/temp 2>/dev/null | sort -n | tail -n 1 || true)
    mem_available=$(awk '/MemAvailable/ {print $2}' /proc/meminfo)
    load1=$(cut -d' ' -f1 /proc/loadavg)
    echo "$(date +%T),$(read_value "$battery/capacity"),$(read_value "$battery/status"),$(read_value "$battery/voltage_now"),$(read_value "$battery/current_now"),${max_temp:--},$(read_value /sys/devices/system/cpu/cpu4/cpufreq/scaling_cur_freq),$mem_available,$load1" >> "$output"
    sleep 10
done
```
Run: `chmod +x tools/phone/log_health.sh`

- [ ] **Step 2: Check it (PC)**

Run: `rm -f /tmp/health.csv; timeout 25 tools/phone/log_health.sh /tmp/health.csv; cat /tmp/health.csv`
Expected: the header and 3 data lines. Fields that do not exist on the machine show `-`.

Run (PC): repeat the `rsync` of Task 4 Step 1.

- [ ] **Step 3: Start from a known state**

Charge the phone above 80% and note the level. Charge it only while powered off (see the safety rules). Connect the robot as in Task 4 Step 2; in setup E, put the USB power meter between the power bank and the Y-cable; in setup P, between the OTG adapter and the ESP. Start the bridge and the LIDAR driver as in Task 5 Steps 5 and 6.

- [ ] **Step 4: Run 30 minutes under load (phone, three more SSH shells)**

```bash
# Shell A, stop with Ctrl+C when the 30 minutes end
~/hoverboard-robot/tools/phone/log_health.sh ~/g5_load.csv
# Shell B
stress-ng --cpu 4 --timeout 1800 --metrics-brief
# Shell C, in the bridge container as in Task 5 Step 6
PYTHONUNBUFFERED=1 timeout 1800 ros2 topic hz /scan | tee /tmp/scan_hz.log
```
Note the USB power meter current at the start and the end. At the end, run `uptime; cat /sys/devices/system/cpu/cpu4/cpufreq/cpuinfo_max_freq` on the phone.
Expected: the last lines of the `ros2 topic hz` output show the `/scan` rate within 0.5 Hz of Gate 4; `uptime` longer than the test; no shutdown.

- [ ] **Step 5: Link loss under load (phone)**

Stop the ROS2 nodes: the ESP sends telemetry to one peer, so the bridge and `link_probe` must not run at once. Start the stress load again: `stress-ng --cpu 4 --timeout 300 &`
Run (from `~/hoverboard-robot/ros2/hoverboard_bridge`): `python3 -m hoverboard_bridge.link_probe --host 192.168.7.1 --duration 300 > ~/g5.log; grep -c CMD_TIMEOUT ~/g5.log; tail -n 3 ~/g5.log`
Expected: `0` `CMD_TIMEOUT`, `lost` under 0.1%.

- [ ] **Step 6: Autonomy (phone)**

Run: `head -2 ~/g5_load.csv; tail -1 ~/g5_load.csv`
Compute `drop_pct_per_hour = 2 * (capacity_start - capacity_end)` and `autonomy_h = 100 / drop_pct_per_hour`. If the capacity did not fall, the autonomy condition passes as long as the external input stays connected. If `capacity_pct` is `-`, use `voltage_uv` and `status` and report that no percentage is available.
Report for each setup: the `capacity` trend (`status` is not reliable on this phone), the `current_ua` sign, the peak temperature, the `cpu4_khz` at the end against `cpuinfo_max_freq`, and the power meter current. In setup E, this current decides whether the robot step-down can feed the phone in the final setup: compare it with the rating of the DSN-mini-360 module plus the LIDAR and IMU consumption. Record Gate 5.

---

### Task 7: Decide how to proceed

- [ ] **Step 1: Apply the decision table**

| Result | Next step |
|---|---|
| All gates pass | Write the follow-up plan: power from the robot, mounting and cooling, ROS2 autostart at boot, kernel update procedure, full Nav2 load check |
| Gate 1 fails | WiFi or boot problem: try the other kernel variant or a newer image once. Then try Mobian, or replace the phone |
| Gate 2 fails in both setups | Try a powered hub, then the Kali NetHunter Pro procedure on Mobian. Otherwise replace the phone. WiFi to the ESP is not a fallback on this board (`esp32s3/README.md`, "Link results") |
| Gate 3 fails | Same as Gate 2, after trying another cable and the other power setup |
| Gate 4 fails | Docker error: try a kernel with the missing options, or run ROS2 in a plain Ubuntu 22.04 root filesystem in a chroot. Otherwise replace the phone |
| Gate 5 fails | Temperature: add passive cooling and repeat. Autonomy: solve the power supply and repeat. CPU: lower the expected load (LIDAR rate, map resolution) or replace the phone |

"Replace the phone" means another on-board computer that works like the development PC: USB tethering to the ESP and the same container.

- [ ] **Step 2: Report**

Fill "Gate results" and present the results and the proposed next step to the user. The user decides.

---

## Gate results

Fill in while running the plan.

| Gate | Date | Result | Measurements |
|---|---|---|---|
| 1. postmarketOS and WiFi | 2026-12-06 | Pass (shortened run: 758 pings, 12.6 min, by user decision) | edge, `7.1.0-rc1-sdm845`, Tianma, systemd; 3 of 3 boots at the first attempt; 2 of 2 reboots recovered; ping loss 0 (the one unanswered ping was cut by the stop), no gap, no reboot, no WiFi disconnect; RTT median 142 ms, p90 205 ms, max 305 ms on 2.4 GHz ch 13, -65 to -76 dBm, power save off (PC to router: 7 ms). WiFi needs `band bg`: roaming to 5 GHz hung the WiFi firmware |
| 2. USB host and ESP network | 2026-12-06 | Pass in setup P (setup E not tested) | ESP `303a:4000` via `cdc_ncm`, `192.168.7.2` by DHCP; 100 pings 0% loss, RTT avg 5.0 ms, max 6.4 ms (PC: 2.3 / 3.9 ms); 3 of 3 replugs and 1 reboot with the ESP connected recovered; port voltage and ESP current not measured (no tool reached the pins, no power meter); battery 46% to 35% in about 1 h of bench work. Open: since host mode, WiFi failed to start on 2 boots (`ath10k ... -110`) and 1 boot hung at the logo and rebooted by itself; with the phone reachable only over WiFi, unattended boots are not yet reliable |
| 3. Link quality | 2026-12-06 | Pass | setup P; 0 lost / 56846 received in 300 s (PC: 0 / 3000); 0 `CMD_TIMEOUT`; `HOVER_OK` and `IMU_OK` throughout; link cut: wheels stopped at once by eye, about 0.4 s from the ticks; link back by itself |
| 4. ROS2 container | 2026-12-06 | Pass | `tools/docker-phone` (`ros:humble`, arm64): image and workspace build 691 s, image 3.37 GB; `/scan` 7.0 Hz, `/odom` 50.0 Hz, `/imu/data` 50.2 Hz, the same as on the development PC (7.0 / 50 / 50.2); load average 0.85 on 8 cores with the bridge and the LIDAR driver |
| 5. Load, temperature, power | | | per setup: `/scan` rate, lost, peak temperature, `cpu4` end/max, charging, power meter current, autonomy |

## Out of scope

- Powering the phone from the robot, mounting, cooling.
- Starting ROS2 at boot, RViz on a remote PC over the phone WiFi.
- The procedure for kernel updates after the gates.
- Real SLAM and Nav2 load on the phone.
