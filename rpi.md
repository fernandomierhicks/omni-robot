# The robot's Raspberry Pi ("omni-cam"): access and current state

The robot computer today is a **Raspberry Pi 4 Model B (4 GB, Rev 1.5)**, hostname `omni-cam`, Ubuntu Server 24.04.5 (arm64+raspi) with ROS 2 Jazzy. It runs the robot step at boot through the operator console. This file holds the current state only; earlier benches, measurements and setup history are in git history and [characterization/pi_camera/README.md](characterization/pi_camera/README.md) (which also covers rebuilding the SD card from scratch).

## Network

```
AT&T router 192.168.1.254 (DHCP), Wi-Fi "Minnexico_5ghz", 192.168.1.0/24
   FernandoDesktop (Windows 11 + WSL2, mirrored)  192.168.1.131
   omni-cam (Pi 4)                                  192.168.1.90 on wlan0 (DHCP, no reservation: use the name)
```

- Names: `omni-cam.local` (mDNS via avahi, resolves from Windows and WSL); the Pi resolves `FernandoDesktop.local`. MACs for a router reservation: wlan0 `d8:3a:dd:e1:19:ea`, eth0 `d8:3a:dd:e1:19:e7`.
- **Keep the PC and the Pi on `Minnexico_5ghz`**: 2.4 GHz `Minnexico` gave 3–10× worse round trips. The router has two 5 GHz radios under that name (BSSIDs `cc:ab:2c:61:b4:cc`, `…b4:c8`); `netsh wlan show interfaces` / `iw dev wlan0 link` show which one each side joined.
- **Wired (bench only, eth0 is unplugged on the robot):** with the PC and the Pi on the same Ethernet switch, eth0 takes a DHCP lease on 192.168.0.x (192.168.0.100 last time; check with `ssh omni-cam 'ip -br a show eth0'`), and the default route prefers it. The link runs at 100 Mb/s. Use the wired link for bulk copies and for split-computer timing; DDS/firewall below assume 192.168.1.x.
- **WSL networking is mirrored** (`C:\Users\ferna\.wslconfig`: `networkingMode=mirrored`): WSL shares the PC's 192.168.1.131, and localhost between Windows and WSL still works.
- **Hyper-V firewall into WSL:** rule `WSL-ROS2-DDS-LAN` allows UDP 7400–32999 (ROS domains 0–101) from 192.168.1.0/24. Inbound TCP to WSL is blocked unless a rule exists (e.g. `WSL-MCU-TCP` for 5761, below). Check with `Get-NetFirewallHyperVRule -Name <name>`.

## Logging in

- From Windows: `ssh omni-cam` in Git Bash (in PowerShell call `C:\Windows\System32\OpenSSH\ssh.exe` by full path). Key login only, key `~/.ssh/id_ed25519`. WSL has no key for the Pi: SSH from Windows. VS Code: Remote - SSH, host `omni-cam`. Scripts use `ssh -o BatchMode=yes`.
- `C:\Users\ferna\.ssh\config`:

  ```
  Host omni-cam
      HostName omni-cam.local
      User fernando
      IdentityFile ~/.ssh/id_ed25519
      ServerAliveInterval 30

  Host omni-cam-eth
      HostName 192.168.0.100
      HostKeyAlias omni-cam.local
      User fernando
      IdentityFile ~/.ssh/id_ed25519
      ServerAliveInterval 30
  ```

  `omni-cam-eth` is the wired address with the Pi's known host key; use it when mDNS hangs (`OMNI_PI=omni-cam-eth` for `pi.sh`, `flash_pi.sh` and the other scripts that take `OMNI_PI`). Edit this file in an editor, not with Git Bash `sed -i`: Windows OpenSSH refuses a config or key that other accounts can read (restore with `icacls <file> /inheritance:r /grant:r ferna:F SYSTEM:F Administrators:F`).
- User `fernando`, passwordless sudo. Local console password (keyboard + monitor only; SSH refuses passwords): `5VpNnhLC30cG`. If you change it with `sudo passwd fernando`, update it here.
- The console: `http://omni-cam.local:8080` (https `:8443`).
- If `ssh` times out while `ping omni-cam.local` answers, the Pi is hung: ask Fernando to power-cycle it (a hard power-off is fine).
- Shut down: `ssh omni-cam 'sync; sudo shutdown -h now'`. Plug USB devices only while the Pi is off (see Gotchas).

## Hardware attached (checked Dec 14)

| Device | Port |
| --- | --- |
| Teensy 4.1, the MCU (arm firmware, protocol 13; BNO085 on SPI; INA3221; SD logger) | `/dev/serial/by-id/usb-Teensyduino_USB_Serial_21076570-if00` |
| SO-101 arm's Waveshare bus servo adapter (CH343, `1a86:55d3`) | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93152972-if00` |
| RPLIDAR A2M8 on its CP2102 adapter, 115200 baud | `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0` (`ttyUSB0`) |
| RealSense D435 (serial 827312072573), USB 3 (5000M) through the VIA hub | `pyrealsense2` in `~/.venvs/rs` |
| Wrist webcam "PC Camera" (Alcor `058f:3880`) | `/dev/v4l/by-id/usb-Alcor_Micro__Corp._USB_2.0_PC_Camera-video-index0` |
| Audio out: the Pi's 3.5 mm jack (ALSA card 0 `Headphones`) | `omni-face-audio` |

No CSI camera is connected (the Arducam IMX708 stack is still installed: `dtoverlay=imx708`, libcamera 0.7.2 in `/usr/local`). The Pi is powered from its own 10 A 5 V DC-DC. `fernando` is in `dialout` and `video`.

## Software on the Pi

| What | State |
| --- | --- |
| Storage | 32 GB SD card, 29 GB root (~12 GB used, 16 GB free Dec 14); 4 GB `/swapfile` (builds hang without it) |
| CPU governor | `performance` at boot (`cpu-performance.service`) |
| Clock | `systemd-timesyncd` (NTP) on; no RTC, so the clock steps forward ~30–40 s at the first sync after boot |
| ROS | Jazzy ros-base + colcon in `/opt/ros/jazzy`, sourced in `~/.bashrc`. Workspace `~/omni_ws`, a copy deployed from the PC, never the master |
| venvs | `~/.venvs/cam` (Picamera2, OpenCV, pupil-apriltags, pyserial: `camera_snap`), `~/.venvs/rs` (`pyrealsense2` 2.59.1), `~/.venvs/tools` (`py-spy`: `sudo ~/.venvs/tools/bin/py-spy dump --pid PID`) |
| apt updates | `unattended-upgrades`, `apt-daily*.timer` disabled and the `apt-daily*` services masked (they took a core mid-drive). Update by hand: `sudo apt update && sudo apt upgrade` |
| `RemoveIPC=no` | `/etc/systemd/logind.conf.d/omni-keep-ipc.conf`, needed so DDS shared memory survives the last SSH logout (Gotchas) |

**Our boot services** (all enabled; ROS domain 0, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`):

- **`omni-console`**: the console's supervisor, the robot's front door. It starts the step `robot` at boot (`omni_bringup hardware.launch.py`): `mcu_link`, mode_manager, rosbridge, rosapi, mission node, lidar (`rplidar_node`, robot_frames, scan_prep), and navigation (EKF, Nav2 composed, loc_monitor, SLAM; `nav_profile:=pi`, 0.6 m/s). The step's switches turn off the lidar, navigation or the D435 depth (`/d435/depth/image_rect_raw` + `height_map`), and add the arm. The Face tab starts `face_node` (off by default). Manage with `bash ros/tools/robot_console.sh install | status | log | restart | stop | remove`; failure behaviour is in [omni_console/systemd/README.md](ros/src/omni_console/systemd/README.md). Logs: `~/.omni/logs/` (steps in `~/.omni/logs/steps/robot.log`).
- **`omni-cam-snap`**: `camera_snap` on :8086 for Sensors › Cameras and Sensors › Lidar. It opens cameras and the lidar only on demand. Manage with `bash ros/tools/cam_snap.sh start | stop | status | log | remove`.
- **`omni-face-audio`**: the face display `--headless`, which plays speech and sounds on the 3.5 mm jack and serves the Face tab's mirror on :9885. The fixed lines come from the cached voice (`voice_cache_sync.sh`), anything else from espeak-ng unless `OMNI_VOICE_SERVER_URL` points at the PC's `voice_server.py` (bind `OMNI_VOICE_BIND=0.0.0.0`, allow TCP 9884 into Windows). Manage with `bash ros/tools/face_audio.sh install | status | log | restart | stop | remove | test "phrase"`. Don't also run the PC's face window against the Pi: both would speak.

Parked with navigation and no recording, the robot step keeps the Pi ~46% busy (load ~4).

Folders: `~/omni_ws/{src,firmware,tools,maps,pi_camera,cam_snap,build,install,log}`, `~/omni_data/{recordings,triplog}`, `~/fw_teensy/firmware.hex` (the last flash), `~/src/libcamera` + `~/src/rpicam-apps` (camera stack sources).

## Getting code onto it

All from Git Bash on the PC, in the repo:

- **Deploy:** `bash characterization/pi_camera/pi.sh deploy` copies `ros/src` (without `omni_sim`), `ros/tools`, `ros/maps`, `firmware` and `characterization/pi_camera` into `~/omni_ws` and writes `version.json` for the Version tab. `ros/maps` is large, so a deploy over Wi-Fi takes minutes.
- **Build:** stop the robot step first (System › Stop), then build sequentially with `-j2` (parallel rclcpp builds hang the 4 GB Pi), for example:
  `bash characterization/pi_camera/pi.sh run "MAKEFLAGS=-j2 colcon build --executor sequential --packages-select omni_console omni_bringup"`.
  A whole-robot build is `OMNI_PI_PKGS="omni_interfaces omni_mcu omni_catch omni_perception omni_cpp omni_camera omni_slam omni_calib omni_arm omni_face omni_console omni_bringup" bash characterization/pi_camera/pi.sh build`. A plain `pi.sh build` builds only the old camera-head set. The install copies files (no `--symlink-install`), so even a web-only change needs a rebuild. A supervisor change needs `robot_console.sh restart`.
- **Firmware:** `bash firmware/flash_pi.sh` builds on the PC and flashes the Teensy on the Pi (`teensy_loader_cli`), stopping and restarting the robot step. Flash only in attended sessions.
- **Other tools:** `pi.sh ssh | run CMD | test` (omni_cpp's core tests on ARM); `ros/tools/pi_console.py` (drive the Pi's page from the PC in Edge); `ros/tools/pi_robust.py` (start/stop cycles and node kills). Benches that use the Pi have their own scripts and READMEs under `characterization/` (lidar, realsense, apriltag, wifi, pi_camera); the ball benches are paused.

## Flight recordings and logs

- **● Rec** (console; `omni_console/recorder.py`, ≤ 5 min) writes to `~/omni_data/recordings`. Each recording `<name>` has:
  - `<name>/`: the bag (MCAP). The default topic profile is `pose`; the others are `mcu` (no bag), `medium`, `lean` and `full`. Pick one in Robot › Settings › Flight recorder.
  - `<name>.mcu.bin`: `mcu_link`'s black box, every MCU byte and command, starting with the minute before Rec.
  - `<name>.sd.bin`: the Teensy's own SD log, pulled over USB once disarmed; `.sd.pending` until then.
  - `<name>.meta.json` and `<name>.cpu.jsonl`.

  A fault stop with no recording writes `faults/` (the newest 20 are kept). Delete old recordings in Logbook › Recordings.
- **Trip log:** `~/omni_data/triplog`, always on: 1 Hz gzip JSON Lines, capped at 500 MB.
- **Fetch to the PC:** `bash ros/tools/rec_fetch.sh list | fetch NAME | latest | faults | sd NAME | trip` copies to `C:/Users/ferna/robot_data/`. Read them with `ros/tools/mcu_log.py`, `sd_log.py` and `trip_log.py` (sim venv).
- Don't probe high-rate topics with Python `ros2 topic hz` on the Pi: it stalls `mcu_link`'s reader. Read rates from the black box instead.

## ROS 2 between the PC and the Pi

- **Discovery must be unicast.** Multicast doesn't cross between WSL and the LAN, so in WSL `export ROS_STATIC_PEERS=omni-cam.local` (only in that shell or script, never in `.bashrc`). The Pi answers the peer that contacted it. `pi.sh ping` checks it (~2 ms one way over 5 GHz Wi-Fi).
- **The robot step's `LOCALHOST` discovery range does not isolate it:** a PC process on domain 0 with the Pi as a static peer sees the robot's whole graph and can publish into it. Never give a sim on domain 0 a static peer to the Pi; use another domain (e.g. 42) for your own experiments. `ros/tools/pc_agent.*` joins the robot's domain 0 on purpose.
- **Split runs** (the robot's nodes on the Pi, the sim on the PC: `pi.sh robot | sim | split | keepup | mcucheck`) run on domain 43 and need:
  - TCP 5761 into WSL: in an admin PowerShell, `New-NetFirewallHyperVRule -Name WSL-MCU-TCP -DisplayName 'WSL MCU port from the LAN' -Direction Inbound -VMCreatorId '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -Protocol TCP -LocalPorts 5761 -RemoteAddresses 192.168.1.0/24 -Action Allow`. `pi.sh mcucheck` tests it.
  - For `clock:=wall`, a synced PC clock: `characterization/wifi/fix_pc_clock.ps1` (admin, once) or `w32tm /resync`. Measure the offset with `ros/tools/clock_offset.py`.
  - Use Ethernet for timing and load numbers.

## Gotchas

- **`pkill -f PATTERN` over SSH** matches the remote shell's own command line and kills it. Use a pattern that can't match itself (`'[o]mni_bringup'`) or kill by PID.
- **`ros2` CLI in an SSH shell** discovers across the subnet and mixes in a WSL sim on domain 0. Run `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; ros2 daemon stop` before reading the robot's topics. `ros2 topic info -v` showing two publishers means this has happened.
- **logind `RemoveIPC`:** without `RemoveIPC=no`, the last SSH logout deletes Fast DDS's shared memory. Running topics keep flowing, but new connections (rosbridge, `ros2` CLI, `/console/command`) never reach the nodes. Check with `systemd-analyze cat-config systemd/logind.conf | grep RemoveIPC`.
- **Only one reader per device:** one process per camera and one per lidar port. The robot step's lidar or D435 depth blocks the Sensors pages and the benches; the console's bench and the robot step can't run together.
- **The lidar's motor** keeps running while DTR is raised (pyserial raises it on open). `omni_console/rplidar.py` keeps DTR cleared and stops the motor with PWM 0. If only `0x00` bytes come back, the lidar's side is unpowered or its cable loose: reseat it.
- **Clock jumps break incremental builds:** stale objects can look newer and link mismatched code (`mcu_link` segfaults). After a jump, rebuild clean (`rm -rf build/<pkg> install/<pkg>`). Check `timedatectl` says synchronized before timing work.
- **A new C++ source** must be added to `omni_cpp`'s CMakeLists (`touch` it if cmake doesn't re-run). Never run two `pi.sh build`s at once.
- **Teensy flash failing mid-write** ("error writing to Teensy") leaves it in HalfKay (`lsusb` 16c0:0478). Rerun `sudo teensy_loader_cli --mcu=TEENSY41 -w -v ~/fw_teensy/firmware.hex` on the Pi, then start the step from the page.
- **After any power cut**, files written just before it can be left at 0 bytes. Run `find ~/omni_ws/src ~/omni_ws/firmware -type f -size 0` (about 14 are legitimately empty: `resource/` markers), then redeploy, `sync`, and rebuild clean whatever was affected.
