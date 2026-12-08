# Software stack review — December 7, 2026

A whole-stack reliability review: firmware, the ROS nodes, the operator console and its page, the v11 engine with the v13 baseline sim, and the AI and voice layer. It lists inconsistencies, out-of-date assumptions and reliability gaps found by reading the code against `design.md` (Dec 7). It is a work list for the sessions that fix them, not a design document: `design.md` stays the baseline.

**Tags.** **[V]** verified by reading the code in the review session; **[R]** reported by a code sweep, not re-read: open the file and confirm before fixing (line numbers drift as files change). **P0** safety or data loss: fix before the next attended drive. **P1** wrong behaviour in plausible conditions. **P2** drift that breeds bugs. **P3** hygiene. **Decision**: Fernando's call before any code changes.

## How to use this file

- Read `AGENTS.md` first. Its invariants still hold: the protocol pair changes together with a version bump; one implementation per node; tunables are described parameters with values in `robot.yaml`; Python nodes spin with `omni_params.spin`; `omni.sh`, `SIM_STEPS` and both Launchers stay consistent.
- Firmware is flashed only in attended sessions. After any firmware change run `pio run -e arm` and `pio run -e catch`.
- Never use `omni.sh stop` or a broad `pkill` (item 1.4 explains why). Use your own `ROS_DOMAIN_ID` and ports.
- Take one group per session, run that group's checks (section 8), then mark the items done here. A fix that changes the baseline (a limit, a behaviour) also updates `design.md` per its rules.

## 0. State at review

- **Branch and uncommitted work:**
  - The branch is `explore-frontier-fix`, 5 commits ahead of `main` (named "WIP sync" and "Commit everything").
  - **67 modified and 11 untracked paths.** The untracked ones include `cad/v18/` (the baseline CAD), `ros/src/omni_slam/omni_slam/locspeed.py` and its test (a driving cap already wired into `robot.yaml`), `omni_arm/jaw_grip.py`, `omni_arm/d435_link.py` and `characterization/arm/` (how the real arm is driven today).
  - The Dec 5–7 safety edits are uncommitted too: `firmware/lib/omni_fw/base.cpp` (BRAKE_GRIP), `mode_manager_node.cpp`, `loc_monitor_node.py`, `robot.yaml`. So the firmware on the robot may not match the repo.
- **Tests run** (sim venv, from the repo root, no caches):

  | Package | Result |
  | --- | --- |
  | omni_mcu | 13 passed |
  | omni_bringup | 20 passed, **1 failed** (item 1.7) |
  | omni_slam | 41 passed |
  | omni_console | 322 passed, 12 skipped |
  | omni_arm | 155 passed (3.4 min) |
  | omni_face | 43 passed |
  | omni_perception | 13 passed |
  | omni_calib | 40 passed, **6 min 44 s**: three `test_arm_load.py` tests take 113–136 s each |
  | omni_mcp (its venv) | 49 passed |
  | Not run | omni_cpp parity (needs g++), `test_v11.py`, the firmware builds |

- **Checked and sound:**
  - `protocol.h` and `protocol.py` match (version 12; every struct's field order and size, the enums, `LOG_CHUNK`).
  - The C++ frame decoder checks its bounds.
  - The `arm_load` and clock-sync twins share their constants.
  - No robot package imports `omni_sim`, and no omni_cpp node has a Python twin.
  - `robot.yaml`'s limits match design.md: 0.8 / 1.4 / 2.0 m/s, the guard at 0.5 × the table after 0.15 s, 1 m/s with the arm out.
  - The generated exports are current (`robot_export` check passes).

## 1. Top 10: do these first

1. **P0 [V] Firmware: a silent IMU freezes the heading.**
   - `firmware/lib/omni_fw/base.cpp:232` sets `imu_ok = true` on every report, and only `reset()` (`:171`) clears it. `integrate()` (`:237`) then holds `pose.yaw = imu_yaw_` and `wz` keeps the last gyro value.
   - `firmware.cpp:777` only raises `F_IMU_SILENT`; it is not a stop cause. VEL_BODY body→world and HOLD_YAW then work from a frozen yaw.
   - A BNO085 reset also restarts the game rotation vector's yaw at an arbitrary zero, so the heading jumps when the IMU returns.
   - Fix: clear `imu_ok` after 50 ms of silence, fall back to the wheels' `tw[2]`, and re-zero `imu_yaw0_` when the IMU returns. Add a core test (`omni_cpp/test`, SIL). Attended flash.
2. **P0 [V] The lidar guard is off until the first scan arrives.**
   - `ros/src/omni_cpp/src/mode_manager_node.cpp:478`: `!have_scan_` sets the status `no_lidar` and passes every twist (RC, joystick, console) unchanged. Only a lidar that was seen and then lost gets capped (`guard_no_scan_speed`).
   - The arm build has no bumpers (`HAS_BUMPERS=false`), and the robot has no bump sensing (design 4.13).
   - Fix: treat "never seen" like "lost" unless the launch disabled the lidar on purpose (an explicit parameter such as `guard_require_scan`), and show it in the status band.
3. **P0 [V] Auto-map can overwrite the default map `home_loc`.**
   - `launcher_full.ps1:53` passes `map:=$(Map-Name)` to every step, and with "Our home" ticked `Map-Name` returns `home_loc` (`:41`).
   - Auto-map saves under `a["map"]` (`ros/src/omni_bringup/omni_bringup/stack.py:630-631`), and `omni.sh`'s copy_back (`rsync --update`, `ros/omni.sh:73`) carries it into `ros/maps`.
   - Fix: auto-map saves under a new name of its own and refuses an existing one.
4. **P0 [V] `omni.sh stop` kills every console and every ROS domain's stack.**
   - Its `pkill -9` alternation (`ros/omni.sh:81`) includes `omni_console/`, which also matches the supervisor's own `--web .../install/omni_console/share/omni_console/web` argument. So it SIGKILLs Fernando's console, the arm bench's console and any test console.
   - Callers: `launcher_full.ps1:98,364` and `characterization/pi_camera/pi.sh:93,102`.
   - Fix: stop by pidfile and by domain, exclude the supervisors, and give `pi.sh` its own stop.
5. **P0 [V] The real robot can drive above the 2 m/s global limit.**
   - **RC RAW:** `firmware.cpp:884` builds `Vec2 vb(rc[1]*vmax, -rc[0]*vmax)`, a square stick region, so RAW's no-ramp path (`:889-897`) passes up to √2 × 2.0 ≈ 2.8 m/s on a diagonal. `simulation/v12 as built/README.md:59` records 2.16 m/s in RAW.
   - **The firmware's own ceiling is 3.68 m/s** (`fw_params_arm.h:35` `ADULT_LIMITS[0]`, generated from `robot_export.py:202-204` `ARM_TOP_SPEED`). The 2 m/s cap exists only in each CMD's `speed_cap` from the computer, and `speed_cap = 0` means the profile's 3.68.
   - **Decision:** clamp RAW's speed to the speed mode's cap and compile a 2.0 ceiling into the arm firmware, or record both as deliberate exceptions in design.md section 2.
6. **P0 [V] Teensy and arm failure paths are unverified.**
   - `firmware/src/main.cpp:150-151` asks for a bench check that the 0.5 s watchdog fires and that the AK40-10s' CAN comm-loss timeout is set. If it isn't, a hung MCU leaves the wheels at their last speed. Test attended, wheels up: hang the loop, watch the wheels stop.
   - `arm_driver_node.cpp:351-356` learns about the e-stop only from an incoming `/mcu/state` (best effort, no staleness check), so with mcu_link dead the arm never hears it. Fix: hold the arm on a stale `/mcu/state` whenever an MCU is expected.
7. **P0 [V] CI is red at HEAD.**
   - `ros/src/omni_bringup/test/test_frames_cal.py::test_the_as_built_imu_mount_reproduces_the_rest_reading_and_flips_the_axes` fails. The committed `config/sensor_mounts.json` IMU quaternion leaves 0.33 m/s² of gravity horizontal, and the test wants under 0.05. Both last changed in `bf7de57`.
   - Work out which is right against the Dec 1 rest reading, then fix the other.
   - Also: `.github/workflows/ci.yml`'s header says the arm variant "stops on purpose until its motor driver exists". That is stale; the job builds it.
8. **P1 [V] Code defaults are less safe than `robot.yaml`.**
   - The guard's `guard_brake_scale` defaults to 0.65 (`mode_manager_node.cpp:261`; the member is initialised to 0.8 at `:736`, and `drive_guard.hpp:48` has 0.8), against `robot.yaml`'s 0.5. `guard_latency` defaults to 0.10 (`:231`) against 0.15.
   - The arm's `deflect_angle` defaults to 0.012 (`arm_driver_node.cpp:231`) against 0.035; 0.012 tripped the bench arm at rest.
   - Any run that doesn't load `robot.yaml` gets the older, more optimistic values. Fix: make the defaults equal `robot.yaml` and add a test for the safety parameters.
   - [R] Parameters marked live that never take effect: `guard_radius` (`mode_manager_node.cpp:227`) and `servo_*` (`arm_driver_node.cpp:207-214`).
9. **P1 [V] The code deployed to the robot may not be the code that runs.**
   - **Wrong package set:** the robot's deploy script lives in a camera bench, `characterization/pi_camera/pi.sh`. `pi.sh build` defaults to the camera head's packages; the arm robot needs `OMNI_PI_PKGS="$ARM_PKGS"`, but `rpi.md:133` documents a plain `pi.sh build`. The Pi's colcon install copies files, so omni_console, omni_slam and omni_arm can keep running stale installs after a deploy.
   - **No dirty flag:** `version.json` (`omni.sh:50-55` and `pi.sh` `deploy`) records only the HEAD commit, so with 67 files modified, a recording can't be tied to the code that produced it.
   - **Unknown firmware build:** nothing reports which firmware build is flashed.
   - Fix:
     - Move the deploy into a robot-owned script (e.g. `ros/tools/robot_deploy.sh`) that builds the arm set.
     - Stamp `git describe --dirty` plus a diff hash and per-package build stamps, and have the console flag a mismatch.
     - Add a firmware build id to INFO at the next protocol bump.
10. **P1 [V] Command-line launches don't match the page's defaults.**
    - `omni.sh arm` keeps `world=home` in a shell variable but never passes `world:=` (`ros/omni.sh:158-175`).
    - `stack.py` defaults to world `house` and map `house` (`:143,214`; the map then becomes `home`, not `home_loc`, at `:397`).
    - So `omni.sh arm` puts the v13 robot in the v7 house, and `busy:=true` starts `dynamic.py` with the home's doors against the house. `ros/tools/ai_smoke.py:25` documents that same command.
    - Fix: one default set in `stack.py` (home, home_loc), and a test that `SIM_STEPS`, `omni.sh` and both Launchers agree. AGENTS.md requires it, but `test_supervisor.py:191-202` checks only the robot step's prefix.

## 2. Robot runtime (firmware, omni_cpp, omni_slam, omni_arm)

- **P1 [R] The guard trusts stale data and lets NaN through.**
  - `mode_manager_node.cpp:434,480` judge a scan's freshness by its arrival, not its stamp.
  - `:415-416` fall back to the latest transform when the lookup at the scan's time fails (20 cm of error at 2 m/s per 0.1 s of mismatch); `people_node.py:143-144` does the same.
  - `:441-446` clamp the odometry's age to 0.2 s however old it really is.
  - A NaN twist (`:296`) passes `drive_guard.cpp:154` (`free >= 1e8` returns the input unchanged). Only mcu_link's `finite()` check (`mcu_link_node.cpp:594`) catches it. Add an `isfinite` check at the input and a test.
- **P1 [V] mcu_link keeps the robot armed with nobody commanding it.** When `/mcu/cmd` goes stale, `mcu_link_node.cpp:609-614` keeps requesting AUTO with a ramped stop. A hung (not crashed) mode_manager leaves the robot stopped but armed indefinitely. After N seconds, request DISARM.
- **P1 [V] slam_arbiter republishes the last map→odom forever.** `ros/src/omni_slam/omni_slam/slam_arbiter_node.py:129-140` stamps it "now + timeout" at 20 Hz even when both SLAMs have gone silent. Its docstring (`:10`) says "Nav2 stops on stale TF (safe)", which can't happen. `on_pc` (`:74`) judges freshness by arrival. **Decision:** stop publishing after both sources have been silent for X s, or leave detection to loc_monitor and correct the docstring.
- **P1 [V] The SLAM speed cap (`locspeed.py`) fails open.**
  - It keeps 120 s of odometry (`locspeed.py:82-83`), so after 2 minutes parked (when slam_toolbox's travel gate sends nothing) a SLAM that dies is never flagged as stalled.
  - With no stream for the source the cap is `inf` (`:135`).
  - A negative lateness is clamped to 0 (`:111`), which hides clock skew.
- **P1 [R] Python concurrency.**
  - loc_monitor's relocalization thread mutates `health`, `reloc` and `search_req` and publishes outside the executor, unlocked (`loc_monitor_node.py:307,332-334`).
  - arm_brain runs a `MultiThreadedExecutor` with a reentrant action-server group, and its shared `goal`/`motion`/`traj_goal` are unlocked (`arm_brain.py:210,1002-1006`).
- **P1 [V] Nodes that call `rclpy.spin` instead of `omni_params.spin`** (the AGENTS rule; the default executor cost the Pi a core):
  - Robot side: `omni_bringup/frames_node.py:130`, `omni_arm/floor_obstacles_node.py:186`, `omni_arm/ball_track_node.py:129`, `omni_perception/people_node.py:276`, `omni_perception/image_preview.py:105`, `omni_slam/tag_detector.py:97`, `omni_slam/tag_slam_node.py:341`, `omni_console/web_server.py:75`.
  - omni_sim: `catch_scorer.py:52`, `ghost_ball.py:147`, `joy_relay.py:84`, `scorer.py:158`.
- **P1 [R] A blind band in front of the robot.** `rplidar_node.cpp:128` sets `range_min 0.15`, but the front rim is 0.12 m ahead of the lidar (lidar at x 0.12, radius 0.24). Something under 3 cm from the front rim drops out of the scan as the guard creeps up to it. VERIFY with the real A2M8 (its own minimum range), and consider a short memory of guard points.
- **P1 [R] arm_driver's serial write has no deadline.** On `EAGAIN` it polls and loops for ever (`arm_driver_node.cpp:86-100`), which blocks the node's executor. mcu_link limits its own write to 50 ms.
- **P2 [R] Error paths.**
  - `omni_slam/slam.py:272,319` turns a failed covariance into `diag(1e-4)`, a very confident one.
  - `loc_monitor_node.py:216,257,271,278` and `height_map_node.py:265,273,300,312` swallow TF errors with no counter or throttled log.
  - `mcu_link_node.cpp:486` adds a writer thread per SD file, joined only in the destructor.
  - `firmware.cpp:175` `push_tx` can truncate frames.
  - SD log stamps are 32-bit and wrap every 71 minutes (`sd_log.h:232`).
- **P2 [V] The arm-robot config defaults to the stereo variant.**
  - `omni_arm/kinematics.py:34-44`: `config_path("")` returns `robot_arm.json` ("the stereo pair's left camera"), and the docstring still places the D435 "on the nose".
  - `hardware.launch.py:321-323` passes mode_manager no `config`, so its arm-out caps and radius come from that file; the sim passes `d435`.
  - Make `d435` the default everywhere.
- **P2 [V] Picks are built around a wrist camera the real SO-101 doesn't have.**
  - `pick.py:150,155` (`held_look = True`, `wrist_wait = 1.5`): every real pick waits 1.5 s in REFINE.
  - [R] `arm_brain.py:342` subscribes `/arm_cam/image_raw`, and arm_driver publishes `arm_wrist_cam_optical`.
  - The sim's arm has a wrist camera, so simulated picks are optimistic.
  - Make the wrist camera a capability in the robot's config, off for the arm robot.
- **P2 [R] Numbers that aren't parameters.**
  - About 15 heading tunables in `heading.hpp:22-36` (plus `heading_node.cpp:157,205,230,275`).
  - About 50 in `PickParams` (`pick.py:98-155`).
  - The arm-out caps in the generated `robot_arm.json:91-95`.
  - `robot.yaml` lacks `heading_node`'s `heading`, `grid_edges` and `cross_plan_look`, and `rplidar`'s `range_min`, `range_max`, `clock_window` and `spin_up`.
  - **Decision:** which of these count as tunables under the AGENTS rule.
- **P2 [R] Tables copied by hand.**
  - The firmware's mode and fault codes appear again in `host_link.cpp:11`, `protocol.py:41-43` and `mcu_link_node.cpp:81,874`, with no test.
  - The protocol test checks only body sizes, not field order or the DIAG and LOG bodies (`omni_mcu/test/test_protocol.py:30-38`). Add a field-offset check to the g++ harness.
  - The RC channel indices are hard-coded (`mode_manager_node.cpp:400,619`, `firmware.cpp:880`) next to the `rc_*` parameters.
  - Python's `Command.pack` has no finite-value check, and a negative `t_brake` raises (`protocol.py:165,507`).
- **P2 [V] The braking assumptions live in three places.**
  - `base.cpp:6` `BRAKE_GRIP = 0.8` is written by hand (and uncommitted). It multiplies `brake_margin` 0.8 (`ADULT_LIMITS[5]`), so `base.cpp:132` brakes at 0.64 × the worst table entry.
  - The guard counts on 0.5 × the raw table (compiled from `fw_params_arm.h`).
  - The follower's copy in `nav2.yaml:189-194` is also by hand (`guard_decel: 2.0`, `guard_radius: 0.24`, `guard_latency: 0.15`). 2.0 m/s² is more than the live guard allows sideways (~1.42), and `drive_guard.hpp:31` still has `radius = 0.217`.
  - Make it one documented chain with a test.
- **P2 [V] The racing line hears the speed mode only through the console.** `omni_follower_node.cpp:411` defaults `v_max_ = 3.5`, as do `nav2.yaml:159` (FastFollow `v_max: 3.5`) and `console_defs.py:147,181` (`FAST_FULL_SPEED 3.5`). The follower honours Nav2's `/speed_limit` and the SLAM speed cap, but the speed mode reaches it only as the console's parameter changes. Subscribe it to `/drive_limits`.
- **P2 [R] With `tags:=true`, loc_monitor doesn't run** (`stack.py:603`), so the Dec 7 SLAM speed cap silently disappears.

## 3. Console, supervisor and web page

- **P1 [V] The supervisor's start and stop.**
  - `subprocess.TimeoutExpired` from `p.wait(timeout=5.0)` (`supervisor.py:279`) escapes `do_POST`, which catches only `ValueError` and `OSError` (`:677`). The step stays "stopping".
  - `start()` holds the lock through a stop that can take up to 30 s (`:242-243`). `/api/state` waits on that lock, so the launcher thinks the console is down.
  - `stop(wait=False)` starts a background stop. A following `start()` or `stop(wait=True)` runs a second stop at the same time (`:270-273`). `launcher.ps1:150-151` does exactly that.
  - [R] On the robot, `stop_all` (`config/robot_steps.json:5`) returns before the old launch frees the serial port and 9090, so the next mcu_link fails and the step goes into its restart loop.
  - [R] Step logs grow without bound (`:251`).
- **P1 [V/R] mission_node.**
  - [V] SLAM's `busy` flag stays true forever if `_switch`'s thread fails (`mission_node.py:343-346`; it is cleared only when slam_toolbox appears).
  - [R] `except Exception: pass` at `:1772-1775` and `:308-309`.
  - [R] `NamedTemporaryFile(delete=False)` leaks at `:400,408` and `stack.py:906-910`.
  - [R] A log handle is never closed (`:416`).
  - [R] `ros2 lifecycle set /slam_toolbox shutdown` hits any slam_toolbox in the domain (`:435`).
- **P1 [R] Writes that can lose settings.**
  - `missions.save_json` replaces the file without an fsync (`missions.py:2619-2626`). A power cut can leave an empty `console.json`, which loads silently as `{}`.
  - Non-atomic writes: `console_calib.py:178,194` (`frames.json`, read at launch), `hardware.launch.py:176`, `recorder.py:433`, `session_log.py:94`, `launcher.ps1:43` (`controller.json`), `omni.sh:52-54`.
  - [V] `hardware.launch.py:164-165`: a calibration entry missing `xyz` or `quat` raises `KeyError` and kills the robot launch.
- **P1 [V] The page can look connected over a dead socket.** `web/js/ros.js:107-112`: a fixed 2 s retry, errors swallowed. [R] `:293-298`: failed pings never close a half-open socket, so the page that shows STOP can say "open" over stale data. Close after N missed pings and grey out stale values.
- **P1 [V] One node exit restarts the whole robot step.** `hardware.launch.py` ends the launch when any node exits (`ends_step`), so a rosbridge or mission_node crash also takes mcu_link and mode_manager down. **Decision:** respawn UI-only nodes instead.
- **P2 [R] Launch defaults drift.**
  - `busy` is false in `omni.sh`, true on the page (`supervisor.py:80`) and in `launcher.ps1:32`, and `launcher_full.ps1:215` never passes it.
  - `foxglove`'s default differs between `supervisor.py:64`, `launcher.ps1:133` and `launcher_full.ps1:179`.
  - `localize`, `save-map` and `score-map` are missing from `SIM_STEPS`.
  - The option sets differ (`launcher_full.ps1:51-58`).
  - `launcher.ps1:139`'s Restart always means `arm`.
  - catch-score's `console` default differs.
  - [V] `SIM_STEPS["stop_all"]` is never used (`supervisor.py:71`).
  - The robot starts at slow, the sim at medium.
- **P2 [R] Text and addresses from older hardware.**
  - Pi addresses: `web/js/tabs/cameras.js:35,44`, `checks.py:438`, `launcher.ps1:299` (firewall subnet `192.168.1.0/24`), `launcher.ps1:337,341`.
  - `config/robot_steps.json:2,13` ("the Pi's CPU", "JetPack").
  - A2M12: `checks.py:62`, `people.py:3`, both `slam_*.yaml:28` (`max_laser_range: 12.0 # A2M12`), `ros.js:12` ("10 Hz"; robot.yaml says 12.5).
  - sllidar: `robot.yaml:131`. Orin: `health.py:33`.
  - Stereo topics on the arm robot: `stack.py:358-360` (`/cam/left`, `/cam/right` preview), `mission_node.py:1606` (`/cam/left/sparse`), `people_node.py:88` (`/front_cam`), `tag_detector.py:57` (`/cam/left`).
  - Fast mode asks the height map for 10 Hz (`console_defs.py:133`) from a camera set to 6 fps (`robot.yaml:227`).
- **P2 [V] The speed modes are defined in four places.**
  - `robot.yaml`'s `speed_*` (marked live).
  - mode_manager's defaults (`mode_manager_node.cpp:168-170,743`).
  - `console_defs.SPEED_CAPS` (`:121`).
  - The compiled firmware's `MANUAL_SPEEDS` (`firmware.h:60`).
  - A live edit of `speed_fast` diverges from RC direct. Make them read-only, or add a test against `firmware.h`.
  - "kid / adult profile" wording survives under the speed modes: `missions.py:25` ("adult 2 m/s"), `console_defs.py:128` (calls 2.0 "the firmware's adult cap"; it is 3.68), `console_ai.py:224,285`, `dance.py:7`, `gestures.py:9`, `stack.py:34-35,130-131`, `web/js/tabs/base.js:67`, `launcher_full.ps1:185` ("medium, 2 m/s"; medium is 1.4).
- **P2 [R] Coupled numbers with no single source.**
  - The SLAM range of 6.0 m (`stack.py:151`, `hardware.launch.py:230`, `host_agent.py:50`; host_agent's parameters aren't in robot.yaml).
  - `blackbox_max_s: 360` against `recorder.MAX_S = 300`.
  - `guard_radius` against nav2's `robot_radius` and `console_defs.BACKOUT_CLEAR`.
  - The trip log's 500 MB in three files.
  - Ports 9090, 8081 and 8765 in several files.
  - The page version in both `ros.js:10` and `console_defs.py:10`.
- **P2 [V] `robot_console.sh status` is broken.** An inline `#` comment at `ros/tools/robot_console.sh:66` comments out `| head -c 600 && echo || echo "(the page server doesn't answer)"`. [R] `restart_console.sh:21` runs an unquoted `exec $1` and leaks its tempfile.

## 4. Simulation (v11 engine, v13 baseline, v12 as built)

- **P1 [V] `OMNI_SIM_STUDY` can silently fall back to v11's geometry.**
  - `robot_export.py:337-344` applies v13's `params` first. Any of `motor`, `mass`, `speed`, `accel_scale` or `cg_dz` then reapplies the whole `ARM_D435` set (lidar 0.14, bumper 0.211) over them, with no warning.
  - Top-level keys are never checked: a typo such as `"paramz"` keeps v11. `"robot"` is never read.
  - Fix: validate the keys, apply `params` last, and log the effective robot.
- **P1 [R] μ 0.5 doesn't rescale the acceleration table on the bridge path.** `params.py:531-544` scales the table by μ only at first construction. ROS v13 runs therefore use the firmware's μ 0.9 table (as the real robot does), while `final.params()` (`simulation/v13 final/final.py:62-65`) scales it to about 2.4 m/s² forward. Python studies and ROS runs of "v13" differ. **Decision:** which is intended; then make them agree.
- **P1 [V] `dynamic.py` can be left running.** `dynamic.py:61` turns SIGTERM into a flag, but the start-up loop (`:69-76`) never checks it. If the stack never comes up, the process outlives the run. [R] Door replies are ignored, and `door_shut` is logged anyway (`:93,101`).
- **P1 [V] The sim's control port is open to the LAN.** It binds `0.0.0.0` with no authentication (`simulation/v11 sil/sim_world.py:496`) and catches only `OSError` and `ValueError` (`:524`). A malformed `shoot`, `toys` or `teleport` request raises `TypeError` in `on_control` (`ros/src/omni_sim/omni_sim/bridge_node.py:322-340`) and ends the bridge (`:738`). Bind 127.0.0.1 by default and catch per request.
- **P1 [V] `run_final.sh` can delete every run.** With an empty first argument `OUT="$HOME/v13_runs/"` (`:16-17`), so `rm -rf "$OUT"` (`:23`) and `rm -rf "$RUNS/$RUN"` (`:56`) wipe all runs. Refuse an empty `RUN`. [R] The video and servo ports go unchecked, and `/mnt/c/Users/ferna` is hard-coded.
- **P2 [R] The robot description drifts from v13.**
  - The robot-side JSON is never exported for v13. `robot_arm_d435.json` keeps lidar x 0.14 and bumper 0.211, and `robot_radius` is hard-coded 0.217 (`robot_export.py:706`).
  - The real robot's frames come from `sensor_mounts.json`, which is right for today's temporary mount. The v18 arm tower's poses don't exist anywhere yet.
  - The arm's keep-outs still include the stereo head's bar and camera (`robot_export.py:678-682`), and `frames()` always adds `cam_left`/`cam_right` (`:499-506`).
  - The lidar's self-mask is cad/v7's `BLOCKED_CAD`, applied to v13's lidar (`bridge_core.py:236-238`, `sensors.py:230`).
  - The Windows render server and viewer rebuild the model without the study (`sim_render.py:160-163`), and their match check compares only `nq` and the D435.
  - The arm mount is still 6.1 mm too high for the tower (design 4.4, open; fix in `robot_export.py` with ros `omni_arm`).
- **P2 [V] Defaults and the pack.**
  - The engine's defaults still name the old robot: `CoreConfig` `arm_camera = "stereo"` and `world = "house"` (`bridge_core.py:96,114`), `bridge_node.py:194`, and `camera="stereo"` in `study_from_env` and `arm_robot` (`robot_export.py:250,321`).
  - The pack is still the OVONIC 5200 (115 Wh, `params.py:98`). The baseline HRB 3300 (73 Wh) isn't in `catalog.py`, so runtime and voltage sag come out optimistic.
- **P2 [R] Runs aren't reproducible.**
  - `dynamic.py` polls the sim clock once per wall second, so its events' timing depends on the PC's speed.
  - `run_final.sh`'s budgets are wall time.
  - `bridge_node.py:742-749` resets `WALL_OFFSET` when the sim falls behind.
  - Schedule by sim time. Every result is a single run.
- **P2 [R] Missing tests.** Nothing checks that `final_env.json` equals `final.env()`, or tests `study_from_env`. Different studies share one build tag (`ros_AK40_10_None_1_0`, `robot_export.py:348`) and can race the SIL build.
- **P3 [R] Clean-up.**
  - Unimported modules: `watch_floor.py`, `watch_shallow.py`, `render.py`.
  - `simulation/v11 sil/README.md` is 107 KB, one line of it a run log.
  - A stray `pytest-cache-files-56beo1hu` directory.
  - Docs drift: `run_final.sh:9`'s usage line, `dynamic.py:15` (port 9513; the code uses 9873), the v11 README's map default.

## 5. AI control and voice

- **P1 [R] There isn't one tool table** (AGENTS: "change tools there").
  - `ros/tools/omni_mcp/voice_tools.py:119-280` and `ros/src/omni_face/omni_face/brain.py:85-110,187-194` define tools outside `toolkit.py`.
  - The ask-first gate, the lease paths and the `remind` timers each exist twice.
  - `robot_express` and reminders can start motion that skips the voice gate.
- **P1 [R] The MCP client can report stale status as fresh.** `rosbridge.py:41,100` keeps `latest` across disconnects, so `robot_client.status()` returns `ok=True` with old data. Attach an age to every cached topic and refuse stale ones. `pending` and `latest` are also changed from several threads without a lock.
- **P2 [V] The wanted 30-minute idle lease release isn't built.** `lease.py:45-49` renews every second for as long as the process lives, and `server.py:105` holds the lease all day. Only voice mode releases it (after 20 s idle).
- **P2 [V/R] Tool details.**
  - [V] The model reads stale camera text. `robot_look`'s description (`toolkit.py:110-114`) speaks of "the stereo robot", "the nose D435 looks 7.5 deg down", and a wrist camera "on the arm's gripper" that the real SO-101 doesn't have.
  - [R] `robot_client.py:170-174` falls back to `/stereo/left/image_color`.
  - [R] `Tool.call` catches only `TypeError` (`toolkit.py:60-63`).
  - [R] `ai_smoke.py:492,540-541` uses the house's coordinates (a known gap).
  - [R] Hard-coded venv path (`toolkit.py:335`); the root `.mcp.json` has `OMNI_HOST 192.168.1.90` while the README says 127.0.0.1.
  - [V] `ros/tools/ai_robot.cmd` and `voice_brain.cmd` pick `claude.exe` from the last VS Code extension folder in alphabetical order (2.0.9 sorts after 2.0.10).

## 6. Deploy, repository and process (P3 unless marked)

- **P1:** ask Fernando to commit the uncommitted and untracked work, `cad/v18` and the safety edits first, and consider bringing `main` up to date.
- **Maps.**
  - `ros/maps` holds 224 MB in 98 tracked files, mostly study scratch: `course_ce1`–`4`, `course_ex*`, `home_ex*`, `house_nofilt`, `house_level`, `_new.places.json`.
  - `omni.sh` syncs maps both ways with `rsync --update` and no delete, so deleted maps come back and the newer mtime wins.
  - `pi.sh deploy` ships all 224 MB every time.
  - `home.py` was edited 26 minutes after `home_loc` was saved (Nov 28); check that they still match.
  - **Decision:** what stays in git.
- **systemd units.** The repo's `omni_console/systemd/omni-console.service`, `omni_face/systemd/omni-face.service` and `omni_console/package.xml:10` say Jetson, `User=omni`, `/home/omni`. The Pi runs units generated by `robot_console.sh` and `face_audio.sh` as `fernando`. Keep one source.
- **Repository.**
  - `.git` is 3.3 GB inside Dropbox.
  - Tracked zero-byte files: `firmware/main.cpp`, `firmware/sd_card.cpp`, `firmware/sd_card.h`.
  - Dead code: `fw_params_arm.h` `MANUAL_SPEED` (`firmware.h:60` uses `MANUAL_SPEEDS`), and `stack.py` `PI_SPEED` (used only by a test).
- **Duplication.**
  - Process-tree killing is written five times: `supervisor.py:391-451`, `child_proc.py:115`, `mission_node.py:363-390,428-446`, `recorder.py:372-386`, `omni.sh:77-83`. Keep `child_proc`.
  - Pi detection twice: `stack.on_a_pi`, `recorder.is_pi`. On the M5 Ultra both fall to "full" (full-rate recording, full nav profile), untested.
  - C++ `open_tcp`/`open_serial` in both `mcu_link_node.cpp` and `arm_driver_node.cpp`; quaternion→yaw in 8+ places.
  - The supervisor's world/map argument definitions, pasted five times.
  - The Launchers' shared helpers, copied between files.
  - `web_server.py` against the supervisor's static handler.
  - `characterization/arm/feetech.py` against `omni_cpp` `feetech.cpp`; nothing checks the calibration JSON that `servo_gui.py` writes and arm_driver reads.
- **Size.** `missions.py` is 2626 lines and `mission_node.py` 1980; only `_reap_orphan` is tested, and that test is skipped on Windows. Split them by concern (SLAM supervisor, recorder, AI) behind tests.
- **Test gaps.**
  - No tests: mission_node, host_agent, the web page's 8k lines of JS (only `console_smoke.py`), the supervisor's start/stop races, `hardware.launch.py`.
  - No node-level tests for mode_manager (source priority, `no_lidar`, the SLAM cap), mcu_link (cmd timeout, protocol mismatch), loc_monitor, slam_arbiter or arm_brain.
  - No firmware IMU-silence case, and no NaN case in `test_drive_guard.py`.
  - `omni_calib` takes 6 min 44 s, 6 of it in three `test_arm_load.py` tests (`test_the_procedure_asks_in_order_and_checks_the_answers` 136 s, `test_the_plans_poses_are_clear_and_light` 130 s, `test_the_fit_finds_a_known_arm` setup 113 s). Share a fixture, shrink the sweeps, or mark them slow.
  - CI doesn't run the omni_mcp tests or any v13 check.
- **`omni.sh` itself.**
  - It has no `OMNI_WS` override (`:18`), so any parallel or test run rsyncs over and rebuilds Fernando's live `~/omni_ws`.
  - Its build stamp misses deleted files and firmware edits, and `colcon >/dev/null` hides build errors (`:62-64`).
  - It hard-codes the Dropbox path (`:14`; also `launcher.ps1:18`, `launcher_full.ps1:14`).

## 7. Decisions for Fernando

1. RC RAW and the firmware's 3.68 m/s ceiling: hold both to 2 m/s, or record them as deliberate exceptions (1.5).
2. slam_arbiter when both SLAMs are silent: stop publishing map→odom, or keep the last one (section 2).
3. Whole-step restart on any node exit, or respawn the UI-only nodes (section 3).
4. Which numbers count as tunables: the heading's, `PickParams`, the arm-out caps (section 2).
5. What stays in `ros/maps` and in git (section 6).
6. v13's acceleration table: the firmware's μ 0.9 table, as on the real robot, or one scaled to μ 0.5 (section 4).
7. The IMU in `sensor_mounts.json` or the frames test: which one is right (1.7).

## 8. Checks for each group (AGENTS.md, Verification)

- **Firmware:** `pio run -e arm` and `pio run -e catch` in `firmware/`; the `omni_cpp/test` parity tests; SIL through `test_v11.py`. Then attended bench checks, wheels up: watchdog, motor timeout, IMU unplugged.
- **omni_cpp nodes** (mode_manager, mcu_link, arm_driver): `python -m pytest -q ros/src/omni_cpp/test` (needs g++), a WSL build through `ros/omni.sh build`, and the arm step in your own ROS domain.
- **ROS-free cores:** `python -m pytest -q ros/src/<package>/test` from the repo root with `C:\Users\ferna\.venvs\omni-robot-sim\Scripts\python.exe`.
- **Console:** `ros/src/omni_console/test`, then `ros/tools/console_smoke.py` (`--tabs --faults`) against your own console on other ports.
- **Sim:** from `simulation/v11 sil`, `python -m pytest -q test_v11.py`; for v13, `run_final.sh` in a free slot, in the background, checked every 5 minutes.
- **AI:** the omni_mcp tests in `C:\Users\ferna\.venvs\omni-mcp`, console `test_ai.py`, `omni_face/test/test_brain.py` in the voice venv, and `ros/tools/ai_smoke.py` against the arm step.
- **Launch consistency:** the new test from 1.10, a dry `omni.sh help`, and both Launchers opened.
