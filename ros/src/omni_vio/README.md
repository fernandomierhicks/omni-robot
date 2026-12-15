# omni_vio: stereo visual-inertial odometry (proposal, Dec 10)

design.md 4.15. The robot's motion from a forward stereo pair and an IMU. It does not replace lidar SLAM, which stays
the absolute anchor. It makes the motion between SLAM's fixes trustworthy, so self-driving needs less of SLAM's
freshness, and it measures how the wheels slip.

**It is off everywhere by default.** The robot has no cameras or computer for it yet (the M5 Ultra; too heavy for the
Pi 4). It runs in the sim with `vio:=true` on the arm step.

## How it fits

```
/vio_cam/left|right/image_raw + camera_info (mono8, 640x400, 20 Hz)      the pair: the sim's bridge (vio:=true)
/vio_cam/imu (400 Hz, frame vio_imu)                                      the pair's own IMU (or /imu: vio_imu:=bno085)
        |
        v
OpenVINS run_subscribe_msckf (~/ov_ws, GPL-3, a black box)  -> /ov_msckf/odomimu, poseimu, points_*, trackhist
        |
        v
vio_monitor (this package) -> /vio/status (JSON, 2 Hz)   health OK/DEGRADED/LOST, rates, latency, drift, slip, factors
                           -> /vio/twist (base_link)     only while OK and enabled: the EKF's twist0 (vx, vy)
                           -> /vio/path (JSON, 1 Hz)     VIO's path on the map, for the console
vio_view (this package)    -> /vio/view/{left,right}/compressed, /vio/view/overlay   the VIO page's camera viewer
                              (only while the page watches it)
```

- **vio_monitor** does the following:
  - Starts OpenVINS as its child. It first waits for TF and both camera_infos, then writes OpenVINS's config from them
    (`omni_vio.config`: one source of truth for the extrinsics, the robot's frames).
  - Restarts OpenVINS if it crashes, on `/vio/reset` (the console's "Restart VIO"), or by itself when it is LOST while
    the robot is parked.
  - Judges OpenVINS (`omni_vio.monitor`): update gaps, features per update, its own velocity sigma, its speed against
    the wheels'.
  - Scores drift against SLAM and the wheels, and against the sim's truth (`/ground_truth/odom`), over ~2 m windows.
  - Measures the wheels' factors (kx, ky) and their slip.
- **Fusion is loose:** VIO's velocity goes into robot_localization next to the wheels (`stack.py` `VIO_EKF`, only with
  `vio:=true`), never as a pose.
  - The gate publishes only while VIO is healthy, so an untrusted VIO simply times out of the EKF.
  - `loc_monitor`'s SLAM speed guard (`omni_slam/locspeed.py`) allows `vio_odom_only_m` (1.5 m, est) on odometry
    instead of 0.6 m while `/vio/status` says fused.
- **Console:**
  - Sensors › VIO: health, charts, drift tiles, factors, the map with both paths, and the camera viewer.
  - The camera viewer (`web/js/tabs/vio_view.js`, with `vio_view` / `omni_vio/view.py`) can show the left camera, the
    right, both side by side, or OpenVINS's own track image. Annotations switch on and off over the picture:
    - corners: FAST, on the image as OpenVINS equalizes it;
    - KLT tracks with trails;
    - stereo matches kept or rejected (off the epipolar line, a bad depth, not found);
    - OpenVINS's MSCKF and SLAM features projected from its pose;
    - a grid of cells with no track;
    - a HUD.
  - Freeze (Space) keeps 3 s of frames to step through (← →). ● Record VIO starts the recorder's `vio` profile.
  - The viewer's tracks are its own look at the images (OpenCV), not OpenVINS's tracker. `vio_view` subscribes to the
    cameras only while the page is open.
  - Sim figures: about 11 ms a frame pair at 10 Hz, about 8 kB of overlay JSON a frame over rosbridge, and two JPEGs of
    about 18 kB each through web_video_server.
  - The status band: a VIO rack icon, and a "VIO odometry" guard line with its switch, `nav.vio` → `/vio/enable`.
  - A warn-only preflight row.
  - The recorder's `vio` profile.
  - A Calibrate card.
- **The sim** (`simulation/v11 sil`):
  - `vio_cam.py` provides the pair: OV9782-like global shutter, 130 mm baseline, 5° down on the nose, all est. It is
    rendered on the Windows GPU render server when it is up (`sim_render.py`), else in WSL.
  - It also provides the 400 Hz IMU, with noise and bias random walks.
  - `home_textures.py` provides procedural textures for the home (`textures:=auto`, on with vio). Untextured walls
    starve VIO.

## Use

```bash
# once: OpenVINS (clone on Windows; WSL has no DNS), then build it in WSL into ~/ov_ws
git clone --depth 1 https://github.com/rpng/open_vins.git C:\Users\ferna\src\open_vins
wsl -d Ubuntu-24.04 -- bash "/mnt/c/Dropbox/Personal Projects/Robotics/omni-robot/ros/tools/vio_build.sh"

# the arm robot in the home with VIO (omni.sh sources ~/ov_ws when it is there)
ros/omni.sh arm vio:=true            # vio_hz:=20, vio_imu:=camera|bno085, textures:=auto|true|false
```

You can also start it from the console's Arm robot step ("VIO stereo pair") or the full launcher's "VIO pair" box.
Parameters are in `ros/src/omni_bringup/config/robot.yaml` `vio_monitor:` (features, clones, thresholds, the gate).
OpenVINS's own log and config go to `~/.omni/vio/`.

## Sim results (Dec 10, `world:=home`, textured, 20 Hz pair)

The runs were Go To tours of family room, kitchen island, fridge and bedroom 3 in a domain of their own. Drift is the
error per distance over 2 m windows, against the sim's truth:

| Run | VIO | Wheels | EKF | SLAM | Health |
| --- | --- | --- | --- | --- | --- |
| VIO fused (`nav.vio` on), 71 m | 1.6% (0.34°/m) | 4.5% | **2.0%** (p90 3.7%) | 1.5% | OK 82 / 83 |
| Not fused (`nav.vio` off), 58 m | 1.2% (0.27°/m) | 4.5% | **4.0%** (p90 9.0%) | 1.7% | OK 72 / 72 |

- Fusing VIO halves the EKF's drift. That is the reason for `vio_odom_only_m` of 1.5 m (est; until the real pair).
- OpenVINS takes 8–12 ms a frame pair, with 7–9 ms latency (p95 13 ms). It made no restarts.
- The factors the monitor measured are kx 0.97 and ky 0.96. These are the sim's wheels, not the robot's.
- Rendering the pair costs the sim about 36 ms a pair, so it runs at about 0.5× real time.

The camera viewer shows two effects of the equalization. On the sim's plain walls and floor it amplifies the render
noise into corners. Those corners' stereo matches mostly fail the epipolar check, and their tracks end within a few
frames while turning. That is a likely reason OpenVINS's feature counts are low (median 5). CLAHE or NONE preprocessing
(`histogram`), or a higher `fast_threshold`, are worth trying before the real pair.

These bugs turned up along the way and are fixed:
- The pair's cameras froze in the render server's path (`mj_camlight` was missing after `mj_kinematics`).
- The renders aliased, so a lens blur (`blur_px` 0.7, est) was added.
- While parked, the monitor flagged DEGRADED and spurious slip.

## Tests

```bash
python -m pytest -q ros/src/omni_vio/test            # frames, config files, health, gate, drift/slip/factors (ROS-free)
python -m pytest -q "simulation/v11 sil/test_v11.py" -k vio_pair
python -m pytest -q ros/src/omni_slam/test/test_locspeed.py -k vio
```

## Licence

OpenVINS is GPL-3. It is built and run as a separate program, not linked into this package.

## Open (before hardware)

- **Cameras:** the parts are VERIFY. The preferred option is an OAK-FFC-4P carrier with two OV9782 modules (hardware
  sync, on-board IMU); the fallback is two UVC global-shutter boards triggered by the Teensy's 120 Hz line. A holder on
  floor 2's grid is also needed.
- **IMU:** the BNO085 measured Dec 3 cannot do 400 Hz gyro without starving its other reports, so the pair's own IMU is
  the plan.
- **Calibration:** stereo and camera-IMU calibration from a recorded board session (`omni_calib`).
- **The M5 Ultra:** a CPU budget of one core or less, to measure.
