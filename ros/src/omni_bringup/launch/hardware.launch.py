"""The robot's software on its real hardware, as far as it exists (the robot computer's "robot" step: omni_console's
config/robot_steps.json, started from the console's Robot > System page). No sim: the MCU on its USB port.

    mcu_link       the MCU (the Teensy, or the UNO R4 standing in for it on the bench: firmware/bench) on its USB port;
                   /odom, /imu, odom -> base_link, the MCU's state
    mode_manager   DISARMED until the console arms it; TELEOP from /cmd_vel/joy > /cmd_vel/manual > /cmd_vel
    the console    rosbridge (the page's topics), rosapi (its ROS tab), omni_console's mission_node (modes, verbs,
                   settings, the session log). The page itself is the supervisor's (port 8080), never console_web here.

    arm:=true      the SO-101 (the console's Arm page switches it on): omni_cpp's arm_driver on the servo bus's USB
                   adapter and omni_arm's arm_brain (arm_node), plus mode_manager's arm-out cap. Only with the arm's
                   LeRobot calibration (arm_calibration, default <state dir>/so101_calibration.json): the sim's nominal
                   one would aim every pose off on a real arm. Without it, or without the adapter, the step runs
                   without the arm and its log says why. The arm nodes don't end the step if they die: the base and
                   the console stay up. The arm brings the D435 (realsense, colour registered to the depth) too.
                   Asleep by default on the robot (Dec 14, the Pi's CPU): the driver's bus at 2 Hz holding, the D435
                   closed (only its depth streams with depth:=true), until the Arm page's Wake arm (/arm/awake,
                   latched; the console pauses driving, Nav2 and SLAM meanwhile) or a task that moves the arm (Tidy,
                   Fetch, Tower wake it for their run). The bench (mcu:=none) keeps it awake.

    lidar:=true    the RPLIDAR A2M8 (Nov 16; on by default since Nov 30): omni_cpp's rplidar_node on its CP210x adapter,
                   /scan stamped from the device's sample clock, /lidar/status; robot_frames (/tf_static: base_link ->
                   laser and the other sensors, from the arm robot's robot_arm_d435.json, as the sim's bridge publishes
                   them); scan_prep, /scan -> /scan_filtered as in the sim, which the preflight and the mode manager's
                   drive guard read (de-skewed with mcu_link's odometry; no floor filter until /lidar/tilt_cal exists).
                   rplidar_node holds the port exclusively, so the console's Test > Lidar (camera_snap) can't open it
                   meanwhile: the page names the driver; lidar:=false frees it.

    face:=true     the robot's character (Nov 30): omni_face's face_node, its feelings and expression as in the sim; the
                   face and voice show on whatever display connects to it (today the main PC's window,
                   `face_view.py --host <robot>`, with the PC's voice service: the picked voice and the voice brain).

    depth:=false   the D435's depth (Dec 1, to try it; the console's Robot > System > D435 depth switch): omni_arm's
                   realsense node (pyrealsense2 from ~/.venvs/rs) publishes /d435/depth/image_rect_raw and its
                   camera_info; with navigation on, omni_arm's height_map turns it into Nav2's floor layer (obstacles
                   and drops the lidar's plane misses, ramps told from steps) and a speed limit. The height map's
                   rate is 5 Hz; every part of it is CPU on a Pi 4, so nav_profile pi runs it at 2 Hz on every 2nd
                   pixel (stack.PI_HEIGHT_MAP, ~0.4 of a core, measured Dec 4). depth_color:=true adds the colour,
                   registered to the depth (the arm's finds); depth_source:=tcp:host:port takes the frames from
                   characterization/arm/d435_bridge.py instead (Dec 6: the arm pen, the camera on Windows).

    arm_fixed:=false  the arm off the robot (Dec 6: the play pen on the arm bench): arm_node's fixed_base.

    nav:=true      navigation (Dec 1, on by default; needs lidar:=true; the console's Robot > System > Navigation switch):
                   the EKF (robot_localization: /odom + /imu, odom -> base_link, so mcu_link stops publishing it), omni_slam's
                   loc_monitor, and, run by the console (Dec 15: so they can move to the main PC, nav_host.py), Nav2
                   composed in one process with heading_node and the follower (omni::OmniFollower) and with depth:=true
                   the height map (nav_stack.launch.py), and slam_toolbox: localization on maps/<map> when that map has a
                   saved pose graph, else a new map, which Go To drives on as it grows. Built as the sim's robot step
                   builds them (stack.py: slam_params, nav2_text, nav2_components), on the system clock, with
                   nav_profile's edits (default: pi on a Raspberry Pi, 0.6 m/s; full elsewhere).

Not yet on the hardware, so not here: the colour cameras and the front camera (Nav2 runs on the lidar alone unless
depth:=true). Each joins this file as its driver is brought up (design.md 8).

    ros2 launch omni_bringup hardware.launch.py [mcu:=auto|/dev/...] [arm:=false] [arm_port:=auto|/dev/...]
                                                [arm_calibration:=<json>] [arm_floor_z:=0.22] [arm_fixed:=false] [arm_config:=<json>]
                                                [map:=home] [lidar:=true] [lidar_port:=auto|/dev/...] [face:=true]
                                                [nav:=true] [nav_profile:=default|full|lean|pi] [depth:=false]
                                                [depth_color:=false] [depth_source:=tcp:127.0.0.1:5772]

mcu (auto): the MCU's serial device; auto takes a Teensy by id, else an Arduino (the bench's UNO R4), else /dev/ttyACM0;
    none: no MCU (the arm bench on the main PC: omni.sh arm-bench).
arm_port (auto): the SO-101 bus adapter (a CH340/CH343 by id: SERVO_PATTERNS), never the MCU's device; tcp:host:port a
    servo bus relayed over TCP (Dec 5: characterization/arm/tcp_bridge.py, the ESP8266 bridge on the main PC).
lidar_port (auto): the lidar's adapter (rplidar_node's own search: a CP210x by id, else /dev/ttyUSB0).
"""

import glob
import json
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, Shutdown
from launch_ros.actions import Node

from omni_bringup import maps_dir
from omni_bringup.stack import robot_params

MCU_PATTERNS = ("/dev/serial/by-id/*Teensy*", "/dev/serial/by-id/*Arduino*", "/dev/ttyACM0")
# the SO-101's bus adapter (Waveshare/Feetech boards: WCH CH340 / CH343, vendor 1a86); VERIFY on the robot's own board
SERVO_PATTERNS = ("/dev/serial/by-id/*1a86*", "/dev/serial/by-id/*USB_Single_Serial*", "/dev/serial/by-id/*CH34*")


def find_mcu() -> str | None:
    for pat in MCU_PATTERNS:
        hit = sorted(glob.glob(pat))
        if hit:
            return hit[0]
    return None


def find_servo_bus(mcu: str | None) -> str | None:
    skip = os.path.realpath(mcu) if mcu else None
    for pat in SERVO_PATTERNS:
        for hit in sorted(glob.glob(pat)):
            if os.path.realpath(hit) != skip:
                return hit
    return None


ARM_AWAKE = "/arm/awake"            # Dec 14: the console's wake (latched Bool): the arm driver and the D435 sleep without it


def arm_nodes(a: dict, mcu: str | None, sleeps: bool = False) -> list:
    """The SO-101 on the robot (arm:=true): its driver and arm_node, or why not (LogInfo). sleeps: the driver sleeps
    until the console wakes it (ARM_AWAKE)."""
    state = os.path.expanduser(os.environ.get("OMNI_STATE_DIR", "~/.omni"))
    cal = os.path.expanduser(a["arm_calibration"]) if a["arm_calibration"] else os.path.join(state, "so101_calibration.json")
    port = find_servo_bus(mcu) if a["arm_port"] == "auto" else a["arm_port"]
    spec = port if port and port.startswith(("tcp:", "serial:")) else f"serial:{port}"   # tcp: the bench's relay
    if not os.path.isfile(cal):
        return [LogInfo(msg=f"hardware: arm:=true but no arm calibration at {cal} (LeRobot's calibration json for this "
                            "SO-101): the arm stays off")]
    if not port:
        return [LogInfo(msg="hardware: arm:=true but no servo bus adapter found (" + ", ".join(SERVO_PATTERNS)
                            + "): plug it in (and its 12 V) and start the robot again, or set arm_port")]
    load_json = os.path.join(state, "arm_load_model.json")       # design.md 4.5: the arm load calibration's model
    config = a["arm_config"] or "d435"                            # the pen: its lowered copy (pen_config.py)
    brain = {"odom_topic": "/odom", "config": config, "load_model_path": load_json}
    if config != "d435":                                          # a path: arm_brain picks the D435's topics by name only
        brain.update(depth_topic="/d435/depth/image_rect_raw", color_topic="/d435/color/image_raw")
    if a["arm_floor_z"]:                                          # the arm clamped on a bench: the table top
        brain["floor_z"] = float(a["arm_floor_z"])
    if a["arm_fixed"].lower() in ("1", "true", "yes"):            # the play pen: no robot under the arm
        brain["fixed_base"] = True
    jaw_cal = os.path.join(state, "jaw_cal.json")                 # Dec 6: the grip from the jaw's own current
    if os.path.isfile(jaw_cal):
        brain["jaw_cal_path"] = jaw_cal
    return [
        LogInfo(msg=f"hardware: the arm on {port}, calibration {cal}"
                    + (" (asleep until the console's Wake arm, or a task that moves it)" if sleeps else "")),
        Node(package="omni_cpp", executable="arm_driver", name="arm_driver", output="screen",
             parameters=[robot_params(), {"port": spec, "calibration": cal, "config": config,
                                          "load_calibration": load_json, "awake_topic": ARM_AWAKE if sleeps else ""}]),
        Node(package="omni_arm", executable="arm_brain", name="arm_node", output="screen",
             parameters=[robot_params(), brain]),
    ]


def mount_calibration() -> dict:
    """robot_frames' calibration: the as-built estimates (config/sensor_mounts.json: cad/v18's places since Dec 14),
    the Calibrate tab's drawn poses over them (<state>/calibration/mount_priors.json: a tweak there is used at the next
    start of the robot step, no rebuild), and whatever the Calibrate tab measured on top ("Use these" writes <state>/calibration/frames.json, each sensor only once a run of
    it passed). Merged per sensor: a measured IMU alone must not drop the lidar back to the sim's drawing (Dec 2)."""
    import json
    from ament_index_python.packages import get_package_share_directory
    state = os.path.join(os.path.expanduser(os.environ.get("OMNI_STATE_DIR", "~/.omni")), "calibration")
    import math
    import numpy as np
    from omni_bringup.frames import BOUNDS, _rpy_quat, angle_between, quat_to_R

    def load(path):
        try:
            with open(path) as f:
                return {k: v for k, v in json.load(f).items() if not k.startswith("_")}
        except (OSError, ValueError):
            return {}

    merged = load(os.path.join(get_package_share_directory("omni_bringup"), "config", "sensor_mounts.json"))
    # Dec 14 (Fernando: tweakable without a rebuild): the Calibrate tab's drawn poses (its "Drawn poses", saved to
    # <state>/calibration/mount_priors.json; the file can be edited on the robot too) replace the package's per sensor
    for child, p in load(os.path.join(state, "mount_priors.json")).items():
        try:
            xyz, rpy = [float(v) for v in p["xyz"]], [float(v) for v in p["rpy_deg"]]
        except (KeyError, TypeError, ValueError):
            print(f"hardware: mount_priors.json's {child} isn't xyz + rpy_deg: the package's pose kept")
            continue
        if len(xyz) != 3 or len(rpy) != 3:
            continue
        merged[child] = dict(xyz=xyz, quat=[float(v) for v in _rpy_quat(*(math.radians(v) for v in rpy))],
                             drawing=dict(xyz=xyz, rpy_deg=rpy))
    for child, c in load(os.path.join(state, "frames.json")).items():
        d = c.get("drawing")
        now = merged.get(child, {}).get("drawing")
        if d and now and (float(np.linalg.norm(np.subtract(d["xyz"], now["xyz"]))) > 0.001
                          or float(np.max(np.abs(np.subtract(d["rpy_deg"], now["rpy_deg"])))) > 0.5):
            # Dec 3: measured against another drawn pose (the sensor was moved since, e.g. onto the temporary mount):
            # stale, so the current as-built pose until Calibrate is run again
            print(f"hardware: the measured {child} was run against another drawn pose ({d['xyz']}, {d['rpy_deg']}) "
                  f"than today's ({now['xyz']}, {now['rpy_deg']}): the sensor moved, its calibration ignored; run "
                  f"Calibrate again")
            continue
        if d:   # robot_frames would refuse it (outside the bounds of the drawing it was run against) and fall back
            # to the sim's drawing: keep the as-built estimate instead, until the drawn pose is updated and rerun
            ref = quat_to_R(_rpy_quat(*(math.radians(v) for v in d["rpy_deg"])))
            dx = float(np.linalg.norm(np.array(c["xyz"]) - np.array(d["xyz"])))
            da = math.degrees(angle_between(ref, quat_to_R(c["quat"])))
            if dx > BOUNDS["xyz_m"] or da > BOUNDS["rot_deg"]:
                print(f"hardware: the measured {child} is {1000 * dx:.0f} mm, {da:.1f} deg from its drawn pose "
                      f"(bounds {1000 * BOUNDS['xyz_m']:.0f} mm, {BOUNDS['rot_deg']:g} deg): the as-built estimate "
                      f"kept; update the drawn pose in Calibrate and run again")
                continue
        merged[child] = c
    if not merged:
        return {}
    os.makedirs(state, exist_ok=True)
    out = os.path.join(state, "frames_in_use.json")
    with open(out, "w") as f:
        json.dump(merged, f, indent=1)
    return {"calibration": out}


def lidar_nodes(a: dict) -> list:
    """The A2M8 (lidar:=true): its driver, the robot's frames (base_link -> laser) and scan_prep (/scan_filtered).
    None of them ends the step: rplidar_node retries the port on its own, and the base runs without a scan (the drive
    guard caps it at guard_no_scan_speed)."""
    try:                                                          # the arm robot's frames, as the sim's bridge has them
        from omni_arm.kinematics import config_path
        frames = str(config_path("d435"))
    except ImportError:                                           # omni_arm not built here: robot_frames' default
        frames = ""                                               # (omni_catch's robot_v11.json, the same laser mount)
    frame_params = {"config": frames, **mount_calibration()}
    return [
        Node(package="omni_cpp", executable="rplidar_node", name="rplidar", output="screen",
             parameters=[robot_params(), {"port": a["lidar_port"]}]),
        Node(package="omni_bringup", executable="robot_frames", name="robot_frames", output="log",
             parameters=[frame_params]),
        Node(package="omni_cpp", executable="scan_prep", name="scan_prep", output="screen",
             parameters=[robot_params()]),
    ]


def face_nodes() -> list:
    """The robot's character (face:=true): omni_face's face_node, its feelings (affect.py: grounded in what the robot
    senses, fading into a mood, /face/affect for the console's emotion.nav) and expression, as in the sim. Its face and
    voice show wherever a display connects (TCP 9881, so bound to every address): the 5 in panel once it exists, or the
    main PC's window today, `python ros/tools/face_view.py --host <robot>`, which speaks through the PC's voice service
    (voice_server.py: the console's face.preset, Fernando's cbt_vocoder, and the voice brain, a Claude Code session
    kept open on the PC). Without omni_face built here (characterization/pi_camera/pi.sh: ARM_PKGS) it says so."""
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory("omni_face")
    except Exception:                                            # noqa: BLE001  (not built on this computer)
        return [LogInfo(msg="hardware: face:=true but omni_face isn't built on this computer: no face or feelings")]
    return [Node(package="omni_face", executable="face_node", name="omni_face", output="screen",
                 parameters=[robot_params(), {"bind": "0.0.0.0", "start_display": "off"}])]


def face_cmd() -> str:
    """face_node as the console runs it (Dec 2: the Face tab's Face on starts and stops it, no restart): its executable
    and the --ros-args face_nodes() gives it, as JSON for mission_node's face_cmd. "" without omni_face built."""
    try:
        from ament_index_python.packages import get_package_prefix
        exe = os.path.join(get_package_prefix("omni_face"), "lib", "omni_face", "face_node")
    except Exception:                                            # noqa: BLE001  (not built on this computer)
        return ""
    return json.dumps([exe, "--ros-args", "-r", "__node:=omni_face", "--params-file", robot_params(),
                       "-p", "bind:=0.0.0.0", "-p", "start_display:='off'"])   # quoted: YAML reads off as false


NAV_SCAN = "/scan_filtered"          # scan_prep's de-skewed scan, as the sim's robot step uses
SLAM_RANGE = 6.0                     # m: slam_toolbox's max_laser_range, the sim's default (stack.py slam_range)


RS_VENV_GLOBS = ("~/.venvs/rs/lib/python3*/site-packages",)   # pyrealsense2 on the Pi (rpi.md)


def depth_nodes(a: dict, arm: bool = False, sleeps: bool = False) -> list:
    """The D435 (depth:=true, or the arm's camera): omni_arm's realsense driver. pyrealsense2 isn't in ROS's Python,
    so the Pi's venv ~/.venvs/rs is put on the node's PYTHONPATH (after ROS's own entries). The node doesn't end the
    step: it says why it can't open the camera and tries again. arm: the colour too (the arm's finds); sleeps: the
    camera closed until the console wakes the arm, except the depth with depth:=true (the height map)."""
    on = lambda k: a[k].lower() in ("1", "true", "yes")          # noqa: E731
    over = {}
    if on("depth_color") or arm:                                  # colour registered to the depth (the arm's finds)
        over["color"] = True
    if sleeps:
        over.update(wake_topic=ARM_AWAKE, depth_always=on("depth"))
    if a["depth_source"]:                                         # tcp:host:port: d435_bridge.py's frames (the pen)
        over["source"] = a["depth_source"]
        return [LogInfo(msg=f"hardware: the D435 from {a['depth_source']} (characterization/arm/d435_bridge.py)"),
                Node(package="omni_arm", executable="realsense", name="realsense", output="screen",
                     parameters=[robot_params(), over])]
    paths = [p for g in RS_VENV_GLOBS for p in sorted(glob.glob(os.path.expanduser(g)))]
    env = {}
    if paths:
        env["PYTHONPATH"] = os.pathsep.join([p for p in (os.environ.get("PYTHONPATH"),) if p] + paths)
    what = "the D435's depth on" if on("depth") else "the arm's D435"
    if sleeps:
        what += ", " + ("its colour" if on("depth") else "closed") + " until the arm is woken"
    return [LogInfo(msg=f"hardware: {what} (realsense node)"
                        + ("" if paths else "; no ~/.venvs/rs: pyrealsense2 must be importable by ROS's Python")),
            Node(package="omni_arm", executable="realsense", name="realsense", output="screen",
                 parameters=[robot_params(), over], additional_env=env)]


def nav_nodes(a: dict, depth: bool = False) -> tuple[list, dict]:
    """Navigation on the hardware (nav:=true): the nodes, and the console's parameters for it (mission_node runs
    slam_toolbox, and Nav2 with the height map: nav_cmd). None of them ends the step: the base, the console and driving
    by hand stay up without navigation (the console greys Go To and says why)."""
    from omni_bringup import stack
    stack.SIM_TIME[0] = False                                     # the robot's nodes run on the system clock
    profile = stack.resolved_profile(a["nav_profile"], "robot")
    extras = stack.PROFILE_EXTRAS.get(profile, {})
    # Dec 4 (Fernando): on the robot the EKF doesn't fuse the BNO085's x / y accelerations: their leftover gravity (the
    # accelerometer's bias, design.md 7) made the parked EKF creep 4-19 cm/s and SLAM yank it back, so the parked
    # robot's map pose wandered ~18 cm in 20 s and the height map rejected 98% of the D435's frames. Wheel velocities
    # and the gyro's yaw / yaw rate stay; the sim's EKF (ekf.yaml) keeps the accelerations.
    imu0 = [False, False, False, False, False, True, False, False, False, False, False, True, False, False, False]
    ekf = {"use_sim_time": False, "imu0_config": imu0,
           **({"frequency": extras["ekf_hz"]} if extras.get("ekf_hz") else {})}
    nodes = [
        LogInfo(msg=f"hardware: navigation on (nav_profile {profile}): EKF, loc_monitor; the console runs Nav2"
                    f"{' and the height map' if depth else ''} (nav_stack.launch.py: here, or on the main PC) and SLAM"),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node", output="log",
             parameters=[stack.cfg("ekf.yaml"), ekf]),
        Node(package="omni_slam", executable="loc_monitor", name="loc_monitor", output="screen",
             parameters=[robot_params(), {"scan_topic": NAV_SCAN}]),
    ]
    # Dec 15 (Fernando: Nav2 and the height map on the main PC, like SLAM): the console runs Nav2 and the height map
    # (design.md 4.5, 4.11) itself, as one job (nav_stack.launch.py, the same nodes this file launched before), so it
    # can stop them while the PC runs that job and start them again when the PC stops or goes quiet (nav_host.py)
    nav_cmd = ["ros2", "launch", "omni_bringup", "nav_stack.launch.py", f"profile:={profile}",
               f"depth:={'true' if depth else 'false'}"]
    mission = {"nav_cmd": json.dumps(nav_cmd), "nav_depth": depth,
               "scan_topic": NAV_SCAN, "slam_sim_time": False, "slam_start": "localization",
               "slam_mapping_params": stack.slam_params("slam_mapping.yaml", NAV_SCAN, SLAM_RANGE, profile),
               "slam_localization_params": stack.slam_params("slam_localization.yaml", NAV_SCAN, SLAM_RANGE, profile)}
    return nodes, mission                                         # (no speed_cap since Dec 5: the speed mode rules)


def ends_step(name: str) -> Shutdown:
    """A node that dies ends the whole launch, so the supervisor starts the step again (keep_running: at most 3 times
    in 5 minutes, then it stays stopped and the page says so). Otherwise ros2 launch carries on without it: on Nov 12
    a killed mcu_link left the step "running" with no MCU link, and nothing restarted it."""
    return Shutdown(reason=f"{name} died: the robot step ends (the console starts it again)")


def build(ctx):
    a = {k: ctx.launch_configurations[k] for k in ("mcu", "arm", "arm_port", "arm_calibration", "arm_floor_z", "arm_fixed",
                                                   "arm_config", "map", "lidar", "lidar_port", "face", "nav", "nav_profile", "depth",
                                                   "depth_source", "depth_color")}
    on = lambda k: a[k].lower() in ("1", "true", "yes")          # noqa: E731
    dev = find_mcu() if a["mcu"] == "auto" else (None if a["mcu"] in ("none", "") else a["mcu"])
    acts = []
    nav, nav_mission = [], {}
    if on("nav") and not on("lidar"):
        acts.append(LogInfo(msg="hardware: nav:=true needs the lidar (lidar:=true): navigation stays off"))
    elif on("nav"):
        nav, nav_mission = nav_nodes(a, on("depth"))
    ekf = bool(nav)                                               # the EKF publishes odom -> base_link then
    if dev:
        acts += [
            LogInfo(msg=f"hardware: the MCU on {dev}"),
            Node(package="omni_cpp", executable="mcu_link", name="mcu_link", output="screen",
                 on_exit=ends_step("mcu_link"),
                 parameters=[robot_params(), {"port": f"serial:{dev}", "publish_tf": not ekf}]),
            Node(package="omni_cpp", executable="mode_manager", name="mode_manager", output="screen",
                 on_exit=ends_step("mode_manager"),
                 parameters=[robot_params(), {"arm": on("arm")}]),     # the speed mode starts slow (robot.yaml)
        ]
    else:
        acts.append(LogInfo(msg="hardware: no MCU found (no Teensy or Arduino in /dev/serial/by-id, no /dev/ttyACM0): "
                                "plug it in and start the robot again. The console runs without it."))
    # Dec 14 (Fernando: the Pi's CPU; arm and SLAM never together): on the robot the arm and its D435 sleep until the
    # Arm page's Wake arm (driving and Nav2 + SLAM paused meanwhile) or a task that uses them; the bench (no MCU) not
    arm = arm_nodes(a, dev, sleeps=dev is not None) if on("arm") else []
    arm_up = any(isinstance(x, Node) for x in arm)
    sleeps = arm_up and dev is not None
    mission = {"map": a["map"], "places_dir": str(maps_dir()), "log_source": "robot", "cmd_vel_topic": "/cmd_vel/manual",
               "face_cmd": "" if on("face") else face_cmd(), "arm_sleeps": sleeps, **nav_mission}
    if os.environ.get("OMNI_STATE_DIR"):
        mission["state_dir"] = os.environ["OMNI_STATE_DIR"]
    acts += [
        Node(package="rosbridge_server", executable="rosbridge_websocket", name="rosbridge_websocket", output="log",
             on_exit=ends_step("rosbridge"),
             parameters=[{"port": int(os.environ.get("OMNI_ROSBRIDGE_PORT", 9090)), "address": ""}]),
        Node(package="rosapi", executable="rosapi_node", name="rosapi", output="log", on_exit=ends_step("rosapi")),
        Node(package="omni_console", executable="mission_node", name="omni_console", output="screen",
             on_exit=ends_step("mission_node"),
             parameters=[robot_params(), mission]),
        # Dec 5: the robot computer's load and modules (/omni/hosts) for the console's status bar
        Node(package="omni_console", executable="host_agent", name="host_agent", output="log",
             parameters=[robot_params()]),
    ]
    acts += arm
    if on("lidar"):
        acts += lidar_nodes(a)
    if on("face"):
        acts += face_nodes()
    if on("depth") or (arm_up and not a["depth_source"]):         # the bench's D435 comes with depth_source
        acts += depth_nodes(a, arm=arm_up, sleeps=sleeps)
    if on("depth") or on("arm"):
        acts += video_nodes()
    return acts + nav


def video_nodes() -> list:
    """web_video_server (Dec 7): the camera topics as MJPEG for the page (the Arm page's annotated view,
    /arm/view_image, and the D435's colour), never through rosbridge; OMNI_VIDEO_PORT (the arm bench's 8091)."""
    from ament_index_python.packages import get_package_share_directory
    try:
        get_package_share_directory("web_video_server")
    except Exception:                                    # noqa: BLE001 (not installed: the page says so)
        return []
    return [Node(package="web_video_server", executable="web_video_server", name="web_video_server", output="log",
                 parameters=[{"port": int(os.environ.get("OMNI_VIDEO_PORT", 8081)), "address": "0.0.0.0"}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mcu", default_value="auto", description="the MCU's serial device; auto: a Teensy by "
                              "id, else an Arduino (the bench's UNO R4), else /dev/ttyACM0; none: no MCU"),
        DeclareLaunchArgument("arm", default_value="false", description="the SO-101: its driver, arm_node and "
                              "mode_manager's arm-out cap (needs arm_calibration)"),
        DeclareLaunchArgument("arm_port", default_value="auto", description="the servo bus adapter; auto: a CH340 / "
                              "CH343 by id; tcp:host:port: a relayed bus (characterization/arm/tcp_bridge.py)"),
        DeclareLaunchArgument("arm_calibration", default_value="", description="the SO-101's LeRobot calibration "
                              "json (default <state dir>/so101_calibration.json)"),
        DeclareLaunchArgument("arm_floor_z", default_value="", description="arm_node's floor_z: the arm clamped on a "
                              "bench, the table top in base_link (0.22); \"\" = robot.yaml's (the floor)"),
        DeclareLaunchArgument("arm_fixed", default_value="false", description="the arm off the robot (the play pen, "
                              "characterization/arm): arm_node's fixed_base, a tidy picks what it reaches from where it "
                              "stands and never drives"),
        DeclareLaunchArgument("arm_config", default_value="", description="the arm's robot_arm*.json for arm_driver "
                              "and arm_node; \"\" = d435 (the robot); the pen: characterization/arm/pen_config.py's copy "
                              "lowered onto its surface"),
        DeclareLaunchArgument("map", default_value="home", description="the console's map (maps/<map>; home: the real "
                              "house, from its drawings)"),
        DeclareLaunchArgument("face", default_value="false", description="omni_face's face_node: the robot's feelings "
                              "and expression; its face and voice on any display that connects (face_view.py --host). "
                              "Off by default since Dec 2 (Fernando: the Pi's CPU goes to navigation); the console's Face tab starts and "
                              "stops it without a restart (Face on), so this is only for a launch without the console"),
        DeclareLaunchArgument("lidar", default_value="true", description="the A2M8: omni_cpp's rplidar_node (/scan "
                              "from the sample clock), robot_frames (base_link -> laser) and scan_prep (/scan_filtered)"),
        DeclareLaunchArgument("lidar_port", default_value="auto", description="the lidar's serial device; auto: a "
                              "CP210x by id, else /dev/ttyUSB0"),
        DeclareLaunchArgument("nav", default_value="true", description="navigation: the EKF, Nav2 (+ heading_node, the "
                              "follower), loc_monitor, and slam_toolbox run by the console (needs lidar:=true)"),
        DeclareLaunchArgument("nav_profile", default_value="default", description="default (pi on a Raspberry Pi, "
                              "else full) | full | lean | pi: stack.py's Nav2 / SLAM profiles"),
        DeclareLaunchArgument("depth", default_value="false", description="the D435's depth: omni_arm's realsense "
                              "driver, and with navigation its height map as Nav2's floor layer (to try it)"),
        DeclareLaunchArgument("depth_source", default_value="", description="\"\": the D435 on this computer; "
                              "tcp:host:port: characterization/arm/d435_bridge.py's frames (the camera on Windows)"),
        DeclareLaunchArgument("depth_color", default_value="false", description="the D435's colour too, registered to "
                              "the depth (the arm's find; align costs CPU on a Pi)"),
        OpaqueFunction(function=build),
    ])
