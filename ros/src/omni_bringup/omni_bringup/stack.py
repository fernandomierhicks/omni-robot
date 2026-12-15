"""The launch files' common body (design.md 28): which nodes each step runs. Today every step runs against the MuJoCo
sim (omni_sim's bridge stands in for the robot's drivers); on the robot the same stack runs with the real drivers.

  sim           the bridge alone (wheel odometry publishes odom -> base_link), RViz, Foxglove, joystick teleop
  mapping       + robot_localization + scan prep + slam_toolbox mapping; drive it with the stick, then `omni.sh save-map`
  auto_map      the same, driven along v9's house tour on the sim's truth; saves the map when the tour ends, then exits
  localization  + slam_toolbox localization on maps/<map>; drive it with the stick
  navigation    localization + Nav2 (send goals from RViz's "2D Goal Pose" or Foxglove)
  robot         the whole robot at once for the operator console: EKF, scan prep, Nav2, and slam_toolbox run by the
                console (mapping, or localizing on maps/<map>), so Manual, Go To, Explore, Patrol, the SLAM tab and the
                Thrower tab switch at runtime; Catch too (catch:=true, the default): when the mode turns CATCH a
                thrower steps in front of the robot in the house (the bridge's house_catch), and the robot's catch
                code (catch_perception, catch_behavior) plays there. 'catch' is still the open field
  tour          localization, driven along v9's tour with v9's estimators in shadow; the scorer writes the result
  goals         navigation + nav_goals (doorways, rugs); writes the result
  arm           design.md 11: the arm robot (the SO-101 on its nose instead of the catch module) in the house with small
                things on the floor: everything 'robot' runs, the bridge also serving the arm's servo bus and cameras,
                and omni_arm's arm_node (the console's Tidy tab starts its tidy task)
  catch         v11 (design.md 30): the catch game. The catch bridge (field, thrower, cameras, the robot with its
                firmware) + the robot's catch code: mcu_link, catch_perception, catch_behavior, mode_manager (CATCH)
  catch_score   the same, no views, `tosses` throws; catch_scorer writes studies/results/<out>.json

v11, firmware (default true): the robot's C++ firmware runs in the loop (SIL) for every step but tour / auto_map
(they drive on the truth through the Python controller, as v10 scored them). Then mcu_link connects to its USB port
(TCP from the bridge) and publishes /odom, /imu and odom -> base_link, and mode_manager (TELEOP) forwards /cmd_vel.
firmware:=false is v10's bridge.

Arguments (name:=value): map (house), seed (0), rviz, foxglove, joy, viewer (MuJoCo's 3D window), console (the operator
console, http://localhost:8080) (true/false; defaults by step), web (true: the console's own page server; false when
omni_console's supervisor serves the page and starts the steps: omni.sh console), fast (the sim's firmware at 1 kHz and 2 ms lidar
batches: ~1.0x real time; off for the scored steps, which keep v10's published settings), flatness (deg; -1 = the A2M12 model's drawn tilt), rtf (real-time factor the bridge
paces to; 0 = flat out), slam_range (m), floor_filter / deskew (scan prep), out (result name), firmware; goals step: speed, heading,
spin_rate (the console's Go To settings), route (house | sprint: the hallway end to end); catch steps:
dist (m, 6.5), floor (flat | home), returns (true), tosses (catch_score: 24), kid (false: the speed mode starts at
medium, the adult profile at 2 m/s as before Dec 1; true: at slow, the kid profile), pass_game (false: two
throwers 2.5 m apart taking turns, the robot returning each ball to the other one). person (false; house steps): a
person walking ahead of the robot, for the console's Follow / Tag. mcu_port (5761): the sim's
firmware USB port on localhost TCP; another value lets a second run go alongside (with its own ROS_DOMAIN_ID).
timing (ideal | real) and sync_gpio (none | hte | irq), house steps with the firmware (design.md 10): the MCU's clock
drifts and its CAN replies arrive as on the real bus; the robot computer stamps the firmware's 1 Hz SYNC_OUT on a modelled
GPIO and mcu_link maps the MCU's clock from those pulses (/mcu/clock says how well). tags (false; house steps):
AprilTags on the walls, the camera's detections simulated by the bridge, omni_slam's tag_slam alongside slam_toolbox
(/tag_slam/*, /localization/health: the console slows with it). loc_monitor (true; robot / arm steps with Nav2, Nov 28):
omni_slam's loc_monitor: /localization/health from the scan against the saved map (no tags), /doors/state, global
relocalization when lost (/initialpose); off with tags (tag_slam owns the health then); false reproduces earlier runs. arm step: objects (toys | clutter | colours: the AI's
find scene, ai_robot_architecture.md 5.2), n_objects (6),
servo_port (5763: the arm's servo bus on localhost TCP), arm_model (simple, every earlier result | detailed: the
detailed arm under emulated STS3215s, design.md 4.5, its truth drawn from seed; the arm load calibration's sim), arm_camera
(d435, the default and the arm robot's camera: the
RealSense D435 on the deck's nose gives the tidy's depth and Nav2's depth layer, design.md 4.11 | stereo: the parked
catch robot's pair, for reproducing earlier arm runs), depth_layer (height: the default since Nov 25, omni_arm's
fused height map, its drops and speed limits | raw: the default before, RAW_LAYER | floor: Nov 5's per-frame grid | off), front_cam (none | imx662: the
proposed forward IMX662 on the nose, design.md 4.12, rendered by the bridge, and omni_perception's people node: people
from the lidar and the camera on /people, which the console's Follow then uses). robot (house steps): drawn (the interactive steps: the
robot as cad/v7 draws it, robot_export.drawn_params: the CAD's masses, its scan plane and lidar shadows; lidar_mask:=false
drops the shadows) | v7 (the scored steps tour / auto_map / goals, as published). catch (robot step, true): the catch game in the house.
terrain (false; house steps, design.md 16): a terrain course in the kitchen's east end (square steps, triangular bumps).
props (false; house steps): the house furnished (simulation/v11 sil/house_props.py: furniture, signs, pictures, tag faces, a
person standing in the office) for the cameras and the lidar; no physics.
world (house; house steps, Nov 24): house (the v7 house above) | home (the real house from its permit drawings,
simulation/v11 sil/home.py: walls, doors, windows, fixtures, furniture; the den off limits, a no-go zone on maps/home);
map then defaults to home (maps/home.yaml: the drawings' own map, for localizer:=amcl; slam_toolbox's localization needs
a session mapped and saved as home). doors (home): its doors opened 0..1 over the defaults (inner open, outer shut),
e.g. doors:="front=1,bedroom 1=0". furniture (home, Nov 28): 0 its est furniture as drawn | N a seeded
rearrangement (home.furniture_layout), a house that no longer matches its map. terrain needs world house; props doesn't apply to the home (always furnished).
course (Nov 26): simulation/v11 sil/course.py, a compact made-up course that stresses Nav2 and Explore (a 16 m hall,
dead ends, a spiral, loops, a 24 in door, the home's ramp doorway); map then defaults to course.
The arm robot's arm: omni_cpp's arm_driver (the servo bus, joint states and TF at 50 Hz) beside omni_arm's arm_brain
(planning and the tidy, design.md 4.10). mcu_link, mode_manager, scan_prep, heading_node, catch_perception and
catch_behavior are omni_cpp's C++ (design.md 4.9; their Python twins were deleted Nov 7, 2026). nav_profile (default = full, pi on a Raspberry Pi | lean | pi): lean sets Nav2 and
slam_toolbox for a smaller computer (LEAN below), pi for a Pi 4 (PI below). catch_sleep (true): catch_perception and catch_behavior asleep
outside CATCH (they wake on /robot_mode; the catch steps start in CATCH). compose (true): Nav2's servers and omni_cpp's
heading_node in one component_container_isolated (nav2_container); all adds mcu_link, mode_manager and scan_prep;
false: a process each. side (both | sim | robot) and mcu_host / mcu_bind: the robot's computer in the loop: sim runs only the world (the
bridge, a step's scorer) with its MCU port open to the LAN, robot everything else, mcu_link on mcu_host:mcu_port
(ros/src/omni_bringup README; characterization/pi_camera/pi.sh robot). localizer (slam; localization, navigation, tour, goals): slam_toolbox's localization on
maps/<map>.posegraph | amcl: Nav2's AMCL (omni motion model) on maps/<map>.yaml, served by map_server (config/amcl.yaml).
"""

from __future__ import annotations

import math
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

from omni_bringup import maps_dir

PKG = "omni_bringup"
SIM_TIME = [True]            # clock:=wall sets it False (build()): the nodes run on the system clock
BOND_TIMEOUT = [4.0]         # Nav2's lifecycle bond, s (its default); a profile may set more (build(), PROFILE_EXTRAS)
SIM = "omni_sim"
DEFAULTS = {               # step: rviz, foxglove, joy, viewer, fast, console
    "sim": ("false", "true", "true", "true", "true", "true"),
    "mapping": ("false", "true", "true", "true", "true", "true"),
    "auto_map": ("false", "false", "false", "false", "false", "false"),
    "localization": ("false", "true", "true", "true", "true", "true"),
    "navigation": ("false", "true", "false", "true", "true", "true"),
    "robot": ("false", "true", "false", "true", "true", "true"),
    "arm": ("false", "true", "false", "true", "true", "true"),
    "tour": ("false", "false", "false", "false", "false", "false"),
    "goals": ("false", "false", "false", "false", "false", "false"),
    "catch": ("false", "true", "false", "true", "true", "true"),
    "catch_score": ("false", "false", "false", "false", "false", "false"),
}
CATCH_HOME_X = 3.5             # catch_world.HOME / AREA: the field the catch bridge builds (odom frame below)
CATCH_AREA = (12.0, 6.0)


def cfg(name: str) -> str:
    return os.path.join(get_package_share_directory(PKG), "config", name)


def robot_params() -> str:
    """config/robot.yaml: the robot nodes' tunable parameters (one section per node), loaded before each node's
    launch-specific values."""
    return cfg("robot.yaml")


def sim_speed(kid: bool) -> str:
    """The sim's speed mode at start (mode_manager speed_mode; the robot's is robot.yaml's slow): kid:=true slow (the kid
    profile), else medium (the adult profile at 2 m/s: the sim's driving before the speed modes, Dec 1)."""
    return "slow" if kid else "medium"


def rplidar_bins() -> int:
    """robot.yaml's rplidar bins: the sim's A2M8 publishes its turns as the robot's driver does."""
    import yaml
    return int(yaml.safe_load(open(robot_params()))["rplidar"]["ros__parameters"]["bins"])


def describe(kind: str) -> LaunchDescription:
    rv, fx, jy, vw, fa, co = DEFAULTS[kind]
    args = [DeclareLaunchArgument("map", default_value="house"), DeclareLaunchArgument("seed", default_value="0"),
            DeclareLaunchArgument("rviz", default_value=rv), DeclareLaunchArgument("foxglove", default_value=fx),
            DeclareLaunchArgument("joy", default_value=jy), DeclareLaunchArgument("viewer", default_value=vw),
            DeclareLaunchArgument("fast", default_value=fa), DeclareLaunchArgument("console", default_value=co),
            DeclareLaunchArgument("web", default_value="true"), DeclareLaunchArgument("person", default_value="false"),
            DeclareLaunchArgument("pass_game", default_value="false"),
            DeclareLaunchArgument("flatness", default_value="-1.0"),
            DeclareLaunchArgument("rtf", default_value="1.0"),
            DeclareLaunchArgument("slam_range", default_value="6.0"),
            DeclareLaunchArgument("floor_filter", default_value="true"),
            DeclareLaunchArgument("deskew", default_value="true"),
            DeclareLaunchArgument("firmware", default_value="true"),
            DeclareLaunchArgument("mcu_port", default_value="5761"),
            # the robot's computer in the loop (design.md 8, phase 1C step 2): side:=sim runs the bridge (the world and the
            # firmware in the loop) on the PC with its MCU port open to the LAN; side:=robot runs the robot's nodes on the
            # robot computer (a Pi), mcu_host:=<the PC> where mcu_link connects; both (default): one machine, as always
            DeclareLaunchArgument("side", default_value="both"),
            # clock: sim (the bridge publishes /clock at clock_period; the nodes run on sim time) | wall (no /clock: the
            # bridge stamps with the system time at rtf 1 and the nodes run on it, like the real robot; both computers
            # need synchronized clocks (chrony) when the sides run on two). clock_period: 0 = the step's default
            DeclareLaunchArgument("clock", default_value="sim"),
            # ghost (catch steps, on one computer): a real ball tracked by the Pi's camera head (pi.sh ghost, /ghost/track)
            # drives the simulated robot: the sim throws nothing and its own perception is off (omni_sim ghost_ball)
            DeclareLaunchArgument("ghost", default_value="false"),
            DeclareLaunchArgument("clock_period", default_value="0"),
            DeclareLaunchArgument("mcu_host", default_value="127.0.0.1"),
            DeclareLaunchArgument("mcu_bind", default_value=""),
            DeclareLaunchArgument("dist", default_value="6.5"),
            DeclareLaunchArgument("floor", default_value="flat"),
            DeclareLaunchArgument("returns", default_value="true"),
            DeclareLaunchArgument("tosses", default_value="24" if kind == "catch_score" else "0"),
            DeclareLaunchArgument("kid", default_value="false"),
            DeclareLaunchArgument("timing", default_value="ideal"),
            DeclareLaunchArgument("sync_gpio", default_value="none"),
            DeclareLaunchArgument("tags", default_value="false"),
            # Nov 28: omni_slam's loc_monitor (robot / arm steps with Nav2): the scan against the saved map as the
            # localization's health, the doors' states, relocalization when lost; false reproduces earlier runs
            DeclareLaunchArgument("loc_monitor", default_value="true"),
            DeclareLaunchArgument("objects", default_value="toys"),
            DeclareLaunchArgument("n_objects", default_value="6"),
            DeclareLaunchArgument("servo_port", default_value="5763"),
            # arm step (design.md 4.11): the depth camera, d435 (the RealSense on the nose: the tidy's looks and Nav2's
            # depth layer; the arm robot's only camera since Nov 5, Fernando) | stereo (the head's pair: the parked
            # catch robot's, kept to reproduce earlier arm runs)
            DeclareLaunchArgument("arm_camera", default_value="d435"),
            # the sim's arm (design.md 4.5): simple | detailed (motors, gearboxes, flex, heat, emulated STS3215s)
            DeclareLaunchArgument("arm_model", default_value="simple"),
            # the D435's layer in Nav2's costmaps (design.md 4.5, 4.11): height (the default since Nov 25: omni_arm's
            # height_map, fused over the frames, obstacles and drops to Nav2, ramps told from steps, speed by
            # certainty) | raw (the default before: the raw cloud in an ObstacleLayer, marking above 4 cm, RAW_LAYER;
            # it sees no toy under 4 cm and no drop) | floor (Nov 5's per-frame grid: false marks on raised floor
            # edges blocked goals) | off
            DeclareLaunchArgument("depth_layer", default_value="height"),
            # the sim's D435 depth errors (simulation/v11 sil/depth_noise.py): realistic (since Nov 5) | ideal (Nov 4's)
            DeclareLaunchArgument("d435_noise", default_value="realistic"),
            # the sim's D435 depth frames a second (the real camera streams 15-30). Dec 4: 10 (was 5, to save the sim's CPU):
            # navigation always runs the height map at 10 Hz, and at 5 a shoe set down on a full-map route was marked only
            # after the robot hit it at 1.8 m/s (simulation/v13 final)
            DeclareLaunchArgument("d435_hz", default_value="10.0"),
            # design.md 4.12 (proposal): none | imx662, the forward camera on the nose, and the people node with it
            DeclareLaunchArgument("front_cam", default_value="none"),
            # design.md 4.16 (proposal, Dec 14): object detection (omni_perception objects) on these cameras, comma-
            # separated (DETECT_CAMS: d435, front, usb, vio) | none | auto (the arm step: the D435, and the forward
            # camera with front_cam; none on a Pi). detect_backend: auto (the PC's GPU when its detect_server is
            # connected, else the robot's CPU) | pc | robot; detect_rate: frames searched a second
            DeclareLaunchArgument("detect", default_value="auto"),
            DeclareLaunchArgument("detect_backend", default_value="auto"),
            DeclareLaunchArgument("detect_rate", default_value="5.0"),
            # design.md 4.15 (proposal, Dec 10): vio:=true (arm step) gives the robot the forward stereo pair and its
            # 400 Hz IMU (simulation/v11 sil/vio_cam.py) and runs OpenVINS under omni_vio's vio_monitor, its velocity
            # fused into the EKF while healthy. Off by default: no cameras or robot computer for it yet. vio_hz: the
            # pair's frame rate; vio_imu: camera (the pair's own IMU) | bno085 (/imu); textures: auto (on with vio) |
            # true | false, the home world's procedural textures (VIO needs texture; untextured walls starve it)
            DeclareLaunchArgument("vio", default_value="false"),
            DeclareLaunchArgument("vio_hz", default_value="20.0"),
            DeclareLaunchArgument("vio_imu", default_value="camera"),
            DeclareLaunchArgument("textures", default_value="auto"),
            DeclareLaunchArgument("robot", default_value="v7" if kind in ("tour", "auto_map", "goals") else "drawn"),
            DeclareLaunchArgument("catch", default_value="true" if kind == "robot" else "false"),
            # the Launcher's live world (simulation/v11 sil/sim_world.py) in the robot and arm steps: clutter off |
            # toys | all (default: toys for the arm robot, off for the other), the house's thrower on / off
            DeclareLaunchArgument("clutter", default_value="toys" if kind == "arm" else "off"),
            DeclareLaunchArgument("thrower", default_value="true"),
            # design.md 16: square steps and triangular bumps in the kitchen's east end (house.TERRAIN_COURSE)
            DeclareLaunchArgument("terrain", default_value="false"),
            DeclareLaunchArgument("props", default_value="false"),
            # Nov 24: house | home (the real house, simulation/v11 sil/home.py); the home's doors, "name=0..1,..."
            DeclareLaunchArgument("world", default_value="house"),
            DeclareLaunchArgument("doors", default_value=""),
            # Nov 28 (localization study): the home's est furniture, 0 as drawn | N a seeded rearrangement
            # (home.furniture_layout: pieces shifted or taken away, chairs added)
            DeclareLaunchArgument("furniture", default_value="0"),
            DeclareLaunchArgument("lidar_mask", default_value="true"),
            # the sim's lidar (design.md 2, 4.6): a2m8 (the robot's since Nov 16) | a2m12 (earlier runs); the A2M8's
            # mode (stability, its default | boost | express | standard) and stamps (clock: omni_cpp rplidar_node's, the
            # robot's, from the sample clock | sllidar: as sllidar_ros2 would, late by a delivery | true: each turn's
            # first sample's own time)
            DeclareLaunchArgument("lidar", default_value="a2m8"),
            DeclareLaunchArgument("lidar_mode", default_value="stability"),
            DeclareLaunchArgument("lidar_stamp", default_value="clock"),
            # the A2M8's bins a turn: "" = robot.yaml's (rplidar_node's) | 0 = one a sample (the runs before Nov 17) | n
            DeclareLaunchArgument("lidar_bins", default_value=""),
            # the A2M8 head's turn rate, Hz: "" = the bench's warm 12.5 at PWM 660 (exactly 320 samples a turn: each
            # turn's samples then sit at the same place in their bins, which the real head's ~327 never do)
            DeclareLaunchArgument("lidar_hz", default_value=""),
            # scan_prep's stamp re-timing (scan_time.ScanClock): "" = robot.yaml's (off) | true | false, and its fixed
            # latency (s; -1 = robot.yaml's)
            DeclareLaunchArgument("scan_refine", default_value=""),
            DeclareLaunchArgument("scan_latency", default_value="-1"),
            # goals step: the console's Go To settings (0 / "" = nav2.yaml's own)
            DeclareLaunchArgument("speed", default_value="0.0"),
            DeclareLaunchArgument("heading", default_value=""),
            DeclareLaunchArgument("spin_rate", default_value="120.0"),
            DeclareLaunchArgument("route", default_value="house"),      # goals step: house | sprint (nav_goals.py)
            DeclareLaunchArgument("nav_profile", default_value="default"),   # | full (= default: a PC, an Orin) | lean | pi (a Pi 4: 0.6 m/s, see PI; the default on a Pi)
            # the catch nodes asleep outside CATCH (design.md 4.9); false: awake in every mode, as before Oct 28
            DeclareLaunchArgument("catch_sleep", default_value="true"),
            # Nav2 in one process (design.md 4.9): true (Nav2 + heading_node) | all (+ omni_cpp's glue: ~0.06 cores less,
            # but a Nav2 crash would take the MCU link and mode_manager with it) | false (a process per server)
            DeclareLaunchArgument("compose", default_value="true"),
            # localization on a saved map (localization, navigation, tour, goals; design.md 4.9): slam_toolbox's
            # localization mode on the pose graph | amcl (Nav2's particle filter on the occupancy grid)
            DeclareLaunchArgument("localizer", default_value="slam"),
            # scaling the robot down for a smaller computer (a Pi 4 in the loop, rpi.md): face (false: no face_node),
            # ekf_hz (the EKF's rate, 0 = ekf.yaml's 100 Hz), arm_hz (arm_driver's cycle, 0 = its 50 Hz)
            DeclareLaunchArgument("face", default_value="true"),
            DeclareLaunchArgument("nav", default_value="true"),      # false: robot / arm steps without Nav2 and slam_toolbox
            DeclareLaunchArgument("ekf_hz", default_value="0"),
            DeclareLaunchArgument("arm_hz", default_value="0"),
            DeclareLaunchArgument("out", default_value={"tour": "ros_tour", "goals": "ros_nav_goals",
                                                        "catch_score": "ros_catch"}.get(kind, ""))]
    return LaunchDescription(args + [OpaqueFunction(function=lambda ctx: build(ctx, kind))])


# design.md 4.15 (proposal): VIO's velocity in the EKF, vx and vy (the yaw rate stays the wheels' and the IMU's), as
# vio_monitor's /vio/twist: published only while its health is OK, so the input times out when VIO isn't trusted
VIO_EKF = {"twist0": "/vio/twist",
           "twist0_config": [False, False, False, False, False, False, True, True, False,
                             False, False, False, False, False, False],
           "twist0_queue_size": 10, "twist0_rejection_threshold": 5.0}

# the robot's always-on nodes and the catch nodes are omni_cpp's (their Python twins were deleted Nov 7, 2026)
CPP = "omni_cpp"


def catch_nodes(a: dict, on, kind: str):
    """v11 (design.md 30): the catch game. The bridge is the world and the MCU; the rest is the robot's own code."""
    sim_t = {"use_sim_time": a["clock"] != "wall"}
    dist = float(a["dist"])
    score = kind == "catch_score"
    bridge = Node(package=SIM, executable="catch_bridge", name="catch_bridge", output="screen",
                  parameters=[{"dist": dist, "seed": 9000 + int(a["seed"]), "floor": a["floor"],
                               "port": int(a["mcu_port"]), "mcu_bind": mcu_bind(a), "ghost": on("ghost"),
                               "clock_mode": a["clock"], "clock_period": clock_period(a, 0.001), "returns": on("returns"), "tosses": int(a["tosses"]), "rtf": float(a["rtf"]),
                               "viewer": on("viewer"), "pass_game": on("pass_game")}])
    # the robot starts at home facing the thrower: its odom frame has the thrower dist m ahead and the field's centre
    # CATCH_HOME_X ahead (what a person detector and the map would give it)
    robot = [
        Node(package=CPP, executable="mcu_link", name="mcu_link", output="screen",
             parameters=[robot_params(), {"port": f"tcp:{a['mcu_host']}:{int(a['mcu_port'])}", "publish_tf": True, **sim_t}]),
        Node(package=CPP, executable="mode_manager", name="mode_manager", output="screen",
             parameters=[robot_params(), {"mode": "CATCH", "speed_mode": sim_speed(on("kid")), "arm": False, **sim_t}]),
        *([] if on("ghost") else [
            Node(package=CPP, executable="catch_perception", name="catch_perception", output="screen",
                 parameters=[robot_params(), {"source": "sparse", "arena_cx": CATCH_HOME_X, "arena_cy": 0.0, "arena_hx": CATCH_AREA[0] / 2,
                              "arena_hy": CATCH_AREA[1] / 2, **sim_t}])]),
        *([Node(package=SIM, executable="ghost_ball", name="ghost_ball", output="screen",
                parameters=[{"clock_mode": a["clock"], **sim_t}])] if on("ghost") else []),
        Node(package=CPP, executable="catch_behavior", name="catch_behavior", output="screen",
             parameters=[robot_params(), {"thrower_x": dist, "thrower_y": 0.0, "arena_cx": CATCH_HOME_X, "arena_cy": 0.0,
                          "arena_hx": CATCH_AREA[0] / 2, "arena_hy": CATCH_AREA[1] / 2, "return_throws": on("returns"),
                          "kid": on("kid"), "return_to": "other" if on("pass_game") else "thrower", **sim_t}]),
    ]
    acts = [bridge] + robot
    sim_side = [bridge]
    if score:
        acts.append(Node(package=SIM, executable="catch_scorer", name="catch_scorer", output="screen",
                         parameters=[{"out": a["out"], "label": f"dist {dist}, seed {a['seed']}, {a['floor']}", **sim_t}]))
        acts.append(RegisterEventHandler(OnProcessExit(target_action=bridge, on_exit=[EmitEvent(event=Shutdown())])))
        sim_side += acts[-2:]
    if on("foxglove"):
        acts.append(Node(package="foxglove_bridge", executable="foxglove_bridge", name="foxglove_bridge",
                         output="log", parameters=[{"port": 8765, "address": "0.0.0.0", **sim_t}]))
    if on("console"):
        acts += console_nodes(a, "/scan")
    return split_sides(a, acts, sim_side)


def mcu_bind(a: dict) -> str:
    """Where the bridge's MCU port listens: localhost, or every interface when the robot side is another computer."""
    return a["mcu_bind"] or ("0.0.0.0" if a["side"] == "sim" else "127.0.0.1")


def clock_period(a: dict, default: float) -> float:
    """The /clock period: the launch argument, or the step's default (1 ms with the firmware, 4 ms without; the arm
    step 4 ms since Nov 26)."""
    return float(a["clock_period"]) or default


# design.md 4.16 (proposal, Dec 14): the cameras the objects node can read: its topics (the image, depth registered to
# it or "", the image's camera_info) and its port's offset from OMNI_DETECT_PORT (9886) for the PC's detect_server
DETECT_CAMS = {
    "d435": ("/d435/color/image_raw", "/d435/depth/image_rect_raw", "/d435/depth/camera_info", 0),
    "front": ("/front_cam/image_raw", "", "/front_cam/camera_info", 1),
    "usb": ("/usb_cam/image_raw/compressed", "", "/usb_cam/camera_info", 2),        # the forward USB camera (later)
    "vio": ("/vio_cam/left/image_raw", "", "/vio_cam/left/camera_info", 3),          # the VIO pair's left (mono)
}


def detect_cams(spec: str, arm: bool, d435: bool, front: bool, vio: bool, profile: str) -> list:
    """detect:= -> the cameras to run the objects node on. auto: the arm step's D435 (and the forward camera with
    front_cam), nothing on a Pi (its stack saturates it, design.md 4.10) or outside the arm step."""
    spec = (spec or "none").strip().lower()
    if spec in ("none", "false", "off", ""):
        return []
    if spec == "auto":
        if not arm or profile == "pi":
            return []
        return [c for c, on in (("d435", d435), ("front", front)) if on]
    cams = [c.strip() for c in spec.split(",") if c.strip()]
    bad = [c for c in cams if c not in DETECT_CAMS]
    if bad:
        raise RuntimeError(f"detect: none, auto or cameras of {', '.join(DETECT_CAMS)}, not {', '.join(bad)}")
    return cams


def objects_nodes(cams: list, backend: str = "auto", rate: float = 5.0, extra: dict | None = None) -> list:
    """One omni_perception objects node per camera (objects_<camera>), each with its own port for the PC's GPU."""
    if backend not in ("auto", "pc", "robot"):
        raise RuntimeError(f"detect_backend: auto, pc or robot, not {backend!r}")
    base = int(os.environ.get("OMNI_DETECT_PORT", 9886))
    out = []
    for c in cams:
        img, depth, info, k = DETECT_CAMS[c]
        out.append(Node(package="omni_perception", executable="objects", name=f"objects_{c}", output="screen",
                        parameters=[robot_params(), {"camera": c, "image_topic": img, "depth_topic": depth,
                                                     "info_topic": info, "backend": backend, "rate": float(rate),
                                                     "port": base + k, **(extra or {})}]))
    return out


def split_sides(a: dict, acts: list, sim_side: list) -> list:
    """side:=both (default) every node on this machine; sim: only the world (the bridge, and a step's scorer);
    robot: everything else, for the robot computer (mcu_host:=<the PC>). Design.md 8, phase 1C step 2."""
    side = a["side"]
    if side == "both":
        return acts
    if side not in ("sim", "robot"):
        raise RuntimeError(f"side: both, sim or robot, not {side!r}")
    keep = [x for x in acts if (x in sim_side) == (side == "sim")]
    return keep


def console_nodes(a: dict, scan: str, slam: tuple | None = None, fw: bool = True):
    """The operator console (omni_console): http://localhost:8080. rosbridge carries the page's topics and its one
    command service, rosapi lists nodes and topics for its ROS tab, the mission node switches modes (and runs
    slam_toolbox when given its parameter files: slam = (mapping, localization template)), web_video_server streams
    camera topics as MJPEG on 8081 (if installed). None of them runs on sim time: that would subscribe each to the
    sim's 1 kHz /clock (in Python: ~60% of a core for the mission node alone). They need no stamps of their own (TF
    lookups take the latest, Nav2 goals carry none); slam_toolbox, their child, does run on sim time."""
    mission = {"map": a["map"], "places_dir": str(maps_dir()), "scan_topic": scan,
               "log_source": "sim",                          # session logs say the sim stood in for the robot
               # its Nav2-bypass driving: the mode manager's manual input, or /cmd_vel itself without the firmware
               "cmd_vel_topic": "/cmd_vel/manual" if fw else "/cmd_vel"}
    if os.environ.get("OMNI_STATE_DIR"):                     # a parallel test run: its own settings, logs, slam log
        mission["state_dir"] = os.environ["OMNI_STATE_DIR"]
    # a study's speed (nav_profile studyX); no profile caps navigation since Dec 5: the speed mode is the one limit
    if a["nav_profile"].startswith("study"):          # the console's Go To / Patrol ask for the study's speed
        import re
        mission["speed_cap"] = float(re.match(r"study(\d+(?:\.\d+)?)", a["nav_profile"]).group(1))
    if slam:
        mission.update(slam_mapping_params=slam[0], slam_localization_params=slam[1], slam_sim_time=SIM_TIME[0],
                       slam_start="localization")
    # OMNI_ROSBRIDGE_PORT / OMNI_VIDEO_PORT: a second stack beside Fernando's (AGENTS.md); omni_mcp reads the same names
    nodes = [
        Node(package="rosbridge_server", executable="rosbridge_websocket", name="rosbridge_websocket", output="log",
             parameters=[{"port": int(os.environ.get("OMNI_ROSBRIDGE_PORT", 9090)), "address": ""}]),
        Node(package="rosapi", executable="rosapi_node", name="rosapi", output="log"),
        Node(package="omni_console", executable="mission_node", name="omni_console", output="screen",
             parameters=[robot_params(), mission]),
        # the cameras' small previews for the Vision tab (idle while nobody watches; no camera topics in the sim yet)
        Node(package="omni_perception", executable="image_preview", name="image_preview", output="log",
             parameters=[robot_params(), {"inputs": ["/cam/left/image_raw", "/cam/right/image_raw"]}]),
    ]
    if a.get("face", "true").lower() in ("1", "true", "yes"):
        # the robot's face and voice (omni_face): in the sim its window opens on Windows, with sound
        nodes.append(Node(package="omni_face", executable="face_node", name="omni_face", output="screen",
                          parameters=[robot_params(), {"bind": "0.0.0.0", "start_display": "auto"}]))
    if a["web"].lower() in ("1", "true", "yes"):     # web:=false when the supervisor serves the page (omni.sh console)
        # OMNI_WEB_PORT: a second stack beside Fernando's (AGENTS.md), with OMNI_ROSBRIDGE_PORT for the page to reach
        nodes.append(Node(package="omni_console", executable="console_web", name="console_web", output="screen",
                          parameters=[{"port": int(os.environ.get("OMNI_WEB_PORT", 8080)),
                                       "rosbridge_port": int(os.environ.get("OMNI_ROSBRIDGE_PORT", 9090))}]))
    try:
        get_package_share_directory("web_video_server")
        nodes.append(Node(package="web_video_server", executable="web_video_server", name="web_video_server",
                          output="log", parameters=[{"port": int(os.environ.get("OMNI_VIDEO_PORT", 8081)),
                                                     "address": "0.0.0.0"}]))
    except Exception:                                # not installed: the Vision tab says so
        pass
    return nodes


def build(ctx, kind: str):
    a = {k: ctx.launch_configurations[k] for k in ("map", "seed", "rviz", "foxglove", "joy", "viewer", "fast", "flatness",
                                                   "console", "rtf", "out", "slam_range", "floor_filter", "deskew", "firmware",
                                                   "dist", "floor", "returns", "tosses", "kid", "mcu_port", "web",
                                                   "person", "pass_game", "timing", "sync_gpio", "tags", "loc_monitor", "objects",
                                                   "n_objects", "servo_port", "arm_camera", "arm_model", "robot", "catch", "lidar_mask", "clutter",
                                                   "thrower", "speed", "heading", "spin_rate", "route", "terrain", "props",
                                                   "nav_profile", "catch_sleep", "compose",
                                                   "localizer", "side", "mcu_host", "mcu_bind", "clock", "clock_period", "ghost",
                                                   "face", "ekf_hz", "arm_hz", "nav", "depth_layer", "d435_noise", "front_cam",
                                                   "lidar", "lidar_mode", "lidar_stamp", "lidar_bins", "lidar_hz", "scan_refine",
                                                   "scan_latency", "world", "doors", "d435_hz",
                                                   "furniture", "vio", "vio_hz", "vio_imu", "textures", "detect",
                                                   "detect_backend", "detect_rate")}
    on = lambda k: a[k].lower() in ("1", "true", "yes")          # noqa: E731
    if a["world"] not in ("house", "home", "course"):
        raise RuntimeError(f"world: house, home or course, not {a['world']!r}")
    if a["world"] in ("home", "course") and a["map"] == "house":  # the world's own map unless another is named
        a["map"] = a["world"]
    a["nav_profile"] = resolved_profile(a["nav_profile"], a["side"])
    if a["clock"] not in ("sim", "wall"):
        raise RuntimeError(f"clock: sim or wall, not {a['clock']!r}")
    SIM_TIME[0] = a["clock"] != "wall"
    if kind in ("catch", "catch_score"):
        return catch_nodes(a, on, kind)
    sim_t = {"use_sim_time": a["clock"] != "wall"}
    acts = []
    tour = kind in ("tour", "auto_map")
    ekf = kind != "sim"
    if a["nav_profile"] not in PROFILES and not a["nav_profile"].startswith("study"):
        raise RuntimeError(f"nav_profile: one of {', '.join(PROFILES)}, not {a['nav_profile']!r}")
    # the EKF's rate: ekf_hz if given, else the profile's, else ekf.yaml's 100 Hz
    ekf_hz = float(a["ekf_hz"]) or PROFILE_EXTRAS.get(a["nav_profile"], {}).get("ekf_hz", 0.0)
    BOND_TIMEOUT[0] = PROFILE_EXTRAS.get(a["nav_profile"], {}).get("bond_timeout", 4.0)
    arm = kind == "arm"
    robot = kind in ("robot", "arm")
    fast = on("fast")
    fw = (on("firmware") or arm) and not tour
    if a["arm_camera"] not in ("stereo", "d435"):
        raise RuntimeError(f"arm_camera: stereo or d435, not {a['arm_camera']!r}")
    d435 = arm and a["arm_camera"] == "d435"
    if a["depth_layer"] not in DEPTH_LAYERS:
        raise RuntimeError(f"depth_layer: {', '.join(DEPTH_LAYERS)}, not {a['depth_layer']!r}")
    if a["front_cam"] not in ("none", "imx662"):
        raise RuntimeError(f"front_cam: none or imx662, not {a['front_cam']!r}")
    front = arm and a["front_cam"] == "imx662"
    vio = arm and on("vio")
    if on("vio") and not arm:
        raise RuntimeError("vio:=true needs the arm step (the pair is the arm robot's, next to its D435)")
    if a["vio_imu"] not in ("camera", "bno085"):
        raise RuntimeError(f"vio_imu: camera or bno085, not {a['vio_imu']!r}")
    if a["textures"] not in ("auto", "true", "false"):
        raise RuntimeError(f"textures: auto, true or false, not {a['textures']!r}")
    detect = detect_cams(a["detect"], arm, d435, front, vio, a["nav_profile"])
    arm_kw = dict(payload="arm", objects=a["objects"], n_objects=int(a["n_objects"]),
                  servo_port=int(a["servo_port"]), arm_camera=a["arm_camera"], arm_model=a["arm_model"],
                  front_cam=a["front_cam"] if arm else "none", d435_hz=float(a["d435_hz"]),
                  vio=vio, vio_hz=float(a["vio_hz"]), textures=a["textures"]) if arm else {}
    if "d435" in detect:                   # the D435's colour while the objects node reads it (2 Hz: an AI's snapshot)
        arm_kw["color_hz"] = max(2.0, float(a["detect_rate"]))
    if "front" in detect:
        arm_kw["front_hz"] = max(5.0, float(a["detect_rate"]))
    acts.append(Node(package=SIM, executable="bridge", name="mujoco_bridge", output="screen",
                     additional_env={"MUJOCO_GL": "egl"} if arm else None,       # the arm's cameras render in WSL
                     parameters=[{"mode": "tour" if tour else "cmd_vel", "seed": int(a["seed"]),
                                  "publish_odom_tf": not ekf, "shadow": kind == "tour",
                                  "lidar_flatness_deg": float(a["flatness"]), "real_time_factor": float(a["rtf"]),
                                  "viewer": on("viewer"), "markers": on("foxglove") or on("rviz"),
                                  "fw_div": 2 if fast else 1, "hook_div": 4 if fast else 1,
                                  "lidar_cast_dt": 0.002 if fast else 0.001, "firmware": fw,
                                  # the arm step 4 ms (Nov 26): /clock at 1 kHz woke ~25 readers, most Python nodes,
                                  # a thousand times a sim second and held the full stack to 0.82x real time (1.0x
                                  # at 4 ms); the MCU clock's fit then 240-290 us rms (stamps <= ~0.35 ms off). The
                                  # robot step keeps 1 ms (the catch game's timing); clock_period:=0.001 brings it back
                                  "clock_period": clock_period(a, 0.004 if arm else (0.001 if fw else 0.004)),
                                  "port": int(a["mcu_port"]),
                                  "mcu_bind": mcu_bind(a), "clock_mode": a["clock"],
                                  "person": on("person"), "timing": a["timing"], "sync_gpio": a["sync_gpio"],
                                  "tags": on("tags"), "base": a["robot"], "lidar_mask": on("lidar_mask"),
                                  "catch": on("catch") and fw and not arm, "catch_dist": float(a["dist"]),
                                  "catch_returns": on("returns"), "live_world": robot, "clutter": a["clutter"],
                                  "thrower": on("thrower"), "terrain": on("terrain"), "props": on("props"),
                                  "world": a["world"], "doors": a["doors"], "furniture": int(a["furniture"]),
                                  # OMNI_CONTROL_PORT: a second stack beside Fernando's (AGENTS.md), as rosbridge's
                                  "control_port": int(os.environ.get("OMNI_CONTROL_PORT", 9873)) if robot else 0,
                                  "d435_noise": a["d435_noise"],
                                  "lidar": a["lidar"], "lidar_mode": a["lidar_mode"], "lidar_stamp": a["lidar_stamp"],
                                  "lidar_bins": int(a["lidar_bins"]) if a["lidar_bins"] else rplidar_bins(),
                                  "lidar_hz": float(a["lidar_hz"]) if a["lidar_hz"] else 0.0,
                                  **arm_kw}]))
    sim_side = [acts[-1]]                                          # what side:=sim keeps (stack.split_sides)
    if arm:
        # design.md 11: the arm's own code, on the sim's servo bus (the bus board's USB port on the robot)
        arm_port = f"tcp:{a['mcu_host']}:{int(a['servo_port'])}"
        arm_cfg = "d435" if d435 else ""
        # the C++ driver owns the bus at 50 Hz; arm_hz only when asked (the pi profile's 20 Hz was the deleted Python
        # arm_node's executor's)
        # design.md 4.5: the arm load calibration's model (written by arm_brain's cal_load, reread by the driver)
        load_json = os.path.join(os.path.expanduser(os.environ.get("OMNI_STATE_DIR", "~/.omni")), "arm_load_model.json")
        acts.append(Node(package=CPP, executable="arm_driver", name="arm_driver", output="screen",
                         parameters=[robot_params(), {"port": arm_port, "config": arm_cfg, "load_calibration": load_json,
                                                      **sim_t,
                                      **({"rate": float(a["arm_hz"])} if float(a["arm_hz"]) > 0 else {})}]))
        acts.append(Node(package="omni_arm", executable="arm_brain", name="arm_node", output="screen",
                         parameters=[robot_params(), {"odom_topic": "/odom", "config": arm_cfg,
                                                      "load_model_path": load_json, **sim_t}]))
        if d435:                                                   # Goalie's ball: asleep until /goalie/enable
            acts.append(Node(package="omni_arm", executable="ball_track", name="ball_track", output="screen",
                             parameters=[robot_params(), {"config": arm_cfg, **sim_t}]))
        if d435 and a["depth_layer"] == "floor" and a["nav"].lower() in ("1", "true", "yes"):
            # design.md 4.5: the D435's floor for Nav2's depth layer (FLOOR_LAYER)
            acts.append(Node(package="omni_arm", executable="floor_obstacles", name="floor_obstacles", output="screen",
                             parameters=[robot_params(), {"config": arm_cfg, **sim_t}]))
    # compose (design.md 4.9): true puts Nav2 and heading_node into one process, all adds omni_cpp's glue nodes
    comps, nav_yaml = [], None
    glue_comp = a["compose"] == "all"

    def glue_node(exe: str, plugin: str, params: dict):
        if glue_comp:
            comps.append(ComposableNode(package=CPP, plugin=plugin, name=exe, parameters=[robot_params(), params]))
        else:
            acts.append(Node(package=CPP, executable=exe, name=exe, output="screen", parameters=[robot_params(), params]))

    if fw:
        # the robot's own MCU link and mode manager: /odom, /imu and odom -> base_link from the firmware (the EKF
        # takes the TF over when it runs), /cmd_vel to the firmware
        sync = {"sync_source": "topic"} if a["sync_gpio"] != "none" else {}
        glue_node("mcu_link", "omni::McuLink",
                  {"port": f"tcp:{a['mcu_host']}:{int(a['mcu_port'])}", "publish_tf": not ekf, **sync, **sim_t})
        # arm: a missing or stale /arm/out caps the base as if the arm were out (only the arm robot has one)
        # (its caps from the same robot_arm*.json as the arm)
        glue_node("mode_manager", "omni::ModeManager", {"mode": "TELEOP", "speed_mode": sim_speed(on("kid")), "arm": arm,
                                                        **({"config": "d435" if d435 else ""} if arm else {}), **sim_t})
        if on("catch") and not arm:
            # the catch game in the house: the robot's catch code on the bridge's camera frames; the field comes on
            # /catch/setup when the mode turns CATCH (the parameters are the open field's, until then)
            # asleep outside CATCH (catch_sleep): they wake on /robot_mode
            acts.append(Node(package=CPP, executable="catch_perception", name="catch_perception",
                             output="screen", parameters=[robot_params(), {"source": "sparse", "sleep": on("catch_sleep"), **sim_t}]))
            acts.append(Node(package=CPP, executable="catch_behavior", name="catch_behavior",
                             output="screen", parameters=[robot_params(), {"return_throws": on("returns"), "kid": on("kid"),
                                                           "sleep": on("catch_sleep"), **sim_t}]))
    if ekf:
        acts.append(Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node", output="log",
                         parameters=[cfg("ekf.yaml"), sim_t,
                                     *([{"frequency": ekf_hz}] if ekf_hz > 0 else []),
                                     *([VIO_EKF] if vio else [])]))
    if vio:
        # design.md 4.15: OpenVINS on the pair + IMU, started, watched and gated by vio_monitor (/vio/status,
        # /vio/twist into the EKF above while healthy, /vio/path for the Map); the track image's preview for the page
        acts.append(Node(package="omni_vio", executable="vio_monitor", name="vio_monitor", output="screen",
                         parameters=[robot_params(), {"imu": a["vio_imu"], **sim_t}]))
        acts.append(Node(package="omni_perception", executable="image_preview", name="vio_preview", output="log",
                         parameters=[robot_params(), {"inputs": ["/ov_msckf/trackhist"], "width": 640}]))
        # the VIO page's frames and annotations (/vio/view/*), working only while the page watches
        acts.append(Node(package="omni_vio", executable="vio_view", name="vio_view", output="log",
                         parameters=[robot_params(), {"imu": a["vio_imu"], **sim_t}]))
    slam_launch = os.path.join(get_package_share_directory("slam_toolbox"), "launch")
    prep = (on("floor_filter") or on("deskew")) and kind != "sim"
    scan = "/scan_filtered" if prep else "/scan"
    if prep:
        refine = {}
        if a["scan_refine"]:
            refine["refine_stamps"] = on("scan_refine")
        if float(a["scan_latency"]) >= 0:
            refine["latency"] = float(a["scan_latency"])
        if a["lidar"].lower() == "a2m12":                      # it turns counter-clockwise: its array runs with time
            refine["time_order"] = 1
        glue_node("scan_prep", "omni::ScanPrep",
                  {"floor": on("floor_filter"), "deskew": on("deskew"), **refine, **sim_t})
    # design.md 4.16 (proposal): what each camera sees by name (/objects/<camera>; the console's Objects page, the AI)
    acts += objects_nodes(detect, a["detect_backend"], float(a["detect_rate"]), sim_t)
    if front:
        # design.md 4.12: people from the lidar and the forward camera (/people; the console's Follow uses it)
        acts.append(Node(package="omni_perception", executable="people", name="people", output="screen",
                         parameters=[robot_params(), {"image_topic": "/front_cam/image_raw", "scan_topic": scan,
                                                      **sim_t}]))

    def slam_yaml(name, extra=""):
        return slam_params(name, scan, float(a["slam_range"]), a["nav_profile"], extra)

    def slam_up():
        # slam_toolbox's launch files send one configure through launch_ros and never retry: lost under load, the node
        # stays unconfigured (Nov 16-17). Started with autostart:=false, lifecycle_up drives it to active instead.
        acts.append(Node(package=PKG, executable="lifecycle_up", name="lifecycle_up_slam_toolbox", output="screen",
                         arguments=["slam_toolbox"]))

    if kind in ("mapping", "auto_map"):
        acts.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam_launch, "online_async_launch.py")),
            launch_arguments={"slam_params_file": slam_yaml("slam_mapping.yaml"), "use_sim_time": str(SIM_TIME[0]).lower(),
                              "autostart": "false"}.items()))
        slam_up()
    if a["localizer"] not in ("slam", "amcl"):
        raise RuntimeError(f"localizer: slam or amcl, not {a['localizer']!r}")
    nav_on = a["nav"].lower() in ("1", "true", "yes")             # nav:=false: no Nav2, no SLAM (a small computer's tiers)
    amcl = a["localizer"] == "amcl"
    if amcl and (kind in ("localization", "navigation", "tour", "goals") or (robot and nav_on)):
        # design.md 4.9: AMCL on the occupancy grid saved with the pose graph (the same map frame), map_server serving it;
        # in the robot and arm steps the console then runs no slam_toolbox (no Explore, no map switching)
        base = str(maps_dir() / a["map"])
        if not os.path.exists(base + ".yaml"):
            raise RuntimeError(f"no occupancy map at {base}.yaml: run `omni.sh map` + `save-map` or `auto-map`")
        src = open(cfg("amcl.yaml")).read().replace("    laser_max_range: 12.0", f"    laser_max_range: {float(a['slam_range'])}")
        src = profiled(src, "amcl.yaml", a["nav_profile"])
        amcl_yaml = tmp_yaml(src.replace("scan_topic: /scan", f"scan_topic: {scan}"), "amcl.yaml")
        st = {"use_sim_time": SIM_TIME[0]}                         # amcl.yaml says true; clock:=wall runs on the system's
        acts.append(Node(package="nav2_map_server", executable="map_server", name="map_server", output="log",
                         parameters=[amcl_yaml, {"yaml_filename": base + ".yaml"}, st]))
        acts.append(Node(package="nav2_amcl", executable="amcl", name="amcl", output="log", parameters=[amcl_yaml, st]))
        acts.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                         name="lifecycle_manager_localization", output="log",
                         parameters=[amcl_yaml, st, {"bond_timeout": BOND_TIMEOUT[0]}]))
    elif kind in ("localization", "navigation", "tour", "goals"):
        base = str(maps_dir() / a["map"])
        if not os.path.exists(base + ".posegraph"):
            raise RuntimeError(f"no serialized map at {base}.posegraph: run `omni.sh map` + `save-map` or `auto-map`")
        extra = f"\n    map_file_name: {base}\n    map_start_pose: [0.0, 0.0, 0.0]\n"
        acts.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam_launch, "localization_launch.py")),
            launch_arguments={"slam_params_file": slam_yaml("slam_localization.yaml", extra),
                              "use_sim_time": str(SIM_TIME[0]).lower(), "autostart": "false"}.items()))
        slam_up()
    if kind in ("navigation", "goals", "robot", "arm") and nav_on:
        nav = nav2_text(scan, a["nav_profile"], a["depth_layer"] if d435 and a["depth_layer"] != "off" else None)
        nav_yaml = tmp_yaml(nav, "nav2.yaml")
        if d435 and a["depth_layer"] == "height":
            # design.md 4.5: the D435's fused height map for Nav2 and the speed limit (DEPTH_LAYERS)
            acts.append(Node(package="omni_arm", executable="height_map", name="height_map", output="screen",
                             parameters=[robot_params(), {"config": "d435", "vx_max": vx_max(nav), "scan_topic": scan,
                                                          **PROFILE_EXTRAS.get(a["nav_profile"], {}).get("height_map", {}),
                                                          **sim_t}]))
        if a["compose"] in ("true", "all"):
            comps += nav2_components(nav_yaml)
        else:
            acts += nav2_nodes(nav_yaml)
    if comps:
        acts.append(composed(nav_yaml, comps))
    if on("tags") and not tour:
        # design.md 10: AprilTags on the house's walls (the bridge simulates the camera's detections) as landmarks,
        # next to slam_toolbox (it keeps map -> odom); the localization health for the console
        # one map -> odom publisher only (REP-105): slam_toolbox's wherever it runs, tag_slam's only without it
        slam_running = kind in ("mapping", "localization", "navigation", "robot", "arm", "goals")
        # the D435 arm robot sees the tags with the D435's colour camera (design.md 4.11; the bridge's tag camera)
        tag_cam = dict(camera_frame="d435_color_optical_frame", fovy_deg=42.0, width=1280, height=720) if d435 else {}
        acts.append(Node(package="omni_slam", executable="tag_slam", name="tag_slam", output="screen",
                         parameters=[robot_params(), {"map": a["map"], "odom_topic": "/odometry/filtered" if ekf else "/odom",
                                      "lidar": slam_running, "publish_map_odom": not slam_running, **tag_cam,
                                      **sim_t}]))
    if robot and nav_on and on("loc_monitor") and not on("tags"):
        # Nov 28: the robot checks its pose against the saved map (/localization/health; tag_slam publishes it when
        # tags run), tracks the house's doors (/doors/state) and relocalizes when lost (/initialpose)
        acts.append(Node(package="omni_slam", executable="loc_monitor", name="loc_monitor", output="screen",
                         parameters=[robot_params(), {"scan_topic": scan, **sim_t}]))
    if on("rviz"):
        acts.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
                         arguments=["-d", cfg("omni.rviz")], parameters=[sim_t]))
    if on("foxglove"):
        acts.append(Node(package="foxglove_bridge", executable="foxglove_bridge", name="foxglove_bridge",
                         output="log", parameters=[{"port": 8765, "address": "0.0.0.0", **sim_t}]))
    if on("console") or robot:
        # Dec 5: this computer's load and modules (/omni/hosts) for the console's status bar (wall clock: no sim time)
        acts.append(Node(package="omni_console", executable="host_agent", name="host_agent", output="log",
                         parameters=[robot_params()]))
        acts += console_nodes(a, scan, (slam_yaml("slam_mapping.yaml"), slam_yaml("slam_localization.yaml"))
                              if robot and nav_on and not amcl else None, fw=fw)
    if on("joy"):
        acts.append(Node(package=SIM, executable="joy_relay", name="joy_relay", output="screen"))
        # the stick on its own topic: the mode manager gives it the top priority (a person at the stick wins); with
        # firmware:=false (v10's bridge, no mode manager) straight to /cmd_vel as before
        acts.append(Node(package="teleop_twist_joy", executable="teleop_node", name="teleop_twist_joy_node",
                         output="log", parameters=[cfg("teleop_extreme3d.yaml")],
                         remappings=[("cmd_vel", "/cmd_vel/joy")] if fw else []))
    # steps that end by themselves: when their last node exits, shut the launch down
    end = None
    if kind == "auto_map":
        end = Node(package=PKG, executable="save_map", name="map_saver_omni", output="screen",
                   parameters=[{"name": a["map"], "wait_for_done": True, **sim_t}])
    elif kind == "tour":
        end = Node(package=SIM, executable="scorer", name="loc_scorer", output="screen",
                   parameters=[{"out": a["out"], "label": f"seed {a['seed']}", "map": a["map"], **sim_t}])
    elif kind == "goals":
        end = Node(package=SIM, executable="nav_goals", name="nav_goals", output="screen",
                   parameters=[{"out": a["out"], "speed": float(a["speed"]), "spin_rate": float(a["spin_rate"]),
                                "route": a["route"],
                                **({"heading": a["heading"]} if a["heading"] else {}), **sim_t}])
    if end is not None:
        acts.append(end)
        acts.append(RegisterEventHandler(OnProcessExit(target_action=end, on_exit=[EmitEvent(event=Shutdown())])))
        if kind in ("tour", "goals"):                              # the scorers drive the test: they stay with the world
            sim_side += acts[-2:]
    return split_sides(a, acts, sim_side)


# nav_profile:=lean (design.md 4.9): Nav2 and slam_toolbox set for a smaller computer. MPPI half the samples (the
# full profile's 1.5 s horizon since Nov 26; lean had cut 2.8 s to 2.0) and a local costmap of 9 m; the behavior tree ticked at 50 Hz; slam_toolbox corrects
# every 0.2 s / 0.2 m instead of 0.1. Each line must still be in the config: a changed config fails loudly here.
LEAN = {
    "nav2.yaml": [("    bt_loop_duration: 10\n", "    bt_loop_duration: 20\n"),
                  ("      batch_size: 2000\n", "      batch_size: 1000\n"),
                  ("      prune_distance: 6.0 ", "      prune_distance: 4.5 "),
                  ("      width: 12 ", "      width: 9 "),
                  ("      height: 12\n", "      height: 9\n")],
    "slam_localization.yaml": [("    minimum_time_interval: 0.1 ", "    minimum_time_interval: 0.2 "),
                               ("    minimum_travel_distance: 0.1 ", "    minimum_travel_distance: 0.2 "),
                               ("    minimum_travel_heading: 0.1 ", "    minimum_travel_heading: 0.2 ")],
}


# nav_profile:=pi (Oct 31, design.md 4.10 / rpi.md; reshaped Nov 2 after runs P1-P4, C3-C7): navigation for a Pi 4
# class computer (4 slow cores), slow but working. It trades speed and reach for CPU:
#   speed    0.6 m/s in MPPI's and the velocity smoother's YAML: slam's corrections per second, the horizon, the local
#            costmap and the tolerated latency all shrink with it. Since Dec 5 (Fernando: the speed mode is the one
#            global limit) the console no longer caps a goal at 0.6: each goal sets the smoother and the follower to its
#            own speed under the speed mode (Dec 5, AI Go To at 1-1.9 m/s held on the Pi; the height map's 2 Hz is thin
#            above 0.6 m/s)
#   control  MPPI 400 samples x 24 steps of 0.1 s at 10 Hz (the model step equals the controller period), the
#            smoother at 10 Hz, the tree at 20 Hz, replanning rate 5 Hz
#   maps     local costmap 5 m at 0.075 m (about 4,400 cells against 32,000 in the default), updated at 2 Hz, the lidar's
#            marking out to 2.8 m; the global costmap at 1 Hz as in full (at 0.5 Hz the planner timed out waiting for
#            it, and the controller for the 2 Hz local one: costmap_update_timeout 3 s / 1 s; C7's "Nav2 gave up")
#   slam     slam_toolbox corrects every 0.5 s / 0.25 m / 0.25 rad (~2 a second at 0.6 m/s, as P3's 0.4 m at 1 m/s),
#            loop closing kept: without it the robot slipped ~1 m at the same spots even on a PC (localization median
#            0.34 m, C3; 0.18 m with it, C7; full slam 0.08 m, C4, but 1.0-1.4 Pi cores while driving and lost, P4).
#            The 1 cm correlation grid kept: 2 cm killed slam_toolbox on activation on the Pi (P2)
#   guard    the collision monitor takes each scan as it is in base_link, not shifted to "now" through odom: on the
#            loaded Pi odom often came >0.2 s late, the lookup failed and the monitor stopped the robot ~100 times a
#            run ("invalid source", P5-P8). At 0.6 m/s a 0.1 s old scan is 6 cm off, inside its 1.2 s approach margin
# and the EKF at 30 Hz, arm_node at 20 Hz. Everything else (face, nav:=false) has its own flag. AMCL (localizer:=amcl) localized
# worse than either slam on the PC (median ~0.35 m, slips to 2 m; C6). The default profile ("full", for a PC or an
# Orin) is the one every scored result in design.md was run with.
PI = {
    "nav2.yaml": [("    bt_loop_duration: 10\n", "    bt_loop_duration: 50\n"),
                  ("    controller_frequency: 20.0\n", "    controller_frequency: 10.0\n"),
                  ("    costmap_update_timeout: 1.0\n", "    costmap_update_timeout: 3.0\n"),      # the planner's
                  ("    costmap_update_timeout: 0.30\n", "    costmap_update_timeout: 1.0\n"),     # the controller's
                  ("      time_steps: 30\n      model_dt: 0.05\n      batch_size: 2000\n",
                   "      time_steps: 24\n      model_dt: 0.1\n      batch_size: 400\n"),
                  ("      vx_std: 0.6 ", "      vx_std: 0.25 "),
                  ("      vy_std: 0.6\n", "      vy_std: 0.25\n"),
                  ("      vx_max: 2.0\n      vx_min: -2.0\n      vy_max: 2.0\n      wz_max: 1.9\n",
                   "      vx_max: 0.6\n      vx_min: -0.6\n      vy_max: 0.6\n      wz_max: 1.2\n"),
                  ("      prune_distance: 6.0 ", "      prune_distance: 3.0 "),
                  ("      update_frequency: 5.0\n      publish_frequency: 2.0\n",
                   "      update_frequency: 2.0\n      publish_frequency: 1.0\n"),
                  ("      width: 12 ", "      width: 5 "),
                  ("      height: 12\n      resolution: 0.05\n", "      height: 5\n      resolution: 0.075\n"),
                  ("          raytrace_max_range: 6.5 ", "          raytrace_max_range: 3.0 "),
                  ("          obstacle_max_range: 6.0 ", "          obstacle_max_range: 2.8 "),
                  ("    expected_planner_frequency: 20.0\n", "    expected_planner_frequency: 5.0\n"),
                  ("    smoothing_frequency: 20.0\n", "    smoothing_frequency: 10.0\n"),
                  ("max_velocity: [2.0, 2.0, 2.0]", "max_velocity: [0.6, 0.6, 1.2]"),
                  ("min_velocity: [-2.0, -2.0, -2.0]", "min_velocity: [-0.6, -0.6, -1.2]"),
                  ("    base_shift_correction: True\n", "    base_shift_correction: False\n")],
    "slam_localization.yaml": [("    minimum_time_interval: 0.1 ", "    minimum_time_interval: 0.5 "),
                               ("    minimum_travel_distance: 0.1 ", "    minimum_travel_distance: 0.25 "),
                               ("    minimum_travel_heading: 0.1 ", "    minimum_travel_heading: 0.25 ")],
    # the scratch map the robot boots into (Dec 5: until the operator loads a map and gives a position, SLAM maps what
    # it sees): at the PC's 5 Hz it took ~0.4 of the Pi's cores on top of Nav2 and the EKF, and goals were refused
    # (error 102, map -> odom stale). Scans at 2 Hz as localization; the map handed to Nav2 and the page every 5 s
    "slam_mapping.yaml": [("    minimum_time_interval: 0.2 ", "    minimum_time_interval: 0.5 "),
                          ("    map_update_interval: 2.0 ", "    map_update_interval: 5.0 ")],
}
PROFILES = {"default": {}, "full": {}, "lean": LEAN, "pi": PI}      # "full" = "default": a PC or an Orin
# what a profile sets outside the two YAMLs, unless the launch argument says otherwise: the EKF's rate (ekf_hz) (the
# console's navigation speed cap, speed_cap 0.6, went Dec 5: the speed mode is the one limit), and Nav2's lifecycle bond
# timeout (s): on a loaded Pi 4 bt_navigator took 25 s to activate and behavior_server's 4 s heartbeat lapsed meanwhile,
# so the lifecycle manager tore Nav2 down and never got it back (Nov 2, run P1); and arm_node's cycle (arm_hz): its
# rclpy executor at 50 Hz took ~0.67 of a Pi 4 core holding still, ~0.5 at 20 Hz, and the tidy still binned (Nov 2, P7)
# height_map (Dec 4, measured on the robot's Pi 4 beside its navigation, a 424 x 240 frame on the home's grid): a frame
# at every pixel 457 ms, every 2nd 137, the full pass 147, the pass round the robot (3 m) 20, a scan's clearing 4. At 5
# frames a second at every pixel it would want two cores; this set is ~0.4 of one, fine at the profile's 0.6 m/s (a
# frame each 0.3 m; one-frame obstacles within 1.5 m)
PI_HEIGHT_MAP = {"rate": 2.0, "stride": 2, "publish_rate": 0.5, "near_rate": 2.0, "near_radius": 3.0,
                 "lidar_rate": 2.0}
PI_SPEED = 0.6                     # m/s: the pi profile's YAML speed (MPPI, the smoother), the start a goal replaces
PROFILE_EXTRAS = {"pi": {"ekf_hz": 30.0, "bond_timeout": 30.0, "arm_hz": 20.0,
                         "height_map": PI_HEIGHT_MAP}}


def on_a_pi(model: str = "/proc/device-tree/model") -> bool:
    try:
        return open(model).read().startswith("Raspberry Pi")
    except OSError:
        return False


def resolved_profile(profile: str, side: str, pi: bool = None) -> str:
    """nav_profile's default: pi when a Raspberry Pi runs the robot's nodes (baselined Nov 2, design.md 4.10), else
    full. A named profile is kept as it is; the sim's half (side:=sim) has no navigation and keeps the default."""
    if profile != "default" or side == "sim":
        return profile
    return "pi" if (on_a_pi() if pi is None else pi) else profile


def study_profile(profile: str) -> dict:
    """nav_profile:=study<v>[a<accel>] (the Nov 1 motor study, phase 6; never a robot default): Nav2 out of the way up to
    v m/s, so the firmware (OMNI_SIM_STUDY's build) and the physics set the robot's speed. MPPI's and the smoother's speed
    and acceleration limits (accel default 4 m/s^2), the yaw rate with them, the path MPPI scores and the local costmap
    long enough for its 2.8 s horizon at v. e.g. study3, study4a5."""
    import re
    mt = re.fullmatch(r"study(\d+(?:\.\d+)?)(?:a(\d+(?:\.\d+)?))?", profile)
    if not mt:
        raise RuntimeError(f"nav_profile {profile!r}: study<v>[a<accel>], e.g. study3 or study4a5")
    v, acc = float(mt.group(1)), float(mt.group(2) or 4.0)
    wz = round(1.9 * v / 2.0, 2)
    reach = round(max(6.0, 2.8 * v), 1)
    width = int(max(12, math.ceil(2 * reach)))
    return {"nav2.yaml": [
        ("      ax_max: 2.0\n      ax_min: -2.0\n      ay_max: 2.0\n      ay_min: -2.0\n",
         f"      ax_max: {acc}\n      ax_min: -{acc}\n      ay_max: {acc}\n      ay_min: -{acc}\n"),
        ("      vx_std: 0.6 ", f"      vx_std: {round(0.3 * v, 2)} "),
        ("      vy_std: 0.6\n", f"      vy_std: {round(0.3 * v, 2)}\n"),
        ("      vx_max: 2.0\n      vx_min: -2.0\n      vy_max: 2.0\n      wz_max: 1.9\n",
         f"      vx_max: {v}\n      vx_min: -{v}\n      vy_max: {v}\n      wz_max: {wz}\n"),
        ("      prune_distance: 6.0 ", f"      prune_distance: {reach} "),
        ("      width: 12 ", f"      width: {width} "),
        ("      height: 12\n", f"      height: {width}\n"),
        ("max_velocity: [2.0, 2.0, 2.0]", f"max_velocity: [{v}, {v}, {wz}]"),
        ("min_velocity: [-2.0, -2.0, -2.0]", f"min_velocity: [-{v}, -{v}, -{wz}]"),
        ("max_accel: [2.0, 2.0, 3.2]", f"max_accel: [{acc}, {acc}, 3.2]"),
        ("max_decel: [-2.0, -2.0, -3.2]", f"max_decel: [-{acc}, -{acc}, -3.2]")]}


def profiled(text: str, name: str, profile: str) -> str:
    if profile.startswith("study"):
        edits = study_profile(profile)
    elif profile not in PROFILES:
        raise RuntimeError(f"nav_profile: one of {', '.join(PROFILES)} or study<v>, not {profile!r}")
    else:
        edits = PROFILES[profile]
    for old, new in edits.get(name, []):
        if old not in text:
            raise RuntimeError(f"nav_profile {profile}: '{old.strip()}' is no longer in {name}")
        text = text.replace(old, new)
    return text


# design.md 4.5, 4.11: the D435 in both costmaps, a layer of its own so the lidar's clearing (its plane is 163 mm up)
# doesn't wipe the low things only the camera sees.
#
# FLOOR_LAYER (depth_layer:=floor; proposed, not the default: simulation/v11 sil/studies/results/
# floor_toys_2026-11-05.md): omni_arm's floor_obstacles node measures each frame
# against the floor that frame sees (the base's pitch and the camera's calibration drop out), so toys 12-40 mm tall are
# marked (floor_vision's objects) besides anything taller than 2.5 cm, and rugs and thresholds aren't. It keeps them on
# the map's own cells (/floor_obstacles/grid, latched, map frame): a mark stays until the camera plainly sees floor
# there, so a toy stays marked when it passes under the camera's view (no floor seen nearer than ~0.34 m from the
# centre) or out of the field, and tall marks lapse after 20 s unseen. Here a StaticLayer reads that grid in both
# costmaps; use_maximum so it adds its marks over the other layers (its -1 is no information in the global costmap,
# free in the local one, which tracks no unknown space). A StaticLayer isn't clearable: Nav2's recoveries keep the
# marks. While the arm is out the node skips frames (its links are in view); back in, it forgets the marks within
# 0.5 m of the robot (a picked thing's). Picking happens outside Nav2 (the tidy's creep). Tried first: the marks in a
# VoxelLayer, cleared by Nav2's ray tracing; a toy's cell was erased by the rays to the floor beside it (floor_obstacles.py).
# Nov 5, sim, 3 seeds: on-route toys driven over 7/12 -> 1/12, but false marks where the floor's level steps (a carpet's
# edge, a 16 mm rug's, the kitchen's tile) closed passages: 41/48 route goals against 48/48 with RAW_LAYER
# RAW_LAYER (depth_layer:=raw, the default until Nov 25; the layer of Nov 4-5): the driver's cloud in an
FLOOR_LAYER = """      use_maximum: True
      trinary_costmap: False
      depth_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        enabled: True
        map_topic: /floor_obstacles/grid
        map_subscribe_transient_local: True
        subscribe_to_updates: True
        footprint_clearing_enabled: False
        transform_tolerance: 1.0
"""
# Dec 4 (height_map's memory): trinary_costmap False (a costmap-wide setting: the SLAM map is 0 / 100 / -1 anyway) so
# a faded mark's 1-99 reaches the costmap as a cost the planner may cross instead of free, and subscribe_to_updates so
# the node's /floor_obstacles/grid_updates (the cells round the robot at near_rate) land between its full grids
# ObstacleLayer. Marking above 4 cm (the floor's noise, plus the base's ~0.9 deg static pitch on its pods: ~1.6 cm at
# 1 m; odom -> base_link carries no pitch) out to 1.2 m, and clearing along every ray to the floor out to 2.0 m. It sees
# none of the toys under 4 cm, and its flat rays to the floor beyond erase what it marked once that leaves the view
RAW_LAYER = """      depth_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        footprint_clearing_enabled: True
        observation_sources: depth_mark depth_clear
        depth_mark:
          topic: /d435/depth/color/points
          data_type: "PointCloud2"
          marking: True
          clearing: False
          min_obstacle_height: 0.04
          max_obstacle_height: 0.60
          obstacle_max_range: 1.2
          obstacle_min_range: 0.0
          expected_update_rate: 0.0
        depth_clear:
          topic: /d435/depth/color/points
          data_type: "PointCloud2"
          marking: False
          clearing: True
          min_obstacle_height: -0.20
          max_obstacle_height: 0.60
          raytrace_max_range: 2.0
          raytrace_min_range: 0.0
          expected_update_rate: 0.0
"""
DEPTH_PLUGINS = [('      plugins: ["obstacle_layer", "inflation_layer"]\n',
                  '      plugins: ["obstacle_layer", "depth_layer", "inflation_layer"]\n'),
                 ('      plugins: ["static_layer", "obstacle_layer", "inflation_layer"]\n',
                  '      plugins: ["static_layer", "obstacle_layer", "depth_layer", "inflation_layer"]\n')]


# depth_layer:=height (the default since Nov 25: the only layer that sees drops, e.g. the home's den, and tells a
# ramp from a step; the real D435 still to check): omni_arm's height_map node, a height map fused over the frames (floor, level steps,
# low things, obstacles, drops, unknown), its obstacles and drops on the same grid and StaticLayer as FLOOR_LAYER. It
# also sets the speed by how sure it is of the way ahead (height_map.speed_limit), so the console's floor-edge zones
# (Nav2's SpeedFilter) publish to /speed_limit_zones and the node passes on the lower of the two on /speed_limit
DEPTH_LAYERS = {"height": FLOOR_LAYER, "floor": FLOOR_LAYER, "raw": RAW_LAYER, "off": None}
SPEED_ZONES = ('        speed_limit_topic: "/speed_limit"\n', '        speed_limit_topic: "/speed_limit_zones"\n')


def with_depth_layer(nav: str, layer: str = "floor") -> str:
    """nav2.yaml with the D435's layer (DEPTH_LAYERS: height | floor | raw) in the local and the global costmap (each
    plugins line must be there once); with height, the speed filter's limit to /speed_limit_zones."""
    if not DEPTH_LAYERS.get(layer):
        raise RuntimeError(f"depth layer: height, floor or raw, not {layer!r}")
    for old, new in DEPTH_PLUGINS:
        if nav.count(old) != 1:
            raise RuntimeError(f"depth layer: '{old.strip()}' is not in nav2.yaml once")
        nav = nav.replace(old, new + DEPTH_LAYERS[layer])
    if layer == "height":
        if nav.count(SPEED_ZONES[0]) != 1:
            raise RuntimeError("depth layer: the speed filter's speed_limit_topic is not in nav2.yaml once")
        nav = nav.replace(*SPEED_ZONES)
    return nav


def slam_params(name: str, scan: str, slam_range: float, profile: str, extra: str = "") -> str:
    """slam_toolbox's parameter file (slam_mapping.yaml / slam_localization.yaml) for a scan topic, range and
    nav_profile, written to a temporary file: the sim's steps and the robot's hardware launch (nav:=true) alike."""
    src = open(cfg(name)).read().replace("    max_laser_range: 12.0", f"    max_laser_range: {float(slam_range)}")
    src = profiled(src, name, profile)
    return tmp_yaml(src.replace("scan_topic: /scan", f"scan_topic: {scan}") + extra, name)


def nav2_text(scan: str, profile: str, depth_layer: str | None = None) -> str:
    """nav2.yaml on a scan topic, with the D435's layer (depth_layer, or None) and the nav_profile's edits."""
    nav = open(cfg("nav2.yaml")).read().replace("topic: /scan\n", f"topic: {scan}\n")
    if depth_layer:
        nav = with_depth_layer(nav, depth_layer)
    return profiled(nav, "nav2.yaml", profile)


def vx_max(nav: str) -> float:
    """MPPI's top speed in a (profiled) nav2.yaml."""
    import re
    return float(re.search(r"\n      vx_max: ([0-9.]+)\n", nav).group(1))


def tmp_yaml(text: str, name: str) -> str:
    f = tempfile.NamedTemporaryFile("w", suffix="_" + name, delete=False)
    f.write(text)
    f.close()
    return f.name


NAV2_LIFECYCLE = ["controller_server", "smoother_server", "planner_server", "behavior_server", "velocity_smoother",
                  "collision_monitor", "bt_navigator"]


def composed(params_file: str | None, comps: list) -> ComposableNodeContainer:
    """compose (design.md 4.9): one process for Nav2 (and heading_node, and with compose:=all omni_cpp's glue), as
    nav2_bringup's composed launch has it: component_container_isolated, each node on its own executor thread. The
    container's own parameters (nav2.yaml and use_sim_time) apply to every node in the process, the costmaps and
    Nav2's helper nodes included (as separate processes had them); a component's own parameters win over them, so a
    wall-time node says use_sim_time false."""
    p = [params_file, {"use_sim_time": SIM_TIME[0], "autostart": True}] if params_file else [{"use_sim_time": SIM_TIME[0]}]
    # it ignores SIGINT for a while at shutdown (launch waited 15 s before SIGKILL): escalate sooner
    return ComposableNodeContainer(name="nav2_container", namespace="", package="rclcpp_components",
                                   executable="component_container_isolated", output="log", parameters=p,
                                   composable_node_descriptions=comps, sigterm_timeout="3", sigkill_timeout="2")


def nav2_components(params_file: str) -> list:
    """nav2_nodes as components (compose:=true), with omni_cpp's heading_node."""
    p = [params_file, {"use_sim_time": SIM_TIME[0], "autostart": True}]
    nav = "cmd_vel_nav"
    C = ComposableNode
    comps = [
        C(package="nav2_controller", plugin="nav2_controller::ControllerServer", name="controller_server",
          parameters=p, remappings=[("cmd_vel", nav)]),
        C(package="nav2_smoother", plugin="nav2_smoother::SmootherServer", name="smoother_server", parameters=p),
        C(package="nav2_planner", plugin="nav2_planner::PlannerServer", name="planner_server", parameters=p),
        C(package="nav2_behaviors", plugin="behavior_server::BehaviorServer", name="behavior_server", parameters=p,
          remappings=[("cmd_vel", nav)]),
        C(package="nav2_bt_navigator", plugin="nav2_bt_navigator::BtNavigator", name="bt_navigator", parameters=p),
        C(package="nav2_velocity_smoother", plugin="nav2_velocity_smoother::VelocitySmoother",
          name="velocity_smoother", parameters=p, remappings=[("cmd_vel", nav), ("cmd_vel_smoothed", "cmd_vel_shape")]),
        C(package="nav2_collision_monitor", plugin="nav2_collision_monitor::CollisionMonitor", name="collision_monitor",
          parameters=p),
        C(package="nav2_lifecycle_manager", plugin="nav2_lifecycle_manager::LifecycleManager",
          name="lifecycle_manager_navigation",
          parameters=[{"use_sim_time": SIM_TIME[0], "autostart": True, "node_names": NAV2_LIFECYCLE,
                       "bond_timeout": BOND_TIMEOUT[0]}]),
    ]
    comps.append(C(package=CPP, plugin="omni::HeadingNode", name="heading_node",
                   parameters=[robot_params(), {"heading": "forward", "use_sim_time": False}]))
    return comps


def nav2_nodes(params_file: str):
    p = [params_file, {"use_sim_time": SIM_TIME[0], "autostart": True}]
    nav = "cmd_vel_nav"
    nodes = [
        Node(package="nav2_controller", executable="controller_server", output="log", parameters=p,
             remappings=[("cmd_vel", nav)]),
        Node(package="nav2_smoother", executable="smoother_server", name="smoother_server", output="log", parameters=p),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", output="log", parameters=p),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", output="log",
             parameters=p, remappings=[("cmd_vel", nav)]),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", output="log", parameters=p),
        Node(package="nav2_velocity_smoother", executable="velocity_smoother", name="velocity_smoother",
             output="log", parameters=p, remappings=[("cmd_vel", nav), ("cmd_vel_smoothed", "cmd_vel_shape")]),
        # which way the robot faces on the way (the console's "Driving" choice, whose default it starts with)
        Node(package=CPP, executable="heading_node", name="heading_node", output="log",
             parameters=[robot_params(), {"heading": "forward"}]),
        Node(package="nav2_collision_monitor", executable="collision_monitor", name="collision_monitor",
             output="log", parameters=p),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
             output="screen", parameters=[{"use_sim_time": SIM_TIME[0], "autostart": True, "node_names": NAV2_LIFECYCLE,
                                           "bond_timeout": BOND_TIMEOUT[0]}]),
    ]
    return nodes
