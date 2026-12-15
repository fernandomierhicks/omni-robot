"""The MuJoCo sim as a ROS 2 robot (design.md 28). It is the clock: everything else runs with use_sim_time.

Publishes  /clock                  rosgraph_msgs/Clock, every clock_period of sim time
           /scan                   sensor_msgs/LaserScan, one lidar turn. The A2M8 (lidar:=A2M8, the default since
                                   Nov 16; sensors.py): 320 samples at 12.5 Hz in Stability, published when the host
                                   would have the turn; turning clockwise, so the array runs against time (Nov 17),
                                   stamped as omni_cpp's rplidar_node stamps it, from the sample clock
                                   (lidar_stamp:=clock; sllidar: as sllidar_ros2 would, late by a delivery; true: the
                                   turn's first sample's own time). lidar:=A2M12, as before: one A2M12 turn (1,600
                                   samples, 10 Hz, counter-clockwise, with time): stamp = the first sample's time,
                                   time_increment = 1 / 16 kHz
           /imu                    sensor_msgs/Imu, BNO085 at 100 Hz (the firmware's rate): game rotation vector, gyro, accelerometer
           /odom                   nav_msgs/Odometry, wheel odometry (50 Hz est) with covariance
           /tf                     odom -> base_link from the wheel odometry (publish_odom_tf; off when an EKF does it)
           /tf_static              base_link -> the robot's frames (robot_export.frames: laser, imu_link, cameras ...)
           /tags/detections        omni_interfaces/TagDetections, 10 Hz, with tags:=true (design.md 10, tag_sim.py)
           /ground_truth/odom      nav_msgs/Odometry in "world" (the house frame): for scoring only
           /v9/<variant>/pose      v9's own estimators on the same readings (shadow), world frame
           /sim/origin             the odom (= SLAM map) frame's pose in the world, latched
           /sim/phase              tour phase ("tour", "wall", "back", "done"), latched
           /sim/house              MarkerArray: the house's true walls, rugs and thresholds (frame "world"), latched,
                                   with a static TF map (or odom) -> world, so Foxglove / RViz draw the real house under
                                   the SLAM map; /sim/robot: the robot's outline on base_link (where the stack thinks
                                   it is) and its true pose (frame "world")
And, with viewer:=true, MuJoCo's own 3D window of the running sim (WSLg), following the robot, the last scan in red.
Subscribes /cmd_vel                geometry_msgs/Twist (body frame) -> Robot.drive_velocity: the firmware limits apply;
                                   no command for 0.5 s -> a ramped stop

v11 (design.md 30), firmware:=true: the robot runs its C++ firmware (SIL). The bridge then serves the firmware's USB
port on localhost TCP (port, default 5761) instead: mcu_link publishes /odom, /imu and odom -> base_link from the
MCU, and /cmd_vel reaches the firmware through the mode manager. The bridge keeps /clock, /scan, the truth and the
markers.

design.md 11, payload:=arm: the arm robot (the SO-101 on its nose, things on the floor ahead of its start). The bridge
also serves the arm's servo bus on localhost TCP (servo_port, default 5763: omni_cpp's arm_driver connects to it as to
the bus board's USB port) and renders its cameras on sim time (MuJoCo, EGL in WSL):
           /stereo/depth (+ /stereo/camera_info)      the left nose camera's depth, 32FC1, as a stereo matcher gives it
                                                      (sil_pick.PickCameras), when /arm/camera_request asks "depth"
           /arm_cam/image_raw (+ /arm_cam/camera_info)  the wrist camera, rgb8: on request ("wrist") and at wrist_hz
                                                      while anything besides arm_brain subscribes (the console's view)
           /stereo/left/image_color                   the depth camera in colour, rgb8, registered to its depth (the same
                                                      camera_info): on request ("color") and at color_hz (2) while
                                                      anything subscribes (an AI's find, web_video_server's snapshot)
           /sim/objects                               std_msgs/String JSON, 1 Hz: the things' true positions (world), their
                                                      catalog names, which are in the bin and how many, for scoring
With arm_camera:=d435 (design.md 4.11) the depth comes from the RealSense D435 on the deck's nose instead, under the
names realsense2_camera gives it on the robot (camera_name d435), at d435_hz (10) and on request:
           /d435/depth/image_rect_raw (+ /d435/depth/camera_info)   16UC1 mm, 480 x 270 (sil_pick.PickCameras' D435 model)
           /d435/depth/color/points                   sensor_msgs/PointCloud2 xyz, the depth decimated 4 x (the driver's
                                                      decimation filter): Nav2's depth layer
           /d435/color/image_raw                      its colour, rgb8, registered to the depth (as the driver's
                                                      align_depth would give it): as /stereo/left/image_color
With front_cam:=imx662 (design.md 4.12, proposal) the arm robot also has the forward IMX662 on its nose, under the
lidar, 20 deg up (imx662_cam.py; a plain pinhole render, no rolling shutter or MJPEG):
           /front_cam/image_raw (+ /front_cam/camera_info)   rgb8, front_wh (960 x 540: the 1920 x 1080 sensor's
                                                      field), frame front_cam_optical, at front_hz (5) while anything
                                                      subscribes (omni_perception's people node)
With vio:=true (design.md 4.15, proposal, Dec 10) the arm robot also has the VIO stereo pair and its module's IMU on its
nose (simulation/v11 sil/vio_cam.py), for omni_vio (OpenVINS); textures:=auto (on with it) textures the home's surfaces:
           /vio_cam/{left,right}/image_raw (+ camera_info)  mono8 640 x 400, both at the same instant (the hardware
                                                      trigger), stamped then, at vio_hz (20) while anything subscribes;
                                                      frames vio_{left,right}_optical; the right's P carries the baseline
           /vio_cam/imu                               sensor_msgs/Imu at 400 Hz, frame vio_imu: the module's own gyro and
                                                      accelerometer (no orientation), every report
"""

from __future__ import annotations

import array
import copy
import json
import math
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, Vector3Stamped
from visualization_msgs.msg import Marker, MarkerArray
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from omni_interfaces.msg import TagDetection, TagDetections
from sensor_msgs.msg import CameraInfo, Image, Imu, Joy, LaserScan, PointCloud2, PointField, TimeReference
from std_msgs.msg import Bool, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from omni_sim import sim_dir

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class FaultTopic:
    """Fault injection from ROS (simulation/v11 sil/faults.py; the console's System tab in the sim):
    /sim/fault (std_msgs/String JSON {"kind", "on", "s", "motor", "volts"}) in, /sim/faults (latched JSON list of
    what's active) out. With the firmware in the loop only."""

    def __init__(self, node, robot):
        from faults import FaultInjector, KINDS
        self.node, self.inj = node, FaultInjector(robot)
        self.pub = node.create_publisher(String, "/sim/faults", LATCHED)
        node.create_subscription(String, "/sim/fault", self.on_fault, 10)
        self.kinds = KINDS
        self.last = None
        self.publish()
        node.create_timer(0.5, self.publish)

    def on_fault(self, m: String):
        try:
            a = json.loads(m.data)
            self.inj.inject(str(a["kind"]), bool(a.get("on", True)), a.get("s"), int(a.get("motor", 0)),
                            float(a.get("volts", 20.5)))
            self.node.get_logger().warn(f"fault injection: {a}")
        except (ValueError, KeyError, TypeError) as e:
            self.node.get_logger().warn(f"/sim/fault: {e}")
        self.publish()

    def publish(self):
        d = json.dumps(dict(active=self.inj.active(), kinds=self.kinds))
        if d != self.last:
            self.last = d
            self.pub.publish(String(data=d))


WALL_OFFSET = [None]        # clock_mode "wall": system time minus sim time, set when the loop starts (rtf 1: the same pace)


def stamp(t: float) -> Time:
    if WALL_OFFSET[0] is not None:       # the robot's nodes run on the system clock, as on the real robot (no /clock)
        t = t + WALL_OFFSET[0]
    ns = int(round(t * 1e9))                  # round once, then split (rounding the fraction can carry a second)
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def yaw_quat(yaw: float):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)        # x y z w


def parse_doors(text: str) -> tuple:
    """The doors parameter, "front=1,bedroom 1=0.5" -> (("front", 1.0), ("bedroom 1", 0.5)) (home.DOORS' names; an
    underscore stands for a space: doors:=den_1=0 needs no quoting)."""
    out = []
    for part in filter(None, (t.strip() for t in text.split(","))):
        name, _, val = part.rpartition("=")
        if not name:
            raise ValueError(f"doors: 'name=open 0..1', not {part!r}")
        out.append((name.strip().replace("_", " "), float(val)))
    return tuple(out)


class Bridge(Node):
    def __init__(self):
        super().__init__("mujoco_bridge")
        sim_dir()
        from bridge_core import CoreConfig, SimCore
        P = self.declare_parameter
        mode = P("mode", "cmd_vel").value
        shadow = P("shadow", mode == "tour").value
        flat = P("lidar_flatness_deg", -1.0).value
        kw = {} if flat < 0 else dict(lidar_flatness=math.radians(flat))
        if not P("lidar_mask", True).value:                 # the drawn robot's lidar shadows off (an experiment)
            kw["lidar_blocked"] = ()
        # the lidar (design.md 2): A2M8 (the robot's since Nov 16, its mode) | A2M12 (earlier runs); the A2M8's stamps:
        # clock (omni_cpp rplidar_node's, the robot's: the sample clock) | sllidar (as sllidar_ros2 would: late by a
        # delivery) | true (the turn's first sample's own time)
        lidar = P("lidar", "A2M8").value.upper()
        lidar_mode = P("lidar_mode", "Stability").value.capitalize()
        stamp_mode = P("lidar_stamp", "clock").value
        if lidar == "A2M8":
            kw["lidar_stamp"] = stamp_mode
            bins = P("lidar_bins", -1).value                # rplidar_node's bins (stack.py: robot.yaml's); 0: one a
            if bins >= 0:                                   # sample (the runs before Nov 17); -1: sensors.py's
                kw["lidar_bins"] = bins
            hz = P("lidar_hz", 0.0).value                   # the head's turn rate; 0: the bench's at PWM 660 (12.5 Hz).
            if hz > 0:                                      # The sim's turns hold a whole number of samples (4000 / hz)
                kw["lidar_scan_hz"] = hz
        fw = P("fw_div", 2).value                           # firmware every fw_div physics steps (2 = 1 kHz)
        hk = P("hook_div", 4).value                         # floor + electrical hooks (4 = 500 Hz, est: they vary slowly)
        sil = P("firmware", False).value and mode != "tour"  # v11: the C++ firmware in the loop
        self.cfg = CoreConfig(base=P("base", "v7").value, assist=P("assist", mode != "tour").value,
                              seed=P("seed", 0).value, mode=mode, tour_rounds=P("tour_rounds", 1).value,
                              shadow=("wheels+IMU", "wheels+IMU+lidar") if shadow else (), sensor_kw=kw,
                              lidar=lidar, lidar_mode=lidar_mode,
                              fw_div=fw, floor_div=hk, post_div=hk, lidar_cast_dt=P("lidar_cast_dt", 0.002).value,
                              person=P("person", False).value,      # a person walking ahead (the console's Follow)
                              timing=P("timing", "ideal").value,    # design.md 10: "real" = drifting MCU clock
                              payload=P("payload", "catch").value,  # design.md 11: "arm" = the arm robot
                              objects=P("objects", "toys").value, n_objects=P("n_objects", 6).value,
                              arm_camera=P("arm_camera", "d435").value,     # design.md 4.11: the riser D435 (stereo: earlier runs)
                              arm_model=P("arm_model", "simple").value,     # design.md 4.5: | detailed (arm_detailed.py)
                              front_cam=P("front_cam", "none").value,       # design.md 4.12: | imx662, the forward camera
                              # design.md 4.15 (proposal): the VIO stereo pair and its IMU; textures: auto = with it
                              vio_stereo="ov9782" if P("vio", False).value else "none",
                              textures={"auto": self.get_parameter("vio").value, "true": True, "false": False}[
                                  str(P("textures", "auto").value).lower()],
                              # the Launcher's live world (sim_world.py): person, clutter, thrower on and off
                              live_world=P("live_world", False).value, clutter=P("clutter", "off").value,
                              thrower=P("thrower", True).value,
                              terrain=P("terrain", False).value,    # design.md 16: the kitchen's terrain course
                              props=P("props", False).value,        # the house furnished (house_props.py)
                              # Nov 24: house (the v7 house) | home (the real house, home.py; the den off limits);
                              # doors: the home's doors opened 0..1 over their defaults, "front=1,bedroom 1=0"
                              world=P("world", "house").value, home_doors=parse_doors(P("doors", "").value),
                              # Nov 28: the home's est furniture, 0 as drawn | N a seeded rearrangement
                              home_furniture=int(P("furniture", 0).value),
                              # Nov 26 (speed): MuJoCo's air auto (off for the arm robot) | on | off; the contact,
                              # floor and arm hooks in C++ (sim_hooks.py)
                              air=P("air", "auto").value, cpp_hooks=P("cpp_hooks", True).value,
                              **(dict(firmware=True) if sil else {}))
        # design.md 10: the robot computer's GPIO stamps of the firmware's SYNC_OUT edges, "hte" | "irq" | "none"
        # (/sim/sync_edge; mcu_link's sync_source:=topic)
        self.sync_gpio = P("sync_gpio", "none").value
        self.want_viewer = P("viewer", False).value
        self.viewer_mode = P("viewer_mode", "windows").value       # "windows" (native GL) or "wsl"
        self.want_markers = P("markers", True).value
        self.rtf = P("real_time_factor", 1.0).value         # 0 = as fast as it goes
        self.clock_period = P("clock_period", 0.004).value   # 250 Hz: plenty for 100 Hz EKF / 20 Hz Nav2; cheaper
        self.wall_clock = P("clock_mode", "sim").value == "wall"   # stamps = system time, no /clock (design.md 4.9, Pi in the loop)
        self.publish_odom_tf = P("publish_odom_tf", True).value
        self.exit_when_done = P("exit_when_done", False).value
        self.get_logger().info(f"building the {'home' if self.cfg.world == 'home' else 'v7 house'} ({self.cfg})")
        self.core = SimCore(self.cfg)
        sc = self.sc = self.core.sn.cfg
        self.n_scan = int(round(sc.lidar_rate / sc.lidar_scan_hz))
        self.get_logger().info(f"sensors: {sc.imu_part} at {sc.imu_rate:.0f} Hz, {sc.lidar_part} {sc.lidar_mode} "
                               f"{sc.lidar_rate:.0f} samples/s at {sc.lidar_rate / self.n_scan:.2f} Hz "
                               f"({self.n_scan} a turn, stamps {sc.lidar_stamp}), scan plane tilt "
                               f"{math.degrees(math.atan(self.core.sn.flat_tilt[0])):.2f} deg")
        self.p_clock = self.create_publisher(Clock, "/clock", 10)
        self.p_scan = self.create_publisher(LaserScan, "/scan", 10)
        self.p_imu = self.create_publisher(Imu, "/imu", 50)
        self.p_odom = self.create_publisher(Odometry, "/odom", 20)
        self.p_truth = self.create_publisher(Odometry, "/ground_truth/odom", 20)
        self.p_origin = self.create_publisher(PoseStamped, "/sim/origin", LATCHED)
        self.p_phase = self.create_publisher(String, "/sim/phase", LATCHED)
        self.p_status = self.create_publisher(String, "/sim/status", 10)
        self.p_shot = self.create_publisher(String, "/sim/goalie_shot", 10)   # a Goalie shot's truth (sim_world.tick)
        self.p_shadow = {k: self.create_publisher(PoseStamped, f"/v9/{k.lower().replace('+', '_')}/pose", 20)
                         for k in self.cfg.shadow}
        self.tf = TransformBroadcaster(self)
        self.tf_static = StaticTransformBroadcaster(self)
        self.port = None
        self.faults = None
        self.no_ekf = self.publish_odom_tf                  # odom -> base_link comes from the odometry, not an EKF
        if getattr(self.core, "firmware", False):
            from omni_sim.mcu_port import McuPort
            self.port = McuPort(P("port", 5761).value, log=self.get_logger().info, bind=P("mcu_bind", "127.0.0.1").value)
            self.faults = FaultTopic(self, self.core.r)
            # the RC receiver (protocol 10): /sim/rc (sensor_msgs/Joy) axes = its 8 channels, -1..1 (ch 5 > 0.5: the
            # drive switch, ch 6: hold the lidar guard off); no axes = its link lost (failsafe)
            self.create_subscription(Joy, "/sim/rc", self.on_rc, 10)
            self.publish_odom_tf = False                    # mcu_link publishes the MCU's odometry
            self.get_logger().info(f"firmware in the loop: its USB port is tcp:{self.port.bind}:{self.port.port}")
            if self.sync_gpio != "none":
                from sil_link import GpioStamp
                self.gpio = GpioStamp(self.sync_gpio, np.random.default_rng(71_000 + self.cfg.seed))
                self.n_sync = 0
                self.p_sync = self.create_publisher(TimeReference, "/sim/sync_edge", 10)
        else:
            self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self._static_frames()
        self.tag_cam = None
        if P("tags", False).value:
            self._tag_sim()
        o = self.core.world_from_odom()
        msg = PoseStamped()
        msg.header.frame_id = "world"
        msg.header.stamp = stamp(self.core.d.time)
        msg.pose.position.x, msg.pose.position.y = float(o[0]), float(o[1])
        q = yaw_quat(float(o[2]))
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = q
        self.p_origin.publish(msg)
        if self.cfg.mode == "tour":
            self.p_phase.publish(String(data="tour"))
        # the lidar's scan-plane tilt as a one-time bench calibration would measure it: (tilt rad, azimuth rad, height
        # of the scan plane above the floor m), with a calibration error (est 0.2 deg, 10 deg in azimuth). The height
        # is above the floor under the robot (Nov 25: world:=home starts it on the family room's raised floor, and its
        # absolute z, 68 mm more, put scan_prep's predicted floor hits 40% too far: the floor came through as walls)
        from floor import height_at
        tz, psi = self.core.sn.flat_tilt
        rng = np.random.default_rng(20_000 + self.cfg.seed)
        cal = Vector3Stamped()
        cal.header.frame_id = "laser"
        cal.vector.x = float(max(0.0, math.atan(tz) + rng.normal(0, math.radians(0.2))))
        cal.vector.y = float(psi + rng.normal(0, math.radians(10)))
        cal.vector.z = float(self.core.d.site_xpos[self.core.m.site("lidar").id][2]
                             - height_at(self.core.p, self.core.r.pose()[:2]))
        self.p_cal = self.create_publisher(Vector3Stamped, "/lidar/tilt_cal", LATCHED)
        self.p_cal.publish(cal)
        self.world_parent = "odom" if self.no_ekf else "map"
        self.p_house = self.create_publisher(MarkerArray, "/sim/house", LATCHED)
        self.p_robot = self.create_publisher(MarkerArray, "/sim/robot", 10)
        if self.want_markers:
            self._house_markers()
        self.viewer = None
        self.last_scan = None
        if self.want_viewer:
            self._open_viewer()
        self.arm = None
        if self.core.bus_sim is not None:
            bind = self.port.bind if self.port else "127.0.0.1"   # the MCU port's: the LAN when side:=sim
            self.arm = ArmSide(self, P("servo_port", 5763).value, P("wrist_hz", 1.0).value, P("d435_hz", 10.0).value,
                               bind=bind, color_hz=P("color_hz", 2.0).value,
                               d435_noise=P("d435_noise", "realistic").value,    # | ideal: the Nov 4 model
                               front_hz=P("front_hz", 5.0).value, front_wh=tuple(P("front_wh", [960, 540]).value),
                               goalie_hz=P("goalie_hz", 15.0).value,   # the D435's rate while the Goalie's tracker runs
                               # Nov 26: auto = the cameras rendered on Windows's GPU when its render server is up
                               # (sim_render.py; WSL renders on the CPU), here until then | local = always here
                               render=P("render", "auto").value)
        self.vio = None
        if getattr(self.core.p, "vio_stereo", "none") != "none":
            self.vio = VioSide(self, P("vio_hz", 20.0).value)
        self.catch = None
        if P("catch", False).value and getattr(self.core, "firmware", False) and self.core.bus_sim is None:
            self.catch = CatchSide(self, P("catch_dist", 6.5).value, P("catch_returns", True).value)
        elif getattr(self.core, "world", None) is not None:
            self.core.world.thrower = None                  # no catch game in this step
        self.rtf_now = None
        self.control = None
        cport = P("control_port", 9873).value
        if cport > 0:
            from sim_world import ControlPort
            try:
                self.control = ControlPort(cport)
                self.get_logger().info(f"the Launcher's control port: tcp {cport}")
            except OSError as e:
                self.get_logger().warn(f"control port {cport}: {e} (the Launcher can't change this sim)")

    def on_rc(self, m: Joy):
        """/sim/rc: the simulated RC receiver's channels into the firmware's inputs (sil_robot.SilRobot.rc)."""
        ax = list(m.axes)
        self.core.r.rc = None if not ax else [float(ax[i]) if i < len(ax) else 0.0 for i in range(8)]

    def on_control(self, req: dict) -> dict:
        """The Launcher (sim_world.ControlPort): {"get": 1} or the live world's changes; the reply is the sim's state."""
        w = getattr(self.core, "world", None)
        msg = ""
        if "shoot" in req:                      # {"shoot": {"side", "aim", "speed"}}: a Goalie shot (sim_world.shoot)
            if w is None:
                return dict(ok=False, message="this step has no live world (the Robot and Arm robot steps have one)")
            return dict(w.shoot(**req["shoot"]), t=round(self.core.d.time, 2))
        if "toys" in req:                       # {"toys": [[x, y, yaw deg], ...]}: a study's scene (sim_world.place_toys)
            if w is None:
                return dict(ok=False, message="this step has no live world (the Robot and Arm robot steps have one)")
            placed = w.place_toys(req["toys"])
            obst = w.place_obstacles(req.get("obstacles", []))     # [[k, x, y, yaw], ...]: sim_world.place_obstacles
            self.get_logger().info(f"world: {sum(placed)} of {len(placed)} toys, {sum(obst)} of {len(obst)} "
                                   f"obstacles placed")
            return dict(ok=True, message=f"{sum(placed)} of {len(placed)} toys, {sum(obst)} of {len(obst)} obstacles "
                        f"placed", placed=placed, placed_obstacles=obst, t=round(self.core.d.time, 1))
        if "teleport" in req:                   # {"teleport": [x, y, yaw deg]} (world): a kidnap (SimCore.kidnap)
            x, y, yaw = (float(v) for v in req["teleport"])
            msg = self.core.kidnap(x, y, yaw)
            self.get_logger().warn(f"control port: {msg}")
            return dict(ok=True, message=msg, t=round(self.core.d.time, 2))
        if "doors" in req:                      # {"doors": {"bedroom 1": 0.0, ...}}: home doors swung now (SimCore.set_door)
            try:
                msg = "; ".join(self.core.set_door(str(k).replace("_", " "), float(v)) for k, v in req["doors"].items())
            except (ValueError, AttributeError, TypeError) as e:
                return dict(ok=False, message=str(e))
            self.get_logger().warn(f"control port: {msg}")
            return dict(ok=True, message=msg, t=round(self.core.d.time, 2))
        # Nov 28, robustness tests (sim_people): people walking round, encounters on the robot's route, things dropped
        # on it, and the truth about them. Routes are world points from the robot onward (the tester's Nav2 plan).
        if "scene" in req:                      # {"scene": 1}: people and things now (sim_world.scene), for a video
            if w is None:
                return dict(ok=False, message="this step has no live world")
            return dict(ok=True, **w.scene())
        robust = ("people", "person_event", "drop", "scatter", "undrop", "stats")
        if any(k in req for k in robust):
            if w is None:
                return dict(ok=False, message="this step has no live world (the Robot and Arm robot steps have one)")
            try:
                if "people" in req:             # {"people": n}
                    rep = dict(ok=True, message=w.set_people(int(req["people"])))
                elif "person_event" in req:     # {"person_event": {"kind": headon|cross|stand, "plan": [[x, y], ...]}}
                    e = dict(req["person_event"])
                    rep = w._people().event(e.pop("kind"), e.pop("plan"), self.core.r.pose()[:2], **e)
                elif "drop" in req:             # {"drop": {"plan": [[x, y], ...], "ahead": m, "kind": name}}
                    e = dict(req["drop"])
                    rep = w.drop(e.pop("plan"), **e)
                elif "scatter" in req:          # {"scatter": {"n": 1, "seed": s, "away": m}}: anywhere in the rooms
                    rep = w.scatter(**dict(req["scatter"] or {}))
                elif "undrop" in req:           # {"undrop": "all" | obstacle index}
                    rep = dict(ok=True, message=w.undrop(req["undrop"]))
                else:                           # {"stats": {"reset": true}}
                    rep = dict(ok=True, **w.stats(**dict(req["stats"] or {})))
            except (ValueError, TypeError, KeyError) as e:
                return dict(ok=False, message=f"{type(e).__name__}: {e}")
            if any(k in req for k in ("people", "person_event", "drop", "scatter", "undrop")):
                self.get_logger().info(f"world: {json.dumps(rep)[:300]}")
            return dict(rep, t=round(self.core.d.time, 2))
        if any(k in req for k in ("person", "clutter", "thrower")):
            if w is None:
                return dict(ok=False, message="this step has no live world (the Robot and Arm robot steps have one)")
            msg = w.set(person=req.get("person"), clutter=req.get("clutter"), thrower=req.get("thrower"))
            if msg:
                self.get_logger().info(f"world: {msg}")
            if "thrower" in req and self.catch is not None:
                self.catch.apply()
        d = self.core.d
        return dict(ok=True, message=msg, t=round(d.time, 1), rtf=self.rtf_now, payload=self.cfg.payload,
                    base=self.cfg.base, world=w.state() if w is not None else None,
                    catch=bool(self.catch is not None and self.catch.hc.on))

    # -- the MuJoCo viewer and the Foxglove / RViz markers ------------------------------------------------
    def _open_viewer(self):
        """MuJoCo's 3D view (omni_sim.viewer_proc): drawn on Windows (default), or in its own WSL process."""
        c = self.core
        self._scan_pts = None
        hello = dict(base=self.cfg.base, wheel_model=self.cfg.wheel_model, nq=int(c.m.nq), nmocap=int(c.m.nmocap))
        try:                                     # v11: the model's own settings (the drawn robot, the arm, the person)
            from bridge_core import model_hello
            hello["core"] = model_hello(self.cfg)
        except ImportError:                      # an older sim folder: the base alone
            pass
        if self.viewer_mode == "wsl":
            from omni_sim.viewer_proc import ViewerLink
            self.viewer = ViewerLink(str(sim_dir()), hello, c.base_id)
            self.get_logger().info("MuJoCo viewer opening in WSL (its own process; slow: see viewer_proc.py)")
        else:
            from omni_sim.viewer_proc import WinViewer
            self.viewer = WinViewer(hello, log=self.get_logger().info)

    def _sync_viewer(self):
        v = self.viewer
        if not v.running():
            v.close()
            self.viewer = None
            self.get_logger().info("MuJoCo viewer closed; the sim keeps running")
            return
        pts = None
        s = self.last_scan
        if s is not None and s is not self._scan_pts:        # the last scan, where its rays really hit (truth)
            self._scan_pts = s
            d, m = self.core.d, self.core.m
            sid = m.site("lidar").id
            p0, R = d.site_xpos[sid], d.site_xmat[sid].reshape(3, 3)
            ok = np.isfinite(s.rng)
            a, r = s.ang[ok], s.rng[ok]
            pts = p0 + (R @ np.vstack([r * np.cos(a), r * np.sin(a), np.zeros(len(r))])).T
        d = self.core.d
        v.push(d.qpos, pts, mocap=(d.mocap_pos, d.mocap_quat))

    def _house_markers(self):
        """The static scene (walls, rugs, thresholds, the start mat ...) as boxes / cylinders in frame "world"."""
        import mujoco
        m, d = self.core.m, self.core.d
        static = m.body_weldid[m.geom_bodyid] == 0
        arr = MarkerArray()
        k = 0
        BOX, CYL = int(mujoco.mjtGeom.mjGEOM_BOX), int(mujoco.mjtGeom.mjGEOM_CYLINDER)
        for g in range(m.ngeom):
            t = int(m.geom_type[g])                 # (a pybind enum == numpy int is False the other way round)
            if not static[g] or t not in (BOX, CYL):
                continue
            rgba = m.mat_rgba[m.geom_matid[g]] if m.geom_matid[g] >= 0 else m.geom_rgba[g]
            if rgba[3] < 0.05 or m.geom_group[g] > 3:
                continue
            mk = Marker()
            mk.header.frame_id = "world"
            mk.ns, mk.id = "house", k
            k += 1
            mk.type = Marker.CUBE if t == BOX else Marker.CYLINDER
            mk.action = Marker.ADD
            p, q = d.geom_xpos[g], np.zeros(4)
            mujoco.mju_mat2Quat(q, d.geom_xmat[g])
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = map(float, p)
            mk.pose.orientation.w, mk.pose.orientation.x, mk.pose.orientation.y, mk.pose.orientation.z = map(float, q)
            s = m.geom_size[g]
            if t == BOX:
                mk.scale.x, mk.scale.y, mk.scale.z = (2 * float(s[0]), 2 * float(s[1]), 2 * float(s[2]))
            else:
                mk.scale.x = mk.scale.y = 2 * float(s[0])
                mk.scale.z = 2 * float(s[1])
            mk.color.r, mk.color.g, mk.color.b = map(float, rgba[:3])
            mk.color.a = float(min(1.0, max(0.3, rgba[3])))
            mk.frame_locked = True
            arr.markers.append(mk)
        self.p_house.publish(arr)
        # where the house is: the map (or, with no SLAM, odom) frame is the robot's pose at the start
        o = self.core.world_from_odom()
        c, s_ = math.cos(o[2]), math.sin(o[2])
        tr = TransformStamped()
        tr.header.stamp = stamp(self.core.d.time)
        tr.header.frame_id = self.world_parent
        tr.child_frame_id = "world"
        tr.transform.translation.x = float(-(c * o[0] + s_ * o[1]))
        tr.transform.translation.y = float(-(-s_ * o[0] + c * o[1]))
        r = tr.transform.rotation
        r.x, r.y, r.z, r.w = yaw_quat(-float(o[2]))
        self.tf_static.sendTransform(self._static + [tr])
        self.get_logger().info(f"/sim/house: {len(arr.markers)} markers of the true house (frame world)")

    def _robot_markers(self, tr):
        t, pos, quat, _ = tr
        arr = MarkerArray()
        for i, (frame, rgba) in enumerate((("base_link", (0.2, 0.5, 1.0, 0.45)), ("world", (0.1, 0.9, 0.3, 0.35)))):
            mk = Marker()
            mk.header.stamp = stamp(t) if frame == "world" else Time()
            mk.header.frame_id = frame
            mk.ns, mk.id, mk.type, mk.action = ("robot (estimate)", "robot (truth)")[i], 0, Marker.CYLINDER, Marker.ADD
            if frame == "world":
                mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = float(pos[0]), float(pos[1]), 0.15
                o = mk.pose.orientation
                o.w, o.x, o.y, o.z = map(float, quat)
            else:
                mk.pose.position.z, mk.pose.orientation.w = 0.15, 1.0
            mk.scale.x = mk.scale.y = 0.468                      # the v7 outline, 0.234 m radius
            mk.scale.z = 0.3
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = rgba
            mk.frame_locked = frame == "base_link"
            arr.markers.append(mk)
            ar = Marker()                                        # heading arrow
            ar.header = mk.header
            ar.ns, ar.id, ar.type, ar.action = mk.ns, 1, Marker.ARROW, Marker.ADD
            ar.pose = copy.deepcopy(mk.pose)
            ar.pose.position.z = 0.32
            ar.scale.x, ar.scale.y, ar.scale.z = 0.35, 0.05, 0.05
            ar.color = copy.deepcopy(mk.color)
            ar.color.a = 0.9
            ar.frame_locked = mk.frame_locked
            arr.markers.append(ar)
        self.p_robot.publish(arr)

    def _static_frames(self):
        """base_link -> the robot's frames (design.md 10: robot_export.frames, the same description robot_frames
        publishes on the robot: laser, imu_link, the cameras and their optical frames, the module pivot, arm mount)."""
        from robot_export import frames
        out = []
        for f in frames(self.core.m, self.core.d, self.core.p):
            t = TransformStamped()
            t.header.stamp = stamp(self.core.d.time)
            t.header.frame_id, t.child_frame_id = f["parent"], f["child"]
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, f["xyz"])
            r = t.transform.rotation
            r.x, r.y, r.z, r.w = map(float, f["quat"])
            out.append(t)
        self._static = out
        self.tf_static.sendTransform(out)
        self._frames = {f["child"]: f for f in frames(self.core.m, self.core.d, self.core.p)}

    def _tag_sim(self):
        """design.md 10: AprilTags on the house's walls, seen by the left camera (tag_sim.py) -> /tags/detections; on
        the D435 arm robot by the D435's colour camera, 1280 x 720 (design.md 4.11: the stereo head looks at the floor)."""
        from tag_sim import TagCamera, TagWorld                      # (it puts omni_slam's source on the path)
        from omni_slam.tags import Pinhole
        d435 = self.core.p.depth_camera == "d435"
        c, f = (self._frames["d435_link"], self._frames["d435_color_optical_frame"]) if d435 else \
            (self._frames["cam_left"], self._frames["cam_left_optical"])
        self.tag_frame = "d435_color_optical_frame" if d435 else "cam_left_optical"

        def mat(fr):
            x, y, z, w = fr["quat"]
            M = np.eye(4)
            M[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
            M[:3, 3] = fr["xyz"]
            return M
        cid = self.core.m.camera("d435_color" if d435 else "stereo_left").id
        self.tag_world = TagWorld(self.core.m, self.core.d)
        cam = Pinhole.from_fovy(float(self.core.m.cam_fovy[cid]), *((1280, 720) if d435 else (1280, 800)))
        self.tag_cam = TagCamera(self.tag_world, cam, mat(c) @ mat(f), seed=self.cfg.seed)
        self.p_tags = self.create_publisher(TagDetections, "/tags/detections", 10)
        self.get_logger().info(f"{len(self.tag_world.tags)} AprilTags on the house's walls (/tags/detections, 10 Hz)")

    def pub_tags(self):
        d, b = self.core.d, self.core.base_id
        T = np.eye(4)
        q = d.xquat[b]
        w, x, y, z = q
        T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
        T[:3, 3] = d.xpos[b]
        dets = self.tag_cam.observe(d.time, T, float(d.sensor("imu_gyro").data[2]))
        m = TagDetections()
        m.header.stamp, m.header.frame_id = stamp(d.time), self.tag_frame
        for k in dets:
            td = TagDetection()
            td.id, td.size, td.margin = int(k.tag_id), float(k.size), float(k.margin)
            td.corners = [float(v) for v in np.asarray(k.corners).ravel()]
            m.detections.append(td)
        self.p_tags.publish(m)

    def on_cmd(self, msg: Twist):
        self.core.set_cmd(msg.linear.x, msg.linear.y, msg.angular.z)

    # -- publishing ------------------------------------------------------------------------------
    def pub_imu(self, imu):
        t, q, g, a = imu
        m = Imu()
        m.header.stamp = stamp(t)
        m.header.frame_id = "imu_link"
        sc = self.sc
        if q is not None:
            m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = map(float, q)
            rp = (0.5 * math.pi / 180) ** 2               # roll / pitch (est)
            m.orientation_covariance = [rp, 0.0, 0.0, 0.0, rp, 0.0, 0.0, 0.0, (1.0 * math.pi / 180) ** 2]
        else:
            m.orientation_covariance[0] = -1.0                # REP-145: no orientation
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, g)
        sg = (sc.gyro_nd * math.sqrt(sc.imu_rate / 2)) ** 2 + sc.gyro_bias ** 2
        m.angular_velocity_covariance = [sg, 0.0, 0.0, 0.0, sg, 0.0, 0.0, 0.0, sg]
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, a)
        sa = (sc.accel_nd * math.sqrt(sc.imu_rate / 2)) ** 2 + 0.1 ** 2   # + tilt leaking gravity in (est)
        m.linear_acceleration_covariance = [sa, 0.0, 0.0, 0.0, sa, 0.0, 0.0, 0.0, sa]
        self.p_imu.publish(m)

    def pub_odom(self, od):
        t, pose, tw, pvar, tvar = od
        m = Odometry()
        m.header.stamp = stamp(t)
        m.header.frame_id = "odom"
        m.child_frame_id = "base_link"
        m.pose.pose.position.x, m.pose.pose.position.y = float(pose[0]), float(pose[1])
        q = yaw_quat(pose[2])
        o = m.pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        big = 1e3
        m.pose.covariance = [0.0] * 36
        for i, v in zip((0, 7, 14, 21, 28, 35), (pvar[0], pvar[1], big, big, big, pvar[2])):
            m.pose.covariance[i] = float(v)
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = map(float, tw)
        m.twist.covariance = [0.0] * 36
        for i, v in zip((0, 7, 14, 21, 28, 35), (tvar[0], tvar[1], big, big, big, tvar[2])):
            m.twist.covariance[i] = float(v)
        self.p_odom.publish(m)
        if self.publish_odom_tf:
            tr = TransformStamped()
            tr.header = m.header
            tr.child_frame_id = "base_link"
            tr.transform.translation.x, tr.transform.translation.y = float(pose[0]), float(pose[1])
            r = tr.transform.rotation
            r.x, r.y, r.z, r.w = q
            self.tf.sendTransform(tr)

    def pub_scan(self, s):
        m = LaserScan()
        # the A2M8 (sensors.py, Nov 16): the driver's stamp and timing, published when the host would have the turn
        m.header.stamp = stamp(float(s.t[0]) if s.stamp is None else s.stamp)
        m.header.frame_id = "laser"
        inc = 2 * math.pi / len(s.rng)                    # the A2M8's bins (sensors.py lidar_bins), else a sample each
        m.angle_min = 0.0
        m.angle_increment = inc
        m.angle_max = inc * (len(s.rng) - 1)
        m.time_increment = 1.0 / self.sc.lidar_rate if s.time_increment is None else s.time_increment
        m.scan_time = 1.0 / self.sc.lidar_scan_hz if s.scan_time is None else s.scan_time
        m.range_min, m.range_max = map(float, self.sc.lidar_range)
        r = np.where(np.isfinite(s.rng), s.rng, np.inf).astype(np.float32)     # REP-117: no return = +inf
        a = array.array("f")
        a.frombytes(r.tobytes())
        m.ranges = a
        self.p_scan.publish(m)

    def pub_truth(self, tr, shadow):
        t, pos, quat, tw = tr
        m = Odometry()
        m.header.stamp = stamp(t)
        m.header.frame_id = "world"
        m.child_frame_id = "base_link_truth"
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = map(float, pos)
        o = m.pose.pose.orientation
        o.w, o.x, o.y, o.z = map(float, quat)
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = map(float, tw)
        self.p_truth.publish(m)
        for k, pose in shadow.items():
            ps = PoseStamped()
            ps.header = m.header
            ps.pose.position.x, ps.pose.position.y = float(pose[0]), float(pose[1])
            q = yaw_quat(float(pose[2]))
            ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
            self.p_shadow[k].publish(ps)

    def pub_sync_edges(self):
        """The firmware's new SYNC_OUT edges as the robot computer's GPIO would stamp them (sim time + its latency)."""
        r = self.core.r
        new = list(r.sync_edges)[-(r.n_sync - self.n_sync):]
        self.n_sync = r.n_sync
        for te in new:
            m = TimeReference()
            m.header.stamp = stamp(te + self.gpio.latency())
            m.source = f"sync_gpio:{self.sync_gpio}"
            self.p_sync.publish(m)

    # -- the loop ----------------------------------------------------------------------------------
    def run(self):
        core, d = self.core, self.core.d
        ex = SingleThreadedExecutor()
        ex.add_node(self)
        next_clock = d.time
        k = 0
        w0, s0 = time.perf_counter(), d.time
        w_rep, s_rep = w0, s0
        if self.wall_clock:
            WALL_OFFSET[0] = time.time() - d.time
        done_t = None
        n_truth, w_view = 0, 0.0
        w_rtf, s_rtf = w0, s0
        fw_div = getattr(core.r, "fw_div", 1)
        while rclpy.ok():
            ev = core.step()
            if self.vio is not None:
                self.vio.step(d.time)
            if self.catch is not None:
                self.catch.step(d.time)
            if self.port is not None and k % fw_div == fw_div - 1:     # once per firmware tick: its USB port
                self.faults.inj.step()
                self.port.exchange(core.r.fw, self.faults.inj.link_down())
                if self.sync_gpio != "none" and core.r.n_sync > self.n_sync:
                    self.pub_sync_edges()
                if self.arm is not None:                                # the arm's servo bus, its cameras
                    self.arm.step(d.time)
            if d.time >= next_clock - 1e-9:
                next_clock += self.clock_period
                if not self.wall_clock:
                    self.p_clock.publish(Clock(clock=stamp(d.time)))
            if ev.imu is not None:
                self.pub_imu(ev.imu)
            if ev.odom is not None:
                self.pub_odom(ev.odom)
            if ev.scan is not None:
                self.pub_scan(ev.scan)
                self.last_scan = ev.scan
            if self.tag_cam is not None and self.tag_cam.due(d.time):
                self.pub_tags()
            if ev.truth is not None:
                self.pub_truth(ev.truth, ev.shadow)
                n_truth += 1
                if self.want_markers and n_truth % 5 == 0:
                    self._robot_markers(ev.truth)
            if self.viewer is not None and k % 20 == 0 and time.perf_counter() - w_view > 1 / 30:
                w_view = time.perf_counter()
                self._sync_viewer()
            if ev.hazard is not None:                         # home: the den's step (bridge_core._den_check)
                self.get_logger().warn(ev.hazard)
                self.p_status.publish(String(data=json.dumps(dict(t=round(d.time, 2), hazard=ev.hazard))))
            if ev.phase is not None:
                self.p_phase.publish(String(data=ev.phase))
                self.get_logger().info(f"phase: {ev.phase} at t = {d.time:.1f} s, {core.dist:.1f} m driven")
                if ev.phase == "done":
                    done_t = d.time
            k += 1
            if k % 10 == 0:                                   # commands in every 5 ms of sim time
                ex.spin_once(timeout_sec=0.0)
                world = getattr(core, "world", None)
                shot = None if world is None else world.tick()
                if shot is not None:
                    self.p_shot.publish(String(data=json.dumps(shot)))
            if self.control is not None and k % 100 == 0:     # the Launcher, every 50 ms of sim time
                self.control.poll(self.on_control)
                if time.perf_counter() - w_rtf >= 1.0:
                    self.rtf_now = round((d.time - s_rtf) / (time.perf_counter() - w_rtf), 2)
                    w_rtf, s_rtf = time.perf_counter(), d.time
            if self.rtf > 0 and k % 4 == 0:                   # pace to the wall clock
                ahead = (d.time - s0) / self.rtf - (time.perf_counter() - w0)
                if ahead > 0.002:
                    time.sleep(ahead)
                elif ahead < -0.25:                           # behind: don't try to catch up in a burst
                    w0, s0 = time.perf_counter(), d.time
                    if self.wall_clock:
                        WALL_OFFSET[0] = time.time() - d.time
            now = time.perf_counter()
            if now - w_rep > 5.0:
                rtf = (d.time - s_rep) / (now - w_rep)
                st = dict(t=round(d.time, 2), rtf=round(rtf, 3), cmds=core.n_cmd, dist=round(core.dist, 2),
                          phase=core.phase, pose=[round(float(x), 3) for x in core.r.pose()])
                self.p_status.publish(String(data=json.dumps(st)))
                self.get_logger().info(f"sim t {d.time:7.1f} s, x{rtf:.2f} real time, {core.n_cmd} cmd_vel, "
                                       f"{core.dist:.1f} m driven")
                w_rep, s_rep = now, d.time
            if done_t is not None and self.exit_when_done and d.time - done_t > 3.0:
                self.get_logger().info("tour done: exiting")
                break


class CatchSide:
    """design.md 7, 13: the catch game in the house (house_catch.HouseCatch), so the console's Catch runs in the same
    world as every other mode. When /robot_mode turns CATCH a thrower steps in front of the robot; the bridge says
    where (/catch/setup, relative to the robot: catch_behavior turns it into its odom frame) and publishes the
    cameras' frames as the catch bridge does (/cam/<side>/sparse) and each throw's truth (/sim/catch_result)."""

    def __init__(self, node, dist: float, returns: bool):
        from house_catch import HouseCatch
        from omni_interfaces.msg import SparseImage
        self.node, self.SparseImage = node, SparseImage
        c = node.core
        self.hc = HouseCatch(c.m, c.d, c.p, c.r, seed=node.cfg.seed, dist=dist, returns=returns)
        self.p_cam = [node.create_publisher(SparseImage, f"/cam/{s}/sparse", 20) for s in ("left", "right")]
        self.p_setup = node.create_publisher(String, "/catch/setup", LATCHED)
        self.p_result = node.create_publisher(String, "/sim/catch_result", 50)
        self.p_event = node.create_publisher(String, "/console/events", 10)
        node.create_subscription(String, "/robot_mode", self.on_mode, 10)
        self.mode = None
        self.n_res = 0
        self.p_setup.publish(String(data=json.dumps(dict(ok=False, seq=0, message="not playing"))))

    def on_mode(self, m: String):
        mode = (m.data.split() or [""])[0].upper()
        if mode == self.mode:
            return
        self.mode = mode
        self.apply()

    def apply(self):
        """The game for the mode and the Launcher's thrower switch (sim_world.World.thrower): CATCH with a thrower
        plays; anything else, or no thrower, doesn't."""
        d = self.node.core.d
        w = getattr(self.node.core, "world", None)
        thrower = w is None or w.thrower is not False
        if self.mode == "CATCH" and thrower:
            if self.hc.on:
                return
            pose = self.node.core.r.pose()
            setup = self.hc.start(pose, d.time)
            self.node.get_logger().info(f"catch: {setup['message']}")
        else:
            self.hc.stop()
            msg = "No thrower: the sim's thrower is off (the Launcher's World)" if self.mode == "CATCH" else "not playing"
            setup = dict(ok=False, seq=self.hc.n_start, message=msg)
        if not setup["ok"] and self.mode == "CATCH":
            self.p_event.publish(String(data=json.dumps(dict(t=time.time(), level="warn", text=setup["message"],
                                                             source="sim"))))
        self.p_setup.publish(String(data=json.dumps(setup)))

    def step(self, t: float):
        hc = self.hc
        hc.step(t)
        if not hc.on:
            return
        for pair in hc.pop_frames(t):
            for f in pair:
                msg = self.SparseImage()
                msg.header.stamp = stamp(f.t_cap)
                msg.header.frame_id = f"cam_{('left', 'right')[f.cam]}_optical"
                msg.width, msg.height = f.width, f.height
                msg.ball = f.idx.astype(np.uint32).tolist()
                msg.clutter = f.clutter.astype(np.uint32).tolist()
                msg.seed = int(f.seed) & 0xFFFFFFFF
                self.p_cam[f.cam].publish(msg)
        while self.n_res < len(hc.results) - (1 if hc.phase == "held" else 0):
            r = hc.results[self.n_res]
            self.n_res += 1
            self.p_result.publish(String(data=json.dumps({k: (None if isinstance(v, float) and math.isnan(v) else v)
                                                          for k, v in r.items()})))
            self.node.get_logger().info(f"catch: throw {self.n_res} {'CAUGHT' if r['caught'] else 'missed'} "
                                        f"({sum(x['caught'] for x in hc.results)}/{self.n_res})")


class VioSide:
    """design.md 4.15 (proposal): the VIO stereo pair (vio_cam.VioRenders + VioSensor) and the module's IMU (VioImu),
    run every physics step from the bridge's loop. The pair renders on Windows's GPU through the arm side's render
    link when it is up (sim_render.py: the people's mocap bodies go along), else here."""

    def __init__(self, node, hz: float):
        from vio_cam import VioImu, VioRenders, VioSensor, VioStereoConfig
        self.node, c = node, node.core
        self.cfg = VioStereoConfig(hz=hz)
        seed = c.cfg.seed
        self.imu = VioImu(c.m, c.d, self.cfg, seed)
        self.local = VioRenders(c.m, c.d, self.cfg)
        self.sensor = VioSensor(self.cfg, seed)
        self.dt = 1.0 / hz if hz > 0 else math.inf
        self.t_next = 0.0
        self.t_info = 0.0                                  # the next camera_info while only it is watched
        self.n, self.ms, self.n_remote = 0, 0.0, 0
        self.p_img = {k: node.create_publisher(Image, f"/vio_cam/{k}/image_raw", 5) for k in ("left", "right")}
        self.p_info = {k: node.create_publisher(CameraInfo, f"/vio_cam/{k}/camera_info", 5) for k in ("left", "right")}
        self.p_imu = node.create_publisher(Imu, "/vio_cam/imu", 400)
        fx, fy, cx, cy = self.cfg.K()
        from vio_cam import Mount
        self.info = {}
        for k, tx in (("left", 0.0), ("right", -fx * Mount().baseline)):
            m = ArmSide._info((fx, fy, cx, cy), (self.cfg.width, self.cfg.height), f"vio_{k}_optical")
            m.p[3] = tx                                  # the rectified pair's baseline, as stereo drivers give it
            self.info[k] = m
        cf = self.cfg
        self.sg = (cf.gyro_nd * math.sqrt(cf.imu_hz / 2)) ** 2
        self.sa = (cf.accel_nd * math.sqrt(cf.imu_hz / 2)) ** 2
        node.get_logger().info(f"VIO pair: {cf.width} x {cf.height} mono at {hz:g} Hz while watched, its IMU at "
                               f"{cf.imu_hz:g} Hz (/vio_cam/*)")

    def _link(self):
        arm = self.node.arm
        link = None if arm is None else arm.cams.remote
        return link if link is not None and getattr(link, "ready", False) else None

    def _raw(self, name: str):
        link = self._link()
        if link is not None:
            d = self.node.core.d
            try:
                a = link.raw(name, d.qpos, (d.mocap_pos, d.mocap_quat))
                self.n_remote += 1
                return a
            except OSError as e:
                self.node.get_logger().warn(f"VIO pair: render link failed ({e}); rendering here")
        return self.local.raw(name)

    def step(self, t: float):
        s = self.imu.step(t)
        if s is not None:
            ts, g, a = s
            m = Imu()
            m.header.stamp, m.header.frame_id = stamp(ts), "vio_imu"
            m.orientation_covariance[0] = -1.0               # REP-145: no orientation
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, g)
            m.angular_velocity_covariance = [self.sg, 0.0, 0.0, 0.0, self.sg, 0.0, 0.0, 0.0, self.sg]
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, a)
            m.linear_acceleration_covariance = [self.sa, 0.0, 0.0, 0.0, self.sa, 0.0, 0.0, 0.0, self.sa]
            self.p_imu.publish(m)
        if t < self.t_next:
            return
        self.t_next = max(self.t_next + self.dt, t)
        if self.p_img["left"].get_subscription_count() == 0 and self.p_img["right"].get_subscription_count() == 0:
            # nobody watches the pictures: camera_info alone at 1 Hz (vio_monitor reads it before it starts OpenVINS)
            if t >= self.t_info:
                self.t_info = t + 1.0
                for k in ("left", "right"):
                    self.info[k].header.stamp = stamp(t)
                    self.p_info[k].publish(self.info[k])
            return
        w = time.perf_counter()
        for k in ("left", "right"):
            img = self.sensor.image(self._raw(f"vio_{k}"))
            self.p_img[k].publish(ArmSide._image(img, "mono8", f"vio_{k}_optical", t))
            info = self.info[k]
            info.header.stamp = stamp(t)
            self.p_info[k].publish(info)
        self.n += 1
        self.ms += 1000 * (time.perf_counter() - w)
        if self.n % 200 == 0:
            self.node.get_logger().info(f"VIO pair: {self.n} frames, {self.ms / self.n:.1f} ms a pair, "
                                        f"{self.n_remote // 2} on Windows")

    def close(self):
        self.local.close()


class ArmSide:
    """design.md 11: the arm robot's servo bus (arm_bus.ServoPort) and cameras (sil_pick.PickCameras) for the ROS
    side, run once per firmware tick from the bridge's loop."""

    def __init__(self, node, port: int, wrist_hz: float, d435_hz: float = 5.0, bind: str = "127.0.0.1",
                 color_hz: float = 2.0, d435_noise: str = "realistic", front_hz: float = 5.0,
                 front_wh: tuple = (960, 540), goalie_hz: float = 15.0, render: str = "auto"):
        from arm_bus import ServoPort
        from sil_pick import PickCameras
        import arm_objects
        self.node, self.core = node, node.core
        c = self.core
        self.objects = arm_objects
        self.names = [arm_objects.name_of(o) for o in c.p.floor_objects]
        self.port = ServoPort(c.bus_sim, port, log=node.get_logger().info,
                              bind=bind)
        self.cams = PickCameras(c.m, c.d, c.p, seed=c.cfg.seed, noise=d435_noise)   # sil_pick / depth_noise
        # Nov 26: the raw renders on Windows (sim_render.py); the noise stays here, so the frames are the same
        if render not in ("auto", "local"):
            raise ValueError(f"render: auto or local, not {render!r}")
        self.render = None
        if render == "auto":
            try:
                from bridge_core import model_hello
                from sim_render import RenderLink, camera_check
                self.render = RenderLink(dict(core=model_hello(c.cfg), seed=c.cfg.seed, noise=d435_noise),
                                         camera_check(self.cams), log=node.get_logger().info)
            except OSError as e:                        # the port taken: render here
                node.get_logger().warn(f"cameras: no render link ({e}); rendered here")
        self.wrist_dt = 1.0 / wrist_hz if wrist_hz > 0 else math.inf
        self.t_wrist = 0.0
        self.wrist_own_subs = 1                 # arm_brain's own subscription (it asks for its frames)
        self.t_obj = 0.0
        self.pending = set()
        # design.md 4.11: the D435 streams (realsense2_camera's topics and frames); the stereo pair renders on request
        self.d435 = self.cams.d435
        self.depth_dt = 1.0 / d435_hz if self.d435 and d435_hz > 0 else math.inf
        self.t_depth = 0.0
        self.dframe = "d435_depth_optical_frame" if self.d435 else "cam_left_optical"
        dtopic = "/d435/depth" if self.d435 else "/stereo"
        self.p_depth = node.create_publisher(Image, f"{dtopic}/image_rect_raw" if self.d435 else f"{dtopic}/depth", 2)
        self.p_dinfo = node.create_publisher(CameraInfo, f"{dtopic}/camera_info", LATCHED)
        self.p_cloud = node.create_publisher(PointCloud2, "/d435/depth/color/points", 2) if self.d435 else None
        self.p_wrist = node.create_publisher(Image, "/arm_cam/image_raw", 2)
        self.p_winfo = node.create_publisher(CameraInfo, "/arm_cam/camera_info", LATCHED)
        # the depth camera in colour (an AI's find, ai_robot_architecture.md 5.2): rendered on request, and while
        # anything subscribes at color_hz (a snapshot of a streaming camera)
        self.p_color = node.create_publisher(Image, "/d435/color/image_raw" if self.d435 else "/stereo/left/image_color",
                                             2)
        self.color_dt = 1.0 / color_hz if color_hz > 0 else math.inf
        self.t_color = -math.inf
        # the Goalie's tracker needs the D435's streams together and quickly (a 3 m/s ball): 15 Hz as studies/goalie.py,
        # while it plays; the depth and colour rates are back to the above when it sleeps
        self.idle_dt = (self.depth_dt, self.color_dt)
        self.goalie_dt = 1.0 / goalie_hz if goalie_hz > 0 else None
        node.create_subscription(Bool, "/goalie/enable", self.on_goalie, LATCHED)
        # design.md 4.5, sim only: a person's hands on the detailed arm (ros/tools/sim_arm_cal_human.py: the arm load
        # calibration's weights and pull) and what their ruler would read
        self.detailed = hasattr(c.r.arm, "hang")
        if self.detailed:
            node.create_subscription(String, "/sim/human", self.on_human, 10)
            self.p_truth = node.create_publisher(String, "/sim/arm_truth", 2)
            self.t_truth = 0.0
        self.p_obj = node.create_publisher(String, "/sim/objects", 5)
        # design.md 4.12: the forward IMX662 (front_cam:=imx662), rendered while anything subscribes
        self.front = None
        if getattr(c.p, "front_camera", "none") == "imx662":
            import mujoco
            w, h = int(front_wh[0]), int(front_wh[1])
            cid = c.m.camera("imx662").id
            c.m.vis.global_.offwidth = max(w, c.m.vis.global_.offwidth)
            c.m.vis.global_.offheight = max(h, c.m.vis.global_.offheight)
            fy = h / 2 / math.tan(math.radians(float(c.m.cam_fovy[cid])) / 2)
            self.front = dict(ren=mujoco.Renderer(c.m, h, w), cam=cid, dt=1.0 / front_hz if front_hz > 0 else math.inf,
                              t=-math.inf, pub=node.create_publisher(Image, "/front_cam/image_raw", 2),
                              ipub=node.create_publisher(CameraInfo, "/front_cam/camera_info", LATCHED),
                              info=self._info((fy, fy, w / 2, h / 2), (w, h), "front_cam_optical"))
            self.front["ipub"].publish(self.front["info"])
        node.create_subscription(String, "/arm/camera_request", lambda m: self.pending.add(m.data), 10)
        self.dinfo = self._info(self.cams.Kd, self.cams.DEPTH_WH, self.dframe)
        self.winfo = self._info(self.cams.Kw, self.cams.WRIST_WH, "arm_wrist_cam_optical")
        self.p_dinfo.publish(self.dinfo)
        self.p_winfo.publish(self.winfo)
        node.get_logger().info(f"arm robot: servo bus on tcp:{self.port.bind}:{port},{len(c.p.floor_objects)} things on "
                               f"the floor; " + (f"the D435's depth at {d435_hz:g} Hz and on request" if self.d435
                                                 else "cameras rendered on request"))

    def on_human(self, m: String):
        """/sim/human JSON: {"op": "hang", "kg", "point" (the gripper's frame)} | {"op": "unhang"} | {"op": "push",
        "force" (N, the robot's frame), "point"} | {"op": "release"}."""
        try:
            a = json.loads(m.data)
        except ValueError:
            return
        arm = self.core.r.arm
        op = a.get("op")
        if op == "hang":
            arm.hang(float(a["kg"]), a["point"])
        elif op == "unhang":
            arm.unhang()
        elif op == "push":
            R = self.core.d.xmat[self.core.base_id].reshape(3, 3)
            arm.push(R @ np.asarray(a["force"], float), a["point"])
        elif op == "release":
            arm.push(None, None)
        self.node.get_logger().info(f"sim human: {op}")

    def publish_truth(self):
        arm = self.core.r.arm
        self.p_truth.publish(String(data=json.dumps(dict(
            t=round(self.core.d.time, 3), tip_height_m=round(arm.tip_height(), 5),
            hung=None if arm.hung is None else [arm.hung[0], arm.hung[1].tolist()],
            winding_c=[round(float(v), 1) for v in arm.T_w], case_c=[round(float(v), 1) for v in arm.T_c],
            masses={k: round(v["mass"], 4) for k, v in arm.mass_truth.items()},
            compliance=[round(1.0 / s.k_flex, 4) for s in arm.truth[:5]]))))

    def on_goalie(self, m: Bool):
        self.depth_dt, self.color_dt = (self.goalie_dt, self.goalie_dt) if m.data and self.goalie_dt else self.idle_dt

    @staticmethod
    def _info(K, wh, frame) -> CameraInfo:
        m = CameraInfo()
        m.header.frame_id = frame
        m.width, m.height = wh
        fx, fy, cx, cy = K
        m.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        m.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        m.distortion_model, m.d = "plumb_bob", [0.0] * 5
        return m

    @staticmethod
    def _image(arr, enc: str, frame: str, t: float) -> Image:
        m = Image()
        m.header.stamp, m.header.frame_id = stamp(t), frame
        m.height, m.width = arr.shape[:2]
        m.encoding = enc
        m.step = arr.strides[0]
        m.data = arr.tobytes()
        return m

    @staticmethod
    def _cloud(xyz: np.ndarray, frame: str, t: float) -> PointCloud2:
        m = PointCloud2()
        m.header.stamp, m.header.frame_id = stamp(t), frame
        m.height, m.width = 1, len(xyz)
        m.fields = [PointField(name=n, offset=4 * k, datatype=PointField.FLOAT32, count=1) for k, n in enumerate("xyz")]
        m.is_bigendian, m.point_step, m.row_step, m.is_dense = False, 12, 12 * len(xyz), True
        m.data = np.ascontiguousarray(xyz, np.float32).tobytes()
        return m

    def step(self, t: float):
        self.port.exchange()
        if self.render is not None and self.render.ready and self.cams.remote is None:
            self.cams.remote = self.render
            self.render = None                          # attached once: a link that fails isn't taken back
        if self.detailed and t - self.t_truth >= 0.5:
            self.t_truth = t
            self.publish_truth()
        # colour first: a node that pairs each depth frame with the newest colour gets the one of this same instant
        asked = "color" in self.pending
        if asked or t - self.t_color >= self.color_dt:
            self.t_color = t                            # the watcher check once a period, not every tick (Nov 26)
            if asked or self.p_color.get_subscription_count() > 0:
                self.pending.discard("color")
                self.p_color.publish(self._image(self.cams.color(), "rgb8", self.dframe, t))
        if "depth" in self.pending or t - self.t_depth >= self.depth_dt:
            # each frame with its camera_info, as camera drivers send them
            self.pending.discard("depth")
            self.t_depth = t
            z = self.cams.depth()
            if self.d435:
                from omni_arm.floor_vision import cloud_points
                mm = np.where(np.isfinite(z), np.round(z * 1000.0), 0).astype(np.uint16)
                self.p_depth.publish(self._image(mm, "16UC1", self.dframe, t))
                self.p_cloud.publish(self._cloud(cloud_points(z, self.cams.Kd, 4), self.dframe, t))
            else:
                self.p_depth.publish(self._image(np.ascontiguousarray(z), "32FC1", self.dframe, t))
            self.p_dinfo.publish(self.dinfo)
        # the wrist camera: every frame arm_brain's task asks for, and the wrist_hz preview only while something
        # besides arm_brain watches (the console's Arm / Tidy tab through web_video_server). Nov 26: WSL renders on
        # the CPU (llvmpipe), ~150 ms a frame with shadows: the preview alone was 12% of the sim's time
        asked = "wrist" in self.pending
        if asked or t - self.t_wrist >= self.wrist_dt:
            self.t_wrist = t                            # the watcher check too: once a period, not every tick
            if asked or self.p_wrist.get_subscription_count() > self.wrist_own_subs:
                self.pending.discard("wrist")
                self.p_wrist.publish(self._image(self.cams.wrist(), "rgb8", "arm_wrist_cam_optical", t))
                self.p_winfo.publish(self.winfo)
        f = self.front
        if f is not None and t - f["t"] >= f["dt"] and f["pub"].get_subscription_count() > 0:
            f["t"] = t
            f["ren"].update_scene(self.core.d, camera=f["cam"])
            f["pub"].publish(self._image(f["ren"].render(), "rgb8", "front_cam_optical", t))
            f["ipub"].publish(f["info"])
        if t - self.t_obj >= 1.0:
            self.t_obj = t
            self.p_obj.publish(String(data=json.dumps(self.objects_state(t))))

    def objects_state(self, t: float) -> dict:
        """The things' true positions (world) and which are in the bin (robot frame, the truth)."""
        c = self.core
        P = self.objects.positions(c.m, c.d)
        here = np.hypot(P[:, 0], P[:, 1]) < 20.0
        names = [n for n, h in zip(self.names, here) if h]
        P = P[here]                                           # not the ones parked outside (sim_world.World)
        b = c.m.body("base").id
        R, pb = c.d.xmat[b].reshape(3, 3), c.d.xpos[b]
        bx, by, L, W, H = c.p.arm_bin
        z0 = float(c.d.xpos[b][2])
        inb = []
        for q in P:
            x, y, z = R.T @ (q - pb)
            inb.append(bool(abs(x - bx) < L / 2 and abs(y - by) < W / 2 and z > 0.15 + z0))
        return dict(t=round(t, 2), positions=[[round(float(v), 3) for v in q] for q in P], in_bin=inb,
                    n_in_bin=int(sum(inb)), n=len(P), names=names)

    def close(self):
        self.port.close()
        for link in (self.render, self.cams.remote):
            if link is not None:
                link.close()
        self.cams.close()


def main():
    rclpy.init()
    node = Bridge()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        if node.viewer is not None:
            node.viewer.close()
        if node.control is not None:
            node.control.close()
        if node.port is not None:
            node.port.close()
        if node.vio is not None:
            node.vio.close()
        if node.arm is not None:
            node.arm.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
