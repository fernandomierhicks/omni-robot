"""height_map: what the D435 adds to the lidar for Nav2, a fused height map (height_map.py; design.md 4.5, 4.11).

Subscribes depth_topic                   sensor_msgs/Image, the depth camera's frames (+ its camera_info): the D435's
                                         /d435/depth/image_rect_raw 16UC1 mm with config:=d435
           /map                          nav_msgs/OccupancyGrid: the map's geometry (the height map uses its cells)
           /odometry/filtered            nav_msgs/Odometry: which way the robot is going (the speed limit's path)
           /speed_limit_zones            nav2_msgs/SpeedLimit: the console's floor-edge zones (Nav2's SpeedFilter,
                                         remapped here by stack.with_depth_layer so the two limits combine)
           /arm/out                      std_msgs/Bool: the arm is out (omni_cpp's arm_driver)
           /terrain/edges                std_msgs/String JSON (latched, the console's): the map's drawn floor edges;
                                         with trust_edges a suspected drop at one doesn't slow the robot
           /floor_obstacles/label        std_msgs/String JSON {"id": a catalog entry | "x", "y", "r" (m, map frame),
                                         "label": floor | rug | step | low | toy | obstacle | drop, "note"}: an AI's or a
                                         person's word on a thing or a spot (height_map.set_label: a word that relaxes
                                         never clears an obstacle or a drop the camera measures)
           color_topic                   sensor_msgs/Image rgb8, the depth camera's colour registered to its depth (the
                                         sim's; on the robot the driver's align_depth, VERIFY): the catalog's crops
           /tf                           map -> base_link at each frame's stamp; base_link -> the depth image's frame
                                         (/tf_static, robot_frames): the camera's pose (camera_tf; else the config's)
           scan_topic                    sensor_msgs/LaserScan (/scan, scan_prep's): clears the camera's marks the scan
                                         plane passes through (height_map.lidar_clear; map -> the scan's frame at its
                                         stamp), at most lidar_rate
Publishes  /floor_obstacles/grid         nav_msgs/OccupancyGrid (latched): 100 where an obstacle or a drop is, a faded
                                         mark's cost (1-99), -1 elsewhere, on the map's cells; Nav2's StaticLayer
                                         (stack.FLOOR_LAYER), at publish_rate
           /floor_obstacles/grid_updates map_msgs/OccupancyGridUpdate: the cells round the robot (near_radius) at
                                         near_rate between full grids (the StaticLayer's subscribe_to_updates)
           /floor_obstacles/classes      nav_msgs/OccupancyGrid: every cell's class x 20 (0 unknown, 20 floor, 40 step,
                                         60 low, 80 obstacle, 100 drop, 120 faded), for the console's map and an AI
           /speed_limit                  nav2_msgs/SpeedLimit (absolute m/s; 0 = none) at 10 Hz: the lower of the height
                                         map's (height_map.speed_limit) and the zones'
           /floor_obstacles/state        std_msgs/String JSON at 2 Hz: the speed limit and why, the classes' counts,
                                         blind: null | "arm out" | "camera silent" (no drop can be seen: the console's
                                         Explore waits, or stops)
           /floor_obstacles/catalog      std_msgs/String JSON (latched): the things found (height_map.Catalog: id, x, y,
                                         size, top, class, label, note, times) and "tiles", the ids in the picture below
           /floor_obstacles/candidates   sensor_msgs/Image rgb8 (again each second): the newest unlabelled things'
                                         crops, 3 x 2 tiles of 160 px, row by row (an AI looks at them through web_video_server: omni_mcp
                                         robot_floor_unknowns; it names them with robot_floor_label)

The catalog: at 2 Hz the small LOW and OBSTACLE regions within 2 m (height_map.things) not yet in it are added, with a
crop of the newest colour frame round each (if under 0.5 s old and the thing in it). It is written to
$OMNI_STATE_DIR/floor_catalog.json (state_dir) but each start begins empty (Dec 4: shoes and toys move, and the
saved one was in the last run's map frame); keep_catalog loads it.

While the arm is out its links are in the camera's view: frames are skipped (counted in the 30 s report, and the state
says blind). When it comes back in, the map forgets
forget_radius round the robot (the thing it just picked: seen again when the camera looks). If no depth frame came
for 1 s the speed limit drops to height_map.V_BLIND (the lidar still sees the tall things).

Memory (Dec 4, height_map.py's module notes): the map starts empty at each start and keeps what it saw until the camera
sees the floor there, the lidar sees through it, or the robot drives over it; obstacles away from the lidar map's walls
fade after fade_time (wall_keep, fade_cost). The 30 s report counts what each of them cleared.

Parameters config ("" | d435 | a json path: the camera's pose in base_link), depth_topic, depth_info_topic, rate (5 Hz),
stride (1), forget_radius (0.5 m), publish_rate (2 Hz: the full pass), near_rate (5 Hz: the pass round the robot, 0 =
none), near_radius (4 m), map_frame (map), vx_max (m/s: the controller's top speed, the base of the zones'
percentages), color_topic, state_dir ("" = $OMNI_STATE_DIR, else ~/.omni_robot), fade_time, wall_keep,
wall_skip, obs_grow, wall_trust, fade_cost, lidar_clear, lidar_rate, lidar_scans, scan_topic, one_frame (robot.yaml
describes each).
"""

from __future__ import annotations

import array
import json
import math
import os
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from omni_params import Params
from omni_params.spin import spin
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from omni_arm import height_map as hm
from omni_arm.floor_obstacles import to_frame
from omni_arm.floor_vision import DepthFrame, decode_depth
from omni_arm.kinematics import ArmConfig, config_path
from omni_arm.pick import MJ_TO_OPTICAL

TICK = 0.1              # s: the speed limit's cycle (0.2 until Nov 27: up to 0.2 s more lag at 1.8 m/s is 0.36 m)


def _yaw(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class HeightMapNode(Node):
    def __init__(self):
        super().__init__("height_map")
        p = Params(self)                                   # described parameters (omni_params; robot.yaml)
        config = p.text("config", "d435", "the robot_arm*.json: d435 | \"\" (stereo) | a path")
        depth_topic = p.text("depth_topic", "/d435/depth/image_rect_raw" if config == "d435" else "/stereo/depth",
                             "the depth image")
        info_topic = p.text("depth_info_topic", "", "its camera_info (\"\" = beside depth_topic)") or \
            depth_topic.rsplit("/", 1)[0] + "/camera_info"
        hz_to_dt = lambda hz: 1.0 / max(float(hz), 0.1)   # noqa: E731
        self.dt = p.number("rate", 5.0, "Hz: depth frames used at most", (0.1, 30.0), live=self, attr="dt",
                           convert=hz_to_dt)
        self.stride = p.number("stride", 1, "use every n-th depth pixel (CPU against detail)", (1, 16), live=self)
        self.forget_r = p.number("forget_radius", 0.5, "m: marks this near the robot forgotten after a pick",
                                 (0.0, 3.0), live=self, attr="forget_r")
        self.pub_dt = p.number("publish_rate", 2.0, "Hz: the grid to Nav2 at most", (0.1, 10.0), live=self,
                               attr="pub_dt", convert=hz_to_dt)
        self.map_frame = p.text("map_frame", "map", "the grid's frame")
        self.vx_max = p.number("vx_max", 2.0, "m/s: Nav2's top speed, for percentage speed limits", (0.1, 5.0),
                               live=self)
        self.map = hm.HeightMap()
        # the speed limit's stopping law (height_map.stop_speed): before floor the camera hasn't seen and low things
        self.map.brake = p.number("brake", hm.BRAKE, "m/s^2: the deceleration the speed limit budgets for",
                                  (0.2, 5.0), live=self.map)
        self.map.latency = p.number("latency", 0.0, "s: reaction time the speed limit budgets for at full speed "
                                    "(frame, classes, controller) before braking", (0.0, 2.0), live=self.map)
        self.map.floor_limit = p.flag("floor_limit", True, "limit the speed for floor the camera hasn't seen and low "
                                      "things (false: a full map in Fast mode, suspected drops still slow it)",
                                      live=self.map)
        self.map.trust_edges = p.flag("trust_edges", False, "a suspected drop within 1.5 m of a floor edge drawn on "
                                      "the map (a ramp, step or rug up to 80 mm) doesn't slow the robot (a full map: "
                                      "Fast mode)", live=self.map)
        self.map.obs_ttl = p.number("obstacle_ttl", hm.OBS_TTL, "s: an obstacle out of the camera's sight stays one this "
                                    "long, 0 = until the camera sees the floor there again", (0.0, 1e6), live=self.map,
                                    attr="obs_ttl")
        self.map.v_min = p.number("v_unknown", hm.V_MIN, "m/s: the speed limit right at floor the camera hasn't seen",
                                  (0.1, 2.0), live=self.map, attr="v_min")
        # memory (Dec 4, height_map.py's module notes)
        self.map.fade_time = p.number("fade_time", hm.FADE_TIME, "s: an obstacle away from walls not seen this long "
                                      "fades to a cost the planner may cross (to look again), 0 = never", (0.0, 1e6),
                                      live=self.map)
        self.map.wall_keep = p.number("wall_keep", hm.WALL_KEEP, "m: an obstacle this near the lidar map's walls and "
                                      "furniture never fades (from the next /map)", (0.0, 2.0), live=self.map)
        self.map.wall_skip = p.number("wall_skip", hm.WALL_SKIP, "m: obstacle cells this near the lidar map's walls "
                                      "stay out of Nav2's grid (the camera's marks of a wall's face or a door's jamb, "
                                      "from the next /map)", (0.0, 0.5), live=self.map)
        self.map.obs_grow = p.number("obs_grow", hm.OBS_GROW, "m: the camera's obstacles grow this much in Nav2's "
                                     "grid (a margin for its marks being a thing's edges and the map's steps)",
                                     (0.0, 0.3), live=self.map)
        self.map.wall_trust = p.number("wall_trust", hm.WALL_TRUST, "m: an obstacle within wall_keep of the lidar map's "
                                       "walls reaches Nav2 only once seen from this near (0 = always)", (0.0, 5.0),
                                       live=self.map)
        self.map.fade_cost = p.number("fade_cost", 40, "a faded mark's occupancy at twice fade_time (99 when "
                                      "it starts fading)", (1, 99), live=self.map)
        self.lidar_on = p.flag("lidar_clear", True, "the lidar clears the camera's marks it sees through (only those "
                               "the camera saw reach its plane)", live=self, attr="lidar_on")
        self.lidar_dt = p.number("lidar_rate", 5.0, "Hz: scans used to clear marks at most", (0.1, 20.0), live=self,
                                 attr="lidar_dt", convert=hz_to_dt)
        self.map.lidar_n = p.number("lidar_scans", 5, "scans through a mark, none returning near it, to "
                                    "clear it", (1, 50), live=self.map, attr="lidar_n")
        scan_topic = p.text("scan_topic", "/scan", "the lidar's scan (scan_prep's)")
        self.map.one_frame = p.flag("one_frame", True, "a tall thing within 1.5 m is an obstacle from one frame (lapses "
                                    "in 2 s unless seen again)", live=self.map, attr="one_frame")
        self.near_dt = p.number("near_rate", 5.0, "Hz: the classes round the robot (and their grid update), 0 = only the "
                                "full pass at publish_rate", (0.0, 20.0), live=self, attr="near_dt",
                                convert=lambda hz: 1.0 / float(hz) if float(hz) > 0 else 0.0)
        self.near_r = p.number("near_radius", 4.0, "m: the pass round the robot covers this (the camera reaches 2.5)",
                               (2.5, 10.0), live=self, attr="near_r")
        color_topic = p.text("color_topic", "/d435/color/image_raw" if config == "d435" else "",
                             "colour for the floor catalog's crops (\"\" = none)")
        sd = p.text("state_dir", "", "where floor_catalog.json lives (\"\" = $OMNI_STATE_DIR or ~/.omni_robot)") or \
            os.environ.get("OMNI_STATE_DIR") or os.path.expanduser("~/.omni_robot")
        self.cat_path = Path(sd) / "floor_catalog.json"
        # Dec 4 (Fernando): the floor's things (shoes, toys) move, so each start begins with an empty catalog; the file is
        # still written for the console. Kept, it carried yesterday's items in another SLAM map's frame
        keep = p.flag("keep_catalog", False, "load the floor catalog saved by the last run (its things in that run's map "
                      "frame) instead of starting empty")
        self.catalog = hm.Catalog()
        if keep:
            try:
                self.catalog = hm.Catalog(json.loads(self.cat_path.read_text()).get("items"))
            except (OSError, ValueError):
                pass
        self.crops = {}                                    # id -> rgb crop (this session)
        self.color = None                                  # (t, rgb)
        self.cat_dirty = True
        self.walls = None                                  # the map's occupied cells (the catalog leaves walls out)
        self.tiles_msg, self.t_tiles = None, -1e9          # the last tile picture, sent again each second (a snapshot
                                                           # subscribes on request and waits for the next frame)
        c = ArmConfig(config_path(config)).cameras[0]
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = np.array(c["R"]), c["pos"]
        self.T = T @ MJ_TO_OPTICAL                         # the config's pose until TF gives the camera's (camera_tf)
        # Dec 3: on the robot the D435 isn't where the sim's config has it (the temporary mount under the lidar, 15 deg
        # down, against the riser's 30); robot_frames publishes its as-built / calibrated pose, so take it from TF
        self.cam_tf = p.flag("camera_tf", True, "the camera's pose from TF (base_link -> the depth image's frame_id: "
                             "robot_frames' as-built or calibrated mount), false: the config's drawn pose")
        self.cam_src, self.t_cam_warn = ("" if self.cam_tf else "config"), None
        self.K = None
        self.out = False
        self.t_last = -1e9
        self.rng = np.random.default_rng(0)
        self.pending = None
        self.vel = (0.0, 0.0)                              # base frame m/s
        self.zone = 0.0                                    # the zones' limit, m/s (0 = none)
        self.cls, self.t_cls = None, -1e9
        self.limit, self.why = 0.0, ""
        self.ms, self.skip = [], {"no map": 0, "no pose": 0, "arm out": 0, "no camera pose": 0}
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.p_grid = self.create_publisher(OccupancyGrid, "/floor_obstacles/grid", latched)
        self.p_cls = self.create_publisher(OccupancyGrid, "/floor_obstacles/classes", 1)
        self.p_state = self.create_publisher(String, "/floor_obstacles/state", 5)
        self.p_cat = self.create_publisher(String, "/floor_obstacles/catalog", latched)
        self.p_tiles = self.create_publisher(Image, "/floor_obstacles/candidates", 1)
        self.p_upd, self.t_near, self.t_scan, self.laser_tf = None, -1e9, -1e9, None
        self.cleared = {"lidar": 0, "driven": 0}           # for the 30 s report
        try:
            from map_msgs.msg import OccupancyGridUpdate
            self.GridUpdate = OccupancyGridUpdate
            self.p_upd = self.create_publisher(OccupancyGridUpdate, "/floor_obstacles/grid_updates", 5)
        except ImportError:
            self.get_logger().warn("map_msgs not installed: the grid only at publish_rate")
        self.p_speed = None
        try:
            from nav2_msgs.msg import SpeedLimit
            self.SpeedLimit = SpeedLimit
            self.p_speed = self.create_publisher(SpeedLimit, "/speed_limit", 5)
            self.create_subscription(SpeedLimit, "/speed_limit_zones", self.on_zone, 5)
        except ImportError:
            self.get_logger().warn("nav2_msgs not installed: no speed limits")
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(CameraInfo, info_topic, lambda m: setattr(self, "K", (m.k[0], m.k[4], m.k[2], m.k[5])),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # Dec 15: on the main PC (navigation run there) the depth crosses Wi-Fi, where reliable big frames back up for
        # seconds when the link stalls (characterization/wifi, Dec 4): a late frame is worth nothing to the map
        depth_be = p.flag("depth_best_effort", False, "take the depth best effort (a height map across Wi-Fi: the main "
                          "PC's); false: reliable, as on the robot")
        self.create_subscription(Image, depth_topic, self.on_depth,
                                 QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT) if depth_be else 2)
        self.create_subscription(Odometry, "/odometry/filtered",
                                 lambda m: setattr(self, "vel", (m.twist.twist.linear.x, m.twist.twist.linear.y)), 5)
        self.create_subscription(Bool, "/arm/out", self.on_out, 10)
        self.create_subscription(String, "/floor_obstacles/label", self.on_label, 10)
        self.create_subscription(String, "/terrain/edges", self.on_edges, latched)
        if color_topic:
            self.create_subscription(Image, color_topic, self.on_color, 1)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.05, self.process)
        self.create_timer(TICK, self.tick)
        self.create_timer(30.0, self.report)
        self.get_logger().info(f"height map from {depth_topic} ({c['name']}) at up to {1 / self.dt:g} Hz -> "
                               f"/floor_obstacles/grid, /speed_limit")

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_map(self, m: OccupancyGrid):
        o = m.info.origin.position
        self.map.geometry(m.info.resolution, o.x, o.y, m.info.width, m.info.height)
        self.walls = np.asarray(m.data, np.int16).reshape(m.info.height, m.info.width) >= 65
        self.map.set_walls(self.walls)                    # by walls and furniture: never fade, not in Nav2's grid

    def on_scan(self, m: LaserScan):
        """The lidar clears the camera's marks it sees through (height_map.lidar_clear), at most lidar_rate."""
        if not self.lidar_on or self.map.res is None:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t - self.t_scan < self.lidar_dt * 0.95:
            return
        try:
            tr = self.tf.lookup_transform(self.map_frame, m.header.frame_id, Time.from_msg(m.header.stamp))
        except Exception:                                  # noqa: BLE001  (SLAM's pose not there yet)
            return
        self.t_scan = t
        if self.laser_tf is None:                          # the scan plane's height over the floor (base_link z 0)
            try:
                lz = self.tf.lookup_transform("base_link", m.header.frame_id, Time()).transform.translation.z
                self.map.scan_h, self.laser_tf = float(lz), True
                self.get_logger().info(f"lidar clearing: the scan plane {1000 * lz:.0f} mm over the floor")
            except Exception:                              # noqa: BLE001
                pass
        p, q = tr.transform.translation, tr.transform.rotation
        yaw = _yaw(q)
        r = np.asarray(m.ranges, np.float32)
        a = yaw + m.angle_min + m.angle_increment * np.arange(len(r))
        r = np.where((r >= m.range_min) & (r <= m.range_max), r, np.inf)
        n = self.map.lidar_clear(t, (p.x, p.y), a, r)
        self.cleared["lidar"] += n

    def on_edges(self, m: String):
        try:
            d = json.loads(m.data)
            n = self.map.set_edges(d.get("edges", []))
            self.get_logger().info(f"/terrain/edges: {n} drawn edges trusted when trust_edges is on")
        except (ValueError, TypeError, KeyError) as e:
            self.get_logger().warn(f"/terrain/edges: {e}")

    def on_zone(self, m):
        if m.speed_limit <= 0:
            self.zone = 0.0
        else:
            self.zone = m.speed_limit / 100.0 * self.vx_max if m.percentage else m.speed_limit

    def pose(self, stamp) -> tuple | None:
        try:
            tr = self.tf.lookup_transform(self.map_frame, "base_link", Time.from_msg(stamp))
        except Exception:
            return None
        p = tr.transform.translation
        return p.x, p.y, _yaw(tr.transform.rotation)

    def camera_pose(self, frame_id: str) -> bool:
        """The camera's pose on base_link from TF (static: looked up once). False until found; after 5 s without it the
        config's drawn pose is used, said once, and TF is still tried."""
        if self.cam_src and self.cam_src != "config?":
            return True
        try:
            tr = self.tf.lookup_transform("base_link", frame_id, Time())
        except Exception:                                  # noqa: BLE001  (not yet on /tf_static)
            now = self.now()
            self.t_cam_warn = self.t_cam_warn or now
            if self.cam_src != "config?" and now - self.t_cam_warn > 5.0:
                self.cam_src = "config?"
                self.get_logger().warn(f"no base_link -> {frame_id} on TF after 5 s: the config's camera pose "
                                       f"({self.T[:3, 3].round(3).tolist()}) is used until it comes")
            return self.cam_src == "config?"
        q, p = tr.transform.rotation, tr.transform.translation
        x, y, z, w = q.x, q.y, q.z, q.w
        T = np.eye(4)
        T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
        T[:3, 3] = (p.x, p.y, p.z)
        moved = float(np.linalg.norm(T[:3, 3] - self.T[:3, 3]))
        turned = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(self.T[:3, :3].T @ T[:3, :3]) - 1) / 2))))
        self.T, self.cam_src = T, "tf"
        down = math.degrees(math.asin(max(-1.0, min(1.0, -T[2, 2]))))   # optical z (the view) below horizontal
        self.get_logger().info(f"camera pose from TF (base_link -> {frame_id}): ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) m, "
                               f"{down:.1f} deg down; {1000 * moved:.0f} mm, {turned:.1f} deg from the config's")
        return True

    def on_out(self, m: Bool):
        if self.out and not m.data:
            pose = self.pose(Time().to_msg())
            if pose is not None:
                self.map.forget(pose[0], pose[1], self.forget_r)
                self.get_logger().info(f"arm in: the map within {self.forget_r:g} m of the robot forgotten")
        self.out = bool(m.data)

    def on_label(self, m: String):
        try:
            r = json.loads(m.data)
            label = str(r["label"])
            if "id" in r:
                it = self.catalog.label(int(r["id"]), label, r.get("note", ""))
                if it is None:
                    raise ValueError(f"no catalog entry {r['id']}")
                x, y, rad = it["x"], it["y"], it["size"] / 2 + 0.05
                self.cat_dirty = True
            else:
                x, y, rad = float(r["x"]), float(r["y"]), float(r.get("r", 0.1))
            n = self.map.set_label(x, y, rad, label)
            self.get_logger().info(f"label {label} at ({x:.2f}, {y:.2f}): {n} cells")
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().warn(f"label {m.data!r}: {e}")

    def on_color(self, m: Image):
        if m.encoding != "rgb8":
            return
        rgb = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
        self.color = (m.header.stamp, rgb)

    def _crop(self, it: dict):
        """A 160 px crop of the newest colour frame round a thing (None: no fresh frame, or not in it)."""
        if self.color is None or self.K is None:
            return None
        stamp, rgb = self.color
        if self.now() - (stamp.sec + stamp.nanosec * 1e-9) > 0.5:
            return None
        pose = self.pose(stamp)
        if pose is None:
            return None
        c, s_ = math.cos(pose[2]), math.sin(pose[2])
        bx = c * (it["x"] - pose[0]) + s_ * (it["y"] - pose[1])          # the thing in base_link
        by = -s_ * (it["x"] - pose[0]) + c * (it["y"] - pose[1])
        pc = self.T[:3, :3].T @ (np.array([bx, by, it["top"] / 2]) - self.T[:3, 3])
        if pc[2] < 0.1:
            return None
        fx, fy, cx, cy = self.K
        u, v = fx * pc[0] / pc[2] + cx, fy * pc[1] / pc[2] + cy
        half = int(max(24, min(120, fx * (it["size"] / 2 + 0.08) / pc[2])))
        H, W = rgb.shape[:2]
        if not (0 <= u < W and 0 <= v < H):
            return None
        u0, v0 = int(u) - half, int(v) - half
        tile = np.zeros((2 * half, 2 * half, 3), np.uint8)
        a0, b0 = max(0, v0), max(0, u0)
        a1, b1 = min(H, v0 + 2 * half), min(W, u0 + 2 * half)
        tile[a0 - v0:a1 - v0, b0 - u0:b1 - u0] = rgb[a0:a1, b0:b1]
        k = np.linspace(0, 2 * half - 1, 160).astype(int)              # nearest-neighbour to 160 x 160
        return tile[k][:, k]

    def catalog_step(self, t: float, pose):
        """New things into the catalog (with a crop when possible); the catalog and the tiles out when changed."""
        for th in self.map.things(self.cls, pose[0], pose[1], walls=self.walls):
            it = self.catalog.add(th, t)
            if it is not None:
                self.cat_dirty = True
                crop = self._crop(it)
                if crop is not None:
                    self.crops[it["id"]] = crop
                self.get_logger().info(f"catalog: {it['cls']} {it['id']} at ({it['x']:.2f}, {it['y']:.2f}), "
                                       f"{it['size'] * 100:.0f} cm across, {it['top'] * 100:.0f} cm up")
        if not self.cat_dirty:
            return
        self.cat_dirty = False
        tiles = [it["id"] for it in reversed(self.catalog.unlabelled()) if it["id"] in self.crops][:6]
        img = np.zeros((320, 480, 3), np.uint8)
        for k, i in enumerate(tiles):
            r, c = divmod(k, 3)
            img[r * 160:(r + 1) * 160, c * 160:(c + 1) * 160] = self.crops[i]
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height, msg.width, msg.encoding, msg.step = 320, 480, "rgb8", 480 * 3
        msg.data = img.tobytes()
        self.tiles_msg = msg
        self.p_tiles.publish(msg)
        doc = {"items": self.catalog.items, "tiles": tiles, "map_frame": self.map_frame}
        self.p_cat.publish(String(data=json.dumps(doc)))
        try:
            self.cat_path.parent.mkdir(parents=True, exist_ok=True)
            self.cat_path.write_text(json.dumps({"items": self.catalog.items}, indent=1))
        except OSError as e:
            self.get_logger().warn(f"catalog not saved: {e}")

    def on_depth(self, m: Image):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        # the camera is alive when frames arrive, not when one is done: on the loaded Pi a frame waits 0.3-0.7 s for
        # SLAM's pose and ~0.2 s to process, and "camera silent" capped the speed while frames came at 6 Hz (Dec 3)
        self.map.t_frame = max(self.map.t_frame, t)
        if self.K is None or t - self.t_last < self.dt * 0.95:
            return
        if self.out:                       # counted: a run blind behind the arm says so (Nov 25: a whole Explore)
            self.t_last = t
            self.skip["arm out"] += 1
            return
        if self.map.res is None:
            self.skip["no map"] += 1
            return
        if not self.camera_pose(m.header.frame_id or "d435_depth_optical_frame"):
            self.skip["no camera pose"] += 1
            return
        z = decode_depth(m.encoding, bytes(m.data), m.height, m.width)
        if z is not None:
            self.t_last = t
            if self.pending is not None:
                self.skip["no pose"] += 1
            self.pending = (m.header.stamp, t, z)
            self.process()

    def process(self):
        """The pending frame, once TF has the base at its stamp (dropped after 1 s)."""
        if self.pending is None:
            return
        stamp, t, z = self.pending
        pose = self.pose(stamp)
        if pose is None:
            if self.now() - t > 1.0:
                self.pending = None
                self.skip["no pose"] += 1
            return
        self.pending = None
        if self.out:
            return
        w0 = time.perf_counter()
        pts = hm.frame_points(DepthFrame(t, z, self.K, self.T), self.stride, self.rng)
        if pts is not None:
            pts = np.c_[to_frame(pts[:, :2], pose), pts[:, 2]]
        self.map.update(t, pts, to_frame(self.T[None, :2, 3], pose)[0])
        self.ms.append(1000 * (time.perf_counter() - w0))

    def tick(self):
        """5 Hz: the speed limit; at publish_rate the grids and the state."""
        t = self.now()
        if self.map.res is None:
            return
        pose = self.pose(Time().to_msg())
        if pose is not None:                               # the robot's own trail: walkable, and driven over
            last = getattr(self, "_walk_last", None)       # (height_map.walk)
            if last is not None and math.hypot(pose[0] - last[0], pose[1] - last[1]) < 1.0:
                n0 = self.map.n_driven
                self.map.walk(last[0], last[1], pose[0], pose[1], t=t)
                self.cleared["driven"] += self.map.n_driven - n0
            self._walk_last = (pose[0], pose[1])
        if t - self.t_cls >= self.pub_dt or self.cls is None or self.cls.shape != self.map.shape:
            self.cls, self.t_cls = self.map.classes(t, None if pose is None else pose[:2]), t
            self.t_near = t
            self._grid(self.p_grid, self.map.occupancy(self.cls))
            self._grid(self.p_cls, (self.cls.astype(np.int16) * 20).astype(np.int8).ravel())
        elif self.near_dt > 0 and pose is not None and t - self.t_near >= self.near_dt * 0.95:
            # the cells round the robot only, several times a second: the far ones can't have changed (Dec 4)
            self.t_near = t
            self.cls = self.map.classes_window(t, self.cls, pose[:2], self.near_r)
            self._update(pose)
        if pose is None or self.cls is None:
            return
        if self.t_cls == t:
            self.catalog_step(t, pose)
        if self.tiles_msg is not None and time.monotonic() - self.t_tiles >= 1.0:
            self.t_tiles = time.monotonic()
            self.tiles_msg.header.stamp = self.get_clock().now().to_msg()
            self.p_tiles.publish(self.tiles_msg)
        vx, vy = self.vel
        heading = pose[2] + (math.atan2(vy, vx) if math.hypot(vx, vy) > 0.08 else 0.0)   # (height_map.V_STOP 0.15)
        v, why = self.map.speed_limit(self.cls, t, pose[0], pose[1], heading, self.vx_max)
        if self.zone > 0 and self.zone < v:
            v, why = self.zone, "a floor-edge zone"
        limited = v < self.vx_max - 1e-6
        if self.p_speed is not None:
            msg = self.SpeedLimit()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.map_frame
            msg.percentage = False
            msg.speed_limit = float(v) if limited else 0.0
            self.p_speed.publish(msg)
        self.limit, self.why = (v if limited else 0.0), why
        if int(t * 2) != int((t - TICK) * 2):
            counts = {hm.NAMES[k]: int(np.sum(self.cls == k)) for k in range(len(hm.NAMES))}
            blind = "arm out" if self.out else "camera silent" if t - self.map.t_frame > 1.0 else None
            self.p_state.publish(String(data=json.dumps({"speed_limit": round(self.limit, 2), "why": why,
                                                         "blind": blind, "cells": counts, "t": round(t, 1)})))

    def _grid(self, pub, data):
        g = self.map
        m = OccupancyGrid()
        m.header.frame_id = self.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = float(g.res)
        m.info.height, m.info.width = g.shape
        m.info.origin.position.x, m.info.origin.position.y = g.origin
        m.info.origin.orientation.w = 1.0
        m.data = array.array("b", np.ascontiguousarray(data, np.int8).tobytes())   # (a list: ~10x the time on a Pi)
        pub.publish(m)

    def _update(self, pose):
        """The grid's cells round the robot (near_radius) to Nav2 as an OccupancyGridUpdate."""
        if self.p_upd is None:
            return
        _, sl = self.map.window(pose[0], pose[1], self.near_r)
        if sl is None:
            return
        occ = self.map.occupancy(self.cls).reshape(self.map.shape)[sl]
        u = self.GridUpdate()
        u.header.frame_id = self.map_frame
        u.header.stamp = self.get_clock().now().to_msg()
        u.x, u.y = int(sl[1].start), int(sl[0].start)
        u.height, u.width = occ.shape
        u.data = array.array("b", np.ascontiguousarray(occ).tobytes())
        self.p_upd.publish(u)

    def report(self):
        skipped = ", ".join(f"{v} {k}" for k, v in self.skip.items() if v)
        if self.ms or skipped:
            ms = f", {np.median(self.ms):.0f} ms median, {max(self.ms):.0f} max" if self.ms else ""
            self.get_logger().info(f"{len(self.ms)} frames in 30 s{ms}{f' (skipped: {skipped})' if skipped else ''}; "
                                   f"speed limit {self.limit:.2f} ({self.why}); floor {1000 * self.map.z:+.0f} mm on "
                                   f"the map's datum, {self.map.n_unreg} of {self.map.n_reg + self.map.n_unreg} "
                                   f"overlapping frames dropped as not agreeing; cleared {self.cleared['lidar']} cells "
                                   f"seen through by the lidar, {self.cleared['driven']} driven over")
        self.cleared = dict.fromkeys(self.cleared, 0)
        self.ms = []
        self.skip = dict.fromkeys(self.skip, 0)


def main():
    rclpy.init()
    n = HeightMapNode()
    try:
        spin(n)                                            # omni_params.spin: rclpy's EventsExecutor (AGENTS.md)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
