"""loc_monitor: the robot checks its own localization against the saved map, knows the house's doors, and
relocalizes when lost (Nov 28; ROS-free cores scanmatch, lochealth, doors).

Subscribes scan_topic (/scan_filtered)  sensor_msgs/LaserScan: up to rate Hz
           TF map -> base_link            the localizer's pose at each scan's stamp (slam_toolbox or AMCL)
           /map                           nav_msgs/OccupancyGrid (latched): the saved map the robot localizes on, taken
                                          once per map (its first message after the console's map changes)
           /console/status                std_msgs/String JSON: the map's name (its places file's doors), whether
                                          SLAM is mapping (nothing to check against then: the monitor idles) and
                                          slam.await_pose (a map just loaded, the operator yet to say where the robot
                                          is: no search of its own until then, Dec 2)
           /localization/relocalize       std_msgs/String: "" or JSON {"x", "y", "r"}: search now (the whole map, or a
                                          disc), as when lost
Publishes  /localization/health           std_msgs/String JSON, 2 Hz: level OK / DEGRADED / POOR / LOST, speed_scale,
                                          reasons, relocalize (null | "searching" | why it isn't accepted yet),
                                          explained (the share of the scan the map explains at the believed pose)
           /doors/state                   std_msgs/String JSON, 1 Hz: {"map", "doors": {name: {state shut / ajar /
                                          open / unknown, open 0..1, confidence, age s, rooms, hinge, shut}}}
           /initialpose                   geometry_msgs/PoseWithCovarianceStamped: an accepted relocalization (slam_
                                          toolbox's localization and AMCL both take it)
Doors are tracked only while the health is OK (a lost robot sees doors where there are none); their swings are left
out of the health's share (an opened or shut door is a change, not an error).
"""

from __future__ import annotations

import json
import math
import os
import threading
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from omni_params import Params
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from omni_params.spin import spin

from omni_slam.doors import DoorTracker, doors_from_places
from omni_slam.lochealth import Reloc, RelocConfig, ScanHealth, ScanHealthConfig
from omni_slam.scanmatch import Fix, MapField, explain, relocalize


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class LocMonitor(Node):
    def __init__(self):
        super().__init__("loc_monitor")
        p = Params(self)
        self.scan_topic = p.text("scan_topic", "/scan_filtered", "the lidar scan checked against the map")
        self.maps_dir = Path(p.text("maps_dir", os.environ.get("OMNI_MAPS_DIR", str(Path.home() / "omni_ws" / "maps")),
                                    "where the maps' places files (doors) are"))
        self.rate = p.number("rate", 4.0, "Hz: scans checked at most", (0.5, 20.0), live=self, attr="rate")
        hc = ScanHealthConfig()
        hc.ok = p.number("ok_explained", hc.ok, "the map explains at least this share of the scan: OK", (0.0, 1.0),
                         live=hc, attr="ok")
        hc.lost = p.number("lost_explained", hc.lost, "below this share for lost_after_s: LOST", (0.0, 1.0), live=hc,
                           attr="lost")
        hc.lost_after_s = p.number("lost_after_s", hc.lost_after_s, "s: how long the share stays low before LOST",
                                   (0.0, 30.0), live=hc, attr="lost_after_s")
        hc.window_s = p.number("window_s", hc.window_s, "s: the median's window", (0.2, 30.0), live=hc, attr="window_s")
        hc.jump_m = p.number("jump_m", hc.jump_m, "m: the localizer's correction moving this far in jump_window_s is a "
                             "jump (DEGRADED a while)", (0.1, 20.0), live=hc, attr="jump_m")
        hc.jump_window_s = p.number("jump_window_s", hc.jump_window_s, "s", (0.5, 60.0), live=hc, attr="jump_window_s")
        rc = RelocConfig()
        rc.fix_explained = p.number("reloc_explained", rc.fix_explained,
                                    "a relocalization counts when the map explains this share of the scan there",
                                    (0.0, 1.0), live=rc, attr="fix_explained")
        rc.margin = p.number("reloc_margin", rc.margin, "its score over the best pose elsewhere (a look-alike room)",
                             (0.0, 1.0), live=rc, attr="margin")
        self.auto_reloc = p.flag("auto_relocalize", True, "search the whole map when LOST", live=self,
                                 attr="auto_reloc")
        self.door_range = p.number("door_range", 6.0, "m: doors further than this aren't judged", (1.0, 15.0))
        self.local_r = p.number("reloc_local_r", 2.0, "m: of two near-equal fits, the one this near the last good pose "
                                "wins", (0.5, 10.0), live=self, attr="local_r")
        self.health = ScanHealth(hc)
        self.reloc = Reloc(rc)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.field = None
        self.map_name = None
        self.map_key = None
        self.want_map = True
        self.mapping = False
        self.await_pose = False              # the console waits for the operator to say where the robot is
        self.doors = DoorTracker([], self.door_range)
        self.ignore = ()
        self.laser = {}
        self.t_last = -1.0
        self.last_scan = None                # (t, pts base_link (N, 2), origin map, ends map)
        self.search = None                   # the relocalization thread
        self.search_req = None
        self.reloc_note = None
        self.last_ok = None                  # (t, pose): the last pose the health called OK (breaks a near-tie)
        self.lock = threading.Lock()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(LaserScan, self.scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(String, "/console/status", self.on_status, 2)
        self.create_subscription(String, "/localization/relocalize", self.on_reloc_req, 2)
        self.p_health = self.create_publisher(String, "/localization/health", 5)
        self.p_doors = self.create_publisher(String, "/doors/state", 2)
        self.p_init = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 2)
        self.create_timer(0.5, self.on_health_tick)
        self.create_timer(1.0, self.on_doors_tick)
        self.get_logger().info(f"loc_monitor on {self.scan_topic}: health from the saved map, doors, relocalization")

    # -- inputs ---------------------------------------------------------------------------------------------------
    def on_status(self, m: String):
        try:
            s = json.loads(m.data)
        except ValueError:
            return
        name = s.get("map")
        slam = s.get("slam") or {}
        self.mapping = slam.get("mode") == "mapping"
        # a map just loaded and the operator hasn't said where the robot is (Dec 2): no search of our own until then
        self.await_pose = bool(slam.get("await_pose"))
        if name != self.map_name:
            self.map_name = name
            self.want_map = True
            self.health.reset()
            self.reloc.reset()
            extras = {}
            try:
                extras = json.loads((self.maps_dir / f"{name}.places.json").read_text()) if name else {}
            except (OSError, ValueError):
                pass
            doors = doors_from_places(extras)
            self.doors = DoorTracker(doors, self.door_range)
            self.ignore = tuple((float(d.hinge[0]), float(d.hinge[1]), d.width + 0.10) for d in doors)
            self.get_logger().info(f"map '{name}': {len(doors)} doors")

    def on_map(self, m: OccupancyGrid):
        i = m.info
        key = (i.width, i.height, round(i.origin.position.x, 3), round(i.origin.position.y, 3))
        if not self.want_map and key == self.map_key:
            return
        d = np.asarray(m.data, dtype=np.int16).reshape(i.height, i.width)
        self.field = MapField(d >= 65, i.resolution, i.origin.position.x, i.origin.position.y, free=(d >= 0) & (d <= 25))
        self.map_key, self.want_map = key, False
        self.get_logger().info(f"map field: {i.width} x {i.height} at {i.resolution} m")

    def on_reloc_req(self, m: String):
        try:
            a = json.loads(m.data) if m.data.strip() else {}
        except ValueError:
            a = {}
        self.search_req = a if isinstance(a, dict) else {}
        self.reloc.reset()

    def laser_pose(self, frame):
        if frame not in self.laser:
            try:
                T = self.tf.lookup_transform("base_link", frame, Time())
            except Exception:
                return None
            self.laser[frame] = (T.transform.translation.x, T.transform.translation.y, yaw_of(T.transform.rotation))
        return self.laser[frame]

    def on_scan(self, m: LaserScan):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if t - self.t_last < 1.0 / max(self.rate, 0.1) or self.field is None or self.mapping:
            return
        lp = self.laser_pose(m.header.frame_id)
        if lp is None:
            return
        try:
            T = self.tf.lookup_transform("map", "base_link", Time(seconds=t, clock_type=self.get_clock().clock_type))
        except Exception:
            return
        self.t_last = t
        pose = (T.transform.translation.x, T.transform.translation.y, yaw_of(T.transform.rotation))
        try:                                               # the localizer's correction: jumps (ScanHealth.correction)
            C = self.tf.lookup_transform("map", "odom", Time(seconds=t, clock_type=self.get_clock().clock_type))
            self.health.correction(t, C.transform.translation.x, C.transform.translation.y)
        except Exception:
            pass
        r = np.asarray(m.ranges, float)
        a = lp[2] + m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > max(m.range_min, 0.15)) & (r < min(m.range_max, 12.0))
        pts = np.stack([lp[0] + r[ok] * np.cos(a[ok]), lp[1] + r[ok] * np.sin(a[ok])], axis=1)   # base_link
        e = explain(self.field, pose, pts, self.ignore)
        level = self.health.update(t, e.explained, e.n)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        origin = np.array([pose[0] + c * lp[0] - s * lp[1], pose[1] + s * lp[0] + c * lp[1]])
        ends = np.stack([pose[0] + c * pts[:, 0] - s * pts[:, 1], pose[1] + s * pts[:, 0] + c * pts[:, 1]], axis=1)
        with self.lock:
            self.last_scan = (t, pts, origin, ends)
        if level == "OK":
            self.doors.update(origin, ends, t)
            self.last_ok = (t, pose)
        if (level == "LOST" and self.auto_reloc and not self.await_pose) or self.search_req is not None:
            self.start_search()

    # -- relocalization -------------------------------------------------------------------------------------------
    def start_search(self):
        if self.search is not None and self.search.is_alive():
            return
        req, self.search_req = self.search_req or {}, None
        with self.lock:
            scan = self.last_scan
        if scan is None:
            return
        self.reloc_note = "searching"
        self.search = threading.Thread(target=self.run_search, args=(scan, req), daemon=True)
        self.search.start()

    def run_search(self, scan, req):
        t, pts = scan[0], scan[1]
        guess = (req["x"], req["y"]) if "x" in req and "y" in req else None
        fix = relocalize(self.field, pts, guess=guess, radius=req.get("r") if guess else None)
        # two places fit about equally: the one within local_r of the last good pose wins (drift, slip or a bump
        # is likelier than a kidnap). Never a search limited to that disc: after a real kidnap every candidate there
        # is wrong and the best wrong one still fits (Nov 28, sim: 4.5 m off, the map explaining 76% of the scan)
        if (fix is not None and fix.runner_up is not None and self.last_ok is not None
                and fix.score - fix.runner_score < self.reloc.c.margin):
            near = [math.hypot(p[0] - self.last_ok[1][0], p[1] - self.last_ok[1][1]) <= self.local_r
                    for p in (fix.pose, fix.runner_up)]
            if near[0] != near[1]:
                pose_near = fix.pose if near[0] else fix.runner_up
                fix = Fix(pose_near, max(fix.score, fix.runner_score), explain(self.field, pose_near, pts).explained,
                          None, 0.0, fix.n)
        pose = self.reloc.offer(fix)
        if pose is None:
            self.reloc_note = self.reloc.why_not(fix)
            if self.reloc.fixes:                      # one good fix: look again at once (the next scan)
                self.search_req = dict(req)
            return
        self.publish_initial(pose, t)
        self.health.reset()
        self.health.quiet_until = t + 5.0                  # the correction moves now on purpose
        self.reloc_note = None
        self.get_logger().warn(f"relocalized at ({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.0f} deg), "
                               f"the map explaining {100 * fix.explained:.0f}% of the scan")

    def publish_initial(self, pose, t):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(pose[0]), float(pose[1])
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.05 ** 2
        cov[35] = math.radians(3) ** 2
        m.pose.covariance = cov
        self.p_init.publish(m)

    # -- outputs --------------------------------------------------------------------------------------------------
    def on_health_tick(self):
        if self.field is None or self.mapping:
            return
        reasons = []
        busy = self.search is not None and self.search.is_alive()
        note = "searching" if busy else self.reloc_note
        if self.await_pose and not busy:
            reasons.append("waiting for the robot's position")
        elif self.health.level == "LOST":
            reasons.append("relocalizing" if note == "searching" else f"relocalization: {note}" if note else "lost")
        self.p_health.publish(String(data=json.dumps(self.health.as_dict(reasons, note))))

    def on_doors_tick(self):
        if not self.doors.beliefs:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        out = {}
        for k, b in self.doors.beliefs.items():
            s = b.state()
            d = b.door
            out[k] = dict(state=s["state"], open=s["open"], confidence=s["confidence"],
                          age=None if s["seen"] is None else round(now - s["seen"], 1), rooms=list(d.rooms),
                          hinge=[round(float(v), 3) for v in d.hinge], shut=[round(float(v), 3) for v in d.shut],
                          outside=d.outside)
        self.p_doors.publish(String(data=json.dumps(dict(map=self.map_name, doors=out))))


def main():
    rclpy.init()
    n = LocMonitor()
    try:
        spin(n)                                       # EventsExecutor (omni_params): /tf wakes it ~100x a second
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
