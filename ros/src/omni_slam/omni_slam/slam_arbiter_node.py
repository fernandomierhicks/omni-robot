"""slam_arbiter: the robot's map -> odom and /map while SLAM runs on the PC (arbiter.py; Dec 5, Fernando). The console
starts it (as its child, like slam_toolbox) when the operator picks "SLAM on: PC", with the robot's own slam_toolbox in
standby (no map -> odom, its map on robot_map_topic); it stops it when SLAM comes back to the robot.

In:  /offload/map_odom (TransformStamped, the PC's map -> odom, pc_relay on the PC), /offload/map (the PC's map),
     robot_map_topic (the robot's own map), /pose (the robot's slam_toolbox), /odometry/filtered (the EKF).
Out: map -> odom on /tf at `rate`, stamped on this clock + transform_timeout (as slam_toolbox does), so the PC's clock
     never matters; /map (latched): the source's; /slam_arbiter/state (String JSON, 2 Hz): source, the PC's age, the
     two estimates' difference, switches.
If this node dies nothing publishes map -> odom: Nav2 stops on stale TF (safe). The console restarts the robot's SLAM
normally when it stops it.
"""
from __future__ import annotations

import bisect
import json
import math
import time
from collections import deque

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from omni_params import Params
from omni_params.spin import spin
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from omni_slam.arbiter import SourcePicker, map_odom

DYN = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100, reliability=ReliabilityPolicy.RELIABLE,
                 durability=DurabilityPolicy.VOLATILE)
LATCHED = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def stamp_s(s):
    return s.sec + s.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Arbiter(Node):
    def __init__(self):
        super().__init__("slam_arbiter")
        p = Params(self)
        lost = p.number("lost_s", 1.5, "s: the PC's map -> odom older than this: the robot's own SLAM takes over",
                        (0.3, 10.0))
        regain = p.number("regain_s", 5.0, "s: the PC's steady this long: it takes back over", (0.5, 60.0))
        start = p.text("start", "robot", "the source at start (robot | pc): robot until the PC has been steady")
        self.timeout = p.number("transform_timeout", 0.2, "s: map -> odom stamped this far ahead (slam_toolbox's)",
                                (0.0, 1.0))
        rate = p.number("rate", 20.0, "Hz: map -> odom published", (5.0, 50.0))
        robot_map = p.text("robot_map_topic", "/slam_robot/map", "the robot's own slam_toolbox's map in standby")
        self.pick = SourcePicker(lost, regain, "pc" if start == "pc" else "robot")
        self.odom = deque(maxlen=500)                # (t, x, y, yaw): odom -> base_link, ~5 s at 100 Hz
        self.m2o = {"pc": None, "robot": None}
        self.maps = {"pc": None, "robot": None}
        self.n = {"pc": 0, "robot": 0}
        self.pub_tf = self.create_publisher(TFMessage, "/tf", DYN)
        self.pub_map = self.create_publisher(OccupancyGrid, "/map", LATCHED)
        self.pub_state = self.create_publisher(String, "/slam_arbiter/state", 10)
        self.create_subscription(TransformStamped, "/offload/map_odom", self.on_pc, 10)
        self.create_subscription(OccupancyGrid, "/offload/map", lambda m: self.on_map("pc", m), LATCHED)
        self.create_subscription(OccupancyGrid, robot_map, lambda m: self.on_map("robot", m), LATCHED)
        self.create_subscription(PoseWithCovarianceStamped, "/pose", self.on_pose, 10)
        self.create_subscription(Odometry, "/odometry/filtered", self.on_odom, 20)
        self.create_timer(1.0 / rate, self.tick)
        self.create_timer(0.5, self.state)
        self.last_src = self.pick.src
        self.get_logger().info(f"slam_arbiter up: the PC's SLAM preferred, the robot's the fallback (start {start})")

    def on_pc(self, t: TransformStamped):
        r = t.transform
        self.m2o["pc"] = (r.translation.x, r.translation.y, yaw_of(r.rotation))
        self.pick.pc_heard(time.monotonic())
        self.n["pc"] += 1

    def on_odom(self, m: Odometry):
        q = m.pose.pose
        self.odom.append((stamp_s(m.header.stamp), q.position.x, q.position.y, yaw_of(q.orientation)))

    def odom_at(self, t):
        o = self.odom
        if not o or t < o[0][0] or t > o[-1][0] + 0.05:
            return None
        hi = bisect.bisect_left([s[0] for s in o], t)
        if hi >= len(o):
            return o[-1][1:]
        if hi == 0:
            return o[0][1:]
        a, b = o[hi - 1], o[hi]
        f = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
        return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * math.remainder(b[3] - a[3], math.tau))

    def on_pose(self, m: PoseWithCovarianceStamped):
        q = m.pose.pose
        o2b = self.odom_at(stamp_s(m.header.stamp))
        if o2b is None:
            self.get_logger().warn("the robot's SLAM pose is outside the odometry buffer", throttle_duration_sec=5.0)
            return
        self.m2o["robot"] = map_odom((q.position.x, q.position.y, yaw_of(q.orientation)), o2b)
        self.n["robot"] += 1

    def on_map(self, src, m):
        self.maps[src] = m
        if src == self.pick.src:
            self.pub_map.publish(m)

    def tick(self):
        src = self.pick.pick(time.monotonic(), self.m2o["robot"] is not None)
        if src != self.last_src:
            why = self.pick.switches[-1][2] if self.pick.switches else ""
            log = self.get_logger().info if src == "pc" else self.get_logger().warn    # the fallback is the news
            log(f"SLAM source {self.last_src} -> {src}: {why}")
            self.last_src = src
            if self.maps[src] is not None:
                self.pub_map.publish(self.maps[src])
        m2o = self.m2o[src] or self.m2o["pc" if src == "robot" else "robot"]
        if m2o is None:
            return
        t = TransformStamped()
        t.header.stamp = (self.get_clock().now() + Duration(seconds=self.timeout)).to_msg()
        t.header.frame_id, t.child_frame_id = "map", "odom"
        t.transform.translation.x, t.transform.translation.y = m2o[0], m2o[1]
        t.transform.rotation.z, t.transform.rotation.w = math.sin(m2o[2] / 2), math.cos(m2o[2] / 2)
        self.pub_tf.publish(TFMessage(transforms=[t]))

    def state(self):
        now = time.monotonic()
        d = None
        if self.m2o["pc"] and self.m2o["robot"]:
            a, b = self.m2o["pc"], self.m2o["robot"]
            d = dict(dx_m=round(a[0] - b[0], 3), dy_m=round(a[1] - b[1], 3),
                     dyaw_deg=round(math.degrees(math.remainder(a[2] - b[2], math.tau)), 2))
        age = self.pick.pc_age(now)
        last = self.pick.switches[-1] if self.pick.switches else None
        s = dict(source=self.pick.src, pc_age_s=None if age is None else round(age, 2), pc_ok=self.pick.pc_ok(now),
                 n_pc=self.n["pc"], n_robot=self.n["robot"], pc_minus_robot=d, switches=len(self.pick.switches),
                 last_switch=None if last is None else dict(to=last[1], why=last[2]),
                 maps={k: v is not None for k, v in self.maps.items()})
        self.pub_state.publish(String(data=json.dumps(s)))


def main():
    rclpy.init()
    n = Arbiter()
    try:
        spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
