"""SLAM takeover arbiter, on the Pi: the PC's SLAM drives the robot, the Pi's own SLAM is the fallback (README.md,
"SLAM on the PC, the Pi as fallback", Dec 5).

While it runs, the robot's /map and its map -> odom on /tf come from here, never straight from a slam_toolbox:

  pc  (preferred)  the PC twin's map -> odom, picked out of its /offload/tf on the PC by tf_relay.py and sent alone
                   on /offload/map_odom (20 Hz), and /offload/map (shadow.sh start slam: namespace /offload)
  pi  (fallback)   the robot's own slam_toolbox in standby (takeover_pi.sh: transform_publish_period 0, map_name
                   /slam_pi/map): map -> odom = its /pose (map -> base_link) x (odom -> base_link at that stamp)^-1,
                   the odom from /odometry/filtered (a Python TF listener on the whole /tf cost the Pi 2/3 of a core)

The PC is "lost" when its map -> odom (slam_toolbox republishes it at 50 Hz) hasn't arrived for --lost-s (1.5 s:
the Wi-Fi's 0.5-0.7 s stalls hold the last correction, which is what slam_toolbox does between scans anyway); it is
taken back after --regain-s (5 s) of steady arrivals. The transform is stamped on the Pi's clock (+ transform_timeout,
as slam_toolbox does), so the PC's clock never matters. Status: /offload/arbiter (JSON, 2 Hz) and the log.

If this process dies nothing publishes map -> odom: Nav2 stops on stale TF (safe, not a fallback). takeover.sh off
puts the robot's SLAM back as it was.

  python3 arbiter.py [--lost-s 1.5] [--regain-s 5] [--start pc|pi]
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import time
from collections import deque

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

DYN = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100, reliability=ReliabilityPolicy.RELIABLE,
                 durability=DurabilityPolicy.VOLATILE)
LATCHED = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def compose(a, b):
    """(x, y, yaw) a then b."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def stamp_s(s):
    return s.sec + s.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Arbiter(Node):
    def __init__(self, a):
        super().__init__("slam_arbiter")
        self.a = a
        self.odom = deque(maxlen=500)                # (t, x, y, yaw): the EKF's odom -> base_link, ~5 s at 100 Hz
        self.pub_tf = self.create_publisher(TFMessage, "/tf", DYN)
        self.pub_map = self.create_publisher(OccupancyGrid, "/map", LATCHED)
        self.pub_status = self.create_publisher(String, "/offload/arbiter", 10)
        self.m2o = {"pc": None, "pi": None}          # (x, y, yaw)
        self.maps = {"pc": None, "pi": None}
        self.t_pc = None                             # monotonic time of the PC's last map -> odom
        self.pc_since = None                         # start of the PC's current run of steady arrivals
        self.src = a.start
        self.switches = []
        self.n_pc = self.n_pi = 0
        self.create_subscription(TransformStamped, "/offload/map_odom", self.on_pc_m2o, 10)
        self.create_subscription(OccupancyGrid, "/offload/map", lambda m: self.on_map("pc", m), LATCHED)
        self.create_subscription(OccupancyGrid, "/slam_pi/map", lambda m: self.on_map("pi", m), LATCHED)
        self.create_subscription(PoseWithCovarianceStamped, "/pose", self.on_pi_pose, 10)
        self.create_subscription(Odometry, "/odometry/filtered", self.on_odom, 20)
        self.create_timer(0.05, self.tick)           # 20 Hz, stamped transform_timeout ahead like slam_toolbox's
        self.create_timer(0.5, self.status)
        self.get_logger().info(f"arbiter up, source {self.src}")

    def on_pc_m2o(self, t: TransformStamped):
        r = t.transform
        self.m2o["pc"] = (r.translation.x, r.translation.y, yaw_of(r.rotation))
        now = time.monotonic()
        if self.t_pc is None or now - self.t_pc > self.a.lost_s:
            self.pc_since = now
        self.t_pc = now
        self.n_pc += 1

    def on_odom(self, m: Odometry):
        p = m.pose.pose
        self.odom.append((stamp_s(m.header.stamp), p.position.x, p.position.y, yaw_of(p.orientation)))

    def odom_at(self, t):
        """odom -> base_link at time t, interpolated in the buffer (None outside it)."""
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
        return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]),
                a[3] + f * math.remainder(b[3] - a[3], math.tau))

    def on_pi_pose(self, m: PoseWithCovarianceStamped):
        p = m.pose.pose
        m2b = (p.position.x, p.position.y, yaw_of(p.orientation))
        o2b = self.odom_at(stamp_s(m.header.stamp))
        if o2b is None:
            self.get_logger().warn("pi pose: its stamp is outside the odometry buffer", throttle_duration_sec=5.0)
            return
        self.m2o["pi"] = compose(m2b, inverse(o2b))
        self.n_pi += 1

    def on_map(self, src, m):
        self.maps[src] = m
        if src == self.src:
            self.pub_map.publish(m)

    def switch(self, to, why):
        if to == self.src:
            return
        self.get_logger().warn(f"SLAM source {self.src} -> {to}: {why}")
        self.switches.append(dict(t=time.time(), to=to, why=why))
        self.src = to
        if self.maps[to] is not None:
            self.pub_map.publish(self.maps[to])

    def tick(self):
        now = time.monotonic()
        pc_ok = self.t_pc is not None and now - self.t_pc <= self.a.lost_s
        if self.src == "pc" and not pc_ok and self.m2o["pi"] is not None:
            self.switch("pi", "the PC's map -> odom is " +
                        ("missing" if self.t_pc is None else f"{now - self.t_pc:.1f} s old"))
        elif self.src == "pi" and pc_ok and self.pc_since is not None and now - self.pc_since >= self.a.regain_s:
            self.switch("pc", f"the PC steady for {now - self.pc_since:.0f} s")
        m2o = self.m2o[self.src] or self.m2o["pc" if self.src == "pi" else "pi"]
        if m2o is None:
            return
        t = TransformStamped()
        t.header.stamp = (self.get_clock().now() + Duration(seconds=self.a.transform_timeout)).to_msg()
        t.header.frame_id, t.child_frame_id = "map", "odom"
        t.transform.translation.x, t.transform.translation.y = m2o[0], m2o[1]
        t.transform.rotation.z, t.transform.rotation.w = math.sin(m2o[2] / 2), math.cos(m2o[2] / 2)
        self.pub_tf.publish(TFMessage(transforms=[t]))

    def status(self):
        now = time.monotonic()
        d = None
        if self.m2o["pc"] and self.m2o["pi"]:
            pc, pi = self.m2o["pc"], self.m2o["pi"]
            d = dict(dx_m=round(pc[0] - pi[0], 3), dy_m=round(pc[1] - pi[1], 3),
                     dyaw_deg=round(math.degrees(math.remainder(pc[2] - pi[2], math.tau)), 2))
        s = dict(source=self.src, pc_age_s=None if self.t_pc is None else round(now - self.t_pc, 3),
                 n_pc_tf=self.n_pc, n_pi_pose=self.n_pi, pc_minus_pi=d, switches=len(self.switches),
                 last_switch=self.switches[-1] if self.switches else None,
                 maps={k: v is not None for k, v in self.maps.items()})
        self.pub_status.publish(String(data=json.dumps(s)))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--lost-s", type=float, default=1.5)
    ap.add_argument("--regain-s", type=float, default=5.0)
    ap.add_argument("--start", choices=("pc", "pi"), default="pc")
    ap.add_argument("--transform-timeout", type=float, default=0.2)   # slam_mapping.yaml's
    a = ap.parse_args()
    rclpy.init()
    n = Arbiter(a)
    try:
        from rclpy.experimental import EventsExecutor
        ex = EventsExecutor()
    except ImportError:
        from rclpy.executors import SingleThreadedExecutor
        ex = SingleThreadedExecutor()
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
