"""pc_relay, on the PC: the robot's TF copied to /offload/tf and /offload/tf_static for the PC's SLAM, and that SLAM's
map -> odom picked out and sent alone on /offload/map_odom (<= 20 Hz) for the robot's slam_arbiter (Dec 5; from the
characterization/wifi bench's shadow/tf_relay.py). omni_console's host_agent (role pc) starts it with the PC's SLAM.

The PC's slam_toolbox runs with /tf and /tf_static remapped to /offload/*: it reads the robot's transforms from here
and its own map -> odom stays on /offload/tf, so the robot's tree never gets a second parent for odom. The robot's own
map -> odom (the arbiter's) is dropped on the way in: on /offload/tf only the PC's SLAM may publish it, or the PC
would seem alive with its SLAM dead. Static transforms are gathered by child frame and republished as one latched
message, the way tf2 expects them.
"""
from __future__ import annotations

import rclpy
from geometry_msgs.msg import TransformStamped
from omni_params.spin import spin
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

DYN = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100, reliability=ReliabilityPolicy.RELIABLE,
                 durability=DurabilityPolicy.VOLATILE)
STATIC = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL)


def is_map_odom(t) -> bool:
    return t.header.frame_id == "map" and t.child_frame_id == "odom"


class Relay(Node):
    def __init__(self):
        super().__init__("pc_relay")
        self.pub = self.create_publisher(TFMessage, "/offload/tf", DYN)
        self.pub_s = self.create_publisher(TFMessage, "/offload/tf_static", STATIC)
        self.pub_m2o = self.create_publisher(TransformStamped, "/offload/map_odom", 10)
        self.statics = {}
        self.last = 0.0
        self.create_subscription(TFMessage, "/tf", self.on_tf, DYN)
        self.create_subscription(TFMessage, "/tf_static", self.on_static, STATIC)
        self.create_subscription(TFMessage, "/offload/tf", self.on_offload_tf, DYN)

    def on_static(self, m: TFMessage):
        changed = False
        for t in m.transforms:
            if self.statics.get(t.child_frame_id) != t:
                self.statics[t.child_frame_id] = t
                changed = True
        if changed:
            self.pub_s.publish(TFMessage(transforms=list(self.statics.values())))

    def on_tf(self, m: TFMessage):
        keep = [t for t in m.transforms if not is_map_odom(t)]
        if keep:
            self.pub.publish(TFMessage(transforms=keep) if len(keep) < len(m.transforms) else m)

    def on_offload_tf(self, m: TFMessage):
        for t in m.transforms:
            if is_map_odom(t):
                now = self.get_clock().now().nanoseconds * 1e-9
                if now - self.last >= 0.05:
                    self.last = now
                    self.pub_m2o.publish(t)


def main():
    rclpy.init(args=None)
    n = Relay()
    try:
        spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
