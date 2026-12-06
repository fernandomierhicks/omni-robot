"""The robot's TF copied to /offload/tf and /offload/tf_static, on the PC, for the shadow nodes (README.md, Phase B).

The shadow slam_toolbox and height map run with /tf and /tf_static remapped to /offload/*: they read the robot's
transforms from here and whatever they broadcast (slam_toolbox's map -> odom) stays on /offload/tf, so the robot's own
tree can't get a second parent for odom. Static transforms are gathered by child frame and republished as one latched
message, the way tf2 expects them.

It also sends the PC SLAM's map -> odom alone on /offload/map_odom for the takeover arbiter (arbiter.py).

  python3 tf_relay.py          (shadow.sh starts it: domain 0, the Pi as static peer)
"""
from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


def main():
    rclpy.init(args=["--ros-args", "--disable-rosout-logs"])
    n = Node("offload_tf_relay")
    dyn = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.VOLATILE)
    static = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = n.create_publisher(TFMessage, "/offload/tf", dyn)
    pub_s = n.create_publisher(TFMessage, "/offload/tf_static", static)
    statics = {}

    def on_static(m: TFMessage):
        changed = False
        for t in m.transforms:
            if statics.get(t.child_frame_id) != t:
                statics[t.child_frame_id] = t
                changed = True
        if changed:
            pub_s.publish(TFMessage(transforms=list(statics.values())))
            n.get_logger().info(f"static frames: {sorted(statics)}")

    def on_tf(m: TFMessage):
        # map -> odom stays out: on /offload/tf only the PC's SLAM may publish it (the robot's, or the takeover
        # arbiter's copy of the PC's own, would echo back as if the PC were alive: arbiter.py)
        keep = [t for t in m.transforms if not (t.header.frame_id == "map" and t.child_frame_id == "odom")]
        if keep:
            pub.publish(TFMessage(transforms=keep) if len(keep) < len(m.transforms) else m)

    n.create_subscription(TFMessage, "/tf", on_tf, dyn)

    # The takeover arbiter on the Pi (arbiter.py) needs only the PC SLAM's map -> odom: picked out here, on the PC, and
    # sent alone at <= 20 Hz on /offload/map_odom, rather than the Pi taking the whole /offload/tf back over Wi-Fi.
    # The relay drops the robot's map -> odom (above), so any on /offload/tf is the PC SLAM's.
    from geometry_msgs.msg import TransformStamped
    pub_m2o = n.create_publisher(TransformStamped, "/offload/map_odom", 10)
    last = [0.0]

    def on_offload_tf(m: TFMessage):
        for t in m.transforms:
            if t.header.frame_id == "map" and t.child_frame_id == "odom":
                now = n.get_clock().now().nanoseconds * 1e-9
                if now - last[0] >= 0.05:
                    last[0] = now
                    pub_m2o.publish(t)

    n.create_subscription(TFMessage, "/offload/tf", on_offload_tf, dyn)
    n.create_subscription(TFMessage, "/tf_static", on_static, static)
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
