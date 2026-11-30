"""Log a run's scans for offline localization-health work (WSL, the ROS env, the run's ROS_DOMAIN_ID): every
/scan_filtered at up to 4 Hz with the robot's map -> base_link at the scan's stamp, the sim's truth (/ground_truth/odom
through /sim/origin, the map frame) and base_link -> laser, saved to OUT/scans.npz on INT; /localization/health and
/doors/state as they come (sim time) to OUT/health.jsonl and OUT/doors.jsonl.
python3 scan_log.py OUT"""
import math
import signal
import sys
from pathlib import Path

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
rclpy.init()
n = Node("loc_scan_log", parameter_overrides=[Parameter("use_sim_time", value=True)])
buf = tf2_ros.Buffer(cache_time=Duration(seconds=30))
tf2_ros.TransformListener(buf, n)
st = dict(origin=None, truth=[], pending=[], last=-1.0, laser=None)
rec = dict(t=[], ranges=[], mpose=[], tpose=[])
meta = {}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def on_origin(m):
    st["origin"] = (m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))


def on_truth(m):
    if st["origin"] is None:
        return
    ox, oy, oyaw = st["origin"]
    wx, wy = m.pose.pose.position.x, m.pose.pose.position.y
    c, s = math.cos(-oyaw), math.sin(-oyaw)
    t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
    st["truth"].append((t, c * (wx - ox) - s * (wy - oy), s * (wx - ox) + c * (wy - oy),
                        yaw_of(m.pose.pose.orientation) - oyaw))
    st["truth"] = st["truth"][-400:]


def on_scan(m):
    t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
    if t - st["last"] < 0.25:
        return
    st["last"] = t
    if not meta:
        meta.update(angle_min=m.angle_min, angle_increment=m.angle_increment, range_min=m.range_min,
                    range_max=m.range_max, frame=m.header.frame_id)
    st["pending"].append((t, np.asarray(m.ranges, np.float32), m.header.frame_id))


def flush():
    """Scans 0.5 s old: their map pose (the TF has caught up) and the nearest truth."""
    now = n.get_clock().now().nanoseconds * 1e-9
    keep = []
    for t, r, frame in st["pending"]:
        if now - t < 0.5:
            keep.append((t, r, frame))
            continue
        try:
            T = buf.lookup_transform("map", "base_link", Time(seconds=t, clock_type=n.get_clock().clock_type))
            mp = (T.transform.translation.x, T.transform.translation.y, yaw_of(T.transform.rotation))
            if st["laser"] is None:
                L = buf.lookup_transform("base_link", frame, Time())
                st["laser"] = (L.transform.translation.x, L.transform.translation.y, yaw_of(L.transform.rotation))
        except Exception:
            continue
        tr = min(st["truth"], key=lambda x: abs(x[0] - t), default=None)
        if tr is None or abs(tr[0] - t) > 0.1:
            continue
        rec["t"].append(t); rec["ranges"].append(r); rec["mpose"].append(mp); rec["tpose"].append(tr[1:])
    st["pending"] = keep


def save(*_):
    if rec["t"]:
        np.savez_compressed(out / "scans.npz", t=np.array(rec["t"]), ranges=np.stack(rec["ranges"]),
                            mpose=np.array(rec["mpose"]), tpose=np.array(rec["tpose"]),
                            laser=np.array(st["laser"] or (0, 0, 0)), **{k: v for k, v in meta.items() if k != "frame"})
    rclpy.try_shutdown()
    sys.exit(0)


fh, fd = open(out / "health.jsonl", "w"), open(out / "doors.jsonl", "w")


def jsonl(f):
    def cb(m):
        f.write(f'{{"t": {n.get_clock().now().nanoseconds * 1e-9:.2f}, "d": {m.data}}}' + "\n")
        f.flush()
    return cb


n.create_subscription(String, "/localization/health", jsonl(fh), 5)
n.create_subscription(String, "/doors/state", jsonl(fd), 5)
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(PoseStamped, "/sim/origin", on_origin, latched)
n.create_subscription(Odometry, "/ground_truth/odom", on_truth, 50)
n.create_subscription(LaserScan, "/scan_filtered", on_scan, qos_profile_sensor_data)
n.create_timer(0.25, flush)
signal.signal(signal.SIGINT, save)
signal.signal(signal.SIGTERM, save)
try:
    rclpy.spin(n)
except Exception:
    save()
