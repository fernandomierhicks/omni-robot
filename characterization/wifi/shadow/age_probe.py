"""On the robot computer: how old each result is when it reaches the robot, the robot's own against the PC's shadow
(README.md, Phase B). Ages are the Pi's clock minus the message's stamp, and every stamp here comes from the Pi's clock
(the scan's, which slam_toolbox's pose and the height map's grid carry on), so the PC's clock never enters.

  python3 age_probe.py [--seconds 60] [--out results/probe_LABEL.json]
  (offload.sh probe S LABEL: domain 0, LOCALHOST discovery + the PC as static peer, so it hears /offload/*)

Per stream: messages, rate, age at arrival (p50 / p95 / max ms), the longest silence. /scan_filtered's age is the
floor (what the scan itself costs to reach a node on the Pi); /pose vs /offload/pose is SLAM here vs SLAM on the PC;
the floor grids likewise. A stream that never arrives is reported as such (the robot's SLAM publishes /pose only on
scans it matches: none while parked).
"""
from __future__ import annotations

import argparse
import json
import math
import statistics as st
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

STREAMS = [   # name, topic, type, qos
    ("scan", "/scan_filtered", LaserScan, "sensor"),
    ("pose_robot", "/pose", PoseWithCovarianceStamped, "rel"),
    ("pose_pc", "/offload/pose", PoseWithCovarianceStamped, "rel"),
    ("map_robot", "/map", OccupancyGrid, "latched"),
    ("map_pc", "/offload/map", OccupancyGrid, "latched"),
    ("grid_robot", "/floor_obstacles/grid_updates", OccupancyGridUpdate, "rel"),
    ("grid_pc", "/offload/floor_obstacles/grid_updates", OccupancyGridUpdate, "rel"),
    ("floor_robot", "/floor_obstacles/grid", OccupancyGrid, "latched"),
    ("floor_pc", "/offload/floor_obstacles/grid", OccupancyGrid, "latched"),
]


def q(v, p):
    v = sorted(v)
    return round(v[min(len(v) - 1, int(p / 100 * len(v)))], 1) if v else None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seconds", type=float, default=60)
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    rclpy.init(args=["--ros-args", "--disable-rosout-logs"])
    n = Node("offload_age_probe")
    rec = {name: [] for name, *_ in STREAMS}         # (arrival wall time, age ms)
    for name, topic, typ, kind in STREAMS:
        if kind == "sensor":
            qos = qos_profile_sensor_data
        elif kind == "latched":
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        else:
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        def cb(m, name=name):
            t = time.time()
            s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            rec[name].append((t, (t - s) * 1e3))
        n.create_subscription(typ, topic, cb, qos)
    odo = []                                          # (wall time, planar speed m/s): the speed ramp (README "Speed ramp")

    def odo_cb(m):
        odo.append((time.time(), math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)))
    n.create_subscription(Odometry, "/odometry/filtered", odo_cb, QoSProfile(depth=10))
    t0 = time.time()
    t_end = t0 + a.seconds
    next_print = t0 + 10
    while time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
        if time.time() >= next_print:
            next_print += 10
            print("  ".join(f"{k} {len(v)}" for k, v in rec.items()), flush=True)
    res = {"test": "age_probe", "time": time.strftime("%Y-%m-%dT%H:%M:%S"), "seconds": a.seconds, "streams": {}}
    for name, topic, *_ in STREAMS:
        v = rec[name]
        if len(v) > 1 and v[0][0] - t0 < 0.5 and name.startswith(("map", "floor")):
            v = v[1:]                                  # a latched message delivered at start is old by design
        ages = [x[1] for x in v]
        ts = [x[0] for x in v]
        g = [b - x for x, b in zip(ts, ts[1:])]
        res["streams"][name] = {"topic": topic, "n": len(v),
                                "hz": round(len(v) / a.seconds, 2),
                                "age_ms": {"p50": q(ages, 50), "p95": q(ages, 95), "max": round(max(ages), 1)
                                           if ages else None, "mean": round(st.fmean(ages), 1) if ages else None},
                                "longest_gap_s": round(max(g), 2) if g else None}
    if odo:                                           # how fast it really went, and the SLAM poses while it moved
        moving = [t for t, v in odo if v > 0.2]
        dt = [b[0] - x[0] for x, b in zip(odo, odo[1:])]
        step = st.median(dt) if dt else 0.0
        res["odom"] = {"v_max": round(max(v for _, v in odo), 3), "moving_s": round(len(moving) * step, 2)}
        for name in ("pose_robot", "pose_pc"):
            ts = [x[0] for x in rec[name]]
            res["odom"][f"{name}_while_moving"] = sum(
                1 for t in ts if any(abs(t - m) < step for m in moving)) if moving else 0
    print(json.dumps(res, indent=1))
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(json.dumps(res, indent=1))
        print(f"-> {a.out}")


if __name__ == "__main__":
    main()
