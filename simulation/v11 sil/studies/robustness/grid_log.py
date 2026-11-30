"""Records what the height map calls obstacles (/floor_obstacles/grid, every 3 s of wall time) and the console's
Explore info, for a robustness run (WSL, the ROS environment sourced): OUT/floor/NNNN.npz (grid, origin, res, sim t)
and OUT/console.jsonl. Stops on SIGINT.

    python3 grid_log.py OUT
"""

import json
import signal
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def main():
    out = Path(sys.argv[1])
    (out / "floor").mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Node("rb_grid_log", parameter_overrides=[Parameter("use_sim_time", value=True)])
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    st = dict(k=0, t_grid=0.0, t_stat=0.0)
    con = open(out / "console.jsonl", "a")

    def on_grid(m):
        if time.time() - st["t_grid"] < 3.0:
            return
        st["t_grid"] = time.time()
        g = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        np.savez_compressed(out / "floor" / f"{st['k']:04d}.npz", grid=g, ox=m.info.origin.position.x,
                            oy=m.info.origin.position.y, res=m.info.resolution,
                            t=m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec)
        st["k"] += 1

    def on_status(m):
        if time.time() - st["t_stat"] < 2.0:
            return
        st["t_stat"] = time.time()
        try:
            s = json.loads(m.data)
        except ValueError:
            return
        con.write(json.dumps(dict(t=node.get_clock().now().nanoseconds * 1e-9, mission=s.get("mission"),
                                  task=s.get("task"), explore=s.get("explore"), stuck=s.get("stuck"))) + "\n")
        con.flush()

    node.create_subscription(OccupancyGrid, "/floor_obstacles/grid", on_grid, latched)
    node.create_subscription(String, "/console/status", on_status, 5)
    signal.signal(signal.SIGINT, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    con.close()


if __name__ == "__main__":
    main()
