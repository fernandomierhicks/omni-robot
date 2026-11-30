"""Log an Explore run's internals to OUT (WSL, the ROS env, the run's ROS_DOMAIN_ID): omni::OmniFollower's
/FastFollow/state (sim time) to follow_state.jsonl and every /FastFollow/line to lines.json; the console's /console/events
(skips, back-outs, blocks, the second pass) to console_events.jsonl; and every new /map to maps/NNNN.npz (data int8, res,
ox, oy, t), so each goal can be replayed offline on the map Explore planned on (replay_goals.py).
python3 follow_log.py OUT"""
import json
import sys
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Path as PathMsg
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
(out / "maps").mkdir(exist_ok=True)
rclpy.init()
n = Node("follow_log", parameter_overrides=[Parameter("use_sim_time", value=True)])
fs = open(out / "follow_state.jsonl", "w")
fe = open(out / "console_events.jsonl", "w")
lines = []
nmap = [0]


def now():
    return n.get_clock().now().nanoseconds * 1e-9


def on_state(m):
    d = json.loads(m.data)
    d["t"] = now()
    fs.write(json.dumps(d) + "\n"); fs.flush()


def on_line(m):
    lines.append(dict(t=now(), pts=[[p.pose.position.x, p.pose.position.y] for p in m.poses]))
    (out / "lines.json").write_text(json.dumps(lines))


def on_event(m):
    try:
        d = json.loads(m.data)
    except ValueError:
        d = dict(text=m.data)
    fe.write(json.dumps(dict(t=now(), ev=d)) + "\n"); fe.flush()


def on_map(m):
    i = m.info
    d = np.asarray(m.data, dtype=np.int8).reshape(i.height, i.width)
    np.savez_compressed(out / "maps" / f"{nmap[0]:04d}.npz", data=d, res=i.resolution, ox=i.origin.position.x,
                        oy=i.origin.position.y, t=now())
    nmap[0] += 1


latched = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(String, "/FastFollow/state", on_state, 50)
n.create_subscription(PathMsg, "/FastFollow/line", on_line, latched)
n.create_subscription(String, "/console/events", on_event, 50)
n.create_subscription(OccupancyGrid, "/map", on_map,
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
try:
    rclpy.spin(n)
except (KeyboardInterrupt, Exception):
    pass
