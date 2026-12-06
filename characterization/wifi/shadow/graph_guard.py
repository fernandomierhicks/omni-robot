"""What the PC offers inside the robot's ROS graph (README.md, Phase B): every topic's publishers and every service, by
node. Ours are the nodes named offload_* or living in the /offload namespace; any of them publishing a topic or offering
a service outside /offload/* (or its own private /<node>/...) fails the check. Run in WSL on the robot's domain with
the Pi as static peer (shadow.sh guard). Exit 0 = clean, 1 = a leak (listed), 2 = the robot's graph not seen.

Services matter as much as topics: slam_toolbox offers slam_toolbox/serialize_map and friends under a fixed name, and
the robot's console calls /slam_toolbox/serialize_map to save a map: a twin offering it could answer instead.
Allowed topics besides those: /rosout (off in our nodes) and /parameter_events (every node's; nothing on the robot
acts on another node's).
"""
from __future__ import annotations

import sys
import time

import rclpy
from rclpy.node import Node

ALLOWED = ("/rosout", "/parameter_events")
ROBOT_MARKERS = ("/mcu/state", "/scan_filtered", "/console/status")
SELF = "offload_guard"


def ours(name: str, ns: str) -> bool:
    return name != SELF and (name.startswith("offload_") or ns == "/offload" or ns.startswith("/offload/"))


def inside(name: str, ns: str, entity: str) -> bool:
    fq = (ns.rstrip("/") + "/" + name)
    return entity.startswith("/offload/") or entity.startswith(fq + "/") or entity in ALLOWED


def main():
    rclpy.init(args=["--ros-args", "--disable-rosout-logs"])
    n = Node(SELF)
    t_end = time.monotonic() + 6.0
    while time.monotonic() < t_end:
        rclpy.spin_once(n, timeout_sec=0.2)
    topics = dict(n.get_topic_names_and_types())
    seen = [m for m in ROBOT_MARKERS if m in topics]
    mine, leaks = {}, []
    for t in sorted(topics):
        for info in n.get_publishers_info_by_topic(t):
            if ours(info.node_name, info.node_namespace):
                key = (info.node_namespace.rstrip("/") + "/" + info.node_name)
                mine.setdefault(key, {"pub": [], "srv": []})["pub"].append(t)
                if not inside(info.node_name, info.node_namespace, t):
                    leaks.append((key, "publishes", t))
    for name, ns in n.get_node_names_and_namespaces():
        if not ours(name, ns):
            continue
        key = ns.rstrip("/") + "/" + name
        try:
            srvs = n.get_service_names_and_types_by_node(name, ns)
        except Exception as e:                                     # a node that left meanwhile
            print(f"  {key}: services not read ({e})")
            continue
        for s, _ in srvs:
            mine.setdefault(key, {"pub": [], "srv": []})["srv"].append(s)
            if not inside(name, ns, s):
                leaks.append((key, "offers", s))
    print(f"robot graph: {len(topics)} topics; markers seen {seen or 'NONE'}")
    for key, d in sorted(mine.items()):
        print(f"  {key}: publishes {', '.join(sorted(set(d['pub']))) or '-'}; "
              f"{len(d['srv'])} services, all private or /offload" if not any(k == key for k, *_ in leaks)
              else f"  {key}: publishes {', '.join(sorted(set(d['pub'])))}; services {', '.join(d['srv'])}")
    if not seen:
        print("NOT CONNECTED: the robot's topics aren't visible (Pi address? robot step running?)")
        sys.exit(2)
    if leaks:
        print("LEAK: our nodes reach into the robot's own names:")
        for key, verb, ent in leaks:
            print(f"  {key} {verb} {ent}")
        sys.exit(1)
    print("clean: our nodes publish and serve only under /offload/* or their own names" if mine
          else "clean: no offload node is running")


if __name__ == "__main__":
    main()
