"""Configure and activate a lifecycle node by its services (shadow.sh: slam_toolbox is a lifecycle node in Jazzy; its
own launch file does this, a bare `ros2 run` doesn't). Not the ros2 CLI: its daemon would keep whatever discovery
settings the first call had.

  python3 lifecycle_up.py NODE [--timeout 30]
"""
from __future__ import annotations

import argparse
import sys
import time

import rclpy
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("node")
    ap.add_argument("--timeout", type=float, default=30)
    a = ap.parse_args()
    rclpy.init(args=["--ros-args", "--disable-rosout-logs"])
    n = Node("offload_lifecycle")
    get = n.create_client(GetState, f"/{a.node}/get_state")
    change = n.create_client(ChangeState, f"/{a.node}/change_state")
    if not get.wait_for_service(timeout_sec=a.timeout):
        print(f"{a.node}: no lifecycle services in {a.timeout:.0f} s (not a lifecycle node, or not up)")
        sys.exit(1)

    def state() -> str:
        f = get.call_async(GetState.Request())
        rclpy.spin_until_future_complete(n, f, timeout_sec=10)
        return f.result().current_state.label if f.result() else "?"

    for tid, want in ((Transition.TRANSITION_CONFIGURE, "inactive"), (Transition.TRANSITION_ACTIVATE, "active")):
        s = state()
        if s == "active":
            break
        if s == want:
            continue
        f = change.call_async(ChangeState.Request(transition=Transition(id=tid)))
        rclpy.spin_until_future_complete(n, f, timeout_sec=30)
        ok = bool(f.result() and f.result().success)
        print(f"{a.node}: transition {tid} -> {'ok' if ok else 'FAILED'}")
        if not ok:
            sys.exit(1)
        time.sleep(0.3)
    print(f"{a.node}: {state()}")


if __name__ == "__main__":
    main()
