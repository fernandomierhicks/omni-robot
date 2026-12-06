"""host_agent: one on each computer (Dec 5). Publishes hosts.HostMonitor's report on /omni/hosts once a second (the
computer's load per core, temperature, memory, the modules running there with their CPU), which the console shows as a
rack per computer.

role robot: the robot computer (omni_bringup launches it). role pc: the main PC (ros/tools/pc_agent.sh, in WSL), which
also runs the PC's SLAM when the robot asks for it (latched /omni/pc/request, the console's "SLAM on: Main PC";
omni_slam pc_slam.PcSlam) and reports the job in its report's "pc_slam". The robot falls back to its own SLAM by itself
when this goes quiet (omni_slam slam_arbiter), so this agent stopping, or the PC, is safe.
"""
from __future__ import annotations

import json
import os
from pathlib import Path

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from omni_params import Params
from omni_params.spin import spin
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from omni_console.hosts import HostMonitor

LATCHED = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class HostAgent(Node):
    def __init__(self):
        super().__init__("host_agent")
        p = Params(self)
        self.role = p.text("role", "robot", "this computer: robot (the robot computer) | pc (the main PC: runs PC SLAM "
                                            "on request)")
        rate = p.number("rate", 1.0, "Hz: reports on /omni/hosts", (0.2, 5.0))
        host = p.text("host_name", "", "the name shown; '' = the hostname")
        self.mon = HostMonitor(self.role, host or None)
        self.pub = self.create_publisher(String, "/omni/hosts", 10)
        self.slam = None
        if self.role == "pc":
            from omni_slam.pc_slam import PcSlam
            home = Path.home()
            maps = p.text("maps_dir", str(home / "omni_ws" / "maps"), "the PC's saved maps (a sim's are here)")
            ssh = p.text("robot_ssh", os.environ.get("OMNI_ROBOT_SSH", ""),
                         "ssh host of the robot computer, to copy a saved map it lacks ('' = only local maps)")
            profile = p.text("slam_profile", "full", "slam_toolbox's profile on the PC (omni_bringup stack: full | pi)")
            rng = p.number("scan_range", 6.0, "m: the scan range SLAM uses (the robot's)", (1.0, 16.0))
            self.group = ReentrantCallbackGroup()
            self.c_get = self.create_client(GetState, "/offload/slam/get_state", callback_group=self.group)
            self.c_set = self.create_client(ChangeState, "/offload/slam/change_state", callback_group=self.group)
            self.slam = PcSlam(self.get_logger().info, home / ".ros" / "omni_pc_slam", maps,
                               home / ".ros" / "omni_pc_slam" / "maps", robot_ssh=ssh, profile=profile,
                               scan_range=rng, lifecycle_up=self.lifecycle_up)
            self.create_subscription(String, "/omni/pc/request", self.on_request, LATCHED)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(f"host_agent up: role {self.role} on {self.mon.host}")

    def on_request(self, m: String):
        try:
            req = json.loads(m.data).get("slam")
        except (ValueError, AttributeError):
            self.get_logger().warn(f"bad /omni/pc/request: {m.data[:120]}")
            return
        self.slam.want(req)

    def lifecycle_up(self, node: str, timeout_s: float) -> bool:
        """Configure + activate the PC's slam_toolbox (it runs without its launch file's lifecycle steps). Called from
        PcSlam's thread: waits on futures while the executor runs the replies."""
        import time
        t_end = time.monotonic() + timeout_s
        if not self.c_get.wait_for_service(timeout_sec=timeout_s):
            return False
        while time.monotonic() < t_end:
            f = self.c_get.call_async(GetState.Request())
            if not self._wait(f, 3.0):
                continue
            sid = f.result().current_state.id
            if sid == State.PRIMARY_STATE_ACTIVE:
                return True
            tr = {State.PRIMARY_STATE_UNCONFIGURED: Transition.TRANSITION_CONFIGURE,
                  State.PRIMARY_STATE_INACTIVE: Transition.TRANSITION_ACTIVATE}.get(sid)
            if tr is None:
                time.sleep(0.5)
                continue
            req = ChangeState.Request()
            req.transition.id = tr
            self._wait(self.c_set.call_async(req), 15.0)
        return False

    @staticmethod
    def _wait(f, timeout_s) -> bool:
        import time
        t_end = time.monotonic() + timeout_s
        while not f.done() and time.monotonic() < t_end:
            time.sleep(0.05)
        return f.done() and f.result() is not None

    def tick(self):
        extra = {"pc_slam": self.slam.state()} if self.slam is not None else None
        self.pub.publish(String(data=json.dumps(self.mon.report(extra))))

    def shutdown(self):
        if self.slam is not None:
            self.slam.shutdown()


def main():
    rclpy.init()
    n = HostAgent()
    try:
        spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        n.shutdown()


if __name__ == "__main__":
    main()
