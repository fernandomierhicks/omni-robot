"""The Calibrate tab's sensors run (omni_console mount_cal.py) from the command line: set the drawn poses, start it,
report its progress every few seconds and print what it stored. For the sim (the ROS plumbing of the lidar, IMU and
D435 inputs) or a robot whose console is up; the robot drives about 4 minutes on the spot, 1.2 m clear.

  ROS_DOMAIN_ID=42 OMNI_STATE_DIR=~/.omni_mounts_test OMNI_ROSBRIDGE_PORT=9190 OMNI_VIDEO_PORT=8181 \
      OMNI_CONTROL_PORT=9973 ros/omni.sh arm viewer:=false face:=false web:=false foxglove:=false \
      mcu_port:=5771 servo_port:=5773
  ROS_DOMAIN_ID=42 (jazzy + ~/omni_ws/install sourced) ~/.venvs/omni-ros/bin/python ros/tools/mounts_sim.py \
      [--priors '{"d435_link": {"xyz": [0.198, 0.0175, 0.189], "rpy_deg": [0, 30, 0]}}'] [--timeout 900]
"""
from __future__ import annotations

import argparse
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from omni_interfaces.srv import ConsoleCommand


class Runner(Node):
    def __init__(self):
        super().__init__("mounts_sim")
        self.cli = self.create_client(ConsoleCommand, "/console/command")
        self.p_hb = self.create_publisher(String, "/console/heartbeat", 10)
        self.create_timer(0.5, lambda: self.p_hb.publish(String(data=json.dumps({"id": "mounts_sim"}))))

    def cmd(self, verb, **a):
        if not self.cli.wait_for_service(timeout_sec=30.0):
            return False, "no /console/command", {}
        f = self.cli.call_async(ConsoleCommand.Request(verb=verb, args=json.dumps(a)))
        rclpy.spin_until_future_complete(self, f, timeout_sec=10.0)
        r = f.result()
        if r is None:
            return False, "timeout", {}
        return r.ok, r.message, json.loads(r.data) if r.data else {}

    def wait(self, s):
        t = time.monotonic() + s
        while time.monotonic() < t:
            rclpy.spin_once(self, timeout_sec=0.1)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--priors", default="", help="JSON: drawn poses to save first (calib_priors)")
    ap.add_argument("--timeout", type=float, default=900.0, help="s of wall time for the run")
    a = ap.parse_args()
    rclpy.init()
    n = Runner()
    n.wait(2.0)
    if a.priors:
        print("priors:", n.cmd("calib_priors", **json.loads(a.priors))[:2], flush=True)
    for _ in range(30):                                  # the console needs the robot's odometry first
        ok, msg, _ = n.cmd("calib_mounts_start")
        if ok:
            break
        print("start:", msg, flush=True)
        n.wait(5.0)
    else:
        raise SystemExit("the run didn't start")
    print("started", flush=True)
    t0, last = time.monotonic(), ""
    data = {}
    while time.monotonic() - t0 < a.timeout:
        n.wait(5.0)
        ok, _, data = n.cmd("calib_mounts")
        run = data.get("run") or {}
        line = f"{time.monotonic() - t0:5.0f} s  {run.get('phase')}  {run.get('progress')}  {run.get('text')}"
        if line != last:
            print(line, flush=True)
            last = line
        if run.get("phase") in ("done", "failed") or (not run and time.monotonic() - t0 > 20):
            break
    n.wait(3.0)
    ok, _, data = n.cmd("calib_mounts")
    for k, runs in (data.get("runs") or {}).items():
        if runs:
            r = runs[-1]
            v = r["value"]
            fr = v.get("frame", v)
            print(json.dumps(dict(item=k, passed=r["passed"], failures=r["failures"], metrics=r["metrics"],
                                  xyz=fr.get("xyz"), rpy_deg=fr.get("rpy_deg"), sigma=fr.get("sigma"),
                                  measured=fr.get("measured")), indent=None), flush=True)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
