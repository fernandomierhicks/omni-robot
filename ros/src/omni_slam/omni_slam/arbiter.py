"""Which SLAM gives the robot its map -> odom when SLAM runs on the PC (Dec 5, Fernando: "when I enable PC SLAM it
overrides the robot's; if the robot doesn't hear from the PC's SLAM it falls back to its own"). ROS-free; the node is
slam_arbiter_node.py, the PC's half is pc_slam.py (run by omni_console's host_agent on the PC).

  pc     (preferred) the PC's slam_toolbox, localizing on the same saved map (or mapping from the same start), its
         map -> odom sent to the robot on /offload/map_odom (pc_relay_node.py)
  robot  (fallback)  the robot's own slam_toolbox, kept running in standby (no map -> odom of its own): its /pose
         (map -> base_link) times odom -> base_link at that stamp, inverted

The PC counts as lost when its map -> odom hasn't arrived for lost_s (1.5 s: Wi-Fi stalls of 0.5-0.7 s hold the last
correction, as slam_toolbox itself does between scans); it is taken back after regain_s (5 s) of steady arrivals.
From the characterization/wifi bench (shadow/arbiter.py, Dec 5), where it was tried on the Pi.
"""
from __future__ import annotations

import math


def compose(a, b):
    """(x, y, yaw): a then b."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def map_odom(map_base, odom_base):
    """map -> odom from base_link in map and in odom at the same instant."""
    return compose(map_base, inverse(odom_base))


class SourcePicker:
    """The source of map -> odom: "pc" while the PC's arrives, else "robot", back to "pc" after regain_s steady."""

    def __init__(self, lost_s: float = 1.5, regain_s: float = 5.0, start: str = "robot"):
        self.lost_s, self.regain_s = lost_s, regain_s
        self.src = start
        self.t_pc = None            # the PC's last map -> odom (monotonic s)
        self.pc_since = None        # the start of the PC's current run of steady arrivals
        self.switches = []          # (t, to, why)

    def pc_heard(self, now: float):
        if self.t_pc is None or now - self.t_pc > self.lost_s:
            self.pc_since = now
        self.t_pc = now

    def pc_ok(self, now: float) -> bool:
        return self.t_pc is not None and now - self.t_pc <= self.lost_s

    def pick(self, now: float, robot_ready: bool) -> str:
        """The source now; switches (and says why) when the PC goes silent or has been steady long enough. With the
        robot's own not ready yet, the PC is kept even when silent (nothing better to give)."""
        if self.src == "pc" and not self.pc_ok(now) and robot_ready:
            age = "missing" if self.t_pc is None else f"{now - self.t_pc:.1f} s old"
            self._switch(now, "robot", f"the PC's map -> odom is {age}")
        elif (self.src == "robot" and self.pc_ok(now) and self.pc_since is not None
              and now - self.pc_since >= self.regain_s):
            self._switch(now, "pc", f"the PC steady for {now - self.pc_since:.0f} s")
        return self.src

    def _switch(self, now, to, why):
        self.switches.append((now, to, why))
        self.src = to

    def pc_age(self, now: float):
        return None if self.t_pc is None else now - self.t_pc
