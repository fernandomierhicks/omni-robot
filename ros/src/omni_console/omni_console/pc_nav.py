"""The main PC's Nav2 and height map job (Dec 15; the robot's side is nav_host.py). host_agent (role pc) runs it when the
robot asks (latched /omni/pc/request "nav": on, seq, depth): nav_stack.launch.py at the PC's profile (full: MPPI 2000 x
30 at 20 Hz, the 12 m local costmap at 5 Hz; the height map at 5 Hz on every pixel, its depth best effort across
Wi-Fi), on the robot's ROS domain, so the robot's console, missions and AI use it by the same names.

  - It starts only for a new seq: a job that failed or was stopped for losing the robot stays off until the robot asks
    again (the robot has by then fallen back to its own: both must never run).
  - **It stops by itself** when the robot's own host_agent hasn't been heard for LOST_ROBOT_S (state failed, "lost the
    robot"), before the robot falls back (nav_host.FALLBACK_S) and starts its own.
  - state(): off | starting (the process up, Nav2 not yet active) | running (Nav2 active) | stopping (until the process
    has ended: the robot waits for that) | failed, with seq, detail and up_s.
"""
from __future__ import annotations

import threading
import time
from pathlib import Path

from omni_console.child_proc import ChildProc

LOST_ROBOT_S = 10.0    # s: no word from the robot this long: the job stops (nav_host.FALLBACK_S is longer). Not shorter:
                       # the PC's reports reached the robot 7-9 s late while its Nav2 came up (Dec 15, the robot parked)
LOST_ROBOT_START_S = 60.0  # s: the same while the job starts (Dec 16: the robot's reports stopped arriving for 10 s+
                           # 50 s into the start, DDS discovery of its Nav2 swamping the Pi). It must stay below
                           # nav_host.PC_START_S less the stop (5 s): the robot starts its own only after that


def nav_cmd(profile: str, depth: bool) -> list:
    return ["ros2", "launch", "omni_bringup", "nav_stack.launch.py", f"profile:={profile}",
            f"depth:={'true' if depth else 'false'}", "depth_best_effort:=true"]


class PcNav:
    def __init__(self, log, run_dir, profile: str = "full", clock=time.monotonic, proc_factory=ChildProc):
        self.log, self.run_dir, self.profile, self.clock = log, Path(run_dir), profile, clock
        self.proc_factory = proc_factory
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.proc = None
        self.seq = None                     # the seq of the job last started (or refused)
        self.status, self.detail = "off", ""
        self.t_start = None
        self.active = False                 # Nav2's lifecycle manager says active (host_agent asks)
        self.lock = threading.Lock()
        # a copy an earlier agent left: reaped by ChildProc's pgid file
        self.proc_factory("pc_nav", nav_cmd(profile, False), self.run_dir / "nav_stack.log", log=log)

    def want(self, req: dict | None):
        """The robot's request (its "nav" part)."""
        req = req or {}
        if not req.get("on"):
            if self.status in ("starting", "running"):
                self._stop("off", "the robot asked")
            elif self.status == "failed":
                self.status = "off"         # the robot has taken it back: say so plainly
            return
        if req.get("seq") == self.seq:
            return                          # this job already started (running, or failed: stays off)
        self.seq = req.get("seq")
        if self.status in ("starting", "running", "stopping"):
            self._stop("off", "a new request")
        threading.Thread(target=self._start, args=(bool(req.get("depth")), self.seq), daemon=True).start()

    def _start(self, depth: bool, seq):
        with self.lock:
            while self.status == "stopping":
                time.sleep(0.1)
            if seq != self.seq:
                return
            self.proc = self.proc_factory("pc_nav", nav_cmd(self.profile, depth), self.run_dir / "nav_stack.log",
                                          log=self.log)
            ok, msg = self.proc.start()
            self.status, self.detail = ("starting", "") if ok else ("failed", msg)
            self.t_start, self.active = self.clock(), False
            self.log(f"PC Nav2 {'starting' if ok else 'failed'}: profile {self.profile}"
                     f"{', the height map' if depth else ''}{'' if ok else ' (' + msg + ')'}")

    def _stop(self, then: str, why: str):
        p, self.proc = self.proc, None
        self.status, self.detail, self.active = "stopping", why, False

        def run():
            if p is not None:
                p.stop(wait=True)
            self.status = then
            self.log(f"PC Nav2 stopped ({why})")
        threading.Thread(target=run, daemon=True).start()

    def tick(self, robot_age_s: float | None, active: bool | None = None):
        """Once a second: robot_age_s, how long since the robot's host_agent was heard (None: never); active, Nav2's
        lifecycle manager's answer (None: unknown)."""
        if active is not None:
            self.active = bool(active)
        if self.status not in ("starting", "running"):
            return
        if self.proc is not None and self.proc.died():
            self._stop("failed", f"it ended: {self.proc.last_line() or 'no word'}")
            return
        limit = LOST_ROBOT_S if self.status == "running" else LOST_ROBOT_START_S
        if robot_age_s is None or robot_age_s > limit:
            self._stop("failed", "lost the robot (no word for "
                       f"{'ever' if robot_age_s is None else f'{robot_age_s:.0f} s'})")
            return
        self.status = "running" if self.active else "starting"

    def state(self) -> dict:
        up = round(self.clock() - self.t_start) if self.t_start is not None and self.status in ("starting", "running") else None
        return dict(state=self.status, seq=self.seq, detail=self.detail, up_s=up, profile=self.profile)

    def shutdown(self):
        p, self.proc = self.proc, None
        if p is not None:
            p.stop(wait=True)
