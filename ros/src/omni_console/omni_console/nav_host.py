"""Where Nav2 and the height map run: the robot computer or the main PC (Dec 15, Fernando: "build the Nav2 and a height
map run on main PC button, similar to the SLAM one"). ROS-free: mission_node ticks it once a second with what the PC's
host_agent reports, starts and stops the robot's own job (a ChildProc running nav_stack.launch.py) as it says, and
publishes request() to the PC (latched /omni/pc/request "nav"); the PC's side is pc_nav.py.

Measured on the robot (Dec 15, parked, characterization/wifi): Nav2 on the PC takes the Pi from 64 to 43% busy; with the
D435's depth, Nav2 and the height map on the PC from 72 to 46%. The PC runs Nav2's full profile and the full height map.

**Never both at once.** The two jobs share every node name (each lifecycle manager would drive the other's nodes), so:
  - to the PC: the robot's job is stopped first, and only once it has ended is the PC asked (request on, a new seq);
  - back to the robot: the PC is told off, and the robot's job starts only when the PC no longer reports its job as
    starting, running or stopping (or the PC has been silent FALLBACK_S, by when pc_nav's watchdog stopped it: it
    stops its job after LOST_ROBOT_S without the robot's reports);
  - a (re)started console waits BOOT_HOLD_S for the PC's word before starting its own.

**Falls back by itself** (the robot keeps navigating, slower, on the Pi): the PC silent FALLBACK_S once its job has run
(not while it starts: see _fallback_why), its job failed (it died, or lost the robot), or not running PC_START_S after
it was asked. The request goes off and stays off: moving it to
the PC again is the operator's choice, never automatic (a switch mid-route drops the goal).

The stop path never depends on this: mode_manager's lidar guard is on the robot, and without the PC's /cmd_vel the
robot stops (its command timeout).
"""
from __future__ import annotations

import threading
import time

BOOT_HOLD_S = 5.0      # s: a new console listens this long for a PC still running the job before starting its own
FALLBACK_S = 18.0      # s: the PC's agent silent this long while the job runs there: back to the robot. Longer than
                       # pc_nav.LOST_ROBOT_S plus its stop (ChildProc: SIGKILL after 5 s): the PC's has ended by then.
                       # 6 s fell back on every try (Dec 15): the PC's reports came 7-9 s late as its Nav2 came up
PC_START_S = 90.0      # s: asked, and the PC's job not running after this: back to the robot
RESTART_S = 30.0       # s: the robot's own job died: started again at most this often
PC_BUSY = ("starting", "running", "stopping")


class NavHost:
    def __init__(self, local, depth: bool, clock=time.monotonic, log=print):
        """local: the robot's own job (child_proc.ChildProc: start, stop(wait), alive, died, last_line)."""
        self.local, self.depth, self.clock, self.log = local, bool(depth), clock, log
        self.host = "robot"                 # where it should run
        self.seq = 0                        # the PC's job asked for (each ask a new one: pc_nav restarts only for that)
        self.t0 = clock()
        self.t_asked = None                 # when the PC was asked (request on)
        self.pc_ran = False                 # the PC's job (this seq) reported running: from then on silence counts
        self.t_heard = None                 # when the PC's agent was last heard
        self.t_local = None                 # when the robot's job was last started
        self.pc = None                      # the PC's last pc_nav report
        self.stopping = False               # the robot's job being stopped (until it has ended)
        self.request_on = False
        self.detail = ""

    # -- the operator ------------------------------------------------------------------------------------------------
    def want(self, host: str) -> str:
        if host == self.host:
            return f"Navigation already runs on the {'main PC' if host == 'pc' else 'robot'}"
        self.host, self.detail = host, ""
        if host == "pc":
            # from the wall clock (Dec 16): a restarted console counting from 1 again reused a seq the PC had
            # already run and stopped, and the PC (which starts only for a new seq) ignored the ask
            self.seq = max(self.seq + 1, int(time.time() * 1000))
            self.t_asked = None             # set when the request goes out (after the robot's job has ended)
            self.pc_ran = False
            return "Navigation moves to the main PC: the robot's Nav2 stops, then the PC's starts"
        self.request_on = False
        return "Navigation moves back to the robot: the PC's Nav2 stops, then the robot's starts"

    # -- once a second -------------------------------------------------------------------------------------------------
    def tick(self, pc_fresh: bool, pc_nav: dict | None) -> list:
        """pc_fresh: the PC's host_agent heard (hosts.FRESH_S); pc_nav: its report's "pc_nav". Returns events
        [(level, text)]."""
        now = self.clock()
        ev = []
        if pc_fresh:
            self.t_heard, self.pc = now, pc_nav
            if pc_nav and pc_nav.get("seq") == self.seq and pc_nav.get("state") == "running":
                self.pc_ran = True
        elif self.t_heard is None or now - self.t_heard >= FALLBACK_S:
            self.pc = None                  # an old word from a PC gone quiet counts for nothing
        if self.host == "pc":
            if self.local.alive() or self.stopping:
                self._stop_local()          # the PC is asked only once the robot's job has ended
                return ev
            if not self.request_on:
                self.request_on, self.t_asked = True, now
            why = self._fallback_why(now, pc_fresh)
            if why:
                self.host, self.request_on, self.detail = "robot", False, why
                ev.append(("warn", f"Navigation back on the robot: {why}"))
        if self.host == "robot":
            self.request_on = False
            pc_busy = bool(self.pc and self.pc.get("state") in PC_BUSY)
            if (not self.local.alive() and not self.stopping and not pc_busy and now - self.t0 >= BOOT_HOLD_S
                    and (self.t_local is None or now - self.t_local >= RESTART_S or not self.local.died())):
                if self.local.died():
                    ev.append(("warn", f"The robot's Nav2 ended ({self.local.last_line() or 'no word'}): starting it again"))
                ok, msg = self.local.start()
                self.t_local = now
                if not ok:
                    ev.append(("error", msg))
                else:
                    self.log("Nav2 started on the robot")
        return ev

    def _fallback_why(self, now: float, pc_fresh: bool) -> str:
        # Silence counts only once the PC's job has run (Dec 16): while it starts, the robot heard none of the PC's
        # reports for 19 s+ on a clean link (DDS discovery of its Nav2's endpoints swamps the Pi's processes), and
        # nothing navigates then anyway; PC_START_S still bounds the start
        quiet = now - (self.t_heard if self.t_heard is not None else self.t_asked)
        if self.pc_ran and not pc_fresh and quiet >= FALLBACK_S:
            return f"the main PC went quiet ({quiet:.0f} s)"
        ours = bool(self.pc and self.pc.get("seq") == self.seq)
        if ours and self.pc.get("state") == "failed":
            return f"the main PC's Nav2 failed ({self.pc.get('detail') or 'no detail'})"
        if now - self.t_asked >= PC_START_S and not (ours and self.pc.get("state") == "running"):
            return f"the main PC's Nav2 didn't start in {PC_START_S:.0f} s"
        return ""

    def _stop_local(self):
        if self.stopping:
            return
        self.stopping = True

        def run():
            try:
                self.local.stop(wait=True)
            finally:
                self.stopping = False
                self.log("Nav2 stopped on the robot")
        threading.Thread(target=run, daemon=True).start()

    def shutdown(self):
        self.request_on = False
        self.local.stop(wait=True)

    # -- what goes out -------------------------------------------------------------------------------------------------
    def request(self) -> dict:
        """The PC's job (/omni/pc/request "nav")."""
        return dict(on=self.request_on, seq=self.seq, depth=self.depth) if self.request_on else dict(on=False)

    def in_use(self) -> str:
        """Which computer's Nav2 runs now: robot | pc | none (moving, starting, or neither)."""
        if self.local.alive() and not self.stopping:
            return "robot"
        if self.pc and self.pc.get("seq") == self.seq and self.pc.get("state") == "running" and self.request_on:
            return "pc"
        return "none"

    def state(self) -> dict:
        """For the console's status ("navhost")."""
        return dict(host=self.host, in_use=self.in_use(), movable=True, depth=self.depth, detail=self.detail,
                    local="stopping" if self.stopping else "running" if self.local.alive() else "stopped",
                    pc=self.pc if self.host == "pc" else None)
