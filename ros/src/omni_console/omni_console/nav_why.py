"""Why a Nav2 goal failed, in words (Dec 2, Fernando: "I want to know when Nav2 goals fail why: robot lost? CPU
overloaded? descriptive reasons"). ROS-free.

Nav2 says little: the action's status (aborted / rejected) and, since Jazzy, NavigateToPose's error_code (the failing
server's: the controller 10x, the planner 20x) and error_msg. What made it fail is usually elsewhere, so the node takes
a snapshot of the robot when the result comes (snapshot keys below) and explain() puts the two together: the cause
first, then whatever else was wrong at that moment.

  ctx: map_odom_age   s: how old SLAM's map -> odom was (the controller refuses one older than its transform
                      tolerance, 1.0 s here: "Transform data too old when converting from map to odom")
       scan_age       s: the newest /scan_filtered (the collision monitor stops the base on a stale scan)
       loc            /localization/health: level (OK / DEGRADED / POOR / LOST), reasons, relocalize
       load, cpus     1-minute load average and core count
       busy           % of all cores busy over the last few seconds (/proc/stat)
       top            [(process, % of one core)], the heaviest few
       slam_busy      slam_toolbox is (re)starting
Dec 2 on the Pi (the log behind this): three Go Tos aborted at once with the controller's TF error, map -> odom 1.8 to
2.9 s old, the Pi at load 13-17 on 4 cores and 0-2% idle (ros2 bag record alone 85-108% of a core), the robot lost
and relocalized twice in the minute; the console said only "Nav2 gave up (blocked or no path)".
"""

from __future__ import annotations

# NavigateToPose's error_code: the code of the server that failed (bt_navigator's error_code_names)
CODES = {
    100: "the controller failed (unknown reason)",
    101: "the controller plugin named isn't loaded",
    102: "the controller couldn't transform the path into the robot's frame (TF)",
    103: "the controller was given an invalid path",
    104: "the controller ran out of patience",
    105: "the robot made no progress (blocked, or the wheels didn't move it)",
    106: "the controller found no safe motion (too close to something)",
    107: "the controller timed out",
    200: "the planner failed (unknown reason)",
    201: "the planner plugin named isn't loaded",
    202: "the planner couldn't get the robot's pose on the map (TF)",
    203: "the robot is outside the map",
    204: "the goal is outside the map",
    205: "the robot sits on an obstacle in the costmap",
    206: "the goal is on an obstacle or a no-go zone",
    207: "the planner took too long",
    208: "no path: a wall, a shut door, a no-go zone or something on the floor is in the way",
}
TF_CODES = (102, 202)
TF_OLD_S = 0.5            # s: map -> odom older than this is a localizer behind (it publishes at 50 Hz when it keeps up)
SCAN_OLD_S = 0.5          # s: the lidar turns at ~10 Hz
OVERLOAD_BUSY = 90.0      # % of all cores
OVERLOAD_LOAD = 1.5       # load average per core


def overloaded(ctx: dict) -> bool:
    busy, load, cpus = ctx.get("busy"), ctx.get("load"), ctx.get("cpus") or 1
    return (busy is not None and busy >= OVERLOAD_BUSY) or (load is not None and load / cpus >= OVERLOAD_LOAD)


def cpu_text(ctx: dict) -> str:
    parts = []
    if ctx.get("load") is not None:
        parts.append(f"load {ctx['load']:.1f} on {ctx.get('cpus') or '?'} cores")
    if ctx.get("busy") is not None:
        parts.append(f"{ctx['busy']:.0f}% busy")
    top = ctx.get("top") or []
    if top:
        parts.append("heaviest: " + ", ".join(f"{n} {p:.0f}%" for n, p in top[:3]))
    return "; ".join(parts)


def explain(outcome: str, code: int = 0, msg: str = "", ctx: dict | None = None) -> str:
    """outcome: aborted | rejected | canceled (from Nav2) -> one sentence: the cause, then what else was wrong."""
    ctx = ctx or {}
    code = int(code or 0)
    loc = ctx.get("loc") or {}
    lost = loc.get("level") == "LOST"
    tf_age, scan_age = ctx.get("map_odom_age"), ctx.get("scan_age")
    tf_old = tf_age is not None and tf_age > TF_OLD_S
    scan_old = scan_age is not None and scan_age > SCAN_OLD_S
    over = overloaded(ctx)
    why: list = []
    if outcome == "rejected":
        why.append("Nav2 refused the goal: navigation isn't active yet (still starting, or it failed to come up: "
                   "Robot > System's log)")
    elif outcome == "canceled":
        why.append("Nav2 cancelled it")
    elif code in TF_CODES or (tf_old and not code):
        age = f"{tf_age:.1f} s old" if tf_age is not None else "missing"
        cause = ("the computer is overloaded, so SLAM falls behind" if over else
                 "SLAM is (re)starting" if ctx.get("slam_busy") else
                 "the robot is lost" if lost else "SLAM isn't keeping up")
        why.append(f"SLAM's map position (map -> odom) was {age}, past what Nav2 accepts (1.0 s): {cause}")
    elif code in CODES:
        why.append(CODES[code][0].upper() + CODES[code][1:])
    else:
        why.append("Nav2 gave up" + (f" (error {code})" if code else " (no reason given: Nav2 before Jazzy's codes)"))
    if msg and msg.strip():
        why.append(f"Nav2 says: {msg.strip()}")
    if lost and code not in (203,):
        r = "; ".join(loc.get("reasons") or [])
        why.append("the robot was lost" + (f" ({r})" if r else ""))
    elif loc.get("level") in ("POOR", "DEGRADED"):
        why.append(f"localization was {loc['level'].lower()}")
    if over:
        why.append("the computer was overloaded (" + cpu_text(ctx) + ")")
    if scan_old:
        why.append(f"the lidar scan was {scan_age:.1f} s old (the collision monitor stops on a stale scan)")
    elif scan_age is None and ctx.get("scan_expected", True):
        why.append("no lidar scan")
    if tf_old and code not in TF_CODES and not (tf_old and not code):
        why.append(f"map -> odom was {tf_age:.1f} s old")
    return why[0] + (". Also: " + "; ".join(why[1:]) if len(why) > 1 else "")


class CpuSampler:
    """How busy the robot computer is, from /proc (Linux; elsewhere it stays None): busy % over the last tick, and every
    `top_every` ticks the heaviest processes by name (a ROS node's __node, `ros2 bag record`, else the program). Cheap:
    one file per tick, ~150 small files per top."""

    def __init__(self, top_every: int = 5):
        self.prev = None
        self.busy = None
        self.top: list = []
        self.n = 0
        self.top_every = top_every
        self.prev_procs: dict = {}
        self.prev_total = None

    @staticmethod
    def _total():
        with open("/proc/stat") as f:
            v = [int(x) for x in f.readline().split()[1:]]
        return sum(v), v[3] + (v[4] if len(v) > 4 else 0)

    @staticmethod
    def _name(pid: str) -> str:
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                args = f.read().decode(errors="replace").split("\0")
        except OSError:
            return "?"
        for a in args:
            if a.startswith("__node:="):
                return a[8:]
        line = " ".join(args)
        if "ros2 bag record" in line or ("ros2" in line and "bag" in line and "record" in line):
            return "ros2 bag record"
        for a in args:
            if a.endswith((".py", "_node", "container_isolated")) or "/lib/" in a:
                return a.rsplit("/", 1)[-1]
        return (args[0].rsplit("/", 1)[-1] if args and args[0] else "?")

    def tick(self):
        try:
            total, idle = self._total()
        except OSError:
            return
        if self.prev is not None and total > self.prev[0]:
            self.busy = round(100.0 * (1.0 - (idle - self.prev[1]) / (total - self.prev[0])), 1)
        self.prev = (total, idle)
        self.n += 1
        if self.n % self.top_every:
            return
        import os
        procs = {}
        for pid in os.listdir("/proc"):
            if not pid.isdigit():
                continue
            try:
                with open(f"/proc/{pid}/stat") as f:
                    st = f.read().rsplit(")", 1)[1].split()
                procs[pid] = int(st[11]) + int(st[12])          # utime + stime, clock ticks
            except (OSError, IndexError, ValueError):
                pass
        if self.prev_total is not None:
            cores = os.cpu_count() or 1
            dt = (total - self.prev_total) / cores            # jiffies of one core over the interval
            if dt > 0:
                use = sorted(((procs[p] - self.prev_procs[p], p) for p in procs if p in self.prev_procs), reverse=True)
                self.top = [(self._name(p), round(100.0 * d / dt, 1)) for d, p in use[:4] if d > 0]
        self.prev_procs, self.prev_total = procs, total
