"""Each computer's load and what runs on it (Dec 5, Fernando: the status bar shows every module on the computer it runs
on, the main PC or the robot computer, and whether each computer keeps up). ROS-free: host_agent.py publishes report()
once a second on /omni/hosts; the console keeps the fresh ones (status "hosts") and the page draws a rack per computer.

Modules are found by their processes (/proc/<pid>/cmdline against MODULES), so a module shows where it really runs
whoever started it, with its own CPU share (100 % = one core). A computer is busy when its total passes BUSY_PCT or one
core passes CORE_PCT (a single-threaded node there falls behind, whatever the total says).
"""
from __future__ import annotations

import os
import socket
import time
from pathlib import Path

BUSY_PCT = 85.0       # %: the whole computer over this: busy (little slack)
CORE_PCT = 95.0       # %: one core over this: something single-threaded can't keep up
FRESH_S = 3.0         # s: a report older than this is a computer gone (its agent, or the link)

# (id, label, what its command line holds): the first match wins, so the specific ones come first
MODULES = (
    ("slam_pc", "SLAM (PC)", ("/offload", "slam_toolbox")),
    ("slam", "SLAM", ("slam_toolbox",)),
    ("slam_arbiter", "SLAM arbiter", ("slam_arbiter",)),
    ("pc_relay", "PC relay", ("pc_relay",)),
    ("nav2", "Nav2", ("nav2_container",)),      # composed (the robot: component_container_isolated)
    ("nav2", "Nav2", ("controller_server",)),
    ("nav2", "Nav2", ("planner_server",)),
    ("nav2", "Nav2", ("bt_navigator",)),
    ("nav2", "Nav2", ("behavior_server",)),
    ("nav2", "Nav2", ("velocity_smoother",)),
    ("nav2", "Nav2", ("collision_monitor",)),
    ("nav2", "Nav2", ("lifecycle_manager",)),
    ("loc", "Localization health", ("loc_monitor",)),
    ("ekf", "EKF", ("ekf_node",)),
    ("mcu_link", "MCU link", ("mcu_link",)),
    ("mode_manager", "Mode manager", ("mode_manager",)),
    ("lidar", "Lidar driver", ("rplidar_node",)),
    ("d435", "D435 driver", ("realsense2_camera",)),
    ("height_map", "Height map", ("height_map",)),
    ("arm", "Arm", ("arm_node",)),
    ("arm", "Arm", ("arm_driver",)),
    ("people", "People", ("people_node",)),
    ("objects", "Objects (YOLO)", ("omni_perception/objects",)),    # design.md 4.16: one per camera
    ("vio", "VIO", ("run_subscribe_msckf",)),          # design.md 4.15: OpenVINS, and omni_vio's monitor
    ("vio", "VIO", ("vio_monitor",)),
    ("vio", "VIO", ("vio_view",)),
    ("face", "Face", ("face_node",)),
    ("voice", "Voice", ("omni_face", "brain")),
    ("ai", "AI (MCP)", ("omni_mcp",)),
    ("console", "Console", ("mission_node",)),
    ("console_web", "Console web", ("omni_console", "web_server")),
    ("rosbridge", "rosbridge", ("rosbridge_websocket",)),
    ("video", "Video", ("web_video_server",)),
    ("sim", "Simulator", ("omni_sim",)),
    ("host_agent", "Host agent", ("host_agent",)),
)


def match_module(cmdline: str):
    """(id, label) of the module a process's command line belongs to, or None."""
    for mid, label, keys in MODULES:
        if all(k in cmdline for k in keys):
            return mid, label
    return None


def _read(path) -> str:
    try:
        return Path(path).read_text(errors="replace")
    except OSError:
        return ""


def cpu_times(stat_text: str) -> dict:
    """/proc/stat's per-core (busy, total) jiffies: {"cpu": all, "cpu0": ...}."""
    out = {}
    for ln in stat_text.splitlines():
        if not ln.startswith("cpu"):
            continue
        f = ln.split()
        v = [int(x) for x in f[1:]]
        idle = v[3] + (v[4] if len(v) > 4 else 0)            # idle + iowait
        out[f[0]] = (sum(v) - idle, sum(v))
    return out


def proc_jiffies(stat_text: str):
    """utime + stime of a /proc/<pid>/stat line (the command may hold spaces and parentheses)."""
    try:
        f = stat_text[stat_text.rindex(")") + 2:].split()
        return int(f[11]) + int(f[12])
    except (ValueError, IndexError):
        return None


class HostMonitor:
    """report() once a second: the computer's load per core and its modules' CPU, from /proc (Linux: the robot
    computer, WSL on the main PC)."""

    def __init__(self, role: str, host: str | None = None, proc=Path("/proc"), clock=time.monotonic):
        self.role, self.host = role, host or socket.gethostname()
        self.proc, self.clock = Path(proc), clock
        self.prev_cpu = None
        self.prev_procs = {}                  # pid -> jiffies
        self.prev_t = None
        try:
            self.hz = os.sysconf("SC_CLK_TCK")
        except (ValueError, OSError, AttributeError):
            self.hz = 100

    def _cpu(self):
        now = cpu_times(_read(self.proc / "stat"))
        prev, self.prev_cpu = self.prev_cpu, now
        if not prev:
            return None, []
        pct = {}
        for k, (busy, tot) in now.items():
            if k in prev and tot > prev[k][1]:
                pct[k] = round(100.0 * (busy - prev[k][0]) / (tot - prev[k][1]), 1)
        cores = [pct[k] for k in sorted((k for k in pct if k != "cpu"), key=lambda k: int(k[3:]))]
        return pct.get("cpu"), cores

    def _modules(self, dt):
        mods, seen = {}, {}
        for d in self.proc.glob("[0-9]*"):
            cmd = _read(d / "cmdline").replace("\0", " ").strip()
            if not cmd:
                continue
            m = match_module(cmd)
            if m is None:
                continue
            j = proc_jiffies(_read(d / "stat"))
            if j is None:
                continue
            pid = int(d.name)
            seen[pid] = j
            e = mods.setdefault(m[0], dict(id=m[0], label=m[1], procs=0, cpu_pct=0.0))
            e["procs"] += 1
            if dt and pid in self.prev_procs:
                e["cpu_pct"] += 100.0 * (j - self.prev_procs[pid]) / self.hz / dt
        self.prev_procs = seen
        out = sorted(mods.values(), key=lambda e: -e["cpu_pct"])
        for e in out:
            e["cpu_pct"] = round(e["cpu_pct"], 1)
        return out

    def report(self, extra: dict | None = None) -> dict:
        t = self.clock()
        dt, self.prev_t = (None if self.prev_t is None else t - self.prev_t), t
        total, cores = self._cpu()
        try:
            load = round(os.getloadavg()[0], 2)
        except (OSError, AttributeError):
            load = None
        temps = []
        for z in Path("/sys/class/thermal").glob("thermal_zone*/temp"):
            try:
                temps.append(int(z.read_text()) / 1000.0)
            except (OSError, ValueError):
                pass
        try:
            mem = {k: int(v.split()[0]) for k, v in
                   (ln.split(":", 1) for ln in _read(self.proc / "meminfo").splitlines() if ":" in ln)}
            mem_pct = round(100 * (1 - mem["MemAvailable"] / mem["MemTotal"]))
        except (ValueError, KeyError, ZeroDivisionError):
            mem_pct = None
        r = dict(host=self.host, role=self.role, cpus=os.cpu_count(), cpu_pct=total, cores=cores, load=load,
                 temp_c=round(max(temps), 1) if temps else None, mem_used_pct=mem_pct, modules=self._modules(dt),
                 wall=round(time.time(), 2))
        r.update(extra or {})
        return r


def verdict(r: dict) -> dict:
    """How a computer keeps up, in words the status bar shows: state ok | busy | over, slack % and the busiest core."""
    total, cores = r.get("cpu_pct"), r.get("cores") or []
    if total is None:
        return dict(state="na", text="measuring", slack_pct=None, top_core=None)
    top = max(cores) if cores else total
    state = "over" if top >= CORE_PCT and total >= BUSY_PCT else "busy" if total >= BUSY_PCT or top >= CORE_PCT else "ok"
    text = {"ok": "keeping up", "busy": "busy: little slack" if total >= BUSY_PCT else
            f"a core at {top:.0f}%: a single-threaded node may fall behind", "over": "overloaded: falling behind"}[state]
    return dict(state=state, text=text, slack_pct=round(max(0.0, 100.0 - total)), top_core=round(top))


TOP_MODULES = 5       # the busiest modules the status carries per computer (all their ids, for the racks)


def fresh_hosts(reports: dict, heard: dict, now: float) -> dict:
    """The reports heard from within FRESH_S (key: host/role), as the console's status carries them (it goes to every
    page ~10 times a second, so only what the band draws: the verdict, the busiest modules, every module's id for
    placing icons; the per-core list went into the verdict's busiest core)."""
    out = {}
    for k, r in reports.items():
        age = now - heard.get(k, -1e9)
        if age > FRESH_S:
            continue
        mods = r.get("modules") or []
        busy = [dict(id=m["id"], label=m["label"], cpu_pct=m["cpu_pct"]) for m in mods[:TOP_MODULES] if m["cpu_pct"] >= 0.5]
        out[k] = {**{f: r.get(f) for f in ("host", "role", "cpus", "cpu_pct", "temp_c", "mem_used_pct")},
                  "ids": sorted({m["id"] for m in mods}), "modules": busy, "age_s": round(age, 1),
                  "keeps_up": verdict(r), **({"pc_slam": r["pc_slam"]} if "pc_slam" in r else {})}
    return out
