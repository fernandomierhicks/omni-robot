"""The flight recorder (Dec 1, Fernando): up to 5 minutes of what the robot does, for troubleshooting and for matching
the sim to the real robot, in two parts that one ● Rec starts and stops together. ROS-free: it runs `ros2 bag record` as
a child process (the robot's own environment: domain, localhost discovery) and asks mcu_link for the other part through
a hook (mission_node's: the latched /mcu_link/record); mission_node serves it to the page (the status bar's REC button,
verbs record / recordings) and the AI. Between recordings, the trip log (trip_log.py, Dec 5) keeps the robot once a
second, always; its lines name the recording running then.

  <name>.mcu.bin   the MCU black box (Dec 2, omni_cpp blackbox.hpp in mcu_link): every byte the Teensy sent and every
                   CMD sent to it, at full rate with the host's times (STATE 200 Hz, IMU 100 Hz, DIAG and INFO 10 Hz,
                   CMD 100 Hz, ~45 kB/s), starting with the minute before Rec (mcu_link keeps it in memory). No DDS: it
                   costs the Pi next to nothing. Read it on the PC with ros/tools/mcu_log.py
  <name>.sd.bin    the MCU's own SD flight log (Dec 2, protocol 12: firmware/lib/omni_fw/sd_log.h; mcu_link starts and
                   stops it with the black box): every AK40-10 status frame (the wheels' angles), the BNO085's
                   accelerometer at 500 Hz and gyro at 400 Hz, every 1 kHz tick's decisions, on the Teensy's clock,
                   through USB drops (~135 kB/s). It lands after the recording, once the robot is disarmed (pulled over
                   USB; <name>.sd.pending until then; <name>.sd-2.bin if the MCU restarted mid-recording). Read it on the PC
                   with ros/tools/sd_log.py
  <name>/          the bag (rosbag2, MCAP on Jazzy), with one of the topic lists (PROFILES):
                   mcu    no bag at all, the black box alone (an empty folder keeps the books): the Pi's default
                          Dec 2-7 (on the floor any bag beside driving took the Pi to 96-99% and Go To aborted, before
                          the events executors)
                   pose   (the default on a Pi, Dec 7) POSE_TOPICS: SLAM's pose and what localization, the guard and the
                          limit stack said, ~30 small messages a second: with the black box, enough to calibrate the
                          odometry against SLAM and to see why it slowed
                   medium lean less /tf, /odom and the raw /scan (MEDIUM_DROP: ~1/3 of
                          lean's messages; SLAM's /pose, the EKF's output, /tf_static and /scan_filtered stay)
                   lean   LEAN_TOPICS: the scans, TF, both odometries, every cmd_vel input and
                          what the mode manager decided, the drive guard, the speed mode, traction, localization, SLAM's
                          pose, the plan and the racing line, the link's status, /rosout and the console's status and
                          events. Not /mcu/state, /imu or /mcu/cmd: the black box has them at full rate
                   full   (the default elsewhere: the future robot computer, design.md 4.9) every topic but pictures and
                          what exists only for a listener (TOPICS_REGEX, EXCLUDE_REGEX)
  <name>.meta.json the note, when, why it stopped, the profile and its topics, the black box's file and drops, the
                   software and firmware, the map, the settings, the launch arguments (what a sim run needs to be set up
                   the same), and a digest of
  <name>.cpu.jsonl the computer's own load every CPU_EVERY_S (ProcSampler: load, user / system / iowait, the busiest
                   processes), so a recording shows what the computer was doing too

root is ~/omni_data/recordings on the robot, outside the workspace a deploy overwrites. Fetch them from the PC with
ros/tools/rec_fetch.sh (the black box comes along). Limits: MAX_S (5 min) and MAX_BYTES, after which it stops by itself;
it won't start with less than MIN_FREE on the disk. One recording at a time.

**A recording must not change what it records.** Dec 1 evening (the Pi 4 with navigation): while a full-graph bag ran
the load average was 15-22 on 4 cores, the EKF missed its rate ~5 times a second and every Go To aborted. Leaving out
what exists only for a listener, nice 10 and 1 s topic polls were not enough: Dec 2 (`2026-12-02_090719`, parked with
navigation) the Pi was 99% busy (load 16-17, against ~95% and 5-7 without a recording), ros2 bag itself 66-108% of a
core for 553 msg/s over 80 subscriptions (0.28 MB/s, iowait ~0), /mcu/state delivered at 166 Hz of 200 and /imu at 83 of
100. The cost is DDS delivery, per message and per subscription, not the disk; hence the lean list and the black box.
Lean against full on the Pi: design.md 4.10 (the Dec 2 A/B's numbers: rpi.md's git history before Dec 14). ros2 bag takes ~5-9 s to subscribe on the Pi
(press Rec a little before the moment; the black box's pre-roll covers the MCU's side). Read a bag on the PC in WSL
(rosbag2_py with the workspace sourced: omni_interfaces' messages).
"""

from __future__ import annotations

import json
import os
import re
import shutil
import signal
import subprocess
import time
from pathlib import Path

MAX_S = 300.0                     # s: a recording stops by itself after this (Fernando: up to 5 min)
MAX_BYTES = 1.5e9                 # it stops at this size too (the Pi's card had ~3.5 GB free on Dec 1)
MIN_FREE = 1.0e9                  # bytes the disk must have free to start
STOP_WAIT_S = 10.0                # s for ros2 bag to close its files after SIGINT before it is killed
# every topic but pictures (ECMAScript regex, rosbag2's --regex): images go through the camera path
TOPICS_REGEX = r"^(?!.*(image|compressed|depth|camera_info)).*$"
# ... less what exists only because something listens, or repeats another topic (rosbag2's --exclude-regex):
#   the costmaps' grids, layers and updates (Nav2 builds each only for a subscriber; the footprints stay), slam_toolbox's
#   pose-graph markers (built per map update for a subscriber, growing with the graph), /mcu/samples and
#   /mcu/state_10hz (/mcu/state at full rate is in), lifecycle bonds (~140 Hz), the page's settings schema, parameter
#   and lifecycle transition events
EXCLUDE_REGEX = (r"^(/(global|local)_costmap/(?!published_footprint$).*|/slam_toolbox/graph_visualization"
                 r"|/mcu/samples|/mcu/state_10hz|/bond|/console/schema|/parameter_events|.*/transition_event)$")
# the lean profile (Dec 2): what navigation, the driving aids and the console did, with the MCU's side in the black box.
# Explicit names (rosbag2 --topics: one subscription each, picked up when they appear, polled every POLL_MS)
LEAN_TOPICS = (
    "/scan", "/scan_filtered", "/tf", "/tf_static", "/odom", "/odometry/filtered", "/pose",       # sensing, SLAM's pose
    "/cmd_vel", "/cmd_vel_nav", "/cmd_vel_smoothed", "/cmd_vel_shape", "/cmd_vel/joy", "/cmd_vel/manual",
    "/console/cmd_vel", "/pick/cmd_vel",                                          # every way of driving
    "/cmd_vel/active", "/robot_mode", "/drive_guard/state", "/speed_mode", "/speed_limit",    # what mode_manager decided
    "/traction/state", "/heading/crossing", "/localization/health", "/initialpose", "/set_pose",
    "/plan", "/FastFollow/line", "/FastFollow/state",                             # NavFn's plan and the racing line
    "/mcu/link", "/rosout", "/console/status", "/console/events",
)
# the medium profile (Dec 2): lean less its three busiest topics, which the rest can stand in for: /tf (77 msg/s parked;
# SLAM's /pose, the EKF's /odometry/filtered and /tf_static stay), /odom (49/s; the black box's STATE has it at 200 Hz)
# and the raw /scan (13/s; /scan_filtered stays): ~1/3 of lean's messages
MEDIUM_DROP = ("/tf", "/odom", "/scan")
MEDIUM_TOPICS = tuple(t for t in LEAN_TOPICS if t not in MEDIUM_DROP)
# the pose profile (Dec 7, the Pi's default): SLAM's pose (the robot's and the PC's, the arbiter's pick), the poses set
# by hand, what localization and the limit stack said and the link's status. Low rates and small messages (/pose at the
# scan-match rate, the rest 2-10 Hz): the odometry calibration's truth beside the black box's 200 Hz STATE and the IMU
POSE_TOPICS = (
    "/pose", "/offload/pose", "/slam_arbiter/state", "/initialpose", "/set_pose", "/tf_static",
    "/localization/health", "/localization/speed", "/drive_limits", "/drive_guard/state", "/speed_mode",
    "/robot_mode", "/cmd_vel/active", "/mcu/link", "/console/events",
)
# the vio profile (Dec 10, design.md 4.15): what OpenVINS needs to run again offline (the pair's raw images and
# camera_info, both IMUs, the MCU clock's pulses) with what judges it (odometry, SLAM's pose, the sim's truth) and what
# omni_vio said. Pictures: ~2 x 256 KB x 20 Hz = ~10 MB/s; MAX_BYTES ends it first (not for a Pi's SD card)
VIO_TOPICS = (
    "/vio_cam/left/image_raw", "/vio_cam/right/image_raw", "/vio_cam/left/camera_info", "/vio_cam/right/camera_info",
    "/vio_cam/imu", "/imu", "/mcu/time_ref", "/odom", "/odometry/filtered", "/pose", "/tf", "/tf_static",
    "/ground_truth/odom", "/vio/status", "/vio/twist", "/vio/path", "/ov_msckf/odomimu", "/ov_msckf/poseimu",
    "/localization/speed", "/console/events",
)
# mcu: the black box alone, no ros2 bag (it costs the Pi ~1% of a core)
PROFILES = ("mcu", "pose", "medium", "lean", "full", "vio")
PROFILE_TOPICS = {"pose": POSE_TOPICS, "medium": MEDIUM_TOPICS, "lean": LEAN_TOPICS, "vio": VIO_TOPICS}
POLL_MS = 1000                    # ms between ros2 bag's looks for new topics (its default 100)
NICE = ("nice", "-n", "10", "ionice", "-c", "2", "-n", "7")    # below every robot node, for the CPU and the SD card
CPU_EVERY_S = 2.0                 # s between ProcSampler's samples
CPU_TOP = 12                      # the busiest processes kept per sample
NOTE_MAX = 200


def is_pi(model: str = "/proc/device-tree/model") -> bool:
    try:
        return "raspberry pi" in Path(model).read_text(errors="replace").lower()
    except OSError:
        return False


def default_profile() -> str:
    """pose (SLAM's pose and the localization's and limits' state, POSE_TOPICS) on a Raspberry Pi, full elsewhere.
    Dec 2 on the floor: any ros2 bag beside driving (even medium) took the Pi to 96-99% busy and every Go To after Rec
    aborted (SLAM's map -> odom late), so the Pi had mcu (the black box alone) until Dec 7, when a recording without
    SLAM's pose couldn't calibrate the odometry. The events executors (later Dec 2) took medium to ~5 points of CPU;
    pose is a fraction of medium's messages."""
    return "pose" if is_pi() else "full"


def topic_args(profile: str) -> list:
    if profile in PROFILE_TOPICS:
        return ["--topics", *PROFILE_TOPICS[profile]]
    return ["--regex", TOPICS_REGEX, "--exclude-regex", EXCLUDE_REGEX]


class NoBag:
    """The mcu profile's stand-in for the ros2 bag process: the black box records, nothing else runs."""
    pid, stderr = -1, None

    def poll(self):
        return None

    def send_signal(self, s):
        pass

    def wait(self, timeout=None):
        return 0

    def kill(self):
        pass


def slug(text: str) -> str:
    s = re.sub(r"[^A-Za-z0-9]+", "-", text.strip()).strip("-").lower()
    return s[:40]


def dir_bytes(path: Path) -> int:
    n = 0
    for root, _, files in os.walk(path):
        for f in files:
            try:
                n += os.path.getsize(os.path.join(root, f))
            except OSError:
                pass
    return n


def node_name(args: list) -> str:
    """A process's name for people: a ROS node's __node, `ros2 <verb> <what>`, else the program's (or script's) name."""
    for a in args:
        if a.startswith("__node:="):
            return a.split(":=", 1)[1]
    if not args:
        return "?"
    rest = list(args)
    if os.path.basename(rest[0]).startswith("python"):
        i = 1
        while i < len(rest) and rest[i].startswith("-"):
            if rest[i] == "-m" and i + 1 < len(rest):
                return rest[i + 1]
            i += 2 if rest[i] in ("-W", "-X") else 1     # flags that take a value
        rest = rest[i:] or rest[:1]
    names = [os.path.basename(a) for a in rest[:3]]
    if names[0] == "ros2":
        return " ".join(names)
    return names[0]


class ProcSampler:
    """What the computer was doing, from /proc (Linux, ROS-free): the load average, the share of all CPUs in user /
    system / iowait / idle, and each process's CPU (% of one core) since the last sample."""

    def __init__(self, proc: str = "/proc", hz: float | None = None, top: int = CPU_TOP):
        self.proc = Path(proc)
        self.hz = hz or (os.sysconf("SC_CLK_TCK") if hasattr(os, "sysconf") else 100)
        self.top = top
        self.prev = None
        self.names = {}

    def _read(self, p: Path) -> str:
        return p.read_text()

    def _cpu(self) -> list:
        line = self._read(self.proc / "stat").splitlines()[0].split()
        return [int(v) for v in line[1:9]]          # user nice system idle iowait irq softirq steal

    def _procs(self) -> dict:
        out = {}
        for d in self.proc.iterdir():
            if not d.name.isdigit():
                continue
            try:
                s = self._read(d / "stat")
                f = s[s.rindex(")") + 2:].split()
                ticks = int(f[11]) + int(f[12])     # utime + stime (fields 14, 15)
                if d.name not in self.names:
                    args = [a for a in self._read(d / "cmdline").split("\0") if a]
                    self.names[d.name] = node_name(args) if args else s[s.index("(") + 1:s.rindex(")")]
                out[d.name] = ticks
            except (OSError, ValueError, IndexError):
                continue
        return out

    def _load(self) -> float | None:
        try:
            return float(self._read(self.proc / "loadavg").split()[0])
        except (OSError, ValueError, IndexError):
            return None

    def sample(self, t: float) -> dict | None:
        """The numbers since the last call (None on the first: it only primes)."""
        try:
            cpu, procs = self._cpu(), self._procs()
        except (OSError, ValueError, IndexError):
            return None
        prev, self.prev = self.prev, (t, cpu, procs)
        if prev is None or t <= prev[0]:
            return None
        d = [a - b for a, b in zip(cpu, prev[1])]
        tot = max(sum(d), 1)
        wall = t - prev[0]
        per = [(self.names.get(pid, pid), int(pid), (ticks - prev[2].get(pid, ticks)) / self.hz / wall * 100.0)
               for pid, ticks in procs.items()]
        per.sort(key=lambda x: -x[2])
        return dict(t=round(t, 2), load=self._load(), ncpu=len(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity")
                    else os.cpu_count(),
                    us=round(100.0 * (d[0] + d[1]) / tot, 1), sy=round(100.0 * (d[2] + d[5] + d[6]) / tot, 1),
                    io=round(100.0 * d[4] / tot, 1), idle=round(100.0 * d[3] / tot, 1),
                    top=[[n, p, round(c, 1)] for n, p, c in per[:self.top] if c >= 0.5])


def cpu_summary(samples: list) -> dict:
    """The meta file's digest of a recording's ProcSampler lines: load and CPU, and the processes that used most."""
    if not samples:
        return {}
    loads = [s["load"] for s in samples if s.get("load") is not None]
    busy = [100.0 - s["idle"] for s in samples]
    use = {}
    for s in samples:
        for n, _, c in s["top"]:
            use[n] = use.get(n, 0.0) + c
    top = sorted(use.items(), key=lambda kv: -kv[1])[:CPU_TOP]
    return dict(samples=len(samples), load_mean=round(sum(loads) / len(loads), 1) if loads else None,
                load_max=max(loads) if loads else None, busy_mean=round(sum(busy) / len(busy), 1),
                busy_max=round(max(busy), 1), iowait_max=max(s["io"] for s in samples),
                top_mean=[[n, round(c / len(samples), 1)] for n, c in top])


class Recorder:
    """blackbox: an object with start(name, root) -> dict and stop(name) -> dict (mission_node's, which asks mcu_link);
    what they return goes into the meta's "blackbox". profile: one of PROFILES | auto (default_profile())."""

    def __init__(self, root, popen=subprocess.Popen, disk=shutil.disk_usage, clock=time.time,
                 cmd=NICE + ("ros2", "bag", "record"), sampler=None, blackbox=None, profile: str = "auto"):
        self.root = Path(os.path.expanduser(str(root)))
        self.blackbox = blackbox
        self.profile = default_profile() if profile in ("auto", "", None) else profile
        if self.profile not in PROFILES:
            raise ValueError(f"recorder profile {profile!r}: lean, full or auto")
        self.popen, self.disk, self.clock, self.cmd = popen, disk, clock, tuple(cmd)
        # the computer's own load beside each recording; off where /proc isn't (Windows) unless one is given
        self.make_sampler = sampler if sampler is not None else (ProcSampler if os.path.isdir("/proc") else None)
        self.sampler = None
        self.cpu = []
        self._t_cpu = -1e9
        self.proc = None
        self.name = None
        self.t0 = 0.0
        self.meta = {}
        self.bytes = 0
        self._t_size = -1e9

    # -- state ------------------------------------------------------------------------------------------------------
    @property
    def on(self) -> bool:
        return self.proc is not None

    def status(self) -> dict:
        if not self.on:
            return dict(on=False, max_s=MAX_S)
        return dict(on=True, name=self.name, t=round(self.clock() - self.t0, 1), max_s=MAX_S,
                    bytes=self.bytes, note=self.meta.get("note", ""), profile=self.meta.get("profile"))

    def free_bytes(self) -> float:
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            return float(self.disk(str(self.root)).free)
        except OSError:
            return 0.0

    # -- start / stop -------------------------------------------------------------------------------------------------
    def start(self, note: str = "", meta: dict | None = None, env: dict | None = None,
              profile: str | None = None) -> tuple[bool, str]:
        profile = profile or self.profile
        if profile not in PROFILES:
            return False, f"Recording profile '{profile}': {', '.join(PROFILES)}"
        if self.on:
            return False, f"Already recording '{self.name}'"
        free = self.free_bytes()
        if free < MIN_FREE:
            return False, (f"Only {free / 1e9:.1f} GB free on the robot's disk (needs {MIN_FREE / 1e9:.0f} GB): "
                           "fetch and delete old recordings first")
        note = str(note or "")[:NOTE_MAX]
        t0 = self.clock()
        name = time.strftime("%Y-%m-%d_%H%M%S", time.localtime(t0)) + (f"_{slug(note)}" if slug(note) else "")
        out = self.root / name
        if out.exists():
            return False, f"'{name}' exists already"
        if profile == "mcu":                                 # the black box alone: an empty folder keeps the books
            args = []
            try:
                out.mkdir(parents=True)
            except OSError as e:
                return False, f"Couldn't make {out}: {e}"
            self.proc = NoBag()
        else:
            args = list(self.cmd) + topic_args(profile) + ["-p", str(POLL_MS), "-o", str(out)]
            try:
                self.proc = self.popen(args, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, start_new_session=True,
                                       env=env)
            except OSError as e:
                self.proc = None
                return False, f"Couldn't start ros2 bag: {e}"
        self.name, self.t0, self.bytes = name, t0, 0
        topics = (dict(topics=list(PROFILE_TOPICS[profile])) if profile in PROFILE_TOPICS else
                  dict(topics=[]) if profile == "mcu" else dict(topics_regex=TOPICS_REGEX, exclude_regex=EXCLUDE_REGEX))
        self.meta = dict(name=name, note=note, start=round(t0, 3), max_s=MAX_S, profile=profile, **topics,
                         command=args, **(meta or {}))
        if self.blackbox is not None:                        # the MCU's side, at full rate (mcu_link's black box)
            # (and the MCU's own SD log, which mcu_link starts with it: <name>.sd.bin, pulled after the recording)
            bb = dict(file=f"{name}.mcu.bin", sd_file=f"{name}.sd.bin", requested=True)
            try:
                bb.update(self.blackbox.start(name, str(self.root)) or {})
            except Exception as e:                           # noqa: BLE001  (the bag records anyway)
                bb.update(requested=False, error=str(e))
            self.meta["blackbox"] = bb
        self._write_meta()
        self.cpu, self._t_cpu = [], -1e9
        self.sampler = self.make_sampler() if self.make_sampler else None
        self._sample_cpu(t0)                                 # primes it: the first numbers come CPU_EVERY_S later
        return True, f"Recording '{name}' (up to {MAX_S / 60:.0f} min)"

    def _sample_cpu(self, now: float):
        if self.sampler is None or now - self._t_cpu < CPU_EVERY_S:
            return
        self._t_cpu = now
        try:
            s = self.sampler.sample(now)
        except Exception:                                    # noqa: BLE001  (never let it stop a recording)
            self.sampler = None
            return
        if s is None:
            return
        s["t"] = round(now - self.t0, 1)                     # s into the recording, as the books
        self.cpu.append(s)
        try:
            with open(self.root / f"{self.name}.cpu.jsonl", "a") as f:
                f.write(json.dumps(s) + "\n")
        except OSError:
            pass

    def stop(self, why: str = "stopped") -> tuple[bool, str]:
        if not self.on:
            return False, "Not recording"
        p, name = self.proc, self.name
        try:
            if isinstance(p, NoBag):
                raise ProcessLookupError
            os.killpg(p.pid, signal.SIGINT)              # ros2 bag closes its files on SIGINT
        except (ProcessLookupError, PermissionError, AttributeError, OSError):
            try:
                p.send_signal(signal.SIGINT)
            except Exception:                            # noqa: BLE001  (already gone)
                pass
        try:
            p.wait(timeout=STOP_WAIT_S)
        except Exception:                                # noqa: BLE001  (subprocess.TimeoutExpired)
            try:
                p.kill()
            except Exception:                            # noqa: BLE001
                pass
            why += " (ros2 bag didn't close in time: killed)"
        dur = self.clock() - self.t0
        self.bytes = dir_bytes(self.root / name)
        self.meta.update(stop=round(self.clock(), 3), duration_s=round(dur, 1), bytes=self.bytes, stopped=why)
        if self.blackbox is not None and "blackbox" in self.meta:
            bb = self.meta["blackbox"]
            try:
                bb.update(self.blackbox.stop(name) or {})
            except Exception as e:                           # noqa: BLE001
                bb["error"] = str(e)
            try:
                bb["bytes"] = os.path.getsize(self.root / f"{name}.mcu.bin")
            except OSError:
                bb["bytes"] = None                           # not on this disk: mcu_link elsewhere, or off
        if self.cpu:
            self.meta["cpu"] = cpu_summary(self.cpu)
        self._write_meta()
        self.proc, self.name, self.sampler = None, None, None
        return True, f"Recording '{name}' saved: {dur:.0f} s, {self.bytes / 1e6:.0f} MB ({why})"

    def tick(self) -> str | None:
        """Call every second or so: stops at the limits or notices ros2 bag dying. Returns a message when it stopped."""
        if not self.on:
            return None
        now = self.clock()
        self._sample_cpu(now)
        if now - self._t_size > 2.0:
            self.bytes, self._t_size = dir_bytes(self.root / self.name), now
        if self.proc.poll() is not None:
            err = ""
            try:
                err = (self.proc.stderr.read() or b"").decode(errors="replace").strip().splitlines()[-1:]
                err = err[0] if err else ""
            except Exception:                            # noqa: BLE001
                pass
            return self.stop(f"ros2 bag ended by itself{': ' + err if err else ''}")[1]
        if now - self.t0 >= MAX_S:
            return self.stop(f"the {MAX_S / 60:.0f} min limit")[1]
        if self.bytes >= MAX_BYTES:
            return self.stop(f"the {MAX_BYTES / 1e9:.1f} GB limit")[1]
        return None

    # -- the books ----------------------------------------------------------------------------------------------------
    def _write_meta(self):
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            (self.root / f"{self.name}.meta.json").write_text(json.dumps(self.meta, indent=1, default=str))
        except OSError:
            pass

    def list(self) -> list:
        """The recordings on disk, newest first: name, note, start, duration, size, why it stopped."""
        out = []
        if not self.root.is_dir():
            return out
        for d in sorted((p for p in self.root.iterdir() if p.is_dir()), reverse=True):
            m = {}
            try:
                m = json.loads((self.root / f"{d.name}.meta.json").read_text())
            except (OSError, ValueError):
                pass
            mcu = self.root / f"{d.name}.mcu.bin"
            sd = self.sd_files(d.name)
            out.append(dict(name=d.name, note=m.get("note", ""), start=m.get("start"), duration_s=m.get("duration_s"),
                            bytes=m.get("bytes") if m.get("bytes") is not None else dir_bytes(d),
                            stopped=m.get("stopped", "recording" if d.name == self.name else "?"),
                            profile=m.get("profile", "full"), mcu_bytes=mcu.stat().st_size if mcu.is_file() else None,
                            sd_bytes=sum(p.stat().st_size for p in sd) if sd else None,
                            sd_pending=any(self.root.glob(f"{d.name}.sd*.pending")), path=str(d)))
        return out

    def sd_files(self, name: str) -> list:
        """The MCU's SD log of a recording: <name>.sd.bin, and <name>.sd-2.bin ... if the MCU restarted mid-recording."""
        return sorted(p for p in self.root.glob(f"{name}.sd*.bin") if re.fullmatch(re.escape(name) + r"\.sd(-\d+)?\.bin",
                                                                                     p.name))

    def delete(self, name: str) -> tuple[bool, str]:
        if name == self.name:
            return False, "It's recording: stop it first"
        d = self.root / name
        if not re.fullmatch(r"[A-Za-z0-9_-]+", name or "") or not d.is_dir():
            return False, f"No recording '{name}'"
        shutil.rmtree(d, ignore_errors=True)
        sides = [f"{name}.meta.json", f"{name}.cpu.jsonl", f"{name}.mcu.bin"] + [p.name for p in self.sd_files(name)]
        sides += [p.name for p in self.root.glob(f"{name}.sd*.pending")]
        for side in sides:
            try:
                (self.root / side).unlink()
            except OSError:
                pass
        return True, f"Deleted recording '{name}'"
