"""omni_console: the operator console's robot side. The web page talks only to this node (through rosbridge); it
switches missions, keeps the settings, runs SLAM in the 'robot' step, and boils the robot down to a few small topics
that cross Wi-Fi cheaply.

The robot computer only sends data; the page does the drawing and the arithmetic for it. Three topics go to the page raw,
straight through rosbridge (cbor-raw: no conversion on the robot, web/js/cdr.js decodes them): the map, the lidar scan
(the page places it with the status's pose and the laser's offset from /console/version) and /mcu/samples (mcu_link,
the Base tab's 200 Hz samples). This node reads its own high-rate inputs as raw bytes too (/tf, /catch/track:
tflite.py, cdr.py) and decodes one message when it publishes, and takes the MCU's state at 10 Hz (/mcu/state_10hz).

Service    /console/command   omni_interfaces/ConsoleCommand: verb + JSON args (missions.py VERBS)
Also: the trip log (trip_log.py: the robot once a second, always, ~/omni_data/triplog), the session logs
(session_log.py: <state_dir>/logs/sessions), the throw log and leaderboard (throws.jsonl),
Health's counters (health.json), the kids' programs (programs.json), the calibration results (calibration.json), and
per map its places, routes, no-go zones and edges (<map>.places.json, which it turns into Nav2's filter masks).

Publishes  /console/status    std_msgs/String JSON, 10 Hz (wall clock): mission, task, MCU, battery, pose, SLAM, RC ...
           /console/schema    std_msgs/String JSON (latched, and every 5 s): settings with values and hints, places,
                              routes
           /console/version   std_msgs/String JSON, every 5 s: software, firmware (expected and running), packages, the
                              raw topics' names and the laser's offset on the robot
           /console/events    std_msgs/String JSON, one per event: mission changes and the stack's WARN / ERROR logs
           /console/plan      std_msgs/String JSON, 1 Hz: Nav2's path, decimated
           /console/camera    std_msgs/String JSON, 10 Hz while the Vision tab is open: the sim's sparse frames as blobs
           /console/throw     std_msgs/String JSON (latched): the last throw's record with its path (the throw radar)
           /keepout_filter_mask /speed_filter_mask (nav_msgs/OccupancyGrid) and /keepout_filter_info
           /speed_filter_info (nav2_msgs/CostmapFilterInfo), latched: the no-go zones and edges for Nav2's filters
           /cmd_vel/manual    geometry_msgs/Twist: the console's stick in MANUAL (mode_manager's lidar guard shapes it)
           /drive_guard/enable (latched Bool): the "Obstacle slow-down" setting; /drive_guard/bypass (Bool) in Goalie
           /traction/config   (latched String JSON): the Base page's traction settings, mcu_link's traction_*
                              parameters (its /traction/state, 10 Hz, comes back as the status's `traction`)
           /thrower/cmd       omni_interfaces/McuCommand, 20 Hz in THROWER: tilt, flywheel rpm, fire_seq
           /wheels/cmd        omni_interfaces/McuCommand, 20 Hz in MOTORS while the stick is held (and 0.3 s of
                              zeros after): a, b, c, v_end = each wheel's rad/s (mode_manager WHEELS)
           /initialpose       geometry_msgs/PoseWithCovarianceStamped: where the robot is on a loaded map
           /face/say /face/hear std_msgs/String: the Say box's lines (JSON: text, mood, act) and typed voice
                              commands, for omni_face's face_node
           /goalie/enable     std_msgs/Bool: omni_arm's ball tracker runs while Goalie plays
           /arm/request /arm/camera_request  std_msgs/String: omni_arm's tidy, find and poses; a frame from a camera
                              the sim renders on request (look)
Also the AI client's tasks (ai_tasks.json: ai_robot_architecture.md, missions.py): kept over restarts, the ones that
were running marked INTERRUPTED; each one that ends goes into the session log.
Subscribes /console/cmd_vel   geometry_msgs/Twist from the page, normalized -1..1 (linear.z > 0.5 = boost), 20 Hz while
                              the dead man is held; older than 0.3 s -> zero, then silence
           /console/heartbeat std_msgs/String JSON {"id": ...} from each open page (counts consoles)
           /mcu/state_10hz /mcu/info /mcu/link /robot_mode /catch/status /catch/target /catch/perception /plan /map
           /goalie/ball (omni_arm's ball tracker: the ball in odom, JSON) /people
           /rosout; raw: /tf /tf_static /catch/track; /cam/left/sparse (only while the Vision tab is open)
Calls      /set_mode, Nav2's navigate_to_pose, parameters of velocity_smoother and catch_behavior, slam_toolbox's
           serialize_map (the pose graph; the map image it writes itself), Nav2's lifecycle manager (is it active? and, when its bring-up failed because the
           map frame came late, a reset and a new start once the map is there)
Runs       slam_toolbox (its own launch files) when given slam_mapping_params: mapping or localization on a saved map
Parameters map, places_dir (maps and their places / routes), state_dir (settings), scan_topic, slam_mapping_params,
           slam_localization_params, slam_start (mapping | localization), slam_sim_time, firmware_dir, version_file.
"""

from __future__ import annotations

import array
from collections import deque
import json
import math
import os
import platform
import signal
import subprocess
import tempfile
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CostmapFilterInfo
from nav2_msgs.srv import ClearEntireCostmap, ManageLifecycleNodes
from lifecycle_msgs.srv import GetState, ChangeState
from lifecycle_msgs.msg import State, Transition
from nav_msgs.msg import OccupancyGrid, Path as PathMsg
from omni_interfaces.msg import ArmHardware, BallTrack, CatchStatus, McuCommand, McuInfo, McuState, SparseImage
from omni_interfaces.srv import ConsoleCommand, SetMode
from omni_mcu.protocol import DRIVE_WHEELS
from rcl_interfaces.msg import Log
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker

from omni_console import checks, session_log
from omni_console import status as st
from omni_console.ai_tasks import log_fields
from omni_console.cdr import parse_ball_track, parse_imu, parse_laser_scan
from omni_console.console_defs import SETTINGS_REV, migrate_settings
from omni_console.explore import Grid, with_blocked
from omni_console.health import Health
from omni_console.missions import NAV_MISSIONS, NEW_MAP, VERSION, Console, load_json, save_json
from omni_console.people import detect as detect_people
from omni_console.console_objects import OBJ_CAMS
from omni_console.people import from_tracks
from omni_console.child_proc import ChildProc
from omni_console.nav_host import NavHost
from omni_console.hosts import fresh_hosts
from omni_console.recorder import Recorder
from omni_console.trip_log import TripLog
from omni_params import Params
from omni_params.spin import spin
from omni_console.nav_bringup import NavBringup
from omni_console.nav_why import CpuSampler, explain as nav_explain
from omni_console.slam import (localization_params, map_start, pc_slam_request, pose_record, resume_pose, saved_maps,
                               standby_params, write_map_image)
from omni_console.tflite import TfLite
from omni_console.throws import ThrowLog, kmh
from omni_console.zones import covers, masks as zone_masks

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
TF_STATIC_QOS = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
PLAN_POINTS = 150
CLUTTER_POINTS = 150
NAV_OUTCOME = {4: "succeeded", 5: "canceled", 6: "aborted"}    # action_msgs/GoalStatus
IMAGE_TYPES = ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage")
VIDEO_PORT = int(os.environ.get("OMNI_VIDEO_PORT", 8081))   # web_video_server (camera streams as MJPEG, never rosbridge)
QUIET_VERBS = ("ping", "schema", "fire", "thrower", "ai_lease", "task", "look", "tf", "frames")    # no schema publish after these
# the flight recorder's verbs (recorder.py), served by the node itself: it owns the ros2 bag process
REC_VERBS = ("record", "recordings", "recording_delete")


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


SESSION_IDLE_END = 30.0            # s in IDLE that end a session log
# warnings that are routine, not news for the operator: Nav2's costmap filters say so (at WARN) each time the console
# sends new masks, and wait for the first one at start-up
QUIET_WARNINGS = ("filter mask arrived", "filter info arrived", "Filter mask was not received")
FILTER_KEEPOUT, FILTER_SPEED_ABS = 0, 2   # nav2_msgs CostmapFilterInfo types


class LoadMeter:
    """What the node's own callbacks cost: time per callback name over 10 s windows, logged (and kept for the Version
    tab) when they add up to more than 5% of a core. design.md 7: "profile the mission node on the robot computer"."""

    def __init__(self, log):
        self.log, self.acc, self.n, self.mx, self.t0, self.last = log, {}, {}, {}, time.monotonic(), {}

    def wrap(self, name, fn):
        def run(*a, **k):
            t = time.perf_counter()
            try:
                return fn(*a, **k)
            finally:
                dt = time.perf_counter() - t
                self.acc[name] = self.acc.get(name, 0.0) + dt
                self.n[name] = self.n.get(name, 0) + 1
                self.mx[name] = max(self.mx.get(name, 0.0), dt)
                now = time.monotonic()
                if now - self.t0 >= 10.0:
                    self.flush(now)
        return run

    def flush(self, now):
        span = now - self.t0
        total = sum(self.acc.values())
        self.last = {k: round(100 * v / span, 2) for k, v in sorted(self.acc.items(), key=lambda kv: -kv[1])}
        if total / span > 0.05:
            top = ", ".join(f"{k} {v}% ({self.n[k]} calls, max {1000 * self.mx[k]:.0f} ms)"
                            for k, v in list(self.last.items())[:5])
            self.log(f"busy: {100 * total / span:.1f}% of a core in 10 s (fast_tick includes drain, status, drive): "
                     f"{top}")
        self.acc, self.n, self.mx, self.t0 = {}, {}, {}, now


MAP_EXTRAS = ("places", "routes", "zones", "edges", "rooms", "doors", "slow")


def load_map_extras(path) -> dict:
    """<map>.places.json: {"places", "routes", "zones", "edges", "rooms", "doors", "slow"}; phase 1 wrote the places
    alone."""
    d = load_json(path)
    if not any(k in d for k in MAP_EXTRAS):
        d = dict(places=d)
    return {k: d.get(k) or {} for k in MAP_EXTRAS}


class Feed(Node):
    """The busy inputs, on a node that is never spun: /tf (~85 Hz) and /catch/track (camera rate) as raw bytes, the
    MCU's 10 Hz state and INFO wait in their queues and drain() takes them all at once, ten times a second, just before
    the status goes out. Woken by the executor per message, the /tf alone cost a few % of a core (rclpy's overhead per
    callback, not the decoding). use_global_arguments=False: the launch's __node remap would otherwise give it the
    mission node's name too."""

    def __init__(self, on_mcu, on_info, on_track, on_target):
        super().__init__("omni_console_feed", use_global_arguments=False)
        self.tf = TfLite()
        never = lambda m: None                                       # noqa: E731  (rclpy wants a callback)
        self.subs = [
            (self.create_subscription(TFMessage, "/tf", never, 100, raw=True), self.tf.add, False),
            (self.create_subscription(TFMessage, "/tf_static", never, TF_STATIC_QOS, raw=True),
             lambda b: self.tf.add(b, static=True), False),
            (self.create_subscription(McuState, "/mcu/state_10hz", never, 5), on_mcu, True),
            (self.create_subscription(McuInfo, "/mcu/info", never, 5), on_info, True),
            (self.create_subscription(BallTrack, "/catch/track", never, 5, raw=True), on_track, True),
            (self.create_subscription(Marker, "/catch/target", never, 5), on_target, True),       # 10 Hz
        ]
        self.scan_sub = None
        self.imu_sub = None
        self.depth_subs = None
        self.never = never

    def set_depth(self, on: bool, on_depth=None, on_info=None):
        """The D435's depth and its intrinsics (the newest of each per drain), only while the sensors run needs them:
        a 424 x 240 frame decoded in Python at 6 Hz is cheap for four minutes, not for good."""
        if not on and self.depth_subs is not None:
            self.subs = [s for s in self.subs if s[0] not in self.depth_subs]
            for s in self.depth_subs:
                self.destroy_subscription(s)
            self.depth_subs = None
        elif on and self.depth_subs is None:
            d = self.create_subscription(Image, "/d435/depth/image_rect_raw", self.never, qos_profile_sensor_data)
            i = self.create_subscription(CameraInfo, "/d435/depth/camera_info", self.never, QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
            self.depth_subs = (d, i)
            self.subs += [(i, on_info, True), (d, on_depth, True)]       # the intrinsics first in each drain

    def set_imu(self, on: bool, handler=None):
        """/imu as raw bytes, every message (~90 Hz), only while the Calibrate tab's sensors run needs it."""
        if not on and self.imu_sub is not None:
            self.subs = [s for s in self.subs if s[0] is not self.imu_sub]
            self.destroy_subscription(self.imu_sub)
            self.imu_sub = None
        elif on and self.imu_sub is None:
            self.imu_sub = self.create_subscription(Imu, "/imu", self.never, 50, raw=True)
            self.subs.append((self.imu_sub, handler, False))

    def set_scan(self, topic: str | None, handler=None):
        """The lidar as raw bytes: subscribed for good (the preflight counts its rate; a raw take parsed only when a mode
        needs people costs next to nothing), or dropped with topic None."""
        if topic is None and self.scan_sub is not None:
            self.subs = [s for s in self.subs if s[0] is not self.scan_sub]
            self.destroy_subscription(self.scan_sub)
            self.scan_sub = None
        elif topic is not None and self.scan_sub is None:
            self.scan_sub = self.create_subscription(LaserScan, topic, self.never, qos_profile_sensor_data, raw=True)
            self.subs.append((self.scan_sub, handler, True))

    MAX_TAKE = 200                     # per subscription per drain: no queue here is deeper (/tf keeps 100)
    flood_info = ""
    n_repeats = 0                      # drains ended by a message handed back twice (see drain)

    def _describe_flood(self, topic: str, msgs: list) -> str:
        """What a capped drain held: how many distinct messages (the same bytes over and over = rmw handing one message
        out again; all distinct = a publisher in a burst), who publishes the topic, and for /tf the frames and the
        stamps' span."""
        distinct = len({bytes(m) for m in msgs})
        try:
            pubs = sorted({f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in self.get_publishers_info_by_topic(topic)})
        except Exception:
            pubs = []
        extra = ""
        if topic == "/tf":
            from omni_console.tflite import parse_tf
            frames, ts = {}, []
            for m in msgs:
                try:
                    for parent, child, t, *_ in parse_tf(bytes(m)):
                        frames[f"{parent}->{child}"] = frames.get(f"{parent}->{child}", 0) + 1
                        ts.append(t)
                except Exception:
                    pass
            if ts:
                extra = (f"; frames {dict(sorted(frames.items(), key=lambda kv: -kv[1])[:4])}, stamps over "
                         f"{max(ts) - min(ts):.3f} s")
        return f"{distinct} distinct of {len(msgs)}; publishers {pubs}{extra}"

    def drain(self):
        """Every waiting message to its handler (only the newest, for the ones marked latest-only). At most MAX_TAKE
        per subscription. The "/tf flood" (a million messages in one 4 s drain, LoadMeter found it; then the cap's 200
        every few minutes) was never a flood: the drain's own describe showed 200 takes holding 1-3 distinct messages
        while a normal /tf subscriber saw nothing unusual (Oct 25). rmw hands a raw take's message back again; the
        first exact repeat now ends the loop."""
        self.n_taken, self.flood = 0, None
        for sub, handler, latest_only in list(self.subs):
            msgs = []
            seen = set()
            try:
                with sub.handle:
                    while len(msgs) < self.MAX_TAKE:
                        r = sub.handle.take_message(sub.msg_type, sub.raw)
                        if r is None:
                            break
                        if sub.raw:
                            # rmw sometimes hands back messages this loop already took (the same bytes over and over:
                            # once a million of them in 4 s, the "/tf flood"): a real message never repeats exactly
                            # (its stamp moves), so the first repeat ends this subscription's drain
                            b = bytes(r[0])
                            if b in seen:
                                self.n_repeats += 1
                                break
                            seen.add(b)
                        msgs.append(r[0])
            except Exception:                         # shutting down, or a message rmw couldn't take
                pass
            if len(msgs) >= self.MAX_TAKE:
                self.flood = sub.topic_name
                self.flood_info = self._describe_flood(sub.topic_name, msgs)
            self.n_taken += len(msgs)
            for m in msgs[-1:] if latest_only else msgs:
                handler(m)


class SlamSupervisor:
    """slam_toolbox as the console runs it: slam_toolbox's own launch file (it configures and activates the lifecycle
    node) as a child process, mapping or localizing on a saved map, one at a time. Switching stops the old one first
    (SIGINT to its process group, SIGKILL after 8 s) in a thread, so the node never blocks."""

    def __init__(self, mapping_params: str, loc_template: str, maps_dir: Path, sim_time: bool, log_dir: Path, log):
        self.mapping_params, self.loc_template = mapping_params, Path(loc_template).read_text()
        self.maps_dir, self.sim_time, self.log = maps_dir, sim_time, log
        self.log_path = log_dir / "slam_toolbox.log"
        self.proc = None
        self.mode = self.map = None
        self.start_pose = None                      # where the localization was told the robot is (map frame)
        self.busy = False
        self.lock = threading.Lock()
        # where SLAM runs (Dec 5): "robot", or "pc": the PC's slam_toolbox (host_agent there) gives map -> odom through
        # omni_slam's slam_arbiter, the robot's own in standby beside it as the fallback
        self.host = "robot"
        self.arbiter = ChildProc("slam_arbiter", self._arbiter_cmd(), log_dir / "slam_arbiter.log", log=log)
        # at once, not at the first start: under the sim's clock a slam_toolbox left from an earlier session stamps
        # map -> odom in that session's future, and the TF buffers then refuse the new one's as old data until the
        # new clock passes it (Nav2's for 690 s, Nov 5)
        self._reap_orphan()

    def start(self, mode: str, map_name: str | None, pose, done, host: str | None = None):
        """host: where it runs from now ("robot" | "pc"); None keeps the current one."""
        self.busy = True
        if host is not None:
            self.host = host
        threading.Thread(target=self._switch, args=(mode, map_name, pose, done), daemon=True).start()

    def _arbiter_cmd(self) -> list:
        cmd = ["ros2", "run", "omni_slam", "slam_arbiter", "--ros-args",
               "-p", f"use_sim_time:={'true' if self.sim_time else 'false'}"]
        try:                                        # its values: robot.yaml's slam_arbiter section
            from ament_index_python.packages import get_package_share_directory
            yml = Path(get_package_share_directory("omni_bringup")) / "config" / "robot.yaml"
            if yml.is_file():
                cmd += ["--params-file", str(yml)]
        except Exception:                           # noqa: BLE001 (not installed: its own defaults, the same values)
            pass
        return cmd

    def _pgid_file(self) -> Path:
        return self.log_path.parent / "slam_toolbox.pgid"

    def _reap_orphan(self):
        """A slam_toolbox left by an earlier console that died without stopping it (SIGKILL, a crash: its own session
        keeps it out of the launch's reach). Left running, its stale map -> odom fights the new one's and its node
        name takes the new one's lifecycle transitions: 0.9 m and 156 deg off after a restart (Nov 5)."""
        f = self._pgid_file()
        try:
            pgid = int(f.read_text())
        except (OSError, ValueError):
            return
        f.unlink(missing_ok=True)
        members = []
        for d in Path("/proc").glob("[0-9]*"):
            try:
                if os.getpgid(int(d.name)) == pgid and b"slam_toolbox" in (d / "cmdline").read_bytes():
                    members.append(int(d.name))
            except (OSError, ValueError):
                pass
        if not members:
            return
        self.log(f"stopping a slam_toolbox an earlier console left running (process group {pgid})")
        try:
            os.killpg(pgid, signal.SIGINT)
            t_end = time.monotonic() + 8.0
            while time.monotonic() < t_end and any(Path(f"/proc/{p}").exists() for p in members):
                time.sleep(0.2)
            os.killpg(pgid, signal.SIGKILL)
        except ProcessLookupError:
            pass

    def _switch(self, mode, map_name, pose, done):
        with self.lock:
            self._stop()
            self._reap_orphan()
            if mode == "mapping":
                params, launch = self.mapping_params, "online_async_launch.py"
                if self.host == "pc":
                    text = standby_params(Path(self.mapping_params).read_text())
                    f = tempfile.NamedTemporaryFile("w", suffix="_console_slam_standby.yaml", delete=False)
                    f.write(text)
                    f.close()
                    params = f.name
            else:
                text = localization_params(self.loc_template, str(self.maps_dir / map_name), pose or (0, 0, 0))
                if self.host == "pc":
                    text = standby_params(text)
                f = tempfile.NamedTemporaryFile("w", suffix="_console_slam_localization.yaml", delete=False)
                f.write(text)
                f.close()
                params, launch = f.name, "localization_launch.py"
            if self.host == "pc":                   # map -> odom from the arbiter: the PC's, else this one's
                self.arbiter.start()
            else:
                self.arbiter.stop(wait=True)
            out = open(self.log_path, "ab")
            self.proc = subprocess.Popen(
                ["ros2", "launch", "slam_toolbox", launch, f"slam_params_file:={params}",
                 f"use_sim_time:={'true' if self.sim_time else 'false'}"],
                stdout=out, stderr=subprocess.STDOUT, start_new_session=True, cwd=str(self.log_path.parent))
            self._pgid_file().write_text(str(self.proc.pid))
            self.mode, self.map = mode, map_name
            self.start_pose = [float(v) for v in (pose or (0.0, 0.0, 0.0))] if mode == "localization" else None
            self.log(f"slam_toolbox {mode}{' on ' + map_name if map_name else ''}"
                     f"{' in standby (SLAM on the PC)' if self.host == 'pc' else ''} (log {self.log_path})")
        done(mode, map_name)

    def _stop(self):
        p, self.proc = self.proc, None
        if p is not None:
            self._pgid_file().unlink(missing_ok=True)
        if p is None or p.poll() is not None:
            return
        try:
            subprocess.run(["ros2", "lifecycle", "set", "/slam_toolbox", "shutdown"],
                           capture_output=True, timeout=2.0)
        except (OSError, subprocess.TimeoutExpired):
            pass
        try:
            os.killpg(p.pid, signal.SIGINT)
            p.wait(timeout=8.0)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass

    def alive(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def shutdown(self):
        with self.lock:
            self._stop()
        self.arbiter.stop(wait=True)


class McuBlackBox:
    """The flight recorder's hook to mcu_link's black box (omni_cpp blackbox.hpp): the latched /mcu_link/record asks it
    to write <root>/<name>.mcu.bin (with the minute before) until {"name": ""}; /mcu/link's "blackbox" says how it went."""

    def __init__(self, node: "MissionNode"):
        self.node = node

    def start(self, name: str, root: str) -> dict:
        self.node.p_bb.publish(String(data=json.dumps(dict(name=name, dir=root))))
        return dict(mcu_link=self.node.link is not None)

    def stop(self, name: str) -> dict:
        self.node.p_bb.publish(String(data=json.dumps(dict(name=""))))
        b = (self.node.link or {}).get("blackbox") or {}
        return {k: b[k] for k in ("records", "dropped", "ring_peak", "error", "path") if k in b}


class MissionNode(Node):
    def __init__(self):
        super().__init__("omni_console")
        P = self.declare_parameter
        state_dir = Path(os.path.expanduser(P("state_dir", "~/.omni").value))
        state_dir.mkdir(parents=True, exist_ok=True)
        # the flight recorder (recorder.py): outside the workspace a deploy overwrites; OMNI_RECORDINGS_DIR for a
        # parallel run
        # parallel run. Its profile: lean (a Pi's default), full (elsewhere's) or auto; the MCU at full rate goes to
        # mcu_link's black box (McuBlackBox) either way
        self.recorder = Recorder(P("recordings_dir", os.environ.get("OMNI_RECORDINGS_DIR",
                                                                     "~/omni_data/recordings")).value,
                                 blackbox=McuBlackBox(self), profile=P("recordings_profile", "auto").value)
        self.settings_path = state_dir / "console.json"
        self.maps_dir = Path(os.path.expanduser(P("places_dir", str(state_dir)).value))
        self.scan_topic = P("scan_topic", "/scan_filtered").value
        # where the console's driving goes: the mode manager's "manual" input (priority 90, above Nav2's /cmd_vel),
        # under its lidar guard; stack.py passes /cmd_vel without the firmware (v10's bridge)
        cmd_vel_topic = P("cmd_vel_topic", "/cmd_vel/manual").value
        # a study's navigation speed, m/s (stack.py nav_profile:=studyX); 0 = the speed mode and the console's settings
        # (the Pi profile's 0.6 m/s cap went Dec 5: the speed mode is the one limit)
        self.speed_cap = float(P("speed_cap", 0.0).value)
        map_name = P("map", "").value or None
        mapping_params = P("slam_mapping_params", "").value
        loc_params = P("slam_localization_params", "").value
        slam_start = P("slam_start", "localization").value
        sim_time = P("slam_sim_time", False).value
        ws_fw = Path.home() / "omni_ws" / "firmware"               # the robot computer's copy (pi.sh / omni.sh)
        self.firmware_dir = P("firmware_dir", os.environ.get("OMNI_FIRMWARE_DIR",
                                                             str(ws_fw) if (ws_fw / "lib" / "omni_fw").is_dir() else "")).value
        self.version_file = P("version_file", os.environ.get("OMNI_VERSION_FILE",
                                                              str(Path.home() / "omni_ws" / "version.json"))).value
        self.log_source = P("log_source", "robot").value             # "sim" when the sim stands in for the robot
        self.state_dir = state_dir
        self.programs_path = state_dir / "programs.json"
        self.calib_path = state_dir / "calibration.json"
        self.mounts_dir = str(state_dir / "calibration")          # omni_calib's store (the Calibrate tab's sensors run)
        self.health_path = state_dir / "health.json"
        self.slam_pose_path = state_dir / "slam_pose.json"     # where it was localized: a restart resumes there
        self.ai_path = state_dir / "ai_tasks.json"
        self.bringup_path = state_dir / "bringup.json"          # the Test workspace's bring-up results (checks.py)
        self.sessions_dir = state_dir / "logs" / "sessions"
        # the trip log (trip_log.py, Dec 5): the robot once a second, always, the oldest files going past a size;
        # ● Rec stays the high-rate recorder. Values: robot.yaml omni_console
        p = Params(self)
        trip_dir = p.text("triplog_dir", os.environ.get("OMNI_TRIPLOG_DIR", ""),
                          "where the trip log goes; '' = ~/omni_data/triplog on the robot, <state_dir>/triplog in the sim")
        trip_dir = trip_dir or ("~/omni_data/triplog" if self.log_source == "robot" else str(state_dir / "triplog"))
        trip_mb = p.number("triplog_max_mb", 500, "MB: the trip log's folder at most (the oldest files go)", (10, 50000))
        trip_flush = p.number("triplog_flush_s", 10.0, "s between the trip log's flushes: what a power loss loses",
                              (1.0, 120.0))
        self.trip = (TripLog(trip_dir, max_bytes=trip_mb * 1e6, flush_s=trip_flush,
                             header=dict(source=self.log_source, host=platform.node()))
                     if p.flag("triplog", True, "the trip log on (the robot once a second, always)") else None)
        self.trip_paused = None
        self.last_status = None            # publish_status's dict: the trip log's sample
        saved = load_json(self.settings_path)
        self.core = Console(migrate_settings(saved.get("settings"), saved.get("rev")),
                            programs=load_json(self.programs_path).get("programs"),
                            calib=load_json(self.calib_path).get("results"),
                            throws=ThrowLog(state_dir / "throws.jsonl"), health=Health(load_json(self.health_path)),
                            ai_tasks=load_json(self.ai_path), bringup=load_json(self.bringup_path).get("results"))
        self.core.caps["sim"] = self.log_source == "sim"
        # Dec 14: the arm driver and its D435 sleep until /arm/awake (hardware.launch.py on the robot)
        self.core.arm_sleeps = bool(P("arm_sleeps", False).value)
        self.slam_paused = False                      # slam_toolbox's pause_new_measurements as last toggled (it toggles)
        self.t_nav_pause = -math.inf                  # when Nav2 was last asked to pause
        self.core.mounts_dir = self.mounts_dir           # the sensors run's store (omni_calib.results)
        self.core.grid_source = self.saved_grid       # the doors check on the saved map (Nov 28)
        self.fw_expected = None                       # dict(expected, protocol_host): publish_version, for preflight
        self.ai_cleanup = self.core.ai_cleanup()      # what the interrupted tasks left moving: stopped in check_caps
        for t in self.core.ai_book.tasks.values():
            if t.state == "INTERRUPTED" and t.t_end is None:
                t.t_end = time.time()
                self.get_logger().warn(f"AI task {t.id} ({t.kind}) was running when the console stopped: INTERRUPTED")
        self.wall = Clock(clock_type=ClockType.STEADY_TIME)
        self.slam = (SlamSupervisor(mapping_params, loc_params, self.maps_dir, sim_time, state_dir,
                                    self.get_logger().info) if mapping_params and loc_params else None)

        self.cpu = CpuSampler()            # how busy the computer is: a failed goal says so (nav_why)
        self.mapping_start = None          # the odometry's pose when the map being made began (saved with it)
        self.core.map_start_source = lambda name: map_start(self.maps_dir, name)
        self.core.map_start_known = lambda name: (self.maps_dir / f"{name}.start.json").is_file()
        self.mcu = self.mcu_t = None
        self.mcu_us = None                 # the MCU's clock (t_mcu_us): which boot its odometry belongs to
        self.info = self.info_t = None
        self.link = None
        self.catch = None
        self.track_raw = self.track = None
        self.t_track = -1e9
        self.perception = None
        self.target = None
        self.grid_msg, self.grid = None, None
        self.floor_grid_msg = None         # the height map's drops / floor obstacles: walls for Explore (with_blocked)
        self.consoles = {}                 # page id -> wall time last heard
        self.nav_handle = None
        self.t_plan = self.t_cam = 0.0
        self.recent_logs = {}
        self.wifi_t, self.wifi = -1e9, None
        self.sys_t, self.sys = -1e9, None
        self.images, self.video = [], False
        self.ext_slam_mode, self.ext_slam_asked = None, False
        self.nav_active = False
        # Nav2's bring-up as its lifecycle manager logs it (/rosout): progress, and when to reset it (nav_bringup.py)
        self.navb = NavBringup(time.monotonic())
        self.n_caps = 0
        self.cam_sub = None
        self.last_toss = None              # the catch code's last throw number seen (a new one is a new record)
        self.fires_seen = None             # the MCU's fire_seq_done last seen (counts balls fired)
        self.session = None                # session_log.SessionLog while a mission runs
        self.t_idle = None
        self.mask_geom = None              # the map geometry the filter masks were made for
        self.scan_laser = None             # the laser on the base (x, y, yaw), for people
        self.scan_times = deque(maxlen=64)  # when each lidar scan arrived (the preflight's lidar rate)
        self.grid_np = None                # (the map message, its cells as numpy), for people's furniture test
        self.t_slam_up, self.t_slam_retry = None, -1e9    # SLAM's bring-up watch (check_slam_frame)

        # the face (Dec 2): face_node as the console's own child, started and stopped by the Face tab's "Face on"
        # (face_cmd: its executable and --ros-args from the launch; empty when the launch runs it, as the sim does)
        face_cmd = json.loads(P("face_cmd", "").value or "[]")
        self.face_proc = (ChildProc("face_node", face_cmd, state_dir / "logs" / "face_node.log",
                                    log=lambda m: self.get_logger().warn(m)) if face_cmd else None)
        self.p_bb = self.create_publisher(String, "/mcu_link/record", LATCHED)     # the recorder's black box
        self.p_bb.publish(String(data=json.dumps(dict(name=""))))  # a console that (re)starts records nothing yet
        # SLAM on the PC (Dec 5): the PC's host_agent runs the job the latched request names; a (re)started console asks
        # for none (its SLAM starts on the robot)
        self.p_pc_req = self.create_publisher(String, "/omni/pc/request", LATCHED)
        # Dec 15: Nav2 and the height map, here (the console runs nav_stack.launch.py: hardware.launch.py's nav_cmd) or
        # on the PC (nav_host.py); none where the robot step runs Nav2 itself (the sim)
        nav_cmd = json.loads(P("nav_cmd", "").value or "[]")
        self.navhost = (NavHost(ChildProc("nav2", nav_cmd, state_dir / "logs" / "nav_stack.log",
                                          log=lambda m: self.get_logger().warn(m)),
                                bool(P("nav_depth", False).value), log=self.get_logger().info) if nav_cmd else None)
        self.core.navhost["movable"] = self.navhost is not None
        self.pc_req = dict(slam=pc_slam_request(False)["slam"], nav=dict(on=False))   # the one latched request
        self.p_pc_req.publish(String(data=json.dumps(self.pc_req)))
        self.hosts_t, self.host_reports = {}, {}     # "host/role" -> monotonic time last heard, its last report
        self.arbiter_state = None
        self.create_subscription(String, "/omni/hosts", self.on_hosts, 10)
        self.create_subscription(String, "/slam_arbiter/state", self.on_arbiter, 5)
        self.arbiter_t = -math.inf
        self.p_status = self.create_publisher(String, "/console/status", 10)
        self.p_schema = self.create_publisher(String, "/console/schema", LATCHED)
        self.p_version = self.create_publisher(String, "/console/version", LATCHED)
        self.p_events = self.create_publisher(String, "/console/events", 50)
        self.p_plan = self.create_publisher(String, "/console/plan", 5)
        self.p_camera = self.create_publisher(String, "/console/camera", 5)
        self.p_cmd = self.create_publisher(Twist, cmd_vel_topic, 10)
        # the mode manager's lidar guard (Nov 23): on / off (the setting), held off for Goalie; its state for the page
        self.p_guard_enable = self.create_publisher(Bool, "/drive_guard/enable", LATCHED)
        self.p_guard_bypass = self.create_publisher(Bool, "/drive_guard/bypass", 10)
        self.guard_enable_sent = None
        # mcu_link's traction control: the Base page's settings as its parameters (latched: a restarted mcu_link gets them)
        self.p_traction = self.create_publisher(String, "/traction/config", LATCHED)
        self.traction_sent = None
        self.guard_state, self.guard_t = None, -1e9
        # loc_monitor's SLAM speed guard (Dec 7): on / off (the setting), its state for the band
        self.p_locspeed_enable = self.create_publisher(Bool, "/localization/speed_cap/enable", LATCHED)
        self.locspeed_enable_sent = None
        self.locspeed, self.locspeed_t = None, -1e9
        # design.md 4.15: omni_vio's gate (the "VIO odometry" setting) and its health
        self.p_vio_enable = self.create_publisher(Bool, "/vio/enable", LATCHED)
        self.p_vio_reset = self.create_publisher(Empty, "/vio/reset", 1)
        self.vio_enable_sent = None
        self.vio, self.vio_t = None, -1e9
        # the speed mode (Dec 1): the console's choice to mode_manager (not latched: a restarted mode_manager starts at
        # its own start mode, robot.yaml's slow), its state back on /speed_mode (latched)
        self.p_speed_set = self.create_publisher(String, "/speed_mode/set", 5)
        self.p_thrower = self.create_publisher(McuCommand, "/thrower/cmd", 10)
        self.p_wheels = self.create_publisher(McuCommand, "/wheels/cmd", 10)
        self.p_initial = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        self.p_reloc = self.create_publisher(String, "/localization/relocalize", 2)     # loc_monitor: search now
        self.p_throw = self.create_publisher(String, "/console/throw", LATCHED)      # the last throw, with its path
        self.p_arm = self.create_publisher(String, "/arm/request", 10)              # omni_arm (design.md 11)
        self.p_camreq = self.create_publisher(String, "/arm/camera_request", 10)    # the sim renders on request
        self.p_face_say = self.create_publisher(String, "/face/say", 10)            # omni_face: the Say box
        self.p_face_hear = self.create_publisher(String, "/face/hear", 10)          # a voice command, typed
        # Goalie: omni_arm's ball tracker wakes while it plays (/goalie/enable) and sends the ball (odom, JSON)
        self.p_goalie = self.create_publisher(Bool, "/goalie/enable", LATCHED)        # the tracker reads it latched
        # Dec 14: the arm driver and the D435 wake on it (latched; hardware.launch.py's awake_topic / wake_topic)
        self.p_arm_awake = self.create_publisher(Bool, "/arm/awake", LATCHED)
        self.p_face_clip = self.create_publisher(String, "/face/clip", 5)
        self.create_subscription(String, "/goalie/ball", self.on_ball, 5)
        # Nav2's costmap filters (nav2.yaml): the Map edit tab's no-go zones and floor edges
        self.p_keep_mask = self.create_publisher(OccupancyGrid, "/keepout_filter_mask", MAP_QOS)
        # the map's floor edges (steps, ramps' lips, rugs; the Map edit tab) for heading_node's square crossings
        self.p_edges = self.create_publisher(String, "/terrain/edges", LATCHED)
        # Nav2's controller for the next goals (bt_navigator's ControllerSelector reads it latched)
        self.p_controller = self.create_publisher(String, "/controller_selector", LATCHED)
        self.p_speed_mask = self.create_publisher(OccupancyGrid, "/speed_filter_mask", MAP_QOS)
        self.p_keep_info = self.create_publisher(CostmapFilterInfo, "/keepout_filter_info", MAP_QOS)
        self.p_speed_info = self.create_publisher(CostmapFilterInfo, "/speed_filter_info", MAP_QOS)

        self.feed = Feed(self.on_mcu, self.on_info, self.on_track, self.on_target)
        lm = self.load = LoadMeter(self.get_logger().warn)
        self.create_subscription(String, "/mcu/link", self.on_link, 5)
        self.create_subscription(String, "/drive_guard/state", self.on_guard, 5)
        self.limits, self.limits_t = None, -1e9      # mode_manager's limit stack (/drive_limits, 10 Hz): the band's chip
        self.create_subscription(String, "/drive_limits", self.on_limits, 5)
        self.create_subscription(String, "/localization/health", self.on_loc_health, 5)     # omni_slam, 2 Hz
        self.create_subscription(String, "/doors/state", self.on_doors, 2)                  # omni_slam, 1 Hz
        self.create_subscription(String, "/localization/speed", self.on_locspeed, 5)        # omni_slam, 2 Hz
        self.create_subscription(String, "/vio/status", self.on_vio, 2)                     # omni_vio, 2 Hz
        self.create_subscription(String, "/robot_mode", self.on_robot_mode, LATCHED)
        self.create_subscription(String, "/speed_mode", self.on_speed_mode, LATCHED)
        self.create_subscription(String, "/mcu/diag", self.on_diag, 20)            # protocol 11: CAN and motors
        self.create_subscription(String, "/traction/state", self.on_traction, 5)   # mcu_link's traction control
        self.create_subscription(CatchStatus, "/catch/status", lm.wrap("catch", self.on_catch), 10)
        self.create_subscription(String, "/catch/perception", self.on_perception, 5)
        self.create_subscription(PathMsg, "/plan", lm.wrap("plan", self.on_plan), 5)
        self.create_subscription(OccupancyGrid, "/map", lm.wrap("map", self.on_map), MAP_QOS)
        self.create_subscription(Log, "/rosout", lm.wrap("rosout", self.on_log), 50)
        self.create_subscription(Twist, "/console/cmd_vel", lm.wrap("stick", self.on_console_twist), 10)
        self.create_subscription(String, "/console/heartbeat", self.on_heartbeat, 10)
        self.create_subscription(String, "/face/affect", self.on_affect, 5)     # omni_face: its feeling, 2 Hz
        self.arm_brain, self.t_arm_brain, self.arm_hw, self.t_arm_hw = {}, -math.inf, {}, -math.inf
        self.create_subscription(String, "/arm/state", lm.wrap("arm", self.on_arm_state), 5)       # omni_arm: the task
        self.create_subscription(String, "/arm/scene", self.on_arm_scene, 2)    # omni_arm: the Arm page's 3D points
        # omni_arm's height map (2 Hz): whether the floor camera can see a drop (Explore waits or stops when blind)
        self.create_subscription(String, "/floor_obstacles/state", self.on_floor_state, 5)
        self.create_subscription(OccupancyGrid, "/floor_obstacles/grid", self.on_floor_grid, MAP_QOS)
        # omni_perception's people node (front_cam:=imx662, design.md 4.12): the lidar and the camera together; kept as
        # it comes, decoded only while Follow runs
        self.people_msg, self.people_t = None, -math.inf
        self.create_subscription(String, "/people", self.on_people_tracks, 5)
        # omni_perception's objects nodes (design.md 4.16): what each camera names (each frame searched, 1 Hz idle)
        for cam in OBJ_CAMS:
            self.create_subscription(String, f"/objects/{cam}", lambda m, c=cam: self.on_objects(c, m), 2)
        self.create_subscription(ArmHardware, "/arm/hw", lm.wrap("arm_hw", self.on_arm_hw), 5)     # arm_driver: the servos

        self.create_service(ConsoleCommand, "/console/command", lm.wrap("command", self.on_command))
        self.set_mode_cli = self.create_client(SetMode, "/set_mode")
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.c_nav_active = self.create_client(Trigger, "/lifecycle_manager_navigation/is_active")
        self.c_nav_cancel = self.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")
        self.c_nav_manage = self.create_client(ManageLifecycleNodes, "/lifecycle_manager_navigation/manage_nodes")
        # Nav2's costmaps cleared (Explore's tree has no recoveries, so nothing else ever clears a stale mark)
        self.c_clear = [self.create_client(ClearEntireCostmap, f"/{c}/clear_entirely_{c}")
                        for c in ("global_costmap", "local_costmap")]
        self.params = {n: AsyncParameterClient(self, n) for n in ("velocity_smoother", "heading_node",
                                                                    "catch_behavior", "slam_toolbox", "height_map",
                                                                    "controller_server", "mode_manager",
                                                                    "collision_monitor")}
        from slam_toolbox.srv import Pause as SlamPause, SerializePoseGraph
        self.SerializePoseGraph = SerializePoseGraph
        self.SlamPause = SlamPause                    # Dec 14: pause_new_measurements while the arm is awake
        self.c_slam_pause = self.create_client(SlamPause, "/slam_toolbox/pause_new_measurements")
        self.slam_pause_pending = False
        self.c_serialize = self.create_client(SerializePoseGraph, "/slam_toolbox/serialize_map")
        self.tf = self.core.tf = self.feed.tf
        self.c_slam_state = self.create_client(GetState, "/slam_toolbox/get_state")
        self.c_slam_change = self.create_client(ChangeState, "/slam_toolbox/change_state")
        self.slam_state_pending = None
        self.t_slam_state = self.t_slam_change = -math.inf

        self.use_map(map_name)
        if self.slam is not None:
            have = map_name in saved_maps(self.maps_dir)
            mode = slam_start if (slam_start == "mapping" or have) else "mapping"
            if slam_start == "localization" and not have:
                self.get_logger().warn(f"no saved map '{map_name}': starting a new map")
            self.core.set_slam(managed=True, busy=True, maps=saved_maps(self.maps_dir))
            if mode == "localization":
                self._start_resumed(map_name, time.monotonic() + 3.0)
            else:
                self.slam.start(mode, None, (0.0, 0.0, 0.0), self.on_slam_started)

        # wall-clock timers: the page sees the robot even while the sim's clock is paused
        self.n_fast = 0
        lm = self.load
        self._drain = lm.wrap("drain", self.feed.drain)              # fast_tick's parts, metered on their own
        self._status = lm.wrap("status", self.publish_status)
        self._drive = lm.wrap("drive", self.drive_tick)
        self.create_timer(0.05, lm.wrap("fast_tick", self.fast_tick), clock=self.wall)   # inputs, driving, status
        self.create_timer(0.5, lm.wrap("mission_tick", self.mission_tick), clock=self.wall)
        self.create_timer(1.0, lm.wrap("check_caps", self.check_caps), clock=self.wall)
        self.create_timer(5.0, lm.wrap("schema", self.publish_schema), clock=self.wall)
        self.create_timer(5.0, lm.wrap("version", self.publish_version), clock=self.wall)
        self.publish_schema()
        self.publish_version()
        self.get_logger().info(f"console ready: settings {self.settings_path}, maps {self.maps_dir}"
                               f"{', running SLAM' if self.slam else ''}")

    # -- maps, places, routes -------------------------------------------------------------------------------------
    def extras_path(self, name):
        return self.maps_dir / f"{name or 'default'}.places.json"

    def use_map(self, name):
        self.core.set_map(name, **load_map_extras(self.extras_path(name)))
        self.mask_geom = None                         # the next /map publishes the new map's masks

    def publish_masks(self):
        """The no-go zones and the edges' slow bands as Nav2's filter masks, on the current map's grid."""
        g = self.grid_msg
        if g is None:
            return
        i = g.info
        keep, speed = zone_masks(self.core.nav_zones(), self.core.edges, i.width, i.height, i.resolution,
                                 i.origin.position.x, i.origin.position.y, slow=self.core.slow_zones)
        for pub, data, info_pub, kind, mult in ((self.p_keep_mask, keep, self.p_keep_info, FILTER_KEEPOUT, 1.0),
                                                (self.p_speed_mask, speed, self.p_speed_info, FILTER_SPEED_ABS, 0.01)):
            m = OccupancyGrid()
            m.header.frame_id = g.header.frame_id or "map"
            m.header.stamp = g.header.stamp
            m.info = g.info
            m.data = array.array("b", data.tobytes())
            pub.publish(m)
            fi = CostmapFilterInfo()
            fi.header.frame_id = m.header.frame_id
            fi.type, fi.base, fi.multiplier = kind, 0.0, mult
            fi.filter_mask_topic = pub.topic_name
            info_pub.publish(fi)
        self.mask_geom = (i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y)
        self.core.zones_changed = False
        self.p_edges.publish(String(data=json.dumps(dict(frame=g.header.frame_id or "map", edges=[
            dict(name=k, points=e.get("points", []), height=float(e.get("height_mm", 0.0)) / 1000.0, kind=e.get("kind", ""))
            for k, e in (self.core.edges or {}).items()]))))

    def _start_resumed(self, map_name, t_give_up):
        """Localization at boot: where a restarted console's robot is (slam.resume_pose: the last record and the
        odometry since, once odom -> base_link and the MCU's clock have come, 3 s at most), else the map's start pose."""
        odom = self.tf.lookup("odom", "base_link")
        if (odom is None or self.mcu_us is None) and time.monotonic() < t_give_up:
            timer = []

            def again():
                timer[0].cancel()
                self.destroy_timer(timer[0])
                self._start_resumed(map_name, t_give_up)
            timer.append(self.create_timer(0.2, again, clock=self.wall))
            return
        pose = resume_pose(load_json(self.slam_pose_path), map_name, odom, time.time(), self.mcu_us)
        if pose is not None:
            self.get_logger().info(f"localizing from the last pose (a restart): ({pose[0]:.2f}, {pose[1]:.2f}, "
                                   f"{math.degrees(pose[2]):.0f} deg)")
        self.slam.start("localization", map_name, pose or (0.0, 0.0, 0.0), self.on_slam_started)

    def on_slam_started(self, mode, map_name):
        """In the supervisor's thread: the new slam_toolbox is starting (check_caps sees it come up)."""
        self.slam_paused = False                      # a new slam_toolbox takes scans (check_nav pauses it again)
        self.use_map(map_name if mode == "localization" else NEW_MAP)
        self.grid_msg = self.grid = None
        odom = self.tf.lookup("odom", "base_link")
        self.tf.invalidate("map", "odom", odom[3] if odom else 0.0)
        self.t_slam_up = None
        pending = self.slam_state_pending
        self.slam_state_pending = None
        if pending is not None:
            self.c_slam_state.remove_pending_request(pending)
            pending.cancel()
        # a new map's frame starts at the odometry's pose now: saved with the map, it is where Load puts the robot
        self.mapping_start = [float(v) for v in odom[:3]] if odom and mode == "mapping" else None
        self.core.set_slam(mode=None, map=map_name, busy=True, maps=saved_maps(self.maps_dir),
                           start=self.slam.start_pose)      # the map view draws the robot there until it is found
        self.publish_schema()

    # -- inputs -------------------------------------------------------------------------------------------------
    def on_mcu(self, m: McuState):
        """The newest /mcu/state_10hz (Feed.drain). Fixed-size arrays arrive as numpy: plain Python types, or json
        can't write them."""
        self.mcu = dict(mode=m.mode, profile=m.profile, faults=list(m.faults), v_bus=float(m.v_bus),
                        dm_err=[int(e) for e in m.dm_err], fly_rpm=[float(r) for r in m.fly_rpm], tilt=float(m.tilt),
                        ball_held=bool(m.ball_held), drive_mode=int(m.drive_mode),
                        fly_target_rpm=float(m.fly_target_rpm), fly_ready=bool(m.fly_ready),
                        tilt_cmd=float(m.tilt_cmd), feed_state=m.feed_state, feed_exit_beam=bool(m.feed_exit_beam),
                        fire_seq_done=int(m.fire_seq_done), fire_rejected=int(m.fire_rejected), vx=float(m.vx),
                        vy=float(m.vy), wz=float(m.wz), slip=float(m.slip), roll=float(m.roll), pitch=float(m.pitch),
                        sync_rtt_ms=float(m.sync_rtt_ms),
                        wheel_cmd=[round(float(v), 3) for v in m.wheel_cmd],
                        wheel_vel=[round(float(v), 3) for v in m.wheel_vel],
                        wheel_cur=[round(float(v), 2) for v in m.wheel_cur])
        self.mcu_t = time.monotonic()
        self.mcu_us = int(m.t_mcu_us)

    def on_info(self, m: McuInfo):
        self.info = dict(protocol=int(m.protocol), build=m.build, rc_ok=bool(m.rc_ok), rc_manual=bool(m.rc_manual),
                         rc=[round(float(c), 3) for c in m.rc], motor_temp=[int(c) for c in m.motor_temp_c],
                         driver_temp=[int(c) for c in m.driver_temp_c],
                         i_bus=round(float(getattr(m, "i_bus", 0.0)), 2),      # protocol 12: the pack's current (0: none)
                         **{k: round(float(getattr(m, k, 0.0)), 2)             # protocol 13: the 12 V and 19 V rails
                            for k in ("v_12", "i_12", "v_19", "i_19")})
        self.info_t = time.monotonic()

    def on_link(self, m: String):
        try:
            self.link = json.loads(m.data)
        except ValueError:
            return
        self.core.on_link(self.link)                 # why the link dropped, the MCU's restarts: the core's messages

    def on_guard(self, m: String):
        """mode_manager's lidar guard (/drive_guard/state, 10 Hz): status, limit, free distance, the scan's age."""
        try:
            self.guard_state, self.guard_t = json.loads(m.data), time.monotonic()
        except ValueError:
            pass

    def on_vio(self, m: String):
        """omni_vio's vio_monitor (/vio/status, 2 Hz): state, why, fused, rates, drift (design.md 4.15)."""
        try:
            self.vio, self.vio_t = json.loads(m.data), time.monotonic()
        except ValueError:
            pass

    def on_locspeed(self, m: String):
        """loc_monitor's SLAM speed guard (/localization/speed, 2 Hz): cap, why, would, source, lateness, correction."""
        try:
            self.locspeed, self.locspeed_t = json.loads(m.data), time.monotonic()
        except ValueError:
            pass

    def on_limits(self, m: String):
        try:
            self.limits, self.limits_t = json.loads(m.data), time.monotonic()
        except ValueError:
            pass

    def on_loc_health(self, m: String):
        try:
            self.core.on_loc_health(json.loads(m.data), time.monotonic())
        except (ValueError, AttributeError):
            pass

    def on_doors(self, m: String):
        try:
            self.core.on_doors(json.loads(m.data), time.monotonic())
        except (ValueError, AttributeError):
            pass

    def saved_grid(self):
        """The current /map as an explore.Grid, made once per map message (the core's doors check)."""
        m = self.grid_msg
        if m is None:
            return None
        if getattr(self, "_sg_msg", None) is not m:
            self._sg_msg, self._sg = m, Grid.from_msg(m)
        return self._sg

    def on_affect(self, m: String):
        """omni_face's feeling: the pace its mood allows its own driving (emotion.nav), for the core."""
        try:
            self.core.on_affect(json.loads(m.data), time.monotonic())
        except (ValueError, AttributeError):
            pass

    def on_robot_mode(self, m: String):
        self.run_effects(self.core.on_robot_mode(m.data))

    def on_diag(self, m: String):
        try:
            self.core.on_diag(json.loads(m.data))
        except ValueError:
            pass

    def on_traction(self, m: String):
        try:
            self.core.on_traction(json.loads(m.data), time.monotonic())
        except ValueError:
            pass

    def on_speed_mode(self, m: String):
        self.run_effects(self.core.on_speed_mode(m.data))
        self.flush_events()
        self.publish_schema()

    def on_catch(self, m: CatchStatus):
        try:
            last = json.loads(m.last) if m.last else {}
        except ValueError:
            last = {}
        self.catch = dict(state=m.state, tosses=int(m.tosses), catches=int(m.catches), last=last)
        toss = last.get("toss")
        if toss is not None and toss != self.last_toss and "speed" in last:
            first = self.last_toss is None and m.tosses > 1          # the console started mid-game: not a new throw
            self.last_toss = toss
            if not first:
                self.on_throw(last)

    def on_throw(self, last: dict):
        """A throw the catch code finished with: the player's tally, the session log, the radar, Health's counters."""
        rec = self.core.throws.add(st.clean(last))
        self.core.health.count("throws")
        if rec.get("caught"):
            self.core.health.count("catches")
        self.p_throw.publish(String(data=json.dumps(rec)))
        if self.session is not None:
            self.session.write("throw", frame="odom", **{k: v for k, v in rec.items() if k != "time"})
        sp = kmh(rec.get("speed"))
        apex = rec.get("apex")
        self.emit("info", f"{rec['player']}: throw {rec.get('toss')}, {sp if sp is not None else '?'} km/h"
                          f"{f', {apex:.1f} m high' if apex is not None else ''}: "
                          f"{'caught!' if rec.get('caught') else 'missed'}")

    def on_track(self, raw: bytes):
        """The newest /catch/track, as bytes (Feed.drain); decoded when the status goes out."""
        self.track_raw, self.t_track = raw, time.monotonic()

    def latest_track(self):
        raw = self.track_raw
        if raw is not None:
            self.track_raw = None
            try:
                self.track = parse_ball_track(raw)
            except Exception:                         # a malformed message: keep the last one
                pass
        return self.track

    def on_target(self, m: Marker):
        p = m.pose
        self.target = [round(p.position.x, 2), round(p.position.y, 2), round(yaw_of(p.orientation), 2)]

    def on_perception(self, m: String):
        try:
            self.perception = json.loads(m.data)
        except ValueError:
            pass

    def on_floor_grid(self, m: OccupancyGrid):
        self.floor_grid_msg = m                      # used at the next /map (Explore's fresh-map wait keys on it)
        # the creep's floor check (Console._floor_ahead): the camera's obstacles that aren't the lidar map's walls
        # (the camera sees every wall's foot; the drive guard stops for walls)
        try:
            f = Grid.from_msg(m)
            data = (f.data >= 100)
            g = self.grid_msg
            if g is not None and (g.info.width, g.info.height) == (m.info.width, m.info.height) and \
                    abs(g.info.resolution - m.info.resolution) < 1e-6:
                walls = np.asarray(g.data, np.int8).reshape(g.info.height, g.info.width) >= 65
                grown = walls.copy()
                for di in (-2, -1, 0, 1, 2):
                    for dj in (-2, -1, 0, 1, 2):
                        grown |= np.roll(np.roll(walls, di, 0), dj, 1)
                data &= ~grown
            self.core.floor_grid = Grid(np.where(data, 100, 0).astype(np.int8), f.res, f.ox, f.oy)
        except (ValueError, AttributeError) as e:
            self.get_logger().warn(f"/floor_obstacles/grid: {e}", throttle_duration_sec=30.0)

    def on_map(self, m: OccupancyGrid):
        self.grid_msg, self.grid = m, None
        i = m.info
        geom = (i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y)
        if not covers(self.mask_geom, geom):
            self.publish_masks()                      # the map is new or grew past the masks: they follow it (empty
                                                      # ones too: Nav2's filters wait for a mask). Not on every rebuild:
                                                      # slam_toolbox's bounds shift a little each time, and each new mask
                                                      # made both costmaps redo their filters (800 times in a 2 h soak)

    def on_console_twist(self, m: Twist):
        self.core.manual_input(m.linear.x, m.linear.y, m.angular.z, m.linear.z > 0.5, time.monotonic())
        if self.core.mission == "MANUAL":
            self.drive_tick()
        elif self.core.mission == "MOTORS":
            self.wheels_tick()

    def on_ball(self, m: String):
        try:
            self.core.on_ball(json.loads(m.data), time.monotonic())
        except (ValueError, AttributeError):
            pass

    def on_objects(self, cam: str, m: String):
        try:
            self.core.on_objects(cam, json.loads(m.data), time.monotonic())
        except (ValueError, AttributeError, KeyError, TypeError):
            pass                                      # a malformed message

    def on_people_tracks(self, m: String):
        self.people_msg, self.people_t = m.data, time.monotonic()

    def on_scan_any(self, raw: bytes):
        """Each lidar scan (Feed.drain): counted for the preflight's rate; people found in it while Follow, Messenger
        or Fetch runs (on_scan_raw)."""
        self.scan_times.append(time.monotonic())
        c = self.core.calib_run
        if c is not None and hasattr(c, "feed_scan"):           # the Calibrate tab's sensors run: its still scans
            try:
                _, _, a0, inc, _, _, ranges = parse_laser_scan(raw)
                c.feed_scan(time.monotonic(), a0, inc, ranges)
            except Exception:                         # a malformed message
                pass
        if self.core.wants_people():
            self.on_scan_raw(raw)
        else:
            self.scan_laser = None

    def on_imu_raw(self, raw: bytes):
        """Each /imu message while the Calibrate tab's sensors run drives (Feed.drain, all of them)."""
        c = self.core.calib_run
        if c is None or not hasattr(c, "feed_imu"):
            return
        try:
            t, g, a = parse_imu(raw)
        except Exception:                             # a malformed message
            return
        c.feed_imu(time.monotonic(), t, g, a)

    depth_K = None

    def on_depth_info(self, m: CameraInfo):
        self.depth_K = (m.k[0], m.k[4], m.k[2], m.k[5])

    def on_depth(self, m: Image):
        """The D435's newest depth frame while the Calibrate tab's sensors run (mount_cal: the still stations keep it)."""
        c = self.core.calib_run
        if c is None or not hasattr(c, "feed_depth") or self.depth_K is None or m.encoding != "16UC1":
            return
        try:
            d = np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.step // 2)[:, :m.width]
        except ValueError:                            # a malformed message
            return
        c.feed_depth(time.monotonic(), d, self.depth_K)

    def lidar_health(self):
        """{hz, age} of the lidar over the last 2 s, or None before its first scan."""
        if not self.scan_times:
            return None
        now = time.monotonic()
        n = sum(1 for t in self.scan_times if now - t <= 2.0)
        return dict(hz=round(n / 2.0, 1), age=round(now - self.scan_times[-1], 2))

    def on_scan_raw(self, raw: bytes):
        """The newest lidar scan while Follow, Messenger or Fetch runs: people in the base frame (people.py), furniture on the map left
        out. When omni_perception's people node runs (the camera too), its tracks instead: camera-confirmed people
        first, never what the camera has looked at and called furniture."""
        if self.people_msg is not None and time.monotonic() - self.people_t < 0.5:
            try:
                msg = json.loads(self.people_msg)
                # Follow keeps lidar candidates (up close the camera loses the head); talking to someone needs the
                # camera's word for it, while the camera works
                sure = bool((msg.get("camera") or {}).get("ok")) and self.core.mission in ("MESSAGE", "FETCH")
                self.core.on_people(from_tracks(msg.get("people", []), confirmed_only=sure), time.monotonic())
                return
            except (ValueError, KeyError, TypeError):
                pass                                  # a malformed message: the lidar alone
        try:
            t, frame, a0, inc, rmin, rmax, ranges = parse_laser_scan(raw)
        except Exception:                             # a malformed message
            return
        if self.scan_laser is None:
            lp = self.tf.lookup("base_link", frame or "laser")
            self.scan_laser = (lp[0], lp[1], lp[2]) if lp is not None else (0.0, 0.0, 0.0)
        occ = None
        g, pose = self.grid_msg, self.core.pose
        if g is not None and pose is not None and pose[0] == "map":
            i = g.info
            if self.grid_np is None or self.grid_np[0] is not g:
                self.grid_np = (g, np.frombuffer(bytes(g.data), dtype=np.int8).reshape(i.height, i.width))
            data = self.grid_np[1]
            c, s = math.cos(pose[3]), math.sin(pose[3])

            def occ(xb, yb):
                x, y = pose[1] + c * xb - s * yb, pose[2] + s * xb + c * yb
                col, row = int((x - i.origin.position.x) / i.resolution), int((y - i.origin.position.y) / i.resolution)
                # 5 cm around: a chair leg is on its mapped cell; a person walking by a wall isn't (10 cm lost them)
                win = data[max(0, row - 1):row + 2, max(0, col - 1):col + 2]
                return win.size > 0 and int(win.max()) >= 65
        r = np.where((ranges > rmin) & (ranges < rmax), ranges, np.inf)
        self.core.on_people(detect_people(r, a0, inc, self.scan_laser, occ), time.monotonic())

    def on_heartbeat(self, m: String):
        try:
            cid = str(json.loads(m.data).get("id", "?"))
        except (ValueError, AttributeError):
            cid = "?"
        self.consoles[cid] = time.monotonic()

    def on_log(self, m: Log):
        """WARN and above from the stack, once per 10 s per message, into the console's event list. Nav2's lifecycle
        manager's own lines (INFO too) are its bring-up's progress (check_nav)."""
        if m.name == "lifecycle_manager_navigation":
            self.navb.feed(m.msg, time.monotonic())
        if m.level < Log.WARN or m.name == self.get_name() or any(n in m.msg for n in QUIET_WARNINGS):
            return
        now = time.monotonic()
        key = (m.name, m.msg[:80])
        if now - self.recent_logs.get(key, -1e9) < 10.0:
            return
        self.recent_logs[key] = now
        if len(self.recent_logs) > 500:
            self.recent_logs = {k: t for k, t in self.recent_logs.items() if now - t < 10.0}
        self.emit("error" if m.level >= Log.ERROR else "warn", m.msg, source=m.name)

    def on_sparse(self, m: SparseImage):
        """Camera rate, only while the Vision tab is open: the left camera's ball and clutter pixels as blobs, 10 Hz."""
        now = time.monotonic()
        if now - self.t_cam < 0.1:
            return
        self.t_cam = now
        w = int(m.width)
        ball = None
        if len(m.ball):
            b = np.asarray(m.ball, dtype=np.int64)
            xs, ys = b % w, b // w
            ball = [round(float(xs.mean()), 1), round(float(ys.mean()), 1),
                    round(float(math.sqrt(len(b) / math.pi)), 1), int(len(b))]
        cl = np.asarray(m.clutter, dtype=np.int64)
        if len(cl) > CLUTTER_POINTS:
            cl = cl[:: math.ceil(len(cl) / CLUTTER_POINTS)]
        clutter = [int(v) for p in zip(cl % w, cl // w) for v in p]
        self.p_camera.publish(String(data=json.dumps(dict(w=w, h=int(m.height), cam=m.header.frame_id, ball=ball,
                                                          clutter=clutter))))

    # -- the fixed frame ---------------------------------------------------------------------------------------
    def frame_pose(self, child: str):
        """(frame, x, y, yaw, t) of child in map, else odom; None while TF has neither."""
        return self.tf.frame_pose(child)

    def on_plan(self, m: PathMsg):
        # Explore's learned blocks go on the plan (_block_ahead); a stalled goal in any nav mission creeps along it
        # (missions._creep, Nov 26)
        if self.core.mission in NAV_MISSIONS:
            self.core.plan_xy = [(p.pose.position.x, p.pose.position.y) for p in m.poses[::4]]
        now = time.monotonic()
        if now - self.t_plan < 1.0 or self.p_plan.get_subscription_count() == 0:
            return
        self.t_plan = now
        poses = m.poses
        step = max(1, math.ceil(len(poses) / PLAN_POINTS))
        xy = []
        for p in poses[::step] + poses[-1:]:
            xy += [round(p.pose.position.x, 2), round(p.pose.position.y, 2)]
        self.p_plan.publish(String(data=json.dumps(dict(frame=m.header.frame_id, xy=xy))))

    # -- commands and their effects ----------------------------------------------------------------------------
    def on_command(self, req, resp):
        try:
            args = json.loads(req.args) if req.args.strip() else {}
        except ValueError:
            args = None
        if not isinstance(args, dict):
            resp.ok, resp.message, resp.data = False, "args must be a JSON object", "{}"
            return resp
        self.core.now = time.monotonic()
        if req.verb in REC_VERBS:
            ok, msg, data = self.on_record(req.verb, args)
            if msg:
                self.emit("info" if ok else "warn", msg)
                self.flush_events()
            resp.ok, resp.message, resp.data = ok, msg, json.dumps(data)
            return resp
        r = self.core.command(req.verb, args)
        self.run_effects(r.effects)
        self.save()
        if req.verb not in QUIET_VERBS:
            self.publish_schema()
        self.flush_events()
        resp.ok, resp.message, resp.data = r.ok, r.message, json.dumps(r.data if r.data is not None else {})
        return resp

    def on_record(self, verb: str, a: dict) -> tuple:
        """The flight recorder: record {do: start | stop, note, profile: lean | full}, recordings (the list),
        recording_delete {name}."""
        rec = self.recorder
        if verb == "recordings":
            return True, "", dict(recordings=rec.list(), status=rec.status(), dir=str(rec.root),
                                  free_gb=round(rec.free_bytes() / 1e9, 1))
        if verb == "recording_delete":
            ok, msg = rec.delete(str(a.get("name", "")))
            return ok, msg, {}
        do = str(a.get("do", "start" if not rec.on else "stop"))
        if do == "stop":
            ok, msg = rec.stop("stopped from the console")
            return ok, msg, rec.status()
        if do != "start":
            return False, "record: do is start or stop", {}
        c = self.core
        i = self.info or {}
        meta = dict(source=self.log_source, host=platform.node(), software=load_json(self.version_file) or None,
                    console=VERSION, firmware=dict(build=i.get("build"), protocol=i.get("protocol")) if i else None,
                    map=c.map_name, slam=dict(c.slam), mission=c.mission, speed_cap=self.speed_cap,
                    settings=dict(c.values), caps=dict(c.caps), ros_domain=os.environ.get("ROS_DOMAIN_ID", "0"),
                    session=None if self.session is None else str(self.session.path))
        prof = a.get("profile") or c.values.get("rec.profile")       # Robot › Settings: Flight recorder (auto: the recorder's own)
        ok, msg = rec.start(str(a.get("note", "")), meta, profile=None if prof in (None, "", "auto") else prof)
        return ok, msg, rec.status()

    def run_effects(self, effects):
        for fx in effects:
            kind = fx[0]
            if kind == "set_mode":
                self.call_set_mode(fx[1], fx[2])
            elif kind == "nav_goal":
                self.send_goal(*fx[1:])
            elif kind == "nav_cancel":
                self.cancel_goal()
            elif kind == "nav_limits":
                v, w, facing, spin = fx[1:5]
                if self.speed_cap > 0.0:                # a study's speed (nav_profile studyX)
                    v = min(v, self.speed_cap)
                self.set_params("velocity_smoother", [
                    Parameter("max_velocity", Parameter.Type.DOUBLE_ARRAY, [v, v, w]),
                    Parameter("min_velocity", Parameter.Type.DOUBLE_ARRAY, [-v, -v, -w])])
                # the holonomic follower plans its racing line for this speed (the smoother would clip each axis)
                self.set_params("controller_server", [Parameter("FastFollow.v_max", value=float(v))])
                self.set_params("heading_node", [Parameter("heading", value=facing),
                                                 Parameter("spin_rate", value=float(spin)),
                                                 Parameter("turn_max", value=float(w))])
            elif kind == "param":
                self.set_params(fx[1], [Parameter(fx[2], value=fx[3])])
            elif kind == "speed_mode":
                self.p_speed_set.publish(String(data=fx[1]))
            elif kind == "vio_reset":
                self.p_vio_reset.publish(Empty())
            elif kind == "face_proc":
                self.set_face(fx[1])
            elif kind == "controller":
                self.p_controller.publish(String(data=fx[1]))
            elif kind == "slam_start":
                if self.slam is not None:
                    self.slam.start(fx[1], fx[2], fx[3], self.on_slam_started, fx[4] if len(fx) > 4 else None)
                    self.send_pc_request(fx[1], fx[2], fx[3])
            elif kind == "nav_host":                    # Dec 15: Nav2 and the height map to the PC or back
                if self.navhost is not None:
                    self.get_logger().info(self.navhost.want(fx[1]))
                    self.nav_tick()
            elif kind == "slam_save":
                self.save_map(fx[1])
            elif kind == "initial_pose":
                self.publish_initial_pose(*fx[1:])
            elif kind == "relocalize":                  # loc_monitor searches the whole map now
                self.p_reloc.publish(String(data=""))
            elif kind == "masks":
                self.publish_masks()
            elif kind == "clear_costmaps":
                for cli in self.c_clear:
                    if cli.service_is_ready():
                        cli.call_async(ClearEntireCostmap.Request())
            elif kind == "arm":
                self.core.arm_touch(fx[1])                 # Dec 14: a request that needs the arm awake wakes it
                self.p_arm.publish(String(data=json.dumps(fx[1])))
            elif kind == "arm_awake":
                self.p_arm_awake.publish(Bool(data=bool(fx[1])))
            elif kind == "nav_pause":
                self.nav_pause(bool(fx[1]))
            elif kind == "face_clip":                   # the Call page's push-to-talk (the supervisor saved it)
                self.p_face_clip.publish(String(data=json.dumps(dict(path=str(self.state_dir / "clips" / fx[1]),
                                                                     caption=fx[2]))))
            elif kind == "goalie":
                self.p_goalie.publish(Bool(data=bool(fx[1])))
            elif kind == "camera_request":
                self.p_camreq.publish(String(data=fx[1]))
            elif kind in ("face", "face_hear"):          # omni_face: a line to say (the Say box), a typed "heard"
                pub = self.p_face_say if kind == "face" else self.p_face_hear
                if pub.get_subscription_count() == 0:
                    self.emit("warn", "The face isn't running: nothing said (it runs with the console's nodes)")
                pub.publish(String(data=json.dumps(fx[1]) if kind == "face" else fx[1]))
        self.flush_events()

    def on_arm_state(self, m: String):
        """omni_arm's /arm/state: the Tidy tab's arm, and the end of a tidy (design.md 11). arm_brain publishes it;
        the servo fields come from arm_driver's /arm/hw (on_arm_hw) and merge here."""
        try:
            s = json.loads(m.data)
        except ValueError:
            return
        self.arm_brain, self.t_arm_brain = s, time.monotonic()
        self.arm_merged()

    def on_arm_scene(self, m: String):
        try:
            s = json.loads(m.data)
        except ValueError:
            return
        if isinstance(s, dict):
            self.core.on_arm_scene(s, time.monotonic())

    def on_arm_hw(self, m: ArmHardware):
        self.arm_hw = dict(connected=bool(m.connected), torque=bool(m.torque), ok=bool(m.ok), missing=list(m.missing),
                           port=m.port, names=list(m.joint_names), joints=[round(math.degrees(v), 1) for v in m.position],
                           loads=[round(float(v), 3) for v in m.load], temps=[int(v) for v in m.temp_c],
                           volts=round(float(m.volts), 1), out=bool(m.tool_out),
                           # design.md 4.5: the load model's view (the outside torque, the strain, the reflex)
                           external=[round(float(v), 3) for v in m.external], strained=[bool(v) for v in m.strained],
                           force=[round(float(v), 2) for v in m.tool_force], load_model=m.load_model,
                           reflexes=int(m.reflexes), reflex=m.reflex, reflex_active=bool(m.reflex_active),
                           current=[round(float(v), 3) for v in m.current], servo_notes=list(m.servo_notes),
                           estop=bool(getattr(m, "estop", False)))
        self.t_arm_hw = time.monotonic()
        self.arm_merged()

    def on_floor_state(self, m: String):
        try:
            s = json.loads(m.data)
        except ValueError:
            return
        if isinstance(s, dict):
            self.core.on_floor_state(s, time.monotonic())

    def arm_merged(self):
        now = time.monotonic()
        s = dict(self.arm_brain) if now - self.t_arm_brain < 3.0 else {}
        if now - self.t_arm_hw < 2.0:
            s.update(self.arm_hw)
        elif not s:
            return
        self.core.now = now
        self.core.caps["arm"] = bool(s.get("connected"))
        self.run_effects(self.core.on_arm_state(s, now))

    def call_set_mode(self, mode: str, kid: bool):
        if not self.set_mode_cli.service_is_ready():
            self.core.on_set_mode_result(False, "the mode manager isn't running")
            return
        fut = self.set_mode_cli.call_async(SetMode.Request(mode=mode, kid=bool(kid)))

        def done(f):
            r = f.result()
            self.core.on_set_mode_result(r is not None and r.success, r.message if r else "no reply")
            self.flush_events()
        fut.add_done_callback(done)

    def set_params(self, node: str, params):
        cli = self.params[node]
        if not cli.services_are_ready():
            if node == "height_map":                    # no depth camera layer (depth_layer:=raw / off): nothing to set
                return
            if node != "catch_behavior" or self.core.caps["catch"]:
                self.emit("warn", f"{node} isn't running: setting not applied there")
            return
        cli.set_parameters(params)

    def send_goal(self, x: float, y: float, yaw: float, seq: int, bt: str = ""):
        g = NavigateToPose.Goal()
        if bt:                                          # a behavior tree of its own (Explore: no recoveries)
            if not os.path.isabs(bt):
                from ament_index_python.packages import get_package_share_directory
                bt = os.path.join(get_package_share_directory("nav2_bt_navigator"), "behavior_trees", bt)
            g.behavior_tree = bt
        g.pose = PoseStamped()
        g.pose.header.frame_id = "map"              # stamp 0: Nav2 takes the latest transform
        g.pose.pose.position.x, g.pose.pose.position.y = x, y
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        fut = self.nav.send_goal_async(
            g, feedback_callback=lambda fb: self.core.on_nav_feedback(seq, fb.feedback.distance_remaining))

        def accepted(f):
            h = f.result()
            if h is None or not h.accepted:
                why = nav_explain("rejected", 0, "", self.nav_context())
                self.get_logger().warn(f"Nav2 refused a goal: {why}")
                self.core.on_nav_done(seq, "rejected", time.monotonic(), why)
                self.flush_events()
                return
            self.nav_handle = h

            def result(rf):
                res = rf.result()
                outcome = NAV_OUTCOME.get(res.status if res else -1, "aborted")
                why = None
                if outcome != "succeeded":
                    r = getattr(res, "result", None)
                    code, msg = int(getattr(r, "error_code", 0) or 0), str(getattr(r, "error_msg", "") or "")
                    why = nav_explain(outcome, code, msg, self.nav_context())
                    self.get_logger().warn(f"Nav2 goal {outcome} (error {code}): {why}")
                self.core.on_nav_done(seq, outcome, time.monotonic(), why)
                self.flush_events()
            h.get_result_async().add_done_callback(result)
        fut.add_done_callback(accepted)

    def cancel_goal(self):
        if self.nav_handle is not None:
            self.nav_handle.cancel_goal_async()
            self.nav_handle = None

    def save_map(self, name: str):
        if not self.c_serialize.service_is_ready():
            self.emit("error", "Can't save: slam_toolbox isn't answering")
            return
        base = str(self.maps_dir / name)
        g = self.grid_msg                            # the image (.pgm / .yaml, map_server's format) from our /map
        if g is not None:
            o = g.info.origin
            write_map_image(base, g.info.width, g.info.height, g.info.resolution,
                            (o.position.x, o.position.y, yaw_of(o.orientation)), g.data)
        r2 = self.SerializePoseGraph.Request()
        r2.filename = base
        old = self.core.map_name

        def done(f):
            ok = f.result() is not None and getattr(f.result(), "result", 0) == 0
            if not ok:
                self.emit("error", f"Saving the map as '{name}' failed (slam_toolbox log)")
                return
            if old in (None, NEW_MAP) or old != name:               # its places, routes, zones and edges go with it
                save_json(self.extras_path(name), self.core.extras())
                self.core.map_name = name
            if self.mapping_start is not None:
                save_json(self.maps_dir / f"{name}.start.json", dict(start=[round(v, 4) for v in self.mapping_start]))
            self.core.set_slam(map=name, maps=saved_maps(self.maps_dir))
            self.emit("info", f"Map saved as '{name}'")
            self.publish_schema()
        self.c_serialize.call_async(r2).add_done_callback(done)

    def publish_initial_pose(self, x: float, y: float, yaw: float):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.25 ** 2
        cov[35] = math.radians(15) ** 2
        m.pose.covariance = cov
        self.p_initial.publish(m)

    def nav_pause(self, pause: bool):
        """Dec 14, the arm woken: Nav2 paused (its lifecycle manager deactivates every node: the costmaps, the
        controller, the collision monitor stop their work) and slam_toolbox's new scans paused (its map -> odom TF
        stays); resumed when the arm sleeps. slam_toolbox's pause toggles: its state is tracked (slam_paused), and a
        SLAM (re)start comes up unpaused."""
        self.navb.set_paused(pause, time.monotonic())
        if self.c_nav_manage.service_is_ready():
            req = ManageLifecycleNodes.Request.PAUSE if pause else ManageLifecycleNodes.Request.RESUME
            self.c_nav_manage.call_async(ManageLifecycleNodes.Request(command=req))
            self.t_nav_pause = time.monotonic() if pause else -math.inf
        self.slam_pause(pause)
        self.get_logger().info("Nav2 and SLAM " + ("paused: the arm is awake" if pause else "resumed: the arm sleeps"))

    def slam_pause(self, pause: bool):
        """slam_toolbox's new scans paused or taken again; check_nav retries until it holds (the service not up yet,
        SLAM restarted, SLAM on the PC: nothing here to pause)."""
        if pause == self.slam_paused or self.slam_pause_pending or not self.c_slam_pause.service_is_ready():
            return
        self.slam_pause_pending = True

        def done(f):
            self.slam_pause_pending = False
            if f.result() is not None:
                self.slam_paused = pause
        self.c_slam_pause.call_async(self.SlamPause.Request()).add_done_callback(done)

    def check_nav(self):
        """Nav2 counts only when its lifecycle manager says it is active (an inactive bt_navigator still has its action
        server, and rejects every goal). A bring-up that failed (the map frame came late) or stalled is reset and
        started again; one still going is left alone (Dec 2: a 30 s clock reset every bring-up on the Pi, which takes
        ~60 s). Its progress goes to the status as "nav" (nav_bringup.py)."""
        now = time.monotonic()
        up = self.c_nav_active.service_is_ready()
        in_map = (self.frame_pose("base_link") or ("",))[0] == "map"
        if not up:
            self.nav_active = False
        else:
            self.c_nav_active.call_async(Trigger.Request()).add_done_callback(
                lambda f: setattr(self, "nav_active", bool(f.result() and f.result().success)))
        self.core.nav_info = self.navb.state(now, up, self.nav_active, in_map)
        pause = bool(self.core.nav_pause_sent)                # Dec 14: the arm woken; held until it sleeps
        if pause != self.slam_paused:
            self.slam_pause(pause)
        if pause and self.nav_active and now - self.t_nav_pause > 10.0 and self.c_nav_manage.service_is_ready():
            self.t_nav_pause = now                            # came up (or back) while paused: pause it again
            self.c_nav_manage.call_async(ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.PAUSE))
        if up and self.c_nav_manage.service_is_ready() and self.navb.should_reset(now, up, self.nav_active, in_map):
            why = self.core.nav_info["text"]
            self.navb.did_reset(now)
            self.emit("warn", f"Navigation didn't come up ({why}): resetting and starting it again")

            def reset_done(f):
                self.c_nav_manage.call_async(ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP))
            self.c_nav_manage.call_async(ManageLifecycleNodes.Request(
                command=ManageLifecycleNodes.Request.RESET)).add_done_callback(reset_done)

    def check_slam_frame(self, up: bool):
        """slam_toolbox running for 40 s without a map frame: its lifecycle bring-up failed (seen in the sim after a
        restart under load: its change_state reply timed out, so it stayed inactive). Start it again, once a minute at
        most: a robot that boots unattended has to come up by itself."""
        now = time.monotonic()
        if not up or self.slam.busy:
            self.t_slam_up = None
            return
        self.t_slam_up = self.t_slam_up or now
        in_map = (self.frame_pose("base_link") or ("",))[0] == "map"
        if in_map:
            self.t_slam_up = now                  # time without fresh map TF, not the process's total uptime
            mp, op = self.tf.lookup("map", "base_link"), self.tf.lookup("odom", "base_link")
            if self.slam.mode == "localization" and mp is not None and op is not None and self.mcu_us is not None:
                save_json(self.slam_pose_path, pose_record(self.slam.map, mp, op, time.time(), self.mcu_us))
        # slam_toolbox's launch can lose the configure response and leave the node inactive indefinitely.
        # Query the actual state after the normal startup grace, then complete its lifecycle without restarting it.
        if not in_map and now - self.t_slam_up > 8.0 and now - self.t_slam_change > 5.0 and self.c_slam_state.service_is_ready():
            pending = self.slam_state_pending
            if pending is not None and now - self.t_slam_state > 3.0:
                self.slam_state_pending = None
                self.c_slam_state.remove_pending_request(pending)
                pending.cancel()
            if self.slam_state_pending is None:
                self.t_slam_state = now
                pid = self.slam.proc.pid
                future = self.c_slam_state.call_async(GetState.Request())
                self.slam_state_pending = future

                def state_done(f):
                    if self.slam_state_pending is not f:
                        return
                    self.slam_state_pending = None
                    if f.cancelled() or not self.slam.alive() or self.slam.proc.pid != pid:
                        return
                    response = f.result()
                    state = response.current_state.id if response else None
                    transition = {State.PRIMARY_STATE_UNCONFIGURED: Transition.TRANSITION_CONFIGURE,
                                  State.PRIMARY_STATE_INACTIVE: Transition.TRANSITION_ACTIVATE}.get(state)
                    if transition is not None and self.c_slam_change.service_is_ready():
                        self.t_slam_change = time.monotonic()
                        req = ChangeState.Request()
                        req.transition.id = transition
                        self.emit("warn", f"Completing SLAM lifecycle startup (state {state})")
                        self.c_slam_change.call_async(req)
                future.add_done_callback(state_done)
        if not in_map and now - self.t_slam_up > 40.0 and now - self.t_slam_retry > 60.0:
            self.t_slam_retry = now
            self.emit("warn", f"SLAM ({self.slam.mode}) gave no map frame in 40 s (no lidar scans to match? Sensors › Lidar): "
                              "starting it again")
            # where the robot was told it is (Load, Set position) unless the map frame had it: a restart must not put it
            # back at the map's start
            pose = (self.core.pose[1:] if self.core.pose and self.core.pose[0] == "map"
                    else self.slam.start_pose or (0.0, 0.0, 0.0))
            self.core.set_slam(busy=True)
            self.slam.start(self.slam.mode, self.slam.map, pose, self.on_slam_started)

    def send_pc_request(self, mode, map_name, pose):
        """The PC's SLAM job (latched /omni/pc/request): the robot's own job while SLAM runs on the PC, else none."""
        on = self.slam is not None and self.slam.host == "pc"
        self.pc_req["slam"] = pc_slam_request(on, mode, map_name, pose, self.slam.sim_time if self.slam else False)["slam"]
        self.p_pc_req.publish(String(data=json.dumps(self.pc_req)))

    def nav_tick(self):
        """Once a second (Dec 15): where Nav2 and the height map run (nav_host.py), the request to the PC when it
        changes, and the core's view."""
        if self.navhost is None:
            return
        pc = self.core.pc_agent()
        for level, text in self.navhost.tick(pc is not None, (pc or {}).get("pc_nav")):
            self.emit(level, text)
            if level == "warn" and self.core.mission in NAV_MISSIONS:      # its goal went with the PC's Nav2
                self.run_effects(self.core._enter("MANUAL", "Navigation moved back to the robot", "warn").effects)
        req = self.navhost.request()
        if req != self.pc_req.get("nav"):
            self.pc_req["nav"] = req
            self.p_pc_req.publish(String(data=json.dumps(self.pc_req)))
        self.core.navhost = dict(self.navhost.state(), movable=True)

    def on_hosts(self, m: String):
        try:
            r = json.loads(m.data)
            key = f"{r['host']}/{r['role']}"
        except (ValueError, KeyError, TypeError):
            return
        self.host_reports[key] = r
        self.hosts_t[key] = time.monotonic()

    def on_arbiter(self, m: String):
        try:
            self.arbiter_state = json.loads(m.data)
            self.arbiter_t = time.monotonic()
        except ValueError:
            pass

    def update_hosts(self):
        """The fresh host reports into the core (status "hosts"), and SLAM's PC side (the agent's job, the arbiter)."""
        now = time.monotonic()
        self.core.hosts = fresh_hosts(self.host_reports, self.hosts_t, now)
        pc = self.core.pc_agent()
        arb = self.arbiter_state if now - self.arbiter_t < 2.0 else None
        self.core.set_slam(pc=None if pc is None else pc.get("pc_slam"), arbiter=arb)

    def stop_interrupted(self):
        """After a restart: the goal or the tidy an interrupted AI task left running is stopped, never resumed."""
        if "nav" in self.ai_cleanup and self.c_nav_cancel.service_is_ready():
            self.c_nav_cancel.call_async(CancelGoal.Request())        # a zero goal id and stamp: every goal
            self.ai_cleanup.discard("nav")
            self.emit("warn", "Cancelled Nav2's goals left by an AI task the restart interrupted")
        if "arm" in self.ai_cleanup and self.p_arm.get_subscription_count() > 0:
            self.p_arm.publish(String(data=json.dumps(dict(verb="stop"))))
            self.ai_cleanup.discard("arm")
            self.emit("warn", "Stopped the arm's tidy left by an AI task the restart interrupted")

    def nav_context(self) -> dict:
        """The robot when a goal failed (nav_why.explain): how old SLAM's map -> odom was against the freshest odometry,
        the scan's age, the localization's health, the computer's load."""
        mo, ob = self.tf.lookup("map", "odom"), self.tf.lookup("odom", "base_link")
        lid = self.lidar_health()
        try:
            load = os.getloadavg()[0]
        except (OSError, AttributeError):
            load = None
        return dict(map_odom_age=None if mo is None or ob is None else round(max(0.0, ob[3] - mo[3]), 2),
                    scan_age=None if lid is None else lid["age"], loc=self.core.loc_health_now(), load=load,
                    cpus=os.cpu_count(), busy=self.cpu.busy, top=list(self.cpu.top),
                    slam_busy=bool(self.slam is not None and self.slam.busy),
                    scan_expected=bool(self.core.caps.get("nav")))

    def check_caps(self):
        self.cpu.tick()
        msg = self.recorder.tick()                       # the flight recorder's limits (1 Hz)
        if msg:
            self.emit("info", msg)
        if self.ai_cleanup:
            self.stop_interrupted()
        names = set(self.get_node_names())
        self.update_hosts()
        self.nav_tick()
        self.check_nav()
        nav = self.nav_active and self.nav.server_is_ready()
        self.core.set_caps(nav=nav, catch="catch_behavior" in names, collision=nav and "collision_monitor" in names,
                           face="omni_face" in names)           # face_node (off by default on the robot since Dec 2)
        self.core.now = time.monotonic()
        self.core.caps["arm"] = self.core._arm_up()
        slam_up = "slam_toolbox" in names
        if self.slam is not None:
            up = slam_up and self.slam.alive()
            self.core.set_slam(mode=self.slam.mode if up else None, busy=self.slam.busy and not up)
            if up:
                self.slam.busy = False
            self.check_slam_frame(up)
        else:                                        # the launch runs slam_toolbox (or nothing): ask it its mode
            if slam_up and not self.ext_slam_asked and self.params["slam_toolbox"].services_are_ready():
                self.ext_slam_asked = True
                fut = self.params["slam_toolbox"].get_parameters(["mode"])
                fut.add_done_callback(lambda f: setattr(self, "ext_slam_mode",
                                                        f.result().values[0].string_value if f.result() else None))
            if not slam_up:
                self.ext_slam_asked, self.ext_slam_mode = False, None
            self.core.set_slam(mode=self.ext_slam_mode, managed=False, maps=saved_maps(self.maps_dir))
        self.n_caps += 1
        # the face as the Face tab says (saved): started at the console's start, again if it died while on
        if self.face_proc is not None and self.core.values.get("face.on") and not self.face_proc.alive():
            if self.face_proc.died():                 # it ended by itself: say why (its log), then try again
                self.emit("error", f"The face stopped by itself ({self.face_proc.last_line()}); trying again in 10 s"
                                   " (log: ~/.omni/logs/face_node.log)")
                self.face_proc.proc = None
            elif self.n_caps % 10 == 1:
                ok, msg = self.face_proc.start()
                self.get_logger().info(f"face on (the Face tab): {msg}")
        if self.n_caps % 3 == 1:                     # cameras: image topics, and the video server for them
            topics = self.get_topic_names_and_types()
            have = {n for n, _ in topics}
            # a preview counts only when its camera is there (image_preview advertises them all the same)
            self.images = sorted(n for n, types in topics if any(t in IMAGE_TYPES for t in types)
                                 and (not n.endswith("/preview/compressed")
                                      or n[:-len("/preview/compressed")] in have and self.count_publishers(
                                          n[:-len("/preview/compressed")]) > 0))
            self.video = "web_video_server" in names
        want_cam = self.p_camera.get_subscription_count() > 0          # the Vision tab is open somewhere
        if want_cam and self.cam_sub is None:
            self.cam_sub = self.create_subscription(SparseImage, "/cam/left/sparse", self.on_sparse,
                                                    qos_profile_sensor_data)
        elif not want_cam and self.cam_sub is not None:
            self.destroy_subscription(self.cam_sub)
            self.cam_sub = None
        self.health_tick()
        self.session_tick()
        self.trip_tick()
        self.flush_events()

    def trip_tick(self):
        """1 Hz: the trip log's sample (the status publish_status last sent), and a word when it can't write."""
        t = self.trip
        if t is None or self.last_status is None:
            return
        i = self.info
        try:
            if self.n_caps % 10 == 1 or t.header.get("map") != self.core.map_name:    # the version file: now and then
                t.set_header(map=self.core.map_name, software=load_json(self.version_file) or None, console=VERSION,
                             firmware=None if i is None else dict(build=i["build"], protocol=i["protocol"]))
            t.sample(self.last_status)
        except Exception as e:                       # noqa: BLE001  (never let the log stop the console)
            t.paused = f"sample failed: {e}"
        if t.paused != self.trip_paused:
            self.trip_paused = t.paused
            if t.paused:
                self.emit("warn", f"Trip log paused: {t.paused}")

    def health_tick(self):
        """1 Hz: the Health tab's history and counters (and balls fired, from the MCU's fire counter)."""
        h = self.core.health
        mcu = self.core.mcu
        if mcu is not None:
            done = mcu.get("fire_seq_done")
            if self.fires_seen is not None and done is not None and done != self.fires_seen:
                h.count("fires", (done - self.fires_seen) & 0xFFFF)
            self.fires_seen = done
        odom = self.tf.lookup("odom", "base_link")
        h.sample(time.time(), mcu, self.info, self.read_sys(), None if odom is None else odom[:2])
        if self.n_caps % 30 == 0 and h.changed:
            h.changed = False
            save_json(self.health_path, h.saved())

    def session_tick(self):
        """1 Hz: a session log (session_log.py) from the first mission after IDLE until 30 s back in IDLE."""
        c = self.core
        now = time.time()
        if c.mission != "IDLE":
            self.t_idle = None
            if self.session is None:
                i = self.info
                self.session = session_log.SessionLog(
                    self.sessions_dir, c.mission, source=self.log_source, start=now,
                    software=load_json(self.version_file) or None, console=VERSION,
                    firmware=None if i is None else dict(build=i["build"], protocol=i["protocol"]),
                    map=c.map_name, settings=dict(c.values))
        elif self.session is not None:
            self.t_idle = self.t_idle or now
            if now - self.t_idle > SESSION_IDLE_END:
                s = self.session.close(now)
                self.session = None
                self.emit("info", f"Session logged: {s['name']} ({s['duration_s'] / 60:.0f} min, {s['throws']} throws)")
                return
        if self.session is None:
            return
        log = self.session
        fp = self.frame_pose("base_link")
        if fp is not None:
            log.write("pose", frame=fp[0], x=round(fp[1], 3), y=round(fp[2], 3), yaw=round(fp[3], 3))
        m = c.mcu or {}
        log.write("status", mission=c.mission, task=c.task, v_bus=m.get("v_bus"), battery=m.get("battery_pct"),
                  mcu=m.get("mode"), faults=[f["name"] for f in m.get("faults", [])])
        if self.n_caps % 10 == 0:
            log.flush()

    # -- outputs -----------------------------------------------------------------------------------------------
    def drive_tick(self):
        """The driving missions' twist (missions.Console.drive_output): the stick in MANUAL, the follower, a program,
        a calibration drive, on the mode manager's manual input. Its lidar guard (Nov 23, mode_manager) shapes every
        twist whoever sends it; the "Obstacle slow-down" setting switches it (/drive_guard/enable, latched), Goalie
        holds it off (/drive_guard/bypass: the ball it must meet is an obstacle to the lidar)."""
        tw = self.core.drive_output(time.monotonic())
        self.run_effects(self.core.pop_fx())
        on = bool(self.core.values["manual.obstacle_stop"])
        if on != self.guard_enable_sent:
            self.p_guard_enable.publish(Bool(data=on))
            self.guard_enable_sent = on
        ls = bool(self.core.values["nav.slam_speed"])
        if ls != self.locspeed_enable_sent:
            self.p_locspeed_enable.publish(Bool(data=ls))
            self.locspeed_enable_sent = ls
        vo = bool(self.core.values["nav.vio"])
        if vo != self.vio_enable_sent:
            self.p_vio_enable.publish(Bool(data=vo))
            self.vio_enable_sent = vo
        tc = self.core.traction_config()
        if tc != self.traction_sent:
            self.p_traction.publish(String(data=json.dumps(tc)))
            self.traction_sent = tc
        if self.core.mission == "GOALIE":
            self.p_guard_bypass.publish(Bool(data=True))
        if tw is None:
            return
        m = Twist()
        m.linear.x, m.linear.y, m.angular.z = tw
        self.p_cmd.publish(m)

    def wheels_tick(self):
        """The motor test's wheel speeds (missions.Console.motors_output) on /wheels/cmd: mode_manager's WHEELS."""
        w = self.core.motors_output(time.monotonic())
        if w is None:
            return
        m = McuCommand()
        m.drive_mode = DRIVE_WHEELS
        m.a, m.b, m.c, m.v_end = (float(v) for v in w)
        m.a_brake = float(self.core.motors_ramp())         # protocol 9: the firmware's ramp for them, rad/s^2
        m.header.stamp = self.get_clock().now().to_msg()
        self.p_wheels.publish(m)

    def fast_tick(self):
        """20 Hz, one timer for everything periodic (each wake-up costs): the inputs (drained, never woken per
        message), the driving missions' twist, the thrower's command, and every second tick the status."""
        self.n_fast += 1
        now = time.monotonic()
        self.tick_gap, self._t_fast = now - getattr(self, "_t_fast", now), now      # a stalled executor shows here
        self._drain()
        if self.feed.flood:                           # a backlog: something floods a feed topic, or a tick stalled
            self.get_logger().warn(f"{self.feed.n_taken} feed messages waited for one tick (capped; {self.feed.flood}: "
                                   f"{self.feed.flood_info}; tick gap {self.tick_gap:.2f} s)", throttle_duration_sec=10.0)
        if self.feed.n_repeats:
            self.get_logger().info(f"{self.feed.n_repeats} drains so far ended on a message rmw handed back twice "
                                   "(dropped)", throttle_duration_sec=300.0)
        odom = self.tf.lookup("odom", "base_link")
        self.core.odom_pose = None if odom is None else odom[:3]
        if self.mcu is not None:
            self.core.on_mcu(st.mcu_summary(self.mcu, time.monotonic() - self.mcu_t))
        i = self.info                                 # the RC holding the drive (SD or SA) takes it back from the AI
        fresh = i is not None and now - self.info_t < 1.0
        self.core.on_rc(checks.rc_holds(dict(ok=i["rc_ok"], manual=i["rc_manual"], ch=i["rc"])) if fresh else "")
        if self.feed.scan_sub is None:                    # the lidar for good: its rate (preflight), its people
            self.feed.set_scan(self.scan_topic, self.on_scan_any)
        c = self.core.calib_run
        mounts_on = c is not None and getattr(c, "proc", "") == "mounts" and c.phase in ("start", "run")
        self.feed.set_imu(mounts_on, self.on_imu_raw)
        self.feed.set_depth(mounts_on, self.on_depth, self.on_depth_info)
        if self.n_fast % 2 == 0:
            self._status()
        self._drive()
        self.wheels_tick()
        t = self.core.thrower_cmd()
        if t is not None:
            m = McuCommand()
            m.tilt, m.fly_rpm, m.fire_seq = float(t[0]), float(t[1]), int(t[2])
            m.header.stamp = self.get_clock().now().to_msg()
            self.p_thrower.publish(m)

    def mission_tick(self):
        grid = None
        if self.core.mission == "EXPLORE" and self.grid_msg is not None:
            if self.grid is None:
                f = self.floor_grid_msg
                self.grid = with_blocked(Grid.from_msg(self.grid_msg), None if f is None else Grid.from_msg(f))
            grid = self.grid
        self.run_effects(self.core.tick(time.monotonic(), grid))

    def emit(self, level: str, text: str, source: str = "console"):
        self.p_events.publish(String(data=json.dumps(dict(t=time.time(), level=level, text=text, source=source))))
        if self.session is not None and (level != "info" or source == "console"):
            self.session.write("event", level=level, text=text, source=source)
        if self.trip is not None and (level != "info" or source == "console"):
            try:
                self.trip.event(level, text, source)
            except Exception:                        # noqa: BLE001
                pass

    def flush_events(self):
        for level, text in self.core.pop_events():
            self.emit(level, text)

    def publish_schema(self):
        self.p_schema.publish(String(data=json.dumps(self.core.schema())))

    def publish_version(self):
        pk = {}
        try:
            from ament_index_python.packages import get_package_share_directory
            import xml.etree.ElementTree as ET
            for name in ("omni_bringup", "omni_catch", "omni_console", "omni_interfaces", "omni_mcu",
                         "omni_perception"):
                try:
                    root = ET.parse(Path(get_package_share_directory(name)) / "package.xml").getroot()
                    pk[name] = root.findtext("version")
                except Exception:                    # a package missing on this machine
                    pk[name] = None
        except ImportError:
            pass
        expected = st.firmware_build_id(Path(self.firmware_dir) / "lib" / "omni_fw") if self.firmware_dir else None
        from omni_mcu.protocol import PROTOCOL_VERSION
        i = self.info
        v = dict(console=VERSION, software=load_json(self.version_file) or None, packages=pk,
                 ros=os.environ.get("ROS_DISTRO"), host=platform.node(), os=platform.platform(),
                 python=platform.python_version(),
                 firmware=dict(expected=expected, running=i["build"] if i else None,
                               protocol=i["protocol"] if i else None, protocol_host=PROTOCOL_VERSION,
                               dir=self.firmware_dir or None),
                 slam_log=str(self.slam.log_path) if self.slam else None, video=self.video,
                 topics=dict(scan=self.scan_topic, map="/map", samples="/mcu/samples"),
                 load=self.load.last)                     # the node's own callbacks, % of a core (LoadMeter)
        self.fw_expected = dict(expected=expected, protocol_host=PROTOCOL_VERSION)
        self.core.robot_config = dict(source=self.log_source, host=platform.node(), firmware=i["build"] if i else None,
                                      protocol=i["protocol"] if i else None)
        lp = self.tf.lookup("base_link", "laser")         # where the page puts the raw scan's origin
        v["frames"] = dict(laser=None if lp is None else [round(lp[0], 4), round(lp[1], 4), round(lp[2], 5)])
        self.p_version.publish(String(data=json.dumps(v)))

    def save(self):
        if self.core.settings_changed:
            self.core.settings_changed = False
            save_json(self.settings_path, dict(settings=self.core.values, rev=SETTINGS_REV))
        if self.core.places_changed:
            self.core.places_changed = False
            save_json(self.extras_path(self.core.map_name), self.core.extras())
        if self.core.programs_changed:
            self.core.programs_changed = False
            save_json(self.programs_path, dict(programs=self.core.programs))
        if self.core.calib_changed:
            self.core.calib_changed = False
            save_json(self.calib_path, dict(results=self.core.calib_results))
        book = self.core.ai_book
        if book.changed:
            book.changed = False
            save_json(self.ai_path, book.saved())
        if self.core.bringup_changed:
            self.core.bringup_changed = False
            save_json(self.bringup_path, dict(results=self.core.bringup))
        for rec in self.core.bringup_new:
            if self.session is not None:
                self.session.write("bringup", **{{"id": "check", "t": "wall_t"}.get(k, k): v for k, v in rec.items()})
        self.core.bringup_new = []
        for rec in book.pop_finished():
            if self.session is not None:
                self.session.write("ai_task", **log_fields(rec))
            self.get_logger().info(f"AI task {rec['task_id']} ({rec['kind']}): {rec['state']}, {rec['message']}")

    def read_wifi(self):
        now = time.monotonic()
        if now - self.wifi_t > 2.0:
            self.wifi_t = now
            try:
                self.wifi = st.parse_wireless(Path("/proc/net/wireless").read_text())
            except OSError:
                self.wifi = None
        return self.wifi

    def read_lidar_test(self):
        """camera_snap's lidar self-test (<state_dir>/lidar_selftest.json, written at its start and on /lidar/test),
        re-read when the file changes; None if it never ran here."""
        now = time.monotonic()
        if now - getattr(self, "_lt_t", -math.inf) > 2.0:
            self._lt_t = now
            p = self.state_dir / checks.LIDAR_TEST_FILE
            try:
                m = p.stat().st_mtime
                if m != getattr(self, "_lt_m", None):
                    self._lt_m, self._lt = m, json.loads(p.read_text())
            except (OSError, ValueError):
                self._lt_m, self._lt = None, None
        return getattr(self, "_lt", None)

    def read_sys(self):
        now = time.monotonic()
        if now - self.sys_t > 2.0:
            self.sys_t, self.sys = now, st.system()
        return self.sys

    def publish_status(self):
        now = time.monotonic()
        self.consoles = {k: t for k, t in self.consoles.items() if now - t < 3.0}
        fp = self.frame_pose("base_link")
        self.core.pose = None if fp is None else fp[:4]
        self.core.pose_t = None if fp is None else fp[4]    # the robot's clock (sim time in the sim): the jam check
        s = self.core.summary()
        s["t"] = time.time()
        s["source"] = self.log_source                 # "sim" when the sim stands in for the robot
        s["map"] = self.core.map_name
        s["mcu"] = None if self.mcu is None else st.mcu_summary(self.mcu, now - self.mcu_t)
        s["link"] = self.link
        # t: the pose's stamp (robot clock; sim time in the sim), which the page matches to the raw scan's stamp
        s["pose"] = None if fp is None else dict(frame=fp[0], x=round(fp[1], 3), y=round(fp[2], 3),
                                                 yaw=round(fp[3], 4), t=round(fp[4], 4))
        if s["pose"] is not None and s["mcu"] is not None and s["mcu"]["age"] > 0.5:
            # no odometry from the MCU: the EKF keeps predicting with its last velocity, so the pose drifts away from
            # a robot that has stopped (found with the sim's fault injection)
            s["pose"]["stale"] = True
        tr = self.latest_track()
        fresh = tr is not None and now - self.t_track < 0.6
        ball = tr["x"][:3] if fresh and tr["tracking"] else None
        s["catch"] = None if self.catch is None else st.catch_summary(dict(self.catch, ball=ball,
                                                                           target=self.target))
        if tr is not None and not fresh:
            tr = dict(tr, tracking=False)
        s["vision"] = dict(perception=self.perception, track=tr, images=self.images,
                           video_port=VIDEO_PORT if self.video else None)
        i = self.info
        s["rc"] = None if i is None else dict(ok=i["rc_ok"], manual=i["rc_manual"], ch=i["rc"],
                                              age=round(now - self.info_t, 2))
        s["fw"] = None if i is None else dict(build=i["build"], protocol=i["protocol"])
        s["motor_temp"] = None if i is None else i["motor_temp"]       # deg C per drive motor (the Motors tab)
        s["power"] = st.power_summary(self.mcu, i)                     # the band's Power: volts, amps, temperatures
        s["wifi"] = self.read_wifi()
        s["sys"] = self.read_sys()
        s["consoles"] = len(self.consoles)
        tw = self.core.last_cmd if self.core.manual_active(now) else None      # what was sent (slow bands applied)
        s["manual"] = dict(active=tw is not None, cmd=None if tw is None else [round(v, 2) for v in tw])
        g = self.guard_state
        s["guard"] = None if g is None or now - self.guard_t > 1.0 else g     # mode_manager's lidar guard, 10 Hz
        s["limits"] = None if now - self.limits_t > 1.0 else self.limits       # what mode_manager enforces now
        s["loc_speed"] = None if now - self.locspeed_t > 1.5 else self.locspeed   # loc_monitor's SLAM speed guard
        s["vio"] = None if now - self.vio_t > 2.0 else self.vio                  # omni_vio (only with the VIO pair)
        s["lidar"] = self.lidar_health()
        s["lidar_test"] = self.read_lidar_test()
        rows = checks.preflight(s, self.fw_expected)     # the Test workspace; failures refuse the starts they block
        self.core.preflight = rows
        s["preflight"] = checks.brief(rows)
        s["avail"] = self.core.unavailable()             # {feature: why} for what can't start: the page greys these
        s["rec"] = self.recorder.status()                # the flight recorder: the status bar's REC button
        self.last_status = s                             # the trip log's next sample (trip_tick, 1 Hz)
        self.p_status.publish(String(data=json.dumps(s)))
        self.save()
        self.flush_events()

    def set_face(self, on: bool):
        """The Face tab's Face on: start or stop face_node (the console's child; nothing when the launch runs it)."""
        if self.face_proc is None:
            if not self.core.caps.get("face"):
                self.emit("warn", "The face can't be switched here: this launch doesn't let the console run it")
            return
        if on:
            ok, msg = self.face_proc.start()
            self.emit("info" if ok else "error", "Face on: its feelings and voice start in a few seconds" if ok else msg)
        else:
            self.face_proc.stop()
            self.emit("info", "Face off: face_node stopped")

    def shutdown(self):
        if self.face_proc is not None:
            self.face_proc.stop(wait=True)
        if self.recorder.on:                             # a step restart closes the recording cleanly
            self.recorder.stop("the robot's software stopped")
        if self.session is not None:
            self.session.close()
            self.session = None
        if self.trip is not None:
            self.trip.event("info", "the robot's software stopped")
            self.trip.close()
        save_json(self.health_path, self.core.health.saved())
        if self.slam is not None:
            self.slam.shutdown()
        if self.navhost is not None:                     # its Nav2 ends with the console (a new one starts its own)
            self.navhost.shutdown()


def main():
    rclpy.init()
    node = MissionNode()
    try:
        spin(node)                                    # node.feed is drained, never spun; EventsExecutor (omni_params)
    except KeyboardInterrupt:
        pass
    finally:
        # The supervisor signals the process group and ros2 launch forwards SIGINT again. A second interrupt must
        # not abandon the separately grouped SLAM child halfway through its bounded cleanup.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.shutdown()
        node.feed.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
