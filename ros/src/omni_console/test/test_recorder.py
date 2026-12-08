"""The flight recorder (recorder.py) without ROS: a fake ros2 bag process, a fake disk and clock."""

import json
import os
import sys
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_console import recorder as rec  # noqa: E402


class FakeBag:
    """Writes a file into its -o folder at start, like ros2 bag; ends on SIGINT (wait) or when told to die."""

    def __init__(self, args, **kw):
        self.args, self.kw = args, kw
        self.out = args[args.index("-o") + 1]
        os.makedirs(self.out)
        with open(os.path.join(self.out, "bag_0.mcap"), "wb") as f:
            f.write(b"x" * 1000)
        self.code = None
        self.pid = -1                        # killpg(-1) fails: the recorder falls back to send_signal
        self.signals = []
        self.stderr = SimpleNamespace(read=lambda: b"[ERROR] no topics\n")

    def poll(self):
        return self.code

    def send_signal(self, s):
        self.signals.append(s)

    def wait(self, timeout=None):
        self.code = 0
        return 0

    def kill(self):
        self.code = -9


def make(tmp_path, free=5e9, sampler=False, profile="full", blackbox=None):
    t = [1.7e9]
    bags = []

    def popen(args, **kw):
        bags.append(FakeBag(args, **kw))
        return bags[-1]

    r = rec.Recorder(tmp_path / "recordings", popen=popen, disk=lambda p: SimpleNamespace(free=free),
                     clock=lambda: t[0], sampler=sampler, profile=profile, blackbox=blackbox)
    return r, t, bags


class FakeBlackBox:
    """mission_node's hook: asks mcu_link (here: writes the file it would) and says what it did."""

    def __init__(self):
        self.calls = []

    def start(self, name, root):
        self.calls.append(("start", name, root))
        with open(os.path.join(root, f"{name}.mcu.bin"), "wb") as f:
            f.write(b"OMNIMCU\0" + b"\0" * 2000)
        return dict(sent=True)

    def stop(self, name):
        self.calls.append(("stop", name))
        return dict(dropped=0, records=1234)


def test_lean_records_a_short_list_and_the_black_box_has_the_mcu(tmp_path):
    """Dec 2: a full-graph bag loads a Pi 4 to 99%; lean names its topics and leaves the MCU's to mcu_link's black box."""
    bb = FakeBlackBox()
    r, t, bags = make(tmp_path, profile="lean", blackbox=bb)
    assert r.start("lean one")[0]
    args = bags[0].args
    topics = args[args.index("--topics") + 1:args.index("-p")]
    assert "--regex" not in args and topics == list(rec.LEAN_TOPICS)
    for need in ("/scan", "/scan_filtered", "/tf", "/tf_static", "/odom", "/odometry/filtered", "/cmd_vel/joy",
                 "/cmd_vel/manual", "/cmd_vel", "/cmd_vel/active", "/drive_guard/state", "/speed_mode", "/traction/state",
                 "/localization/health", "/rosout", "/console/status", "/console/events", "/plan", "/FastFollow/line"):
        assert need in topics, need
    for heavy in ("/mcu/state", "/imu", "/mcu/cmd", "/map", "/global_costmap/costmap"):
        assert heavy not in topics, heavy
    name = r.name
    assert bb.calls == [("start", name, str(tmp_path / "recordings"))] and r.status()["profile"] == "lean"
    t[0] += 30
    r.stop("stopped")
    meta = json.loads((tmp_path / "recordings" / f"{name}.meta.json").read_text())
    assert meta["profile"] == "lean" and meta["topics"] == list(rec.LEAN_TOPICS)
    assert meta["blackbox"] == dict(file=f"{name}.mcu.bin", sd_file=f"{name}.sd.bin", requested=True, sent=True,
                                    dropped=0, records=1234, bytes=2008)
    [item] = r.list()
    assert item["profile"] == "lean" and item["mcu_bytes"] == 2008
    assert item["sd_bytes"] is None and not item["sd_pending"]      # the MCU's SD log lands later (mcu_link)
    (tmp_path / "recordings" / f"{name}.sd.pending").write_text("7 1\n")
    assert r.list()[0]["sd_pending"]
    (tmp_path / "recordings" / f"{name}.sd.bin").write_bytes(b"x" * 100)
    (tmp_path / "recordings" / f"{name}.sd-2.bin").write_bytes(b"y" * 20)
    assert r.list()[0]["sd_bytes"] == 120
    assert r.delete(name)[0] and not (tmp_path / "recordings" / f"{name}.mcu.bin").exists()
    assert not list((tmp_path / "recordings").glob(f"{name}.sd*"))           # the SD log and its marker go too


def test_full_stays_selectable_and_a_failing_black_box_never_stops_the_bag(tmp_path):
    class Broken:
        def start(self, name, root):
            raise RuntimeError("no mcu_link")

        def stop(self, name):
            raise RuntimeError("no mcu_link")
    r, t, bags = make(tmp_path, profile="lean", blackbox=Broken())
    assert r.start("x", profile="full")[0] and "--regex" in bags[0].args
    name = r.name
    r.stop("stopped")
    meta = json.loads((tmp_path / "recordings" / f"{name}.meta.json").read_text())
    assert meta["profile"] == "full" and meta["blackbox"]["requested"] is False and meta["blackbox"]["bytes"] is None
    assert not r.start("y", profile="everything")[0]


def test_lean_is_the_default_on_a_pi_only(tmp_path):
    pi, pc = tmp_path / "pi", tmp_path / "pc"
    pi.write_text("Raspberry Pi 4 Model B Rev 1.5\0")
    pc.write_text("To Be Filled By O.E.M.\0")
    assert rec.is_pi(str(pi)) and not rec.is_pi(str(pc)) and not rec.is_pi(str(tmp_path / "none"))
    assert rec.default_profile() in rec.PROFILES


def test_pose_profile_records_slams_pose(tmp_path):
    # Dec 7: a Pi recording must carry SLAM's pose (the odometry calibration's truth), and stay a short list
    assert rec.topic_args("pose") == ["--topics", *rec.POSE_TOPICS]
    assert {"/pose", "/offload/pose", "/tf_static", "/localization/speed"} <= set(rec.POSE_TOPICS)
    assert not {"/scan", "/tf", "/odom", "/mcu/state", "/imu", "/console/status"} & set(rec.POSE_TOPICS)
    assert len(rec.POSE_TOPICS) < len(rec.MEDIUM_TOPICS)
    r, t, bags = make(tmp_path, profile="pose")
    assert r.start("calibration drive")[0] and len(bags) == 1


def test_medium_drops_the_busiest_three_and_mcu_runs_no_bag(tmp_path):
    bb = FakeBlackBox()
    r, t, bags = make(tmp_path, profile="medium", blackbox=bb)
    assert r.start("m")[0]
    args = bags[0].args
    topics = args[args.index("--topics") + 1:args.index("-p")]
    assert topics == list(rec.MEDIUM_TOPICS)
    assert not {"/tf", "/odom", "/scan"} & set(topics)
    assert {"/tf_static", "/scan_filtered", "/odometry/filtered", "/pose", "/plan", "/rosout"} <= set(topics)
    r.stop("stopped")
    assert r.start("only the mcu", profile="mcu")[0] and len(bags) == 1           # no ros2 bag process
    name = r.name
    assert (tmp_path / "recordings" / name).is_dir() and bb.calls[-1][0] == "start"
    t[0] += 20
    assert r.tick() is None and r.on
    ok, msg = r.stop("stopped")
    meta = json.loads((tmp_path / "recordings" / f"{name}.meta.json").read_text())
    assert ok and meta["profile"] == "mcu" and meta["topics"] == [] and meta["blackbox"]["bytes"] == 2008
    assert [i["profile"] for i in r.list()][0] == "mcu"


def test_a_recording_starts_with_every_topic_but_pictures_and_stops_with_its_books(tmp_path):
    r, t, bags = make(tmp_path)
    ok, msg = r.start("Go To jam", dict(map="home", firmware=dict(build="825c1e2a")))
    assert ok and r.on and "go-to-jam" in r.name and "5 min" in msg
    args = bags[0].args
    i = args.index("ros2")
    assert args[i:i + 3] == ["ros2", "bag", "record"] and args[args.index("--regex") + 1] == rec.TOPICS_REGEX
    assert args[:i] == list(rec.NICE) and args[0] == "nice"         # below every robot node
    assert args[args.index("--exclude-regex") + 1] == rec.EXCLUDE_REGEX and args[args.index("-p") + 1] == "1000"
    assert bags[0].kw["start_new_session"]                          # its own process group: SIGINT reaches it alone
    assert not r.start("again")[0]                                  # one at a time
    t[0] += 42.0
    assert r.tick() is None and r.status()["t"] == 42.0 and r.status()["bytes"] == 1000
    ok, msg = r.stop("stopped from the console")
    assert ok and not r.on and "42 s" in msg and bags[0].signals    # SIGINT, then it closed
    meta = json.loads((tmp_path / "recordings" / f"{bags[0].out.split(os.sep)[-1]}.meta.json").read_text())
    assert meta["note"] == "Go To jam" and meta["duration_s"] == 42.0 and meta["bytes"] == 1000
    assert meta["map"] == "home" and meta["firmware"]["build"] == "825c1e2a" and meta["stopped"].startswith("stopped")
    [item] = r.list()
    assert item["duration_s"] == 42.0 and item["note"] == "Go To jam"
    assert r.delete(item["name"])[0] and r.list() == []


def test_it_stops_itself_at_five_minutes_and_says_why(tmp_path):
    r, t, _ = make(tmp_path)
    r.start()
    t[0] += rec.MAX_S
    msg = r.tick()
    assert msg and "5 min limit" in msg and not r.on


def test_a_bag_that_dies_is_reported_with_its_last_words(tmp_path):
    r, t, bags = make(tmp_path)
    r.start()
    bags[0].code = 1
    msg = r.tick()
    assert msg and "ended by itself" in msg and "no topics" in msg and not r.on


def test_it_refuses_to_start_on_a_full_disk_and_never_deletes_a_running_one(tmp_path):
    r, _, _ = make(tmp_path, free=0.4e9)
    ok, msg = r.start()
    assert not ok and "0.4 GB free" in msg
    r2, _, _ = make(tmp_path / "b")
    r2.start()
    assert not r2.delete(r2.name)[0] and not r2.delete("../../etc")[0]


def test_the_topic_filter_keeps_sensors_and_commands_and_drops_pictures():
    import re
    keep = ["/mcu/state", "/mcu/cmd", "/imu", "/odom", "/scan", "/scan_filtered", "/tf", "/tf_static", "/cmd_vel/joy",
            "/drive_guard/state", "/map", "/plan", "/rosout", "/console/status", "/localization/health"]
    drop = ["/d435/color/image_raw", "/d435/depth/image_rect_raw", "/cam/left/image_raw/compressed",
            "/d435/color/camera_info"]
    pat = re.compile(rec.TOPICS_REGEX)
    assert all(pat.match(t) for t in keep) and not any(pat.match(t) for t in drop)


def test_it_leaves_out_what_exists_only_for_a_listener_and_what_repeats_another_topic():
    """Dec 1: while ros2 bag recorded everything, Nav2 on the Pi aborted every goal (recorder.py's header)."""
    import re
    ex = re.compile(rec.EXCLUDE_REGEX)
    out = ["/global_costmap/costmap", "/global_costmap/costmap_raw", "/global_costmap/obstacle_layer",
           "/global_costmap/static_layer_raw", "/global_costmap/costmap_updates", "/local_costmap/costmap",
           "/local_costmap/obstacle_layer_raw_updates", "/slam_toolbox/graph_visualization", "/mcu/samples",
           "/mcu/state_10hz", "/bond", "/console/schema", "/parameter_events", "/planner_server/transition_event",
           "/local_costmap/local_costmap/transition_event"]
    stay = ["/mcu/state", "/mcu/cmd", "/imu", "/odom", "/odometry/filtered", "/scan", "/scan_filtered", "/tf",
            "/tf_static", "/map", "/plan", "/cmd_vel", "/cmd_vel_nav", "/cmd_vel_smoothed", "/rosout", "/pose",
            "/console/status", "/console/events", "/diagnostics", "/behavior_tree_log", "/drive_guard/state",
            "/local_costmap/published_footprint", "/global_costmap/published_footprint", "/mcu/diag", "/lidar/status"]
    assert all(ex.match(t) for t in out), [t for t in out if not ex.match(t)]
    assert not any(ex.search(t) for t in stay), [t for t in stay if ex.search(t)]


def fake_proc(root, ticks, idle, load="3.50 2.0 1.0 1/200 999"):
    """A /proc with three processes: (user+system) ticks per pid and the CPUs' idle ticks."""
    root.mkdir(parents=True, exist_ok=True)
    busy = sum(ticks.values())
    (root / "stat").write_text(f"cpu  {busy} 0 {busy // 2} {idle} 4 0 0 0 0 0\ncpu0 1 1 1 1\n")
    (root / "loadavg").write_text(load + "\n")
    cmd = {"101": ["/opt/ros/jazzy/lib/robot_localization/ekf_node", "--ros-args", "-r", "__node:=ekf_filter_node"],
           "102": ["python3", "/opt/ros/jazzy/bin/ros2", "bag", "record", "--regex", "x"],
           "103": ["python3", "-m", "omni_face.display", "--listen", "none"]}
    for pid, n in ticks.items():
        d = root / pid
        d.mkdir(exist_ok=True)
        # pid (comm) state ppid ... utime is field 14, stime 15: 11 fields after the state before utime
        (d / "stat").write_text(f"{pid} (x y) S 1 " + "0 " * 9 + f"{n} 0 0 0\n")
        (d / "cmdline").write_text("\0".join(cmd[pid]) + "\0")


def test_the_computer_is_recorded_beside_the_bag_and_digested_in_the_books(tmp_path):
    proc = tmp_path / "proc"
    fake_proc(proc, {"101": 0, "102": 0, "103": 0}, idle=0)
    r, t, _ = make(tmp_path, sampler=lambda: rec.ProcSampler(str(proc), hz=100))
    r.start("cpu")
    # 2 s later: the EKF used 1 s of CPU (50% of a core), ros2 bag 2 s (100%), the face 0.2 s (10%)
    fake_proc(proc, {"101": 100, "102": 200, "103": 20}, idle=480)
    t[0] += rec.CPU_EVERY_S
    r.tick()
    lines = (tmp_path / "recordings" / f"{r.name}.cpu.jsonl").read_text().splitlines()
    s = json.loads(lines[0])
    assert s["load"] == 3.5 and s["t"] == 2.0 and s["idle"] < 100 and s["us"] > 0
    assert s["top"][0][0] == "ros2 bag record" and s["top"][0][2] == 100.0
    assert ["ekf_filter_node", 101, 50.0] in s["top"] and s["top"][-1][0] == "omni_face.display"
    name = r.name
    r.stop("stopped")
    meta = json.loads((tmp_path / "recordings" / f"{name}.meta.json").read_text())
    assert meta["cpu"]["load_max"] == 3.5 and meta["cpu"]["top_mean"][0] == ["ros2 bag record", 100.0]
    assert r.delete(name)[0] and not (tmp_path / "recordings" / f"{name}.cpu.jsonl").exists()


def test_a_broken_sampler_never_stops_a_recording(tmp_path):
    class Boom:
        def sample(self, t):
            raise RuntimeError("no /proc")
    r, t, _ = make(tmp_path, sampler=Boom)
    assert r.start()[0]
    t[0] += 10
    assert r.tick() is None and r.on and r.sampler is None


def test_node_names_people_can_read():
    assert rec.node_name(["/x/ekf_node", "--ros-args", "-r", "__node:=ekf_filter_node"]) == "ekf_filter_node"
    assert rec.node_name(["/usr/bin/python3", "/opt/ros/jazzy/bin/ros2", "launch", "slam_toolbox", "a.py"]) == \
        "ros2 launch slam_toolbox"
    assert rec.node_name(["python3", "-u", "-m", "omni_face.display", "--listen", "none"]) == "omni_face.display"
    assert rec.node_name(["/usr/bin/python3", "-W", "ignore:x", "setup.py", "--help"]) == "setup.py"
    assert rec.node_name(["/usr/bin/python3", "/usr/bin/unattended-upgrade", "--download-only"]) == "unattended-upgrade"
