"""The trip log (trip_log.py): 1 Hz samples and events, hourly gzip files, readable when cut off, pruned to a size."""

from __future__ import annotations

import gzip
import json
import os
import random
import subprocess
import sys
import time
from collections import namedtuple
from pathlib import Path

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_console.trip_log import TripLog, read, record  # noqa: E402

Disk = namedtuple("Disk", "total used free")
ROOT = Path(__file__).resolve().parents[4]


class Clock:
    def __init__(self, t):
        self.t = t

    def __call__(self):
        return self.t


def status(t, **kw):
    s = dict(t=t, mission="GOTO", task="driving", robot_mode="TELEOP", control=dict(who="task", text="Nav2"),
             speed=dict(mode="slow", top=0.8), pose=dict(frame="map", x=1.23456, y=-2.0, yaw=0.5, t=1.0),
             mcu=dict(mode="TELEOP", drive_mode=1, profile="adult", v_bus=23.456, battery_pct=80, age=0.02,
                      vx=0.4, vy=0.0, wz=0.1, slip=0.0, roll=0.0, pitch=0.0, sync_rtt_ms=1.2,
                      faults=[dict(name="LOW_BATT", text="")], wheel_vel=[1.0, 2.0, 3.0, 4.0], dm_err=[0, 0, 0, 0],
                      fly_rpm=[0, 0], tilt=0.0),
             motor_temp=[30, 31, 32, 33], rc=dict(ok=True, manual=False, ch=[0.0] * 8, age=0.1),
             guard=dict(status="clear", limit=0.8, free=1.5), localization=dict(level="OK", explained=0.8, reasons=[]),
             link=dict(connected=True, drops=1, mcu_restarts=0, blackbox=dict(on=True, kind="fault", name="",
                                                                            path="/x/faults/a.mcu.bin")),
             sys=dict(load=1.234, cpus=4, temp_c=55.0), rec=dict(on=True, name="2026-12-05_120000"),
             catch=None, vision=dict(images=[]))
    s.update(kw)
    return s


def mk(tmp_path, t=1_765_000_000.0, **kw):
    clock = Clock(t)
    kw.setdefault("disk", lambda p: Disk(1e12, 0, 1e12))
    return TripLog(tmp_path / "trip", clock=clock, header=dict(source="robot"), **kw), clock


def test_record_keeps_what_matters_and_drops_the_rest():
    r = record(status(100.0))
    assert r["type"] == "s" and r["t"] == 100.0 and r["mission"] == "GOTO" and r["who"] == "task"
    assert r["pose"] == ["map", 1.235, -2.0, 0.5]
    assert r["mcu"]["v_bus"] == 23.456 and r["mcu"]["faults"] == ["LOW_BATT"] and r["mcu"]["wheel_vel"] == [1, 2, 3, 4]
    assert r["rec"] == "2026-12-05_120000" and r["link"]["blackbox"].startswith("fault:")
    assert "catch" not in r and "vision" not in r and "fly_rpm" not in r["mcu"]
    assert len(json.dumps(r)) < 1000
    assert record(dict(t=1.0)) == dict(type="s", t=1.0, mission=None, task=None, mode=None)


def test_samples_and_events_land_in_a_readable_file_even_while_open(tmp_path):
    log, clock = mk(tmp_path, flush_s=10.0)
    for i in range(30):
        clock.t += 1.0
        log.sample(status(clock.t))
    log.event("warn", "The drive guard stopped the robot")
    recs = read(log.path)                            # still open: no gzip end, flushed by the event
    assert recs[0]["type"] == "start" and recs[0]["source"] == "robot" and recs[0]["format"] == "omni-trip/1"
    assert sum(r["type"] == "s" for r in recs) == 30
    assert recs[-1] == dict(type="event", t=round(clock.t, 3), level="warn",
                            text="The drive guard stopped the robot", source="console")
    log.close()
    with gzip.open(log.path, "rt") as f:             # closed: an ordinary gzip file
        assert len(f.read().splitlines()) == 32


def test_a_burst_of_events_flushes_once_a_second_and_the_header_follows(tmp_path):
    log, clock = mk(tmp_path, flush_s=10.0)
    log.sample(status(clock.t))
    clock.t += 2.0
    flushes = []
    real = log.flush
    log.flush = lambda: (flushes.append(clock.t), real())
    for i in range(50):                              # a /rosout flood in 0.5 s
        clock.t += 0.01
        log.event("error", f"Failed to meet update rate! {i}", "ekf_filter_node")
    assert len(flushes) == 1                         # the first; the rest wait for the next second
    clock.t += 1.0
    log.sample(status(clock.t))
    assert len(flushes) == 2 and not log.dirty
    log.set_header(map="home_loc", firmware=dict(build="abc"))
    log.set_header(map="home_loc", firmware=dict(build="abc"))        # unchanged: nothing
    log.flush()
    recs = read(log.path)
    assert sum(r["type"] == "event" for r in recs) == 50
    hdr = [r for r in recs if r["type"] == "header"]
    assert len(hdr) == 1 and hdr[0]["map"] == "home_loc" and hdr[0]["firmware"] == {"build": "abc"}
    clock.t += 3600.0                                # the next file starts with them
    log.sample(status(clock.t))
    assert read(log.path)[0]["map"] == "home_loc"


def test_a_file_cut_off_by_a_power_loss_keeps_what_was_flushed(tmp_path):
    log, clock = mk(tmp_path, flush_s=5.0)
    for i in range(12):
        clock.t += 1.0
        log.sample(status(clock.t))
    log.f.fileobj.flush()                            # what the OS has; then the power goes (no close)
    data = log.path.read_bytes()
    cut = tmp_path / "cut.jsonl.gz"
    cut.write_bytes(data)
    n = sum(r["type"] == "s" for r in read(cut))
    assert 5 <= n <= 12                              # at least everything up to the last flush


def test_a_new_file_each_hour_and_each_start(tmp_path):
    log, clock = mk(tmp_path)
    log.sample(status(clock.t))
    first = log.path
    clock.t += 3600.0
    log.sample(status(clock.t))
    assert log.path != first and len(log.files()) == 2
    log.close()
    log2 = TripLog(tmp_path / "trip", clock=clock, disk=lambda p: Disk(1e12, 0, 1e12))
    log2.sample(status(clock.t))                     # the same second: a new name, never appended
    assert log2.path not in (first, log.path) and len(log2.files()) == 3
    assert all(read(p)[0]["type"] == "start" for p in log2.files())


def test_the_oldest_files_go_past_max_bytes_never_the_open_one(tmp_path):
    log, clock = mk(tmp_path, max_bytes=15_000)
    rnd = random.Random(1)
    for h in range(8):                               # 8 hours of samples that don't compress away
        for i in range(60):
            clock.t += 1.0
            log.sample(status(clock.t, task="".join(rnd.choice("abcdefgh") for _ in range(200))))
        clock.t += 3600.0
    log.flush()
    names = [p.name for p in log.files()]
    assert log.path.name in names and len(names) < 8
    assert sum(p.stat().st_size for p in log.files() if p != log.path) <= 15_000
    assert names == sorted(names)                    # the newest kept


def test_a_full_disk_pauses_it(tmp_path):
    log, clock = mk(tmp_path, disk=lambda p: Disk(1e9, 1e9, 1e6))
    log.sample(status(clock.t))
    assert log.f is None and "free" in log.paused and log.files() == []


def test_the_reader_tool_lists_and_shows(tmp_path):
    t0 = time.mktime(time.strptime("2026-12-05 14:00:00", "%Y-%m-%d %H:%M:%S"))
    log, clock = mk(tmp_path, t=t0)
    for i in range(120):
        clock.t += 1.0
        log.sample(status(clock.t, pose=dict(frame="map", x=0.01 * i, y=0.0, yaw=0.0)))
    log.event("error", "Fault stop: a motor went silent")
    log.close()
    tool = ROOT / "ros" / "tools" / "trip_log.py"
    env = dict(os.environ, PYTHONPATH="")
    out = subprocess.run([sys.executable, str(tool), "--dir", str(tmp_path / "trip")], capture_output=True, text=True,
                         env=env, check=True).stdout
    assert "120 s" in out and "1 warn/err" in out and "1.2 m" in out
    out = subprocess.run([sys.executable, str(tool), "--dir", str(tmp_path / "trip"), "show", "2026-12-05 14:01", "30s"],
                         capture_output=True, text=True, env=env, check=True).stdout
    assert "14:01:00" in out and "14:01:30" in out and "14:00:59" not in out and "rec 2026-12-05_120000" in out
    out = subprocess.run([sys.executable, str(tool), "--dir", str(tmp_path / "trip"), "events", "2026-12-05"],
                         capture_output=True, text=True, env=env, check=True).stdout
    assert "ERROR" in out and "motor went silent" in out
    csvp = tmp_path / "x.csv"
    subprocess.run([sys.executable, str(tool), "--dir", str(tmp_path / "trip"), "csv", "2026-12-05 14:00", "1h",
                    str(csvp)], capture_output=True, text=True, env=env, check=True)
    lines = csvp.read_text().splitlines()
    assert len(lines) == 121 and "pose.x" in lines[0] and "mcu.v_bus" in lines[0]
