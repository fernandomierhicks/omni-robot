"""omni_cpp's MCU black box (blackbox.hpp: mcu_link's ring and writer thread) through test/core_check.cpp's "blackbox"
core, read back with ros/tools/mcu_log.py. No Python twin (the logger exists only in mcu_link): the checks are that what
goes in comes out in order, that a full ring drops and counts and never makes the link's thread wait (a stalled
writer stands in for a stuck SD card), the pre-roll, the restart append and the time limit.
    & $py -m pytest -q ros/src/omni_cpp/test/test_blackbox.py
"""

from __future__ import annotations

import struct
import sys
from pathlib import Path

from test_cores import run

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
import mcu_log  # noqa: E402

MS = 1_000_000


def records(path: Path):
    segs = mcu_log.read_segments(path.read_bytes())
    return segs, [r for _, rs in segs for r in rs]


def test_records_come_back_in_order_with_their_header(tmp_path):
    f = tmp_path / "a.mcu.bin"
    out = run("blackbox", ["cfg 65536 0 20", f"start {f.as_posix()} 0 5000", "sync",
                           "push 1000 0 0102030400", "push 2000 1 aabb", "push 3000 2 -", "mark 4000 link-up", "sync",
                           "stop", "sync", "status"])
    assert out[:3] == ["1", "1", "1"]
    on, enabled, nbytes, nrec, dropped = out[-1].split()[:5]
    assert (on, enabled, dropped) == ("0", "0", "0")
    segs, rs = records(f)
    assert len(segs) == 1
    h = segs[0][0]
    assert (h["protocol_host"], h["protocol_mcu"], h["build"], h["t_ros_ns"]) == (11, 11, "testbuild", 5000)
    assert h["meta"] == {"node": "core_check"} and h["t_realtime_ns"] > 1.6e18 and h["t_steady_ns"] > 0
    assert int(nbytes) == f.stat().st_size and int(nrec) == len(rs)
    # the drop baseline, the start mark, then the records as pushed
    assert rs[0][1] == mcu_log.DROP and struct.unpack("<QQ", rs[0][2]) == (0, 0)
    assert rs[1] == (5000, mcu_log.MARK, b"start")
    assert rs[2:] == [(1000, 0, bytes.fromhex("0102030400")), (2000, 1, b"\xaa\xbb"), (3000, 2, b""),
                      (4000, mcu_log.MARK, b"link-up")]


def test_nothing_is_taken_while_off():
    out = run("blackbox", ["cfg 65536 0 20", "push 1 0 00", "sync", "status"])
    assert out[0] == "0"
    assert out[-1].split()[:7] == ["0", "0", "0", "0", "0", "0", "0"]


def test_a_full_ring_drops_and_counts_and_never_blocks(tmp_path):
    """The writer is stuck in a file write (as on a stalled SD card) while 20 000 chunks arrive: the ring takes what fits,
    the rest are dropped and counted, and no push waits (each is a memcpy under a short lock)."""
    f = tmp_path / "b.mcu.bin"
    ring, n, ln = 64 * 1024, 20000, 100
    out = run("blackbox", [f"cfg {ring} 0 10", f"start {f.as_posix()} 0 1", "sync", "stall",
                           "push 10 0 00", "waitstall",        # the writer drained this and is stuck writing it
                           f"burst {n} {ln} {MS} {MS}", "unstall", "sync", "sync", "stop", "sync", "status"])
    taken, dropped, worst_ns = map(int, out[1].split())
    fits = ring // (16 + ln)
    assert taken + dropped == n
    assert taken == fits and dropped > 0
    assert worst_ns < 20 * MS                                  # no push waited on the stalled writer (20 ms: CI noise)
    st = out[-1].split()
    assert int(st[4]) == dropped and int(st[5]) == dropped * ln
    segs, rs = records(f)
    rx = [r for r in rs if r[1] == mcu_log.RX]
    assert len(rx) == 1 + taken
    # what got in is the first `taken` of the burst, whole and in order
    for i, (t, _, d) in enumerate(rx[1:]):
        assert t == MS + i * MS and d == bytes((i + k) & 0xFF for k in range(ln))
    drops = [struct.unpack("<QQ", r[2]) for r in rs if r[1] == mcu_log.DROP]
    assert drops[0] == (0, 0) and drops[-1] == (dropped, dropped * ln)
    _, rep = mcu_log.decode(f.read_bytes())
    assert rep["logger_dropped_records"] == dropped


def test_the_pre_roll_comes_first_and_ages_out(tmp_path):
    """With pre_s, the records before start() are written first (the moment before Rec), up to pre_s old."""
    f = tmp_path / "c.mcu.bin"
    lines = ["cfg 65536 2 5"]
    for k in range(50):                                        # 0.1 s apart: 4.9 s of records, in five batches
        lines.append(f"push {k * 100 * MS} 0 {k:02x}")
        if k % 10 == 9:
            lines.append("sync")
    lines += [f"start {f.as_posix()} 0 {5000 * MS}", "sync", f"push {5000 * MS + 1} 0 ff", "sync", "stop", "sync"]
    run("blackbox", lines)
    _, rs = records(f)
    rx = [(t, d) for t, k, d in rs if k == mcu_log.RX]
    start = next(i for i, r in enumerate(rs) if r[1] == mcu_log.MARK and r[2] == b"start")
    pre = [r for r in rs[:start] if r[1] == mcu_log.RX]
    assert pre and pre[-1][2] == bytes([49])                   # up to the start
    assert pre[0][0] >= (4900 - 2000 - 1000) * MS              # ~2 s back (batches of 1 s age out whole)
    assert rx[-1] == (5000 * MS + 1, b"\xff")
    ts = [t for t, _ in rx]
    assert ts == sorted(ts)


def test_a_restart_appends_a_segment_and_max_s_stops(tmp_path):
    f = tmp_path / "d.mcu.bin"
    run("blackbox", ["cfg 65536 0 10", f"start {f.as_posix()} 0 1", "sync", "push 1 0 01", "sync", "stop", "sync"])
    out = run("blackbox", ["cfg 65536 0 10", f"start {f.as_posix()} 0.05 2", "sync", "push 2 0 02", "sync",
                           "burst 1 1 3 1", "sleep 120", "sync", "status"])
    segs, rs = records(f)
    assert len(segs) == 2 and segs[1][0]["t_ros_ns"] == 2
    assert [d for _, k, d in rs if k == mcu_log.RX][:2] == [b"\x01", b"\x02"]
    assert out[-1].split()[0] == "0" and "limit" in out[-1]    # closed itself after max_s
