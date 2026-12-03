"""mcu_link's side of the MCU's SD flight logger (omni_cpp sd_fetch.hpp) against the firmware itself: the SIL library
(firmware/sil, its RAM card) ticked at 1 kHz as the Teensy's loop, test/core_check.cpp's "sdfetch" core fed every LOG_INFO,
LOG_DATA and the MCU's mode as mcu_link's reader thread does and polled every 10 ms as its send timer does, its LOG_CMDs
sent back to the firmware. Checks that one recording's start / stop gives a file pulled exactly once the robot is
disarmed, never while armed, through dropped chunks and a USB outage, and a second part when the MCU restarts mid-recording.
    & $py -m pytest -q ros/src/omni_cpp/test/test_sd_fetch.py
"""

from __future__ import annotations

import subprocess
import sys
import zlib
from pathlib import Path

import pytest

from test_cores import build

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "firmware" / "sil"))
sys.path.insert(0, str(ROOT / "ros" / "tools"))

import omni_fw_sil as S  # noqa: E402
import sd_log  # noqa: E402
from omni_mcu import protocol as P  # noqa: E402
from test_sd_log import Mcu  # noqa: E402   (firmware/sil: the MCU harness)


class Node:
    """mcu_link's glue around the fetch core: the reader thread's messages in, the 100 Hz timer's poll out."""

    def __init__(self, mcu: Mcu):
        self.mcu = mcu
        self.p = subprocess.Popen([str(build()), "sdfetch"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                  bufsize=1)
        self.mode = -1
        self.t = 100.0                            # the host's own clock (monotonic: an MCU restart doesn't move it)

    def close(self):
        self.p.stdin.close()
        self.p.wait(timeout=10)

    def put(self, line: str):
        self.p.stdin.write(line + "\n")

    def ask(self, line: str) -> str:
        self.put(line)
        self.p.stdin.flush()
        return self.p.stdout.readline().strip()

    def lines(self, line: str) -> list:
        self.put(line)
        self.p.stdin.flush()
        out = []
        while (s := self.p.stdout.readline().strip()) != "end":
            out.append(s)
        return out

    def now(self) -> float:
        return self.t

    def step(self, n: int = 1):
        for _ in range(n):
            self.t += 0.001
            for m in self.mcu.tick():
                if isinstance(m, P.LogInfo):
                    vals = [getattr(m, f) for f in P.LogInfo.__dataclass_fields__ if f != "t_host"]
                    self.put(f"info {self.now():.6f} {P.LOG_INFO_FMT.pack(*vals).hex()}")
                elif isinstance(m, P.LogData):
                    body = P.LOG_DATA_HEAD.pack(m.index, len(m.data), m.chunk) + m.data
                    self.put(f"data {self.now():.6f} {body.hex()}")
                elif isinstance(m, P.State) and m.mode != self.mode:
                    self.mode = m.mode
                    self.put(f"mode {m.mode}")
            if self.mcu.n % 10 == 0 and self.mcu.link_up:      # the send timer: the CMD and the logger's commands
                r = self.ask(f"poll {self.now():.6f}")
                if r != "-":
                    for h in r.split():
                        sub, _, index, arg = P.LOG_CMD_FMT.unpack(bytes.fromhex(h))
                        self.mcu.send(self.mcu.host.encode_log(sub, index, arg))

    def status(self) -> list:
        return [int(x) for x in self.ask("status").split()]

    def until_done(self, max_s=60.0) -> list:
        done = []
        for _ in range(int(max_s * 100)):
            self.step(10)
            done += [d.split() for d in self.lines("done")]
            if done:
                return done
        raise AssertionError(f"no file pulled; status {self.status()}")


@pytest.fixture
def card():
    c = S.Card("arm")
    yield c
    c.close()


def test_a_recording_is_pulled_once_the_robot_is_disarmed(card, tmp_path):
    mcu = Mcu(card)
    node = Node(mcu)
    node.step(600)
    node.put(f"start {node.now()} 2026-12-03_101500 {tmp_path.as_posix()} 360000")
    node.step(2000)
    jobs = node.lines("newjobs")
    assert len(jobs) == 1 and jobs[0].split()[0].endswith("/2026-12-03_101500.sd.bin")
    idx = int(jobs[0].split()[1])
    assert mcu.fw.log_status()["state"] == P.LS_RECORDING
    node.put(f"stop {node.now()}")
    (ok, path, n, crc, note), = node.until_done()
    data = card.read(idx)
    assert ok == "1" and path.endswith(".sd.bin") and int(n) == len(data) and int(crc) == zlib.crc32(data)
    assert note == "-"
    _, rep = sd_log.decode(data)
    assert rep["end"]["crc_ok"] and rep["span_s"] > 1.9
    node.close()


def test_never_while_armed_and_through_drops_and_an_outage(card, tmp_path):
    mcu = Mcu(card)
    node = Node(mcu)
    node.step(600)
    node.put(f"start {node.now()} rec {tmp_path.as_posix()} 360000")
    mcu.cmd = P.Command(req_mode=P.REQ_AUTO, drive_mode=P.DRIVE_VEL_BODY, a=0.5)   # armed and driving
    node.step(3000)
    mcu.cmd = P.Command(req_mode=P.REQ_AUTO, drive_mode=P.DRIVE_IDLE)
    node.put(f"stop {node.now()}")
    node.step(3000)                                # stopped and closed, but still armed: nothing moves
    assert mcu.fw.mode == 2 and node.status()[1] == 0 and not node.lines("done")
    lost = set()

    def drop(m):
        if isinstance(m, P.LogData) and m.chunk % 97 == 3 and m.chunk not in lost:
            lost.add(m.chunk)
            return True
        return False

    mcu.drop = drop
    mcu.cmd = P.Command(req_mode=P.REQ_DISARM)
    for _ in range(4000):                          # disarmed: it starts; USB drops for 0.5 s halfway
        node.step()
        st = node.status()
        if st[1] and st[3] and st[2] > st[3] // 2:
            break
    mcu.link_up = False
    node.step(500)
    mcu.link_up = True
    (ok, path, n, crc, _), = node.until_done()
    idx = max(i for i in card.files() if i != max(card.files()))
    data = card.read(idx)
    assert ok == "1" and int(n) == len(data) and int(crc) == zlib.crc32(data)
    assert len(lost) >= 3
    node.close()


def test_an_mcu_restart_mid_recording_makes_a_second_part(card, tmp_path):
    mcu = Mcu(card)
    node = Node(mcu)
    node.step(3000)                                # the next file erased ahead, so the cut one is trimmed at boot
    node.put(f"start {node.now()} rec {tmp_path.as_posix()} 360000")
    node.step(1500)
    mcu.fw.close()                                 # the watchdog resets the MCU; mcu_link keeps going
    mcu2 = Mcu(card, t0_s=0.3)
    node.mcu = mcu2
    node.step(2500)                                # it sees the MCU not recording and starts it again: part 2
    jobs = node.lines("newjobs")
    assert [j.split()[2] for j in jobs] == ["1", "2"]
    assert jobs[1].split()[0].endswith("/rec.sd-2.bin")
    node.put(f"stop {node.now()}")
    done = node.until_done()
    for _ in range(3000):
        if len(done) == 2:
            break
        node.step(10)
        done += [d.split() for d in node.lines("done")]
    assert [d[0] for d in done] == ["1", "1"]
    assert done[0][1].endswith("rec.sd.bin") and done[0][4].startswith("no_END_record")
    assert done[1][1].endswith("rec.sd-2.bin") and done[1][4] == "-"
    node.close()


@pytest.mark.parametrize("stopped", [True, False, "closed"])
def test_power_off_after_a_recording_then_on_and_pulled(card, tmp_path, stopped):
    """Fernando's plan: record an experiment, switch the robot off (both the Teensy and the Pi), later switch it on and
    get the log. The Pi keeps the job in its pending marker (written at the recording's start); here a new node is given
    that job as mcu_link's start does from the marker. stopped=False: switched off mid-recording (no Stop pressed)."""
    mcu = Mcu(card)
    node = Node(mcu)
    node.step(3000)                                # at rest after boot: the next file's space erased ahead
    node.put(f"start {node.now()} exp {tmp_path.as_posix()} 360000")
    mcu.cmd = P.Command(req_mode=P.REQ_AUTO, drive_mode=P.DRIVE_VEL_BODY, a=0.8)    # the experiment
    node.step(3000)
    mcu.cmd = P.Command(req_mode=P.REQ_AUTO, drive_mode=P.DRIVE_IDLE)
    node.step(300)
    (path, index, part), = [j.split() for j in node.lines("newjobs")]   # the marker mcu_link writes: "index part"
    if stopped:
        node.put(f"stop {node.now()}")
        # True: switched off 0.1 s after Stop (the file not closed yet); "closed": 1 s after, at rest (it closed),
        # but armed, so not pulled before the power went
        node.step(1000 if stopped == "closed" else 100)
        if stopped == "closed":
            assert mcu.fw.log_status()["state"] == P.LS_IDLE and not node.lines("done")
    mcu.fw.close()                                 # power off: the Teensy and the Pi together
    node.close()
    mcu2 = Mcu(card, t0_s=0.5)                     # power on: the Teensy boots (trims a cut file) ...
    node2 = Node(mcu2)                             # ... mcu_link starts and reads the marker
    node2.put(f"job exp {tmp_path.as_posix()} {index} {part}")
    (ok, got, n, crc, note), = node2.until_done()
    data = card.read(int(index))
    assert ok == "1" and got == path and int(n) == len(data) and int(crc) == zlib.crc32(data)
    tables, rep = sd_log.decode(data)
    t = [r["t"] for r in tables["tick"]]
    assert t[-1] - t[0] > 3.0 and max(abs(r["c0"]) for r in tables["tick"]) > 5.0     # the experiment is there
    if stopped == "closed":                        # closed properly: its END record and whole-file CRC check
        assert note == "-" and rep["end"]["crc_ok"] and rep["end"]["dropped"] == 0
    print(f"stopped={stopped}: {len(data)} B, {t[-1] - t[0]:.2f} s of ticks, note {note}")
    node2.close()


def test_no_card_says_so_and_makes_no_job(tmp_path):
    mcu = Mcu(None)
    node = Node(mcu)
    node.step(1500)
    node.put(f"start {node.now()} rec {tmp_path.as_posix()} 360000")
    node.step(1500)
    assert node.lines("newjobs") == []
    st = node.status()
    assert st[0] == 1 and st[4] == 0               # it heard the logger; no job
    node.close()
