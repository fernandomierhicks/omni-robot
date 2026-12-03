"""The SD flight logger (lib/omni_fw/sd_log.h, Dec 2) in the SIL: the firmware core with the SIL's RAM card
(sil_api.cpp RamCard), driven tick by tick as the Teensy's loop drives it, talking to the robot computer's Python
protocol (omni_mcu/protocol.py), its files read back with ros/tools/sd_log.py.

    & $py -m pytest -q firmware/sil/test_sd_log.py          ($py: the sim venv)

What it checks: records come back exactly (every CAN frame, every BNO085 report, every tick); the ring never makes a
tick wait, a stalled card drops records (counted, the file still ends with its CRC) only once the ring is full; a start
is instant while driving and every blocking card step waits for the base to be quiet; the transfer streams a file
exactly, resumes after dropped chunks and a link outage, stops the moment the robot arms and resumes after; a file a
reset cut is trimmed at the next boot; no card is a state, not an error.
"""

from __future__ import annotations

import struct
import sys
import time
import zlib
from pathlib import Path

import pytest

SIL = Path(__file__).resolve().parent
ROOT = SIL.parents[1]
sys.path.insert(0, str(SIL))
sys.path.insert(0, str(ROOT / "ros" / "src" / "omni_mcu"))
sys.path.insert(0, str(ROOT / "ros" / "tools"))

import omni_fw_sil as S  # noqa: E402
import sd_log  # noqa: E402
from omni_mcu import protocol as P  # noqa: E402

VARIANT = "arm"
CHUNK = P.LOG_CHUNK


def ak_frame(can_id: int, pos_deg: float, erpm: float, cur: float, temp: int = 30, err: int = 0, t_rx_us: int = 0):
    """An AK40-10 servo-mode status frame as the motor sends it (ak_motor.cpp ak_encode_status)."""
    f = S.CanFrame()
    f.id = (0x29 << 8) | can_id
    f.ext, f.len = 1, 8
    sat = lambda x: max(-32768, min(32767, int(round(x))))          # noqa: E731
    d = struct.pack(">hhhbB", sat(pos_deg * 10), sat(erpm / 10), sat(cur * 100), temp, err)
    for i in range(8):
        f.data[i] = d[i]
    f.t_rx_us = t_rx_us
    return f


class Mcu:
    """One firmware with a card, ticked at 1 kHz; fake AK40-10s that follow their commands; the host's protocol."""

    def __init__(self, card, ring=128 * 1024, boot=True, t0_s=1.0):
        self.fw = S.Firmware(VARIANT)
        self.card = card
        self.t = int(t0_s * 1e6)
        self.fw.attach_log(card, ring, boot, self.t)
        self.host = P.HostLink()
        self.ids = [int(S.param(f"DM_ID{i}", VARIANT)) for i in range(4)]
        self.dirs = [S.param(f"DM_DIR{i}", VARIANT) for i in range(4)]
        self.gear, self.pp = S.param("AK_GEAR", VARIANT), S.param("AK_POLE_PAIRS", VARIANT)
        self.pos = [0.0] * 4                     # each motor's shaft, deg
        self.vel = [0.0] * 4                     # each wheel's speed, rad/s (the firmware's sign)
        self.n = 0
        self.sent_can = []                       # (t_rx_us, wheel, pos_deg as sent, erpm, cur) of every frame given
        self.sent_imu = []                       # (t_us, kind, values) of every BNO085 report given
        self.msgs = []
        self.drop = None                         # host side: drop(msg) -> True loses it (a link losing frames)
        self.link_up = True
        self.tick_s = []
        self.cmd = None                          # a Command repeated every 10 ms (the host's heartbeat)

    def send(self, frame: bytes):
        self.fw.rx(frame, self.t)

    def log_cmd(self, sub, index=0, arg=0):
        self.send(self.host.encode_log(sub, index, arg))

    def tick(self, n=1, imu=True):
        out = []
        for _ in range(n):
            self.t += 1000
            self.n += 1
            inp = self.fw.inputs
            inp.t_us = self.t
            inp.v_bus = 24.0
            if self.cmd is not None and self.n % 10 == 0:
                self.send(self.host.encode(self.cmd, self.t * 1000))
            # each motor broadcasts at 500 Hz, staggered
            k = 0
            for w in range(4):
                if (self.n + w) % 2 == 0:
                    self.pos[w] += self.dirs[w] * self.vel[w] * 0.002 * 57.29578
                    if self.pos[w] > 3276.0:
                        self.pos[w] -= 6553.6
                    elif self.pos[w] < -3276.0:
                        self.pos[w] += 6553.6
                    erpm = self.dirs[w] * self.vel[w] * 9.5492966 * self.gear * self.pp
                    cur = 1.5 * self.vel[w] / 10.0 + 0.01 * w
                    t_rx = self.t - 300 + 37 * w
                    inp.can_rx[k] = ak_frame(self.ids[w], self.pos[w], erpm, cur, 30 + w, 0, t_rx)
                    self.sent_can.append((self.t, t_rx, w, round(self.pos[w] * 10) / 10, round(erpm / 10) * 10,
                                          round(cur * 100) / 100))
                    k += 1
            inp.n_can_rx = k
            # the BNO085: accelerometer 500 Hz, gyro 400 Hz, rotation vector 100 Hz
            r = 0
            if imu:
                for kind, every_us, vals in ((S.IMU_ACCEL, 2000, (0.1 * (self.n % 7), -0.2, 9.7 + 0.001 * self.n)),
                                             (S.IMU_GYRO, 2500, (0.01, -0.02 * (self.n % 3), 0.003 * self.n)),
                                             (S.IMU_RV, 10000, (1.0, 0.0, 0.0, 0.001 * self.n))):
                    if self.t % every_us < 1000:
                        s = inp.imu_raw[r]
                        s.t_us = self.t - 400
                        s.kind = kind
                        for i, v in enumerate(vals):
                            s.v[i] = v
                        f32 = struct.unpack(f"<{len(vals)}f", struct.pack(f"<{len(vals)}f", *vals))
                        self.sent_imu.append((self.t, self.t - 400, kind, f32))
                        r += 1
            inp.imu_raw_n = r
            a = time.perf_counter()
            o = self.fw.tick()
            self.tick_s.append(time.perf_counter() - a)
            for w in range(4):                    # the motors follow their commands at once
                self.vel[w] = o.dbg_wheel_cmd[w]
            data = self.fw.tx()
            if self.link_up:
                for m in self.host.feed(data, self.t * 1000):
                    if self.drop is not None and self.drop(m):
                        continue
                    self.msgs.append(m)
                    out.append(m)
        return out

    def infos(self, kind=None):
        return [m for m in self.msgs if isinstance(m, P.LogInfo) and (kind is None or m.info == kind)]

    def until(self, pred, max_ticks=20000):
        for _ in range(max_ticks):
            for m in self.tick():
                if pred(m):
                    return m
        raise AssertionError("timed out")


@pytest.fixture
def card():
    c = S.Card(VARIANT)
    yield c
    c.close()


def record(mcu: Mcu, seconds: float, drive: float = 0.0):
    """START, run, STOP; returns the file's index. drive: forward m/s while recording (AUTO), then a stop."""
    mcu.log_cmd(P.LOG_START, arg=60000)
    ack = mcu.until(lambda m: isinstance(m, P.LogInfo) and m.info == P.LI_ACK and m.cmd == P.LOG_START)
    assert ack.result == P.LOG_OK, P.LOG_RESULTS[ack.result]
    if drive:
        mcu.cmd = P.Command(req_mode=P.REQ_AUTO, drive_mode=P.DRIVE_VEL_BODY, a=drive)
    mcu.tick(int(seconds * 1000))
    mcu.log_cmd(P.LOG_STOP)
    mcu.tick(5)
    return ack.index


def closed(mcu: Mcu, index: int, max_ticks=5000) -> P.LogInfo:
    """The file's LI_STOPPED (already received, or waited for)."""
    pred = lambda m: isinstance(m, P.LogInfo) and m.info == P.LI_STOPPED and m.index == index   # noqa: E731
    for m in mcu.msgs:
        if pred(m):
            return m
    return mcu.until(pred, max_ticks)


# -- records ---------------------------------------------------------------------------------------------------------------
def test_records_decode_back_exactly(card):
    mcu = Mcu(card)
    mcu.tick(600)                                 # quiet: the file was created at boot
    assert mcu.fw.log_status()["prepared"] == 1
    n_can0, n_imu0 = len(mcu.sent_can), len(mcu.sent_imu)
    idx = record(mcu, 2.0)
    st = closed(mcu, idx)
    assert st.result == P.LOG_OK
    data = card.read(idx)
    assert len(data) == st.size and zlib.crc32(data) == st.crc32
    tables, rep = sd_log.decode(data)
    assert rep["end"]["crc_ok"] and rep["end"]["dropped"] == 0
    assert rep["start"]["index"] == idx and rep["start"]["protocol"] == P.PROTOCOL_VERSION
    # every motor frame given while recording (the ticks with a tick record), in order, the same numbers and times
    t0, t1 = round(tables["tick"][0]["t"] * 1e6), round(tables["tick"][-1]["t"] * 1e6)
    given = [c for c in mcu.sent_can[n_can0:] if t0 <= c[0] <= t1]
    got = [(round(r["t"] * 1e6), r["wheel"], r["pos_deg"]) for r in tables["motor"]]
    assert got == [(c[1], c[2], c[3]) for c in given]
    for r, c in zip(tables["motor"], given):
        assert r["vel"] == pytest.approx(c[4] * mcu.dirs[c[2]] / (9.5492966 * mcu.gear * mcu.pp), abs=1e-9)
        assert r["cur"] == pytest.approx(c[5] * mcu.dirs[c[2]], abs=1e-9)
    # every BNO085 report, bit for bit
    imu = [x[1:] for x in mcu.sent_imu[n_imu0:] if t0 <= x[0] <= t1]
    back = ([(round(r["t"] * 1e6), S.IMU_ACCEL, (r["ax"], r["ay"], r["az"])) for r in tables["accel"]] +
            [(round(r["t"] * 1e6), S.IMU_GYRO, (r["gx"], r["gy"], r["gz"])) for r in tables["gyro"]] +
            [(round(r["t"] * 1e6), S.IMU_RV, (r["qw"], r["qx"], r["qy"], r["qz"])) for r in tables["rv"]])
    assert sorted(back) == sorted(imu)
    # one tick record per tick, 1 ms apart; the rates
    ts = [r["t"] for r in tables["tick"]]
    assert all(abs(b - a - 0.001) < 1e-9 for a, b in zip(ts, ts[1:]))
    assert 1990 <= len(ts) <= 2010
    assert rep["streams"]["accel"]["hz"] == pytest.approx(500, rel=0.01)
    assert rep["streams"]["gyro"]["hz"] == pytest.approx(400, rel=0.01)
    assert rep["streams"]["odom"]["hz"] == pytest.approx(200, rel=0.01)
    assert len(tables["state"]) > 300 and len(tables["imu"]) == len(tables["accel"])


def test_a_drive_is_logged_and_a_start_is_instant_while_driving(card):
    """START while driving starts at once (the file was made ahead); STOP while driving keeps writing sectors but
    closes the file only once the base has been at rest for LOG_QUIET_US; no blocking step while it moves."""
    mcu = Mcu(card)
    mcu.tick(3000)                                # quiet long enough to erase the file's space ahead
    mcu.cmd = P.Command(req_mode=P.REQ_AUTO, drive_mode=P.DRIVE_VEL_BODY, a=0.8)
    mcu.tick(1500)
    assert mcu.fw.mode == 2
    c0 = card.counts()
    mcu.log_cmd(P.LOG_START, arg=60000)
    mcu.tick(1)
    assert mcu.fw.log_status()["state"] == P.LS_RECORDING
    mcu.tick(1500)
    mcu.log_cmd(P.LOG_STOP)
    mcu.tick(200)
    assert mcu.fw.log_status()["state"] == P.LS_STOPPING        # still driving: not closed
    c1 = card.counts()
    assert (c1["create"], c1["erase"], c1["close"]) == (c0["create"], c0["erase"], c0["close"])
    assert c1["write"] > c0["write"]                             # sectors kept going out while driving
    mcu.cmd = P.Command(req_mode=P.REQ_AUTO, drive_mode=P.DRIVE_VEL_BODY, a=0.0)
    st = closed(mcu, mcu.fw.log_status()["index"])
    assert st.result == P.LOG_OK
    tables, rep = sd_log.decode(card.read(st.index))
    assert rep["end"]["crc_ok"]
    peak = max(abs(r["c0"]) for r in tables["tick"])
    assert peak > 5.0                                            # the wheels' commands while driving
    moving = [r for r in tables["motor"] if abs(r["vel"]) > 5.0]
    assert moving and all(r["angle"] != 0 for r in moving)
    assert [e for e in tables["events"] if e["kind"] == "sync"]
    assert max(r["mode"] for r in tables["tick"]) == 2


# -- the ring and the card's stalls --------------------------------------------------------------------------------------
def test_a_card_stall_within_the_ring_loses_nothing(card):
    mcu = Mcu(card)
    mcu.tick(600)
    mcu.log_cmd(P.LOG_START)
    mcu.tick(500)
    card.busy_until(mcu.t + 400_000)              # 0.4 s stalled: ~54 kB of records wait in the 128 kB ring
    mcu.tick(1200)
    mcu.log_cmd(P.LOG_STOP)
    st = closed(mcu, mcu.fw.log_status()["index"])
    _, rep = sd_log.decode(card.read(st.index))
    e = rep["end"]
    assert e["crc_ok"] and e["dropped"] == 0
    assert 395_000 <= e["stall_max_us"] <= 401_000
    assert 40_000 < e["ring_peak"] < 128 * 1024


def test_the_ring_never_blocks_and_a_long_stall_drops_and_counts(card):
    """A small ring and a card stuck for 2 s: each tick still takes its memcpy-time, the ring fills, later records are
    dropped and counted (END, SYNC), the file still ends with a good CRC and records resume after the stall."""
    mcu = Mcu(card, ring=16 * 1024)
    mcu.tick(600)
    mcu.log_cmd(P.LOG_START)
    mcu.tick(300)
    w0 = card.counts()["write"]
    card.busy_until(mcu.t + 2_000_000)
    mcu.tick_s.clear()
    mcu.tick(1990)
    assert card.counts()["write"] == w0                          # nothing went to the stuck card
    mcu.tick(10)
    stalled = sorted(mcu.tick_s)
    assert stalled[len(stalled) // 2] < 0.002 and stalled[-1] < 0.05   # (ctypes + Python per tick; never a wait)
    assert mcu.fw.log_status()["dropped"] > 1000
    mcu.tick(1000)
    mcu.log_cmd(P.LOG_STOP)
    st = closed(mcu, mcu.fw.log_status()["index"])
    tables, rep = sd_log.decode(card.read(st.index))
    e = rep["end"]
    assert e["crc_ok"] and e["dropped"] == mcu.fw.log_status()["dropped"] > 1000
    assert e["stall_max_us"] >= 1_990_000
    syncs = [ev["c"] for ev in tables["events"] if ev["kind"] == "sync"]
    assert syncs[0] == 0 and syncs[-1] > 1000                    # where the drops happened
    ts = [r["t"] for r in tables["tick"]]
    gaps = [b - a for a, b in zip(ts, ts[1:]) if b - a > 0.0015]
    assert gaps and max(gaps) > 1.5                              # the ticks lost while the ring was full ...
    assert ts[-1] - ts[0] > 3.0                                  # ... and the records after the stall


def test_no_card_is_a_state(card):
    mcu = Mcu(None)
    mcu.tick(1200)
    st = mcu.infos(P.LI_STATUS)
    assert st and st[-1].card == P.LC_NONE
    mcu.log_cmd(P.LOG_START)
    ack = mcu.until(lambda m: isinstance(m, P.LogInfo) and m.info == P.LI_ACK)
    assert ack.result == P.LOG_NO_CARD
    assert mcu.fw.mode in (0, 1)


# -- the transfer ---------------------------------------------------------------------------------------------------------------
class Fetch:
    """The host's side of a GET, as mcu_link's (omni_cpp sd_fetch.hpp) does it: hold the chunks, ACK what it holds in
    order every 10 ms, GET again from there after silence, check each XFER_END's CRC over what that GET sent."""

    def __init__(self, mcu: Mcu, index: int):
        self.mcu, self.index = mcu, index
        self.chunks = {}
        self.size = self.total = None
        self.got_from = 0
        self.gets = 0
        self.crc_checks = []
        self.done = False

    def held(self) -> int:
        k = 0
        while k in self.chunks:
            k += 1
        return k

    def get(self):
        self.got_from = self.held()
        self.gets += 1
        self.mcu.log_cmd(P.LOG_GET, self.index, self.got_from)

    def run(self, max_ticks=60000, quiet_reget_ms=300):
        self.get()
        last = self.mcu.n
        for _ in range(max_ticks):
            for m in self.mcu.tick():
                if isinstance(m, P.LogData) and m.index == self.index:
                    self.chunks.setdefault(m.chunk, m.data)
                    last = self.mcu.n
                elif isinstance(m, P.LogInfo) and m.index == self.index:
                    if m.info == P.LI_XFER_BEGIN:
                        self.size, self.total = m.size, m.chunks
                        last = self.mcu.n
                    elif m.info == P.LI_XFER_END:
                        if m.result == P.LOG_OK:
                            sent = b"".join(self.chunks[k] for k in range(self.got_from, self.total))
                            self.crc_checks.append(zlib.crc32(sent) == m.crc32)
                            if self.held() >= self.total:
                                self.done = True
                                return self.bytes()
                        last = self.mcu.n - quiet_reget_ms + 50       # aborted / short: GET again soon
            if self.mcu.n % 10 == 0 and self.total is not None:
                self.mcu.log_cmd(P.LOG_ACK, self.index, self.held())
            if self.mcu.n - last > quiet_reget_ms and self.mcu.link_up:
                self.get()
                last = self.mcu.n
        raise AssertionError(f"transfer stuck at {self.held()} of {self.total}")

    def bytes(self) -> bytes:
        return b"".join(self.chunks[k] for k in range(self.total))


def test_the_transfer_is_exact_and_resumes_after_dropped_chunks_and_an_outage(card):
    mcu = Mcu(card)
    mcu.tick(600)
    idx = record(mcu, 3.0)
    st = closed(mcu, idx)
    mcu.tick(600)                                 # disarmed and at rest
    lost = set()

    def drop(m):                                  # the link loses chunks 5, 40-44 the first time, and everything
        if isinstance(m, P.LogData):              # from 600 to the outage's end
            if (m.chunk == 5 or 40 <= m.chunk <= 44) and m.chunk not in lost:
                lost.add(m.chunk)
                return True
        return False

    mcu.drop = drop
    f = Fetch(mcu, idx)
    f.get()
    outage = False
    for _ in range(60000):
        for m in mcu.tick():
            if isinstance(m, P.LogData):
                f.chunks.setdefault(m.chunk, m.data)
            elif isinstance(m, P.LogInfo) and m.info == P.LI_XFER_BEGIN:
                f.size, f.total = m.size, m.chunks
        if f.total and not outage and f.held() > 600:
            mcu.link_up, outage, t_out = False, True, mcu.n        # USB drops for 0.6 s
        if outage and not mcu.link_up and mcu.n - t_out > 600:
            mcu.link_up = True
            break
        if mcu.n % 10 == 0 and f.total is not None and mcu.link_up:
            mcu.log_cmd(P.LOG_ACK, idx, f.held())
    assert lost == {5, 40, 41, 42, 43, 44}
    data = f.run()                                # resumes from what it holds
    assert f.gets >= 2 and f.got_from > 600
    assert data == card.read(idx) and len(data) == st.size and zlib.crc32(data) == st.crc32
    assert f.crc_checks and all(f.crc_checks)
    _, rep = sd_log.decode(data)
    assert rep["end"]["crc_ok"]


def test_a_transfer_stops_when_the_robot_arms_and_resumes_after(card):
    mcu = Mcu(card)
    mcu.tick(600)
    idx = record(mcu, 2.0)
    closed(mcu, idx)
    mcu.tick(600)
    f = Fetch(mcu, idx)
    f.get()
    while f.held() < 100:
        for m in mcu.tick():
            if isinstance(m, P.LogData):
                f.chunks.setdefault(m.chunk, m.data)
            elif isinstance(m, P.LogInfo) and m.info == P.LI_XFER_BEGIN:
                f.size, f.total = m.size, m.chunks
        if mcu.n % 10 == 0:
            mcu.log_cmd(P.LOG_ACK, idx, f.held())
    mcu.cmd = P.Command(req_mode=P.REQ_AUTO, drive_mode=P.DRIVE_IDLE)       # the operator arms the robot
    end = mcu.until(lambda m: isinstance(m, P.LogInfo) and m.info == P.LI_XFER_END)
    assert end.result == P.LOG_ABORTED and mcu.fw.mode == 2
    mcu.log_cmd(P.LOG_GET, idx, f.held())                                   # armed: refused
    ack = mcu.until(lambda m: isinstance(m, P.LogInfo) and m.info == P.LI_ACK and m.cmd == P.LOG_GET)
    assert ack.result == P.LOG_NOT_NOW
    mcu.cmd = P.Command(req_mode=P.REQ_DISARM)
    mcu.tick(1200)
    assert mcu.fw.mode == 1
    data = f.run()
    assert data == card.read(idx)


def test_list_and_delete_and_get_refused_on_the_file_being_written(card):
    mcu = Mcu(card)
    mcu.tick(600)
    a = record(mcu, 0.5)
    closed(mcu, a)
    mcu.tick(600)
    b = record(mcu, 0.5)
    closed(mcu, b)
    mcu.tick(600)
    mcu.log_cmd(P.LOG_LIST)
    mcu.until(lambda m: isinstance(m, P.LogInfo) and m.info == P.LI_LIST_END)
    entries = {m.index: m.size for m in mcu.infos(P.LI_ENTRY)}
    files = card.files()
    assert entries == {i: s for i, s in files.items() if i in (a, b)}       # not the empty file waiting
    assert mcu.fw.log_status()["prepared"] == 1 and max(files) == b + 1
    mcu.log_cmd(P.LOG_GET, b + 1)
    ack = mcu.until(lambda m: isinstance(m, P.LogInfo) and m.info == P.LI_ACK and m.cmd == P.LOG_GET)
    assert ack.result == P.LOG_BUSY
    mcu.log_cmd(P.LOG_DELETE, a)
    ack = mcu.until(lambda m: isinstance(m, P.LogInfo) and m.info == P.LI_ACK and m.cmd == P.LOG_DELETE)
    assert ack.result == P.LOG_OK and a not in card.files()


# -- a reset mid-recording ---------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("erased_byte", [0xFF, 0x00])
def test_a_file_a_reset_cut_is_trimmed_at_the_next_boot(card, erased_byte):
    card.set(erased_byte=erased_byte)
    mcu = Mcu(card)
    mcu.tick(3000)                                # the next file's space erased ahead (1 MB steps)
    mcu.log_cmd(P.LOG_START)
    mcu.tick(1500)
    idx = mcu.fw.log_status()["index"]
    written = card.counts()["write"] * 512
    assert card.files()[idx] == 128 << 20         # still the preallocation: never closed
    mcu.fw.close()                                # the MCU resets (watchdog, power): the ring's last bytes are lost
    mcu2 = Mcu(card, t0_s=0.5)                    # boots: trims the cut file, creates the next one
    size = card.files()[idx]
    assert size == written                        # trimmed at the first erased sector: exactly what reached the card
    tables, rep = sd_log.decode(card.read(idx))
    assert rep["end"] is None                     # no END: the records up to where the card's data stops
    assert len(tables["tick"]) > 1000
    assert mcu2.fw.log_status()["prepared"] == 1 and max(card.files()) == idx + 1
    # and the new recording works
    mcu2.tick(600)
    j = record(mcu2, 0.5)
    assert j == idx + 1 and closed(mcu2, j).result == P.LOG_OK


def test_an_unused_prepared_file_is_reused_after_a_power_off(card):
    mcu = Mcu(card)
    mcu.tick(100)
    first = max(card.files())
    mcu.fw.close()
    Mcu(card)
    assert list(card.files()) == [first]          # the empty file was removed and made again with the same index
