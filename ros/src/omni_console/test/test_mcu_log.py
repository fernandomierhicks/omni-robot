"""ros/tools/mcu_log.py, the flight recorder's MCU black box reader: a synthetic .mcu.bin built with the robot's own
protocol.py (STATE 200 Hz, IMU 100 Hz, DIAG and INFO 10 Hz, CMDs 100 Hz, chunks split at odd places as USB reads them,
a corrupted frame, a logger drop, an mcu_link restart) decodes back to the same messages, rates and counts."""

from __future__ import annotations

import csv
import random
import struct
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "ros" / "tools"))
import mcu_log  # noqa: E402
from mcu_log import P  # noqa: E402

T0 = 1_764_000_000_000_000_000           # ns, the host's clock (realtime-like)
LAT = 400_000                            # ns: each frame arrives 0.4 ms after the MCU stamped it


def state_body(t_us: int, echo_ns: int, echo_rx_us: int, k: int) -> bytes:
    vals = [t_us, echo_ns, echo_rx_us, 2, 0, 1, 0, 0, 0, 0, 0, 0]  # times, mode AUTO, VEL_BODY, faults, dm_err x4
    vals += [0.001 * k, 0.002 * k, 0.01, 0.3, 0.0, 0.0, 0.0, 0.0, 0.0]          # x y yaw vx vy wz slip roll pitch
    vals += [0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]                           # v_cmd x y w, fly x2, target, tilt x2
    vals += [0, 0, 0, 0, 24.0, k & 0xFFFF, 0, 0, 0, 0]                         # beams .. v_bus, cmd_count .. tick_max
    vals += [1.0, 2.0, 3.0, 4.0, 1.1, 2.1, 3.1, 4.1, 0.5, 0.5, 0.5, 0.5, 1, 0] + [0] * 8
    return P.STATE_FMT.pack(*vals)


def build_stream(seconds=2.0, seed=3):
    """The MCU's frames in time order (t_ns of arrival, bytes) and mcu_link's CMDs (t_ns, frame), as the node sees them."""
    rnd = random.Random(seed)
    rx, tx, last_cmd = [], [], (T0, 0)
    seq = 0
    n_ms = int(seconds * 1000)
    mcu_off_us = 5_000_000                                     # the MCU booted 5 s before T0's clock... its own clock
    for ms in range(n_ms):
        t_ns = T0 + ms * 1_000_000
        t_us = mcu_off_us + ms * 1000
        if ms % 10 == 0:                                       # CMD at 100 Hz
            cmd = P.Command(drive_mode=P.DRIVE_VEL_BODY, a=0.3, a_cap=2.0)
            frame = P.frame(P.MSG_CMD, (ms // 10) & 0xFF, cmd.pack(t_ns))
            tx.append((t_ns, frame))
            last_cmd = (t_ns, t_us + 300)
        out = b""
        if ms % 5 == 0:
            seq += 1
            out += P.frame(P.MSG_STATE, seq, state_body(t_us, last_cmd[0], last_cmd[1], ms // 5))
        if ms % 10 == 3:
            seq += 1
            out += P.frame(P.MSG_IMU, seq, P.IMU_FMT.pack(t_us, 1, 0, 0, 0, 0.01, 0.02, 0.03, 0.1, 0.2, 9.8))
        if ms % 100 == 7:
            seq += 1
            out += P.frame(P.MSG_INFO, seq, P.INFO_FMT.pack(t_us, 11, b"abc123", 1, 0, *([0] * 8), *([30] * 8), 0.0,
                                                            12.0, 0.5, 0.0, 0.0))
        if ms % 100 == 9:
            seq += 1
            out += P.frame(P.MSG_DIAG, seq, P.DIAG_FMT.pack(t_us, *([5] * 16), *([0] * 6), 0, 0, 0, 4, 0, 0, 0, 0,
                                                            50, 400, 3, 1))
        if out:
            rx.append((t_ns + LAT, out))
    # USB reads: the byte stream cut at random places
    data = b"".join(b for _, b in rx)
    times = []
    for t, b in rx:
        times += [t] * len(b)
    chunks, i = [], 0
    while i < len(data):
        n = rnd.randint(1, 300)
        chunks.append((times[min(i + n, len(data)) - 1], data[i:i + n]))
        i += n
    return chunks, tx


def make_file(chunks, tx, corrupt_at=None, drop=None, restart_at=None) -> bytes:
    out = bytearray(mcu_log.write_header(protocol_mcu=11, t_ros_ns=T0, t_real_ns=T0, t_steady_ns=1, build="abc123",
                                         meta={"why": "test"}))
    out += mcu_log.write_record(T0, mcu_log.DROP, struct.pack("<QQ", 7, 70))   # totals before this file: a baseline
    out += mcu_log.write_record(T0, mcu_log.MARK, b"start")
    events = [(t, 0, b) for t, b in chunks] + [(t, 1, b) for t, b in tx]
    events.sort(key=lambda e: (e[0], e[1]))
    for k, (t, d, b) in enumerate(events):
        if restart_at is not None and k == restart_at:
            out += mcu_log.write_header(protocol_mcu=0, t_ros_ns=t, meta={"why": "restart"})
        if corrupt_at is not None and k >= corrupt_at and d == 0 and len(b) > 4:
            b = b[:2] + bytes([b[2] ^ 0x55]) + b[3:]
            corrupt_at = None
        out += mcu_log.write_record(t, d, b)
        if drop is not None and k == drop:
            out += mcu_log.write_record(t, mcu_log.DROP, struct.pack("<QQ", 7 + 3, 70 + 300))
    return bytes(out)


def test_crc_fast_matches_the_protocol_bit_loop():
    rnd = random.Random(1)
    for n in (0, 1, 5, 188, 300):
        d = bytes(rnd.randrange(256) for _ in range(n))
        assert mcu_log.crc16_fast(d) == mcu_log.crc16_bitwise(d)


def test_round_trip_rates_and_values(tmp_path):
    chunks, tx = build_stream()
    f = tmp_path / "2026-12-02_101500.mcu.bin"
    f.write_bytes(make_file(chunks, tx))
    tables, rep = mcu_log.decode(f.read_bytes())
    assert len(tables["state"]) == 400 and len(tables["imu"]) == 200
    assert len(tables["info"]) == 20 and len(tables["diag"]) == 20 and len(tables["cmd"]) == 200
    s = rep["streams"]
    assert s["state"]["hz"] == pytest.approx(200, rel=1e-3) and s["state"]["missing"] == 0 and s["state"]["gaps"] == 0
    assert s["imu"]["hz"] == pytest.approx(100, rel=1e-3) and s["cmd"]["hz"] == pytest.approx(100, rel=1e-3)
    assert rep["crc_errors"] == 0 and rep["logger_dropped_records"] == 0
    st = tables["state"][10]
    assert st["mode"] == 2 and st["x"] == pytest.approx(0.010) and st["wheel_vel_3"] == pytest.approx(4.1)
    assert st["t_mcu"] == pytest.approx(5.0 + 10 * 0.005)
    # the clock map from the CMD echoes puts STATE back on the host's clock: arrival - latency ~ its time
    late = tables["state"][-1]
    assert late["t_host"] == pytest.approx(late["t_rx"] - LAT * 1e-9, abs=1e-3)
    assert tables["cmd"][3]["a"] == pytest.approx(0.3) and tables["cmd"][3]["protocol"] == P.PROTOCOL_VERSION
    assert tables["info"][0]["build"] == "abc123"
    assert rep["segments"][0]["build"] == "abc123" and rep["segments"][0]["meta"]["why"] == "test"
    assert rep["rx_kB_s"] > 40                                     # ~45 kB/s from the MCU at these rates
    # the CLI: tables beside the file, found by the recording's name
    mcu_log.main([str(tmp_path / "2026-12-02_101500")])
    out = tmp_path / "2026-12-02_101500_mcu"
    rows = list(csv.DictReader(open(out / "state.csv")))
    assert len(rows) == 400 and float(rows[10]["x"]) == pytest.approx(0.010)
    assert (out / "report.json").exists() and (out / "cmd.csv").exists()


def test_crc_errors_drops_and_a_restart_are_reported():
    chunks, tx = build_stream(seconds=1.0)
    data = make_file(chunks, tx, corrupt_at=200, drop=300, restart_at=350)
    tables, rep = mcu_log.decode(data)
    assert rep["crc_errors"] >= 1
    assert rep["logger_dropped_records"] == 3 and rep["logger_dropped_bytes"] == 300
    assert len(rep["segments"]) == 2 and rep["segments"][1]["meta"]["why"] == "restart"
    assert any(m["kind"] == "drop" for m in tables["marks"])
    assert any(m["text"] == "start" for m in tables["marks"])
    assert 190 <= len(tables["state"]) <= 200                       # one corrupted frame, one cut at the restart


def test_a_truncated_file_still_reads():
    chunks, tx = build_stream(seconds=0.5)
    data = make_file(chunks, tx)
    segs = mcu_log.read_segments(data[:-7])
    assert segs[0][0]["truncated"] > 0
    tables, _ = mcu_log.decode(data[:-7])
    assert len(tables["state"]) >= 99
