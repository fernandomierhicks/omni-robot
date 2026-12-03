"""Read the MCU link's black box (<name>.mcu.bin, omni_cpp blackbox.hpp, written by mcu_link beside a flight recording)
into tidy tables, and say how well the link and the logger kept up.

    & $py ros/tools/mcu_log.py C:/Users/ferna/robot_data/recordings/2026-12-02_101500.mcu.bin
    & $py ros/tools/mcu_log.py C:/Users/ferna/robot_data/recordings/2026-12-02_101500      (the recording's name)
    options: --out DIR (default <name>_mcu/ beside the file), --parquet (needs pandas + pyarrow), --report (no tables)

$py is the sim venv (C:/Users/ferna/.venvs/omni-robot-sim/Scripts/python.exe); no ROS needed. The bytes go through the
robot's own Python protocol (ros/src/omni_mcu/omni_mcu/protocol.py: the same COBS / CRC parser and clock map as
mcu_link's C++, which test_cores.py checks against it), so a table's t_host is what /mcu/state was stamped with (after the
clock map's first second: the pre-roll starts it afresh).

Tables (CSV, one row per message):
  state.csv  every STATE (200 Hz): t_rx (s, the host's receive time on the node's clock), t_mcu (s, the MCU's), t_host
             (t_mcu on the host's clock, the clock map's), then every protocol.State field (tuples as name_0..name_n)
  imu.csv    every IMU (100 Hz), the same times, quat_0..3 (w x y z), gyro_0..2, accel_0..2
  diag.csv   DIAG (10 Hz); info.csv INFO (10 Hz); time.csv TIME events
  sdlog.csv  the MCU's SD logger's status (1 Hz) and answers (protocol 12, Dec 2; its file is <name>.sd.bin: sd_log.py)
  cmd.csv    every CMD mcu_link wrote: t_tx (s, its send time), seq, then every protocol.Command field (t_host_ns is in
             the body; t_brake_us / t_tilt_us are MCU times)
  marks.csv  the logger's own records: link up / lost, the recording's start (after the pre-roll), fault stops, drops
  report.json  what's printed: rates, gaps, CRC errors, the logger's drops, bytes per second each way

File format, version 1 (little-endian):
  header  "OMNIMCU\\0" | u16 version | u16 header_len | u16 host protocol | u16 MCU protocol (0 unknown) | i64 t_ros_ns |
          i64 t_realtime_ns | i64 t_steady_ns | char[12] MCU build | u32 json_len | 8 reserved | json
  record  i64 t_host_ns | u8 dir (0 RX bytes from the MCU, 1 TX a frame to it, 2 EDGE a SYNC edge, 3 DROP u64 records +
          u64 bytes dropped so far, 4 MARK text) | 3 x u8 0 | u32 len | len bytes
  A restarted mcu_link appends a new header: each starts a segment (a fresh parser and clock map).
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import json
import math
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ros" / "src" / "omni_mcu"))

import binascii                          # noqa: E402

from omni_mcu import protocol as P      # noqa: E402


def crc16_fast(data: bytes) -> int:
    """protocol.crc16 (CRC-16/CCITT-FALSE) in C: binascii's CRC-CCITT from 0xFFFF. The bit loop would take a minute for
    five minutes of STATE; test_mcu_log.py checks the two agree."""
    return binascii.crc_hqx(bytes(data), 0xFFFF)


crc16_bitwise = P.crc16                  # the protocol's own (the tests compare)
P.crc16 = crc16_fast                     # HostLink.feed looks it up at each frame

MAGIC = b"OMNIMCU\0"
VERSION = 1
HEAD = struct.Struct("<8sHHHHqqq12sI8x")      # 64 bytes
REC = struct.Struct("<qB3xI")                 # 16 bytes
RX, TX, EDGE, DROP, MARK = 0, 1, 2, 3, 4
DIR_NAMES = {RX: "rx", TX: "tx", EDGE: "edge", DROP: "drop", MARK: "mark"}
NOMINAL_HZ = dict(state=200.0, imu=100.0, diag=10.0, info=10.0, cmd=100.0)
assert HEAD.size == 64 and REC.size == 16


# -- the file --------------------------------------------------------------------------------------------------------
def write_header(protocol_host=P.PROTOCOL_VERSION, protocol_mcu=0, t_ros_ns=0, t_real_ns=0, t_steady_ns=0, build="",
                 meta=None) -> bytes:
    """A header as mcu_link writes it (the tests build synthetic files with it)."""
    js = json.dumps(meta or {}).encode()
    return HEAD.pack(MAGIC, VERSION, HEAD.size + len(js), protocol_host, protocol_mcu, t_ros_ns, t_real_ns, t_steady_ns,
                     build.encode()[:12], len(js)) + js


def write_record(t_ns: int, direction: int, data: bytes = b"") -> bytes:
    return REC.pack(t_ns, direction, len(data)) + data


def read_segments(data: bytes) -> list:
    """[(header dict, [(t_ns, dir, bytes), ...]), ...]: one segment per header (an mcu_link start)."""
    segs, i, n = [], 0, len(data)
    while i < n:
        if data[i:i + 8] == MAGIC:
            if i + HEAD.size > n:
                break
            magic, ver, hlen, ph, pm, tr, tre, tst, build, jl = HEAD.unpack_from(data, i)
            if ver != VERSION:
                raise ValueError(f"black box version {ver} at byte {i}; this reader knows {VERSION}")
            js = data[i + HEAD.size:i + HEAD.size + jl]
            try:
                meta = json.loads(js.decode() or "{}")
            except ValueError:
                meta = {"raw": js.decode(errors="replace")}
            segs.append((dict(offset=i, version=ver, protocol_host=ph, protocol_mcu=pm, t_ros_ns=tr, t_realtime_ns=tre,
                              t_steady_ns=tst, build=build.split(b"\0", 1)[0].decode(errors="replace"), meta=meta), []))
            i += hlen
            continue
        if not segs:
            raise ValueError("not a black box file (no OMNIMCU header)")
        if i + REC.size > n:
            segs[-1][0]["truncated"] = n - i          # a recording cut mid-record (power, a crash): the rest is fine
            break
        t, d, ln = REC.unpack_from(data, i)
        if i + REC.size + ln > n:
            segs[-1][0]["truncated"] = n - i
            break
        segs[-1][1].append((t, d, data[i + REC.size:i + REC.size + ln]))
        i += REC.size + ln
    return segs


# -- decoding --------------------------------------------------------------------------------------------------------
def flat(obj, skip=("t_host",)) -> dict:
    out = {}
    for f in dataclasses.fields(obj):
        if f.name in skip:
            continue
        v = getattr(obj, f.name)
        if isinstance(v, tuple):
            for k, x in enumerate(v):
                out[f"{f.name}_{k}"] = x
        else:
            out[f.name] = v
    return out


def parse_cmd(frame: bytes):
    """A TX record (one framed CMD) -> (seq, Command fields) or None."""
    enc = frame[:-1] if frame.endswith(b"\0") else frame
    raw = P.cobs_decode(enc)
    if raw is None or len(raw) < 4 or P.crc16(raw[:-2]) != (raw[-2] | raw[-1] << 8) or raw[0] != P.MSG_CMD:
        return None
    body = raw[2:-2]
    if len(body) != P.CMD_FMT.size:
        return None
    v = P.CMD_FMT.unpack(body)
    names = ["t_host_ns", "req_mode", "profile", "drive_mode", "flags", "a", "b", "c", "v_end", "a_cap", "speed_cap",
             "t_brake_us", "coast_s", "a_brake", "tilt", "t_tilt_us", "tilt_after", "fly_rpm", "fire_seq", "protocol"]
    return raw[1], dict(zip(names, v))


class SegmentDecoder:
    """One mcu_link run: its own frame parser and clock map, as the node had."""

    def __init__(self, tables: dict, counts: dict):
        self.link = P.HostLink()
        self.tables, self.counts = tables, counts

    def rx(self, t_ns: int, data: bytes):
        t_rx = t_ns * 1e-9
        for m in self.link.feed(data, t_ns):
            if isinstance(m, P.LogData):                # an SD log transfer's chunk (mcu_link pauses the box for them)
                self.counts["sd_chunks"] = self.counts.get("sd_chunks", 0) + 1
                continue
            kind = {P.State: "state", P.Imu: "imu", P.Info: "info", P.Diag: "diag", P.TimeEvent: "time",
                    P.LogInfo: "sdlog"}[type(m)]
            row = dict(t_rx=t_rx, t_mcu=m.t_mcu_us * 1e-6, t_host=m.t_host)
            row.update(flat(m))
            self.tables[kind].append(row)

    def tx(self, t_ns: int, data: bytes):
        c = parse_cmd(data)
        if c is None:
            self.counts["tx_bad"] += 1
            return
        seq, f = c
        self.tables["cmd"].append(dict(t_tx=t_ns * 1e-9, seq=seq, **f))


def decode(data: bytes) -> tuple:
    """(tables {name: [row dict]}, report dict) for a whole file."""
    tables = {k: [] for k in ("state", "imu", "info", "diag", "time", "cmd", "marks", "sdlog")}
    counts = dict(tx_bad=0, crc_errors=0, frames=0)
    segs = read_segments(data)
    bytes_dir = {RX: 0, TX: 0}
    t_first = t_last = None
    drops = dict(records=0, bytes=0)
    for head, recs in segs:
        dec = SegmentDecoder(tables, counts)
        base = None                                     # the drop totals at the segment's start
        for t, d, b in recs:
            if d in (RX, TX):
                bytes_dir[d] += len(b)
                t_first = t if t_first is None else min(t_first, t)
                t_last = t if t_last is None else max(t_last, t)
            if d == RX:
                dec.rx(t, b)
            elif d == TX:
                dec.tx(t, b)
            elif d == EDGE:
                dec.link.add_sync_edge(t)
            elif d == DROP and len(b) == 16:
                rec_n, byt = struct.unpack("<QQ", b)
                if base is None:
                    base = (rec_n, byt)
                else:
                    tables["marks"].append(dict(t=t * 1e-9, kind="drop", text=f"{rec_n - base[0]} records dropped so far"))
                drops["records"] = max(drops["records"], rec_n - base[0])
                drops["bytes"] = max(drops["bytes"], byt - base[1])
            elif d == MARK:
                tables["marks"].append(dict(t=t * 1e-9, kind="mark", text=b.decode(errors="replace")))
        counts["crc_errors"] += dec.link.stats.errors
        counts["frames"] += dec.link.stats.frames
    return tables, report(tables, segs, counts, bytes_dir, drops, t_first, t_last)


def stream_stats(times: list, nominal_hz: float) -> dict:
    """Rate and gaps of one stream from its own clock (the MCU's for what it sent, the host's for CMDs)."""
    n = len(times)
    if n < 2:
        return dict(n=n)
    dts = [b - a for a, b in zip(times, times[1:])]
    span = times[-1] - times[0]
    period = 1.0 / nominal_hz
    late = [x for x in dts if x > 2.5 * period]
    dts_s = sorted(dts)
    return dict(n=n, span_s=round(span, 3), hz=round((n - 1) / span, 2) if span > 0 else None,
                nominal_hz=nominal_hz, missing=max(0, round(span * nominal_hz) + 1 - n),
                gaps=len(late), max_gap_ms=round(max(dts) * 1e3, 2), p99_ms=round(dts_s[int(0.99 * (n - 2))] * 1e3, 2),
                back=sum(1 for x in dts if x < 0))


def report(tables, segs, counts, bytes_dir, drops, t_first, t_last) -> dict:
    span = (t_last - t_first) * 1e-9 if t_first is not None and t_last > t_first else 0.0
    rep = dict(segments=[{k: v for k, v in h.items()} for h, _ in segs], span_s=round(span, 3),
               rx_bytes=bytes_dir[RX], tx_bytes=bytes_dir[TX],
               rx_kB_s=round(bytes_dir[RX] / span / 1e3, 2) if span else None,
               tx_kB_s=round(bytes_dir[TX] / span / 1e3, 2) if span else None,
               frames=counts["frames"], crc_errors=counts["crc_errors"], tx_unreadable=counts["tx_bad"],
               logger_dropped_records=drops["records"], logger_dropped_bytes=drops["bytes"], streams={})
    for k in ("state", "imu", "diag", "info"):
        rep["streams"][k] = stream_stats([r["t_mcu"] for r in tables[k]], NOMINAL_HZ[k])
        rx = [r["t_rx"] for r in tables[k]]
        if len(rx) > 1:
            rep["streams"][k]["rx_max_gap_ms"] = round(max(b - a for a, b in zip(rx, rx[1:])) * 1e3, 2)
    rep["streams"]["cmd"] = stream_stats([r["t_tx"] for r in tables["cmd"]], NOMINAL_HZ["cmd"])
    lat = [r["t_rx"] - r["t_host"] for r in tables["state"] if not math.isnan(r["t_host"])]
    if lat:
        lat.sort()
        rep["state_rx_after_mapped_ms"] = dict(median=round(lat[len(lat) // 2] * 1e3, 3),
                                               p99=round(lat[int(0.99 * (len(lat) - 1))] * 1e3, 3))
    return rep


# -- output ----------------------------------------------------------------------------------------------------------
def write_tables(tables: dict, out: Path, parquet: bool = False) -> list:
    out.mkdir(parents=True, exist_ok=True)
    written = []
    for name, rows in tables.items():
        if not rows:
            continue
        cols = list(rows[0].keys())
        for r in rows[1:]:
            for k in r:
                if k not in cols:
                    cols.append(k)
        if parquet:
            import pandas as pd          # noqa: PLC0415  (optional)
            p = out / f"{name}.parquet"
            pd.DataFrame(rows, columns=cols).to_parquet(p)
        else:
            p = out / f"{name}.csv"
            with open(p, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=cols)
                w.writeheader()
                w.writerows(rows)
        written.append(p)
    return written


def find_file(arg: str) -> Path:
    p = Path(arg)
    if p.is_file():
        return p
    for c in (p.with_name(p.name + ".mcu.bin"), p.parent / (p.name.rstrip("/\\") + ".mcu.bin")):
        if c.is_file():
            return c
    raise SystemExit(f"no black box at {arg} (expected NAME.mcu.bin beside the recording)")


def print_report(rep: dict, path: Path):
    print(f"{path}: {rep['span_s']} s, {len(rep['segments'])} segment(s)")
    for s in rep["segments"]:
        print(f"  mcu_link start: protocol host {s['protocol_host']} MCU {s['protocol_mcu'] or '?'}, build "
              f"{s['build'] or '?'}, {s['meta'].get('why', '')}" + (f"; TRUNCATED {s['truncated']} B" if s.get("truncated") else ""))
    print(f"  bytes: from the MCU {rep['rx_kB_s']} kB/s, to it {rep['tx_kB_s']} kB/s; frames {rep['frames']}, "
          f"CRC/framing errors {rep['crc_errors']}; the logger dropped {rep['logger_dropped_records']} records")
    for k, s in rep["streams"].items():
        if s.get("n", 0) < 2:
            print(f"  {k:6s} {s.get('n', 0)} messages")
            continue
        print(f"  {k:6s} {s['n']:7d} msgs  {s['hz']:7.2f} Hz of {s['nominal_hz']:g}  missing {s['missing']:5d}  "
              f"gaps>2.5T {s['gaps']:4d}  max gap {s['max_gap_ms']:7.2f} ms  p99 {s['p99_ms']:6.2f} ms"
              + (f"  (host side max {s['rx_max_gap_ms']} ms)" if "rx_max_gap_ms" in s else ""))
    if "state_rx_after_mapped_ms" in rep:
        m = rep["state_rx_after_mapped_ms"]
        print(f"  STATE received after its mapped time: median {m['median']} ms, p99 {m['p99']} ms")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("file", help="NAME.mcu.bin, or the recording's NAME / folder")
    ap.add_argument("--out", help="where the tables go (default NAME_mcu/ beside the file)")
    ap.add_argument("--parquet", action="store_true", help="parquet instead of CSV (pandas + pyarrow)")
    ap.add_argument("--report", action="store_true", help="the report only, no tables")
    a = ap.parse_args(argv)
    path = find_file(a.file)
    tables, rep = decode(path.read_bytes())
    print_report(rep, path)
    if not a.report:
        out = Path(a.out) if a.out else path.with_name(path.name[:-len(".mcu.bin")] + "_mcu"
                                                       if path.name.endswith(".mcu.bin") else path.stem + "_mcu")
        files = write_tables(tables, out, a.parquet)
        (out / "report.json").write_text(json.dumps(rep, indent=1, default=str))
        print(f"  tables: {out} ({', '.join(f.name for f in files)}, report.json)")
    return rep


if __name__ == "__main__":
    main()
