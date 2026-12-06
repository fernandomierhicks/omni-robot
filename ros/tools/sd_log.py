"""Read the MCU's SD flight log (<name>.sd.bin: the Teensy's own recording on its microSD card, firmware/lib/omni_fw/
sd_log.h, pulled over USB by mcu_link beside a flight recording) into tidy tables, and say how well the logger kept up.

    & $py ros/tools/sd_log.py C:/Users/ferna/robot_data/recordings/2026-12-03_101500.sd.bin
    & $py ros/tools/sd_log.py C:/Users/ferna/robot_data/recordings/2026-12-03_101500      (the recording's name)
    options: --out DIR (default <name>_sd/ beside the file), --report (no tables)

$py is the sim venv; no ROS needed. Unlike the black box (mcu_log.py: the bytes the robot computer received over USB),
this is written on the Teensy, at full rate, through USB drops, on the MCU's own clock (times in s since its boot).

Tables (CSV):
  motor.csv  every drive motor status frame as received (the AK40-10s' 500 Hz broadcast): t, wheel (0-3, the firmware's
             order FL RL RR FR), id, pos_deg (the motor's, as sent: 0.1 deg steps, wrapping at +/-3276.8 deg), angle
             (rad, the wheel's, unwrapped, signed as the wheel turns), vel (rad/s at the wheel), cur (A, signed like the
             wheel), temp_c (the driver board's), err
  accel.csv  every BNO085 accelerometer report (~280 Hz delivered since Dec 3): t, ax, ay, az (imu_link, m/s^2 with gravity)
  gyro.csv   every calibrated gyro report (100 Hz since Dec 3): t, gx, gy, gz (rad/s)
  rv.csv     every game rotation vector (100 Hz): t, qw, qx, qy, qz
  tick.csv   every 1 ms tick: the commanded wheel speeds c0..c3 (rad/s), the controller's v_cmd_x/y, w_cmd, a_cap,
             speed_cap, faults, flags (and each flag as a column), mode, drive_mode, profile, phase, cmd_age_ms, gap_us
             (since the tick before), loop_us (the board's loop work)
  cmd.csv    every CMD the firmware accepted (its receive time, then every protocol.Command field)
  rc.csv     the RC receiver at 100 Hz: ok, direct, ch1..ch8 (-1..1)
  odom.csv   the firmware's odometry and the pack with each STATE (200 Hz)
  can.csv    other CAN frames (not a known motor's status), raw
  events.csv link up / lost, fault stop / clear (its cause and the motors' codes), mode changes, the sync records
  state.csv / imu.csv   the same in mcu_log.py's columns, so simulation/v12 as built's replay.py and order_track.py read
             an SD log as they read the black box: state at 200 Hz (t_mcu, wheel_vel_k, wheel_cmd_k, wheel_cur_k,
             wheel_pos_k (the unwrapped angle), slip, mode, rc_direct, vx, vy, wz, ...) and imu at the accelerometer's
             500 Hz (t_mcu, accel_k, gyro_k and quat_k the nearest reports)
  report.json  what's printed: span, record rates, drops, the logger's stalls, the CRC check, the loop's timing

File format, version 1 (little-endian, packed; sd_log.h is the source):
  record   u8 type | u8 len | u32 t_us (the MCU clock's low 32 bits) | len bytes
  START 0x01 (first)  8s magic "OMNISD" | u16 format | u16 protocol | 12s build | u64 t_us | u32 reset_cause |
           u32 session | u16 index | u8 n_wheels | u8 damiao | 4B wheel ids | 4b wheel signs | f ak_gear, ak_pole_pairs,
           ak_kt, wheel_radius | u32 erased_bytes | u32 ring_bytes
  END 0x02 (last)     u32 records, dropped, dropped_bytes, bytes (before it), crc32 (zlib's, of those bytes), ring_peak,
           stall_max_us
  SYNC 0x03 (1 Hz)    u64 t_us | u32 session | u32 records | u32 dropped
  EVENT 0x04          u8 kind (1 link up, 2 link lost, 3 fault stop, 4 fault clear, 5 mode) | u8 a | u16 b | u32 c
  TICK 0x10           4f wheel_cmd | 2f v_cmd | f w_cmd | f a_cap | f speed_cap | u16 faults | u16 flags | u8 mode,
           drive_mode, profile, phase | u16 cmd_age_ms | u16 gap_us | u16 loop_us | u16 0
  CAN_RX 0x11         u32 id (bit 31 extended) | u8 len | 8s data        CMD 0x12  CmdBody (protocol.py CMD_FMT)
  RC 0x13             u8 ok | u8 direct | 8h channels x 1000             ODOM 0x14  10f x y yaw vx vy wz slip roll pitch v_bus
  ACCEL 0x20 / GYRO 0x21  3f        RV 0x22  4f w x y z        FORK_ACCEL 0x28  u8 wheel | 3x | 3f (reserved)
  A file a reset cut has no END: its records are good up to where they stop (a record that doesn't parse, or a SYNC of
  another session: the old contents of the preallocated space).
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import sys
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ros" / "src" / "omni_mcu"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from omni_mcu import protocol as P      # noqa: E402

MAGIC = b"OMNISD\0\0"
FORMAT = 1
HEAD = struct.Struct("<BBI")
LR_START, LR_END, LR_SYNC, LR_EVENT = 0x01, 0x02, 0x03, 0x04
LR_TICK, LR_CAN_RX, LR_CMD, LR_RC, LR_ODOM = 0x10, 0x11, 0x12, 0x13, 0x14
LR_ACCEL, LR_GYRO, LR_RV, LR_FORK_ACCEL = 0x20, 0x21, 0x22, 0x28
START = struct.Struct("<8sHH12sQIIHBB4B4b4fII")
END = struct.Struct("<7I")
SYNC = struct.Struct("<QIII")
EVENT = struct.Struct("<BBHI")
TICK = struct.Struct("<4f2f3f2H4B4H")
CAN = struct.Struct("<IB8s")
RC = struct.Struct("<BB8h")
ODOM = struct.Struct("<10f")
VEC3 = struct.Struct("<3f")
QUAT = struct.Struct("<4f")
FORK = struct.Struct("<B3x3f")
SIZES = {LR_START: START.size, LR_END: END.size, LR_SYNC: SYNC.size, LR_EVENT: EVENT.size, LR_TICK: TICK.size,
         LR_CAN_RX: CAN.size, LR_CMD: P.CMD_FMT.size, LR_RC: RC.size, LR_ODOM: ODOM.size, LR_ACCEL: VEC3.size,
         LR_GYRO: VEC3.size, LR_RV: QUAT.size, LR_FORK_ACCEL: FORK.size}
assert (START.size, END.size, SYNC.size, EVENT.size, TICK.size, CAN.size, RC.size, ODOM.size) == \
    (76, 28, 20, 8, 52, 13, 18, 40), "sd_log.h changed"
NAMES = {LR_START: "start", LR_END: "end", LR_SYNC: "sync", LR_EVENT: "event", LR_TICK: "tick", LR_CAN_RX: "can",
         LR_CMD: "cmd", LR_RC: "rc", LR_ODOM: "odom", LR_ACCEL: "accel", LR_GYRO: "gyro", LR_RV: "rv",
         LR_FORK_ACCEL: "fork"}
EVENT_NAMES = {1: "link up", 2: "link lost", 3: "fault stop", 4: "fault clear", 5: "mode"}
TICK_FLAGS = ("link_ok", "have_cmd", "rc_ok", "rc_raw", "wheel_test", "ramp_out", "fault_stop", "enabled", "bumper",
              "estop", "quiet", "blocked")
CMD_NAMES = ("t_host_ns", "req_mode", "profile", "drive_mode", "flags", "a", "b", "c", "v_end", "a_cap", "speed_cap",
             "t_brake_us", "coast_s", "a_brake", "tilt", "t_tilt_us", "tilt_after", "fly_rpm", "fire_seq", "protocol")
ODOM_NAMES = ("x", "y", "yaw", "vx", "vy", "wz", "slip", "roll", "pitch", "v_bus")
AK_STATUS = 0x29
AK_WRAP_DEG = 3276.8                       # the status position's half span (ak_motor.h AK_POS_WRAP_DEG)
NOMINAL_HZ = dict(tick=1000.0, accel=281.0, gyro=100.0, rv=100.0,   # (Dec 3: what the BNO085 delivers, firmware Bno085)
                   odom=200.0, rc=100.0, cmd=100.0)


def unwrap32(t32: int, ref: int) -> int:
    """A 32-bit MCU time as the 64-bit one nearest ref."""
    d = ((t32 - (ref & 0xFFFFFFFF) + (1 << 31)) & 0xFFFFFFFF) - (1 << 31)
    return ref + d


def read_records(data: bytes) -> tuple:
    """(start dict, [(type, t_us 64-bit, payload, offset), ...], info dict). The records up to the file's end, its END,
    or the first that isn't this recording's (info["stopped"] says why)."""
    if len(data) < HEAD.size + START.size:
        raise ValueError("too short for an SD log")
    typ, ln, _ = HEAD.unpack_from(data, 0)
    if typ != LR_START or ln != START.size or data[HEAD.size:HEAD.size + 8] != MAGIC:
        raise ValueError("not an SD flight log (no OMNISD start record)")
    v = START.unpack_from(data, HEAD.size)
    if v[1] != FORMAT:
        raise ValueError(f"SD log format {v[1]}; this reader knows {FORMAT}")
    start = dict(format=v[1], protocol=v[2], build=v[3].split(b"\0", 1)[0].decode(errors="replace"), t_us=v[4],
                 reset_cause=v[5], reset_text=P.reset_text(v[5]), session=v[6], index=v[7], n_wheels=v[8],
                 damiao=v[9], wheel_id=list(v[10:14]), wheel_dir=list(v[14:18]), ak_gear=v[18], ak_pole_pairs=v[19],
                 ak_kt=v[20], wheel_radius=v[21], erased_bytes=v[22], ring_bytes=v[23])
    recs, i, n, ref = [], 0, len(data), start["t_us"]
    info = dict(stopped="end of file", end=None, bytes=n)
    while i < n:
        if i + HEAD.size > n:
            info["stopped"] = f"cut mid-record at byte {i}"
            break
        typ, ln, t32 = HEAD.unpack_from(data, i)
        if SIZES.get(typ) != ln:
            info["stopped"] = f"no record at byte {i} (type 0x{typ:02x}, len {ln}): the end of this recording's data"
            break
        if i + HEAD.size + ln > n:
            info["stopped"] = f"cut mid-record at byte {i}"
            break
        payload = data[i + HEAD.size:i + HEAD.size + ln]
        if typ == LR_SYNC:
            t64, sess, _, _ = SYNC.unpack(payload)
            if sess != start["session"]:
                info["stopped"] = f"another recording's data from byte {i} (session {sess:08x})"
                break
            ref = t64
        elif typ == LR_START and i:
            info["stopped"] = f"another start record at byte {i}"
            break
        t = unwrap32(t32, ref)
        if typ in (LR_TICK, LR_SYNC):          # the tick's own time moves the reference (events may be a bit earlier)
            ref = t
        recs.append((typ, t, payload, i))
        i += HEAD.size + ln
        if typ == LR_END:
            e = END.unpack(payload)
            crc = zlib.crc32(data[:recs[-1][3]]) & 0xFFFFFFFF
            info["end"] = dict(records=e[0], dropped=e[1], dropped_bytes=e[2], bytes=e[3], crc32=e[4], ring_peak=e[5],
                               stall_max_us=e[6], crc_ok=crc == e[4] and e[3] == recs[-1][3])
            info["stopped"] = "its END record"
            if i < n:
                info["after_end"] = n - i
            break
    info["bytes_read"] = i
    return start, recs, info


def ak_status(can_id: int, data: bytes):
    """A CubeMars servo-mode status frame (ak_motor.cpp ak_decode_status): (id, pos_deg, erpm, current, temp, err)."""
    if not (can_id & 0x80000000) or ((can_id >> 8) & 0xFF) != AK_STATUS or ((can_id & 0x7FFFFFFF) >> 16):
        return None
    p, s, c = struct.unpack(">hhh", data[:6])
    return can_id & 0xFF, 0.1 * p, 10.0 * s, 0.01 * c, struct.unpack("b", data[6:7])[0], data[7]


def decode(data: bytes) -> tuple:
    """(tables {name: [row dict]}, report dict) for a whole file."""
    start, recs, info = read_records(data)
    T = {k: [] for k in ("motor", "accel", "gyro", "rv", "tick", "cmd", "rc", "odom", "can", "events")}
    ids = {wid: k for k, wid in enumerate(start["wheel_id"][:start["n_wheels"]])}
    sign = start["wheel_dir"]
    k_vel = 1.0 / (9.5492966 * start["ak_gear"] * start["ak_pole_pairs"]) if start["ak_gear"] else 0.0
    last_deg, turns = {}, {}
    counts = {}
    for typ, t_us, p, _ in recs:
        counts[typ] = counts.get(typ, 0) + 1
        t = t_us * 1e-6
        if typ == LR_CAN_RX:
            cid, ln, d = CAN.unpack(p)
            st = ak_status(cid, d) if ln == 8 and not start["damiao"] else None
            if st is not None and st[0] in ids:
                w = ids[st[0]]
                deg = st[1]
                if w in last_deg:                  # unwrap the int16 position (+/-3276.8 deg)
                    jump = deg - last_deg[w]
                    if jump > AK_WRAP_DEG:
                        turns[w] -= 1
                    elif jump < -AK_WRAP_DEG:
                        turns[w] += 1
                else:
                    turns[w] = 0
                last_deg[w] = deg
                s = sign[w]
                T["motor"].append(dict(t=t, wheel=w, id=st[0], pos_deg=round(deg, 1),
                                       angle=s * math.radians(deg + turns[w] * 2 * AK_WRAP_DEG),
                                       vel=s * st[2] * k_vel, cur=round(s * st[3], 2), temp_c=st[4], err=st[5]))
            else:
                T["can"].append(dict(t=t, id=cid & 0x7FFFFFFF, ext=int(bool(cid & 0x80000000)), len=ln,
                                     data=d[:ln].hex()))
        elif typ == LR_ACCEL:
            T["accel"].append(dict(zip(("t", "ax", "ay", "az"), (t, *VEC3.unpack(p)))))
        elif typ == LR_GYRO:
            T["gyro"].append(dict(zip(("t", "gx", "gy", "gz"), (t, *VEC3.unpack(p)))))
        elif typ == LR_RV:
            T["rv"].append(dict(zip(("t", "qw", "qx", "qy", "qz"), (t, *QUAT.unpack(p)))))
        elif typ == LR_TICK:
            v = TICK.unpack(p)
            row = dict(t=t, c0=v[0], c1=v[1], c2=v[2], c3=v[3], v_cmd_x=v[4], v_cmd_y=v[5], w_cmd=v[6], a_cap=v[7],
                       speed_cap=v[8], faults=v[9], flags=v[10], mode=v[11], drive_mode=v[12], profile=v[13],
                       phase=v[14], cmd_age_ms=v[15], gap_us=v[16], loop_us=v[17])
            for b, name in enumerate(TICK_FLAGS):
                row[name] = (v[10] >> b) & 1
            T["tick"].append(row)
        elif typ == LR_CMD:
            T["cmd"].append(dict(t=t, **dict(zip(CMD_NAMES, P.CMD_FMT.unpack(p)))))
        elif typ == LR_RC:
            v = RC.unpack(p)
            T["rc"].append(dict(t=t, ok=v[0], direct=v[1], **{f"ch{k + 1}": v[2 + k] / 1000.0 for k in range(8)}))
        elif typ == LR_ODOM:
            T["odom"].append(dict(t=t, **dict(zip(ODOM_NAMES, ODOM.unpack(p)))))
        elif typ == LR_EVENT:
            kind, a, b, c = EVENT.unpack(p)
            text = EVENT_NAMES.get(kind, str(kind))
            if kind == 5:
                text += f" {P.MODES.get(b, b)} -> {P.MODES.get(a, a)}"
            elif kind == 3:
                text += f": {', '.join(n for bit, n in P.FAULTS.items() if b & bit)}; motor codes {list(c.to_bytes(4, 'little'))}"
            T["events"].append(dict(t=t, kind=EVENT_NAMES.get(kind, str(kind)), text=text, a=a, b=b, c=c))
        elif typ == LR_SYNC:
            t64, _, nrec, ndrop = SYNC.unpack(p)
            T["events"].append(dict(t=t, kind="sync", text=f"{nrec} records, {ndrop} dropped so far", a=0, b=0,
                                    c=ndrop))
    T["state"], T["imu"] = compat_tables(T)
    return T, report(start, recs, info, T, counts)


def compat_tables(T: dict) -> tuple:
    """state.csv / imu.csv in mcu_log.py's columns (v12's replay.py and order_track.py): state on the odometry's 200 Hz
    with each wheel's latest motor frame and the latest tick; imu on the accelerometer's 500 Hz with the nearest gyro and
    rotation vector."""
    state = []
    motors = T["motor"]
    ticks = T["tick"]
    im, it = 0, 0
    last = {}
    tick = None
    for o in T["odom"]:
        while im < len(motors) and motors[im]["t"] <= o["t"]:
            last[motors[im]["wheel"]] = motors[im]
            im += 1
        while it < len(ticks) and ticks[it]["t"] <= o["t"]:
            tick = ticks[it]
            it += 1
        if tick is None or len(last) < 4:
            continue
        row = dict(t_mcu=o["t"], mode=tick["mode"], drive_mode=tick["drive_mode"],
                   rc_direct=2 if tick["rc_raw"] else (1 if tick["mode"] == 3 else 0), faults=tick["faults"])
        row.update({k: o[k] for k in ODOM_NAMES})
        row.update({"v_cmd_x": tick["v_cmd_x"], "v_cmd_y": tick["v_cmd_y"], "w_cmd": tick["w_cmd"]})
        for k in range(4):
            row[f"wheel_cmd_{k}"] = tick[f"c{k}"]
            row[f"wheel_vel_{k}"] = last[k]["vel"]
            row[f"wheel_cur_{k}"] = last[k]["cur"]
            row[f"wheel_pos_{k}"] = last[k]["angle"]
        state.append(row)
    imu = []
    gy, rv = T["gyro"], T["rv"]
    ig = ir = 0
    for a in T["accel"]:
        while ig + 1 < len(gy) and abs(gy[ig + 1]["t"] - a["t"]) <= abs(gy[ig]["t"] - a["t"]):
            ig += 1
        while ir + 1 < len(rv) and rv[ir + 1]["t"] <= a["t"]:
            ir += 1
        if not gy or not rv:
            break
        g, q = gy[ig], rv[ir]
        imu.append(dict(t_mcu=a["t"], quat_0=q["qw"], quat_1=q["qx"], quat_2=q["qy"], quat_3=q["qz"],
                        gyro_0=g["gx"], gyro_1=g["gy"], gyro_2=g["gz"], accel_0=a["ax"], accel_1=a["ay"],
                        accel_2=a["az"]))
    return state, imu


def stream_stats(times: list, nominal_hz: float) -> dict:
    n = len(times)
    if n < 2:
        return dict(n=n)
    dts = sorted(b - a for a, b in zip(times, times[1:]))
    span = times[-1] - times[0]
    return dict(n=n, hz=round((n - 1) / span, 2) if span > 0 else None, nominal_hz=nominal_hz,
                max_gap_ms=round(dts[-1] * 1e3, 2), p99_ms=round(dts[int(0.99 * (len(dts) - 1))] * 1e3, 3),
                gaps=sum(1 for x in dts if x > 2.5 / nominal_hz))


def report(start, recs, info, T, counts) -> dict:
    span = (recs[-1][1] - recs[0][1]) * 1e-6 if len(recs) > 1 else 0.0
    rep = dict(start={k: v for k, v in start.items()}, stopped=info["stopped"], end=info["end"],
               bytes=info["bytes"], bytes_read=info["bytes_read"], span_s=round(span, 3), records=len(recs),
               kB_s=round(info["bytes_read"] / span / 1e3, 1) if span else None,
               counts={NAMES.get(k, hex(k)): v for k, v in sorted(counts.items())}, streams={})
    for k in ("tick", "accel", "gyro", "rv", "odom", "rc", "cmd"):
        rep["streams"][k] = stream_stats([r["t"] for r in T[k]], NOMINAL_HZ[k])
    for w in range(start["n_wheels"]):
        rep["streams"][f"motor{w}"] = stream_stats([r["t"] for r in T["motor"] if r["wheel"] == w], 500.0)
    if T["tick"]:
        gaps = sorted(r["gap_us"] for r in T["tick"] if not r["blocked"])
        loops = sorted(r["loop_us"] for r in T["tick"] if r["loop_us"])
        rep["loop"] = dict(gap_us_p50=gaps[len(gaps) // 2] if gaps else None,
                           gap_us_p99=gaps[int(0.99 * (len(gaps) - 1))] if gaps else None,
                           gap_us_max=gaps[-1] if gaps else None,
                           late_ticks=sum(1 for g in gaps if g > 1500),
                           loop_us_p50=loops[len(loops) // 2] if loops else None,
                           loop_us_max=loops[-1] if loops else None)
    return rep


def write_tables(tables: dict, out: Path) -> list:
    import csv
    out.mkdir(parents=True, exist_ok=True)
    written = []
    for name, rows in tables.items():
        if not rows:
            continue
        p = out / f"{name}.csv"
        with open(p, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        written.append(p)
    return written


def find_file(arg: str) -> Path:
    p = Path(arg)
    if p.is_file():
        return p
    for c in (p.with_name(p.name + ".sd.bin"), p.parent / (p.name.rstrip("/\\") + ".sd.bin")):
        if c.is_file():
            return c
    raise SystemExit(f"no SD log at {arg} (expected NAME.sd.bin beside the recording)")


def print_report(rep: dict, path: Path):
    s = rep["start"]
    print(f"{path}: LOG{s['index']:04d}, {rep['span_s']} s, {rep['records']} records, {rep['kB_s']} kB/s; firmware "
          f"{s['build']} (protocol {s['protocol']}); the MCU last reset: {s['reset_text'] or '?'}")
    e = rep["end"]
    if e:
        print(f"  ends properly: CRC {'OK' if e['crc_ok'] else 'BAD'}; dropped {e['dropped']} records "
              f"({e['dropped_bytes']} B); ring peak {e['ring_peak'] / 1024:.1f} of {s['ring_bytes'] / 1024:.0f} kB; "
              f"the card's longest stall {e['stall_max_us'] / 1000:.1f} ms")
    else:
        print(f"  no END record (a reset or power loss cut it): stopped at {rep['stopped']}")
    for k, st in rep["streams"].items():
        if st.get("n", 0) < 2:
            print(f"  {k:7s} {st.get('n', 0)} records")
            continue
        print(f"  {k:7s} {st['n']:8d}  {st['hz']:8.2f} Hz of {st['nominal_hz']:g}  max gap {st['max_gap_ms']:7.2f} ms  "
              f"p99 {st['p99_ms']:6.3f} ms  gaps>2.5T {st['gaps']}")
    if "loop" in rep:
        L = rep["loop"]
        print(f"  the 1 kHz tick: gap p50 {L['gap_us_p50']} us, p99 {L['gap_us_p99']} us, max {L['gap_us_max']} us, "
              f"late (>1.5 ms) {L['late_ticks']}; loop work p50 {L['loop_us_p50']} us, max {L['loop_us_max']} us")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("file", help="NAME.sd.bin, or the recording's NAME")
    ap.add_argument("--out", help="where the tables go (default NAME_sd/ beside the file)")
    ap.add_argument("--report", action="store_true", help="the report only, no tables")
    a = ap.parse_args(argv)
    path = find_file(a.file)
    tables, rep = decode(path.read_bytes())
    print_report(rep, path)
    if not a.report:
        stem = path.name[:-len(".sd.bin")] if path.name.endswith(".sd.bin") else path.stem
        out = Path(a.out) if a.out else path.with_name(stem + "_sd")
        files = write_tables(tables, out)
        (out / "report.json").write_text(json.dumps(rep, indent=1, default=str))
        print(f"  tables: {out} ({', '.join(f.name for f in files)}, report.json)")
    return rep


if __name__ == "__main__":
    main()
