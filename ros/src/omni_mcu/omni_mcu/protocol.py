"""The robot computer side of the robot computer <-> MCU link (design.md 5, 30). Mirror of firmware/lib/omni_fw/protocol.h; no ROS here,
so the sim's in-process harness and the link node share it. test_v11.py checks it against the firmware's C++ through
the SIL library.

Frame:   COBS( type | seq | body | crc16 ) 0x00      crc16 = CRC-16/CCITT-FALSE over type | seq | body, little-endian
  CMD   0x01  host -> MCU (100 Hz; also the heartbeat)
  STATE 0x81  MCU -> host (200 Hz)
  IMU   0x82  MCU -> host (every BNO085 sample, 100 Hz; protocol 4: stamped with the sample's own time)
  INFO  0x83  MCU -> host (10 Hz): protocol version, firmware build id, the RC receiver
  TIME  0x84  MCU -> host (protocol 4): an edge of a time reference: the 1 Hz sync pulse, a camera trigger, the
              left camera's measured exposure (design.md 10)
  LOG_CMD 0x02 / LOG_INFO 0x86 / LOG_DATA 0x87 (protocol 12, Dec 2): the SD flight logger on the MCU (sd_log.h): the
              host starts / stops it, lists, GETs a file as LOG_CHUNK-byte chunks (ACKing what it holds), deletes

Time: the MCU stamps everything with its own clock (microseconds since boot), where it happened. TimeSync
(clock_sync.ClockSync) maps it onto the host's clock: a line t_host = a t_mcu + b from the sync pulses the robot computer
also stamps on a GPIO (HostLink.add_sync_edge), else from the CMD / STATE echo (NTP-style: the fastest exchange of
each second).
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass, fields

from omni_mcu.clock_sync import ClockSync

MSG_CMD, MSG_STATE, MSG_IMU, MSG_INFO, MSG_TIME, MSG_DIAG = 0x01, 0x81, 0x82, 0x83, 0x84, 0x85
MSG_LOG_CMD, MSG_LOG_INFO, MSG_LOG_DATA = 0x02, 0x86, 0x87          # protocol 12: the SD flight logger
TE_SYNC, TE_CAM_TRIGGER, TE_CAM_STROBE = 1, 2, 3
TIME_KINDS = {TE_SYNC: "sync", TE_CAM_TRIGGER: "cam_trigger", TE_CAM_STROBE: "cam_strobe"}
PROTOCOL_VERSION = 13          # protocol.h PROTOCOL_VERSION: bump both with any body change (12: the SD logger;
                               # 13, Dec 14: INFO's 12 V and 19 V rails)
DM_NO_REPLY = 0xFF             # protocol 8: State.dm_err for a motor that isn't answering (protocol.h)
REQ_DISARM, REQ_AUTO = 0, 1
PROFILE_ADULT, PROFILE_KID = 0, 1
DRIVE_IDLE, DRIVE_VEL_BODY, DRIVE_GOTO = 0, 1, 2
DRIVE_WHEELS = 4               # protocol 7: a, b, c, v_end = each wheel's speed, rad/s (the motor test);
                               # protocol 9: a_brake = their ramp, rad/s^2 (0 = the firmware's default)
CMD_HOLD_YAW = 1
MODES = {0: "BOOT", 1: "DISARMED", 2: "AUTO", 3: "MANUAL", 4: "ESTOP"}
FAULTS = {1: "LINK_LOST", 2: "ESTOP", 4: "BUMPER", 8: "MOTOR_ERR", 16: "MOTOR_SILENT", 32: "LOW_BATT",
          64: "IMU_SILENT", 128: "FLY_TELEM", 256: "FAULT_STOP"}
FEED_STATES = {0: "IDLE", 1: "SEAT", 2: "RUN", 3: "DONE"}

CMD_FMT = struct.Struct("<Q4B6fQ3fQ2fHH")
STATE_FMT = struct.Struct("<3Q4BH4B9f3f2f3f2B2HfHH3H4f4f4f2B8h")
IMU_FMT = struct.Struct("<Q4f3f3f")
INFO_FMT = struct.Struct("<QH12s2B8h4B4Bf4f")   # + i_bus, the battery current (protocol 12, Dec 3); + v_12, i_12,
                                                # v_19, i_19, the 12 V and 19 V rails (protocol 13, Dec 14)
INFO_FMT_12 = struct.Struct("<QH12s2B8h4B4Bf")  # protocol 12's (older recordings, an MCU still to flash)
TIME_FMT = struct.Struct("<QB3xII")
DIAG_FMT = struct.Struct("<Q4H4H4H4H6H4B4HI2HI")     # protocol 11 (Dec 1): the drive motors' and CAN1's health, 10 Hz
assert DIAG_FMT.size == 76, "DiagBody layout changed: update protocol.h"
# protocol 12 (Dec 2): the SD flight logger (protocol.h LogCmdBody, LogInfoBody, LogDataHead)
LOG_CMD_FMT = struct.Struct("<BBHI")
LOG_INFO_FMT = struct.Struct("<QBBHIIIBBBBIIIIHH")
LOG_DATA_HEAD = struct.Struct("<HHI")
assert (LOG_CMD_FMT.size, LOG_INFO_FMT.size, LOG_DATA_HEAD.size) == (8, 48, 8), "protocol.h changed"
LOG_CHUNK = 224                # file bytes per LOG_DATA frame
LOG_START, LOG_STOP, LOG_LIST, LOG_GET, LOG_ACK, LOG_DELETE, LOG_STATUS, LOG_ABORT = range(1, 9)
LI_STATUS, LI_ACK, LI_ENTRY, LI_LIST_END, LI_XFER_BEGIN, LI_XFER_END, LI_STARTED, LI_STOPPED = range(1, 9)
LOG_OK, LOG_NO_CARD, LOG_BUSY, LOG_NOT_NOW, LOG_NO_FILE, LOG_CARD_ERROR, LOG_ABORTED, LOG_BAD = range(8)
LOG_RESULTS = ("ok", "no card", "busy (recording that file)", "not now (the robot isn't at rest / disarmed)",
               "no such file", "card error", "aborted (the robot armed)", "bad command")
LC_NONE, LC_READY, LC_ERROR = 0, 1, 2
LS_IDLE, LS_RECORDING, LS_STOPPING = 0, 1, 2
LOG_CARD_NAMES = ("none", "ready", "error")
LOG_STATE_NAMES = ("idle", "recording", "stopping")
CAN_ERR_NAMES = ("bit 0", "bit 1", "ACK", "CRC", "form", "stuff")   # DiagBody.can_err_ticks, in order
FLTCONF_NAMES = ("error active", "error passive", "bus off")
# DiagBody.reset_cause bits (the Teensy's SRC_SRSR at boot), in words
RESET_CAUSES = {0: "power-on or the reset pin", 1: "a CPU lockup or software reset (a crash: CrashReport)",
                3: "a user reset", 4: "its watchdog (WDOG1: the loop stalled for 0.5 s)", 5: "JTAG", 6: "JTAG software",
                7: "watchdog 3", 8: "over-temperature"}


LOOP_STAGES = ("", "reading USB from the robot computer", "reading CAN", "polling the IMU", "reading the other inputs",
               "the core's tick", "writing the outputs (CAN, serial buses)", "sending USB to the robot computer",
               "idle between ticks")                     # DiagBody.reset_cause bits 16-23 (main.cpp LoopStage)


def reset_text(bits: int) -> str:
    """Why the MCU last reset, and where its loop was then, in words ('' if unknown)."""
    s = ", ".join(t for b, t in RESET_CAUSES.items() if bits & (1 << b))
    st = (bits >> 16) & 0xFF
    if 0 < st < len(LOOP_STAGES):
        s += ("; " if s else "") + "the loop was " + LOOP_STAGES[st]
    return s
assert (CMD_FMT.size, STATE_FMT.size, IMU_FMT.size, INFO_FMT.size, TIME_FMT.size) == (76, 188, 48, 68, 20), \
    "protocol.h changed"


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(raw: bytes) -> bytes:
    out = bytearray([0])
    code_at, code = 0, 1
    for b in raw:
        if b == 0:
            out[code_at] = code
            code_at = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_at] = code
                code_at = len(out)
                out.append(0)
                code = 1
    out[code_at] = code
    return bytes(out)


def cobs_decode(enc: bytes) -> bytes | None:
    out = bytearray()
    i, n = 0, len(enc)
    while i < n:
        code = enc[i]
        i += 1
        if code == 0 or i + code - 1 > n:
            return None
        out += enc[i:i + code - 1]
        i += code - 1
        if code < 0xFF and i < n:
            out.append(0)
    return bytes(out)


def frame(msg_type: int, seq: int, body: bytes) -> bytes:
    raw = bytes([msg_type, seq & 0xFF]) + body
    c = crc16(raw)
    return cobs_encode(raw + bytes([c & 0xFF, c >> 8])) + b"\x00"


@dataclass
class Command:
    """What the robot computer asks of the MCU (CmdBody). Angles rad, speeds m/s, times are MCU microseconds."""
    req_mode: int = REQ_AUTO
    profile: int = PROFILE_ADULT
    drive_mode: int = DRIVE_IDLE
    flags: int = 0
    a: float = 0.0                # VEL_BODY vx | GOTO x
    b: float = 0.0                # VEL_BODY vy | GOTO y
    c: float = 0.0                # VEL_BODY wz | GOTO yaw
    v_end: float = 0.0
    a_cap: float = 0.0
    speed_cap: float = 0.0
    t_brake_us: int = 0
    coast_s: float = 0.0
    a_brake: float = 0.0
    tilt: float = 0.0
    t_tilt_us: int = 0
    tilt_after: float = 0.0
    fly_rpm: float = 0.0
    fire_seq: int = 0

    def pack(self, t_host_ns: int) -> bytes:
        return CMD_FMT.pack(int(t_host_ns), self.req_mode, self.profile, self.drive_mode, self.flags,
                            self.a, self.b, self.c, self.v_end, self.a_cap, self.speed_cap, int(self.t_brake_us),
                            self.coast_s, self.a_brake, self.tilt, int(self.t_tilt_us), self.tilt_after, self.fly_rpm,
                            self.fire_seq & 0xFFFF, PROTOCOL_VERSION)


@dataclass
class State:
    t_mcu_us: int
    echo_t_host_ns: int
    echo_rx_us: int
    mode: int
    profile: int
    drive_mode: int
    feed_state: int
    faults: int
    dm_err: tuple
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    wz: float
    slip: float
    roll: float
    pitch: float
    v_cmd_x: float
    v_cmd_y: float
    w_cmd: float
    fly_rpm: tuple
    fly_target_rpm: float
    tilt: float
    tilt_cmd: float
    beams: int
    fly_ready: int
    fire_seq_done: int
    fire_rejected: int
    v_bus: float
    cmd_count: int
    rx_errors: int
    cmd_rejected: int = 0         # protocol 6: CMDs the MCU dropped (version, non-finite, out of range)
    tick_late: int = 0            # protocol 6: MCU ticks more than 1.5 ms late (count)
    tick_max_us: int = 0          # protocol 6: the longest gap between MCU ticks since the last STATE
    wheel_cmd: tuple = (0.0, 0.0, 0.0, 0.0)    # protocol 7: each wheel's commanded speed, rad/s
    wheel_vel: tuple = (0.0, 0.0, 0.0, 0.0)    # protocol 7: each wheel's measured speed (motor feedback), rad/s
    wheel_cur: tuple = (0.0, 0.0, 0.0, 0.0)    # protocol 9: each wheel motor's current (its feedback), A
    rc_ok: int = 0                # protocol 10: the RC receiver's link is up
    rc_direct: int = 0            # protocol 10: MANUAL, the sticks driving the base directly (no lidar guard)
    rc: tuple = (0.0,) * 8        # protocol 10: the 8 channels, -1..1 (ch 5 > 0.5: the drive switch)
    t_host: float = math.nan      # filled by HostLink: t_mcu_us on the host's clock (s)

    @classmethod
    def unpack(cls, body: bytes) -> "State":
        v = STATE_FMT.unpack(body)
        return cls(*v[:8], tuple(v[8:12]), *v[12:24], tuple(v[24:26]), *v[26:39], tuple(v[39:43]), tuple(v[43:47]),
                   tuple(v[47:51]), v[51], v[52], tuple(c / 1000.0 for c in v[53:61]))

    @property
    def ball_held(self) -> bool:
        return bool(self.beams & 1)

    @property
    def mode_name(self) -> str:
        return MODES.get(self.mode, str(self.mode))

    def fault_names(self) -> list:
        return [n for b, n in FAULTS.items() if self.faults & b]


@dataclass
class Imu:
    t_mcu_us: int
    quat: tuple          # w x y z
    gyro: tuple
    accel: tuple
    t_host: float = math.nan

    @classmethod
    def unpack(cls, body: bytes) -> "Imu":
        v = IMU_FMT.unpack(body)
        return cls(v[0], tuple(v[1:5]), tuple(v[5:8]), tuple(v[8:11]))


@dataclass
class Info:
    t_mcu_us: int
    protocol: int        # the firmware's PROTOCOL_VERSION
    build: str           # its build id (firmware/fw_build_id.py)
    rc_ok: bool          # the RC receiver's link is up
    rc_manual: bool      # its switch asks for MANUAL
    rc: tuple            # 8 channels, -1..1
    t_rotor: tuple = (0, 0, 0, 0)    # protocol 3: each drive motor's winding and driver temperature, deg C
    t_mos: tuple = (0, 0, 0, 0)
    i_bus: float = 0.0               # protocol 12: the main battery's current, A (+ = out of the pack; 0: not measured)
    v_12: float = 0.0                # protocol 13: the 12 V rail, V and A (the INA3221's CH2; 0: not measured)
    i_12: float = 0.0
    v_19: float = 0.0                # protocol 13: the 19 V rail, V and A (its CH3; 0: off or not measured)
    i_19: float = 0.0
    t_host: float = math.nan

    @classmethod
    def unpack(cls, body: bytes) -> "Info":
        """INFO, or protocol 12's shorter one (the rails then 0)."""
        v = INFO_FMT.unpack(body) if len(body) == INFO_FMT.size else INFO_FMT_12.unpack(body) + (0.0,) * 4
        return cls(v[0], v[1], v[2].split(b"\0", 1)[0].decode("ascii", "replace"), bool(v[3]), bool(v[4]),
                   tuple(c / 1000.0 for c in v[5:13]), tuple(v[13:17]), tuple(v[17:21]), *v[21:26])


@dataclass
class TimeEvent:
    """A time reference's edge (TimeBody): kind TE_*, seq, the MCU time and, mapped, the robot computer's."""
    t_mcu_us: int
    kind: int
    seq: int
    value: int                   # CAM_STROBE: the exposure's length, us
    t_host: float = math.nan

    @classmethod
    def unpack(cls, body: bytes) -> "TimeEvent":
        return cls(*TIME_FMT.unpack(body))

    @property
    def kind_name(self) -> str:
        return TIME_KINDS.get(self.kind, str(self.kind))


@dataclass
class Diag:
    """The drive motors' and CAN1's health (DiagBody, protocol 11): per wheel (FL, RL, RR, FR) its frames this period
    (100 ms), its longest silence (ms), ms since its last frame and its silent episodes since boot; the controller's
    error flags (ticks flagged this period, CAN_ERR_NAMES), error counters, worst fault confinement, bus-off entries;
    frames lost to an overwritten mailbox, writes that found no free mailbox, frames from other ids; the loop's longest
    tick gap and the robot computer's last CMD's age."""
    t_mcu_us: int
    rx_frames: tuple
    max_gap_ms: tuple
    gap_now_ms: tuple
    silent_events: tuple
    can_err_ticks: tuple
    tec: int
    rec: int
    fltconf: int
    n_wheels: int
    bus_off: int
    rx_overrun: int
    tx_full: int
    rx_other: int
    rx_total: int
    tick_max_us: int
    cmd_age_ms: int
    reset_cause: int = 0         # the MCU's last reset (RESET_CAUSES)
    t_host: float = math.nan

    @classmethod
    def unpack(cls, body: bytes) -> "Diag":
        v = DIAG_FMT.unpack(body)
        return cls(v[0], tuple(v[1:5]), tuple(v[5:9]), tuple(v[9:13]), tuple(v[13:17]), tuple(v[17:23]), *v[23:])


@dataclass
class LogInfo:
    """The SD logger's status or answer (LogInfoBody, protocol 12): info LI_*, result LOG_*, the file, sizes, the
    transfer's CRC32, the card (LC_*), its state (LS_*), whether the next file waits ready, the recording's counts."""
    t_mcu_us: int
    info: int
    result: int
    index: int
    size: int
    chunks: int
    crc32: int
    card: int
    state: int
    prepared: int
    cmd: int
    records: int
    dropped: int
    ring_peak: int
    ring_cap: int
    stall_ms: int
    block_ms: int
    t_host: float = math.nan

    @classmethod
    def unpack(cls, body: bytes) -> "LogInfo":
        return cls(*LOG_INFO_FMT.unpack(body))


@dataclass
class LogData:
    """One chunk of a file being transferred (LOG_DATA): its file, chunk number (offset / LOG_CHUNK) and bytes."""
    index: int
    chunk: int
    data: bytes
    t_host: float = math.nan

    @classmethod
    def unpack(cls, body: bytes) -> "LogData | None":
        if len(body) < LOG_DATA_HEAD.size:
            return None
        index, n, chunk = LOG_DATA_HEAD.unpack_from(body)
        if n > LOG_CHUNK or len(body) != LOG_DATA_HEAD.size + n:
            return None
        return cls(index, chunk, bytes(body[LOG_DATA_HEAD.size:]))


def log_cmd(sub: int, index: int = 0, arg: int = 0) -> bytes:
    """A LOG_CMD body: START (arg: the longest it may run, ms; 0 none), STOP, LIST, GET (arg: the first chunk), ACK
    (arg: chunks held from the start, in order), DELETE, STATUS, ABORT."""
    return LOG_CMD_FMT.pack(sub, 0, index & 0xFFFF, arg & 0xFFFFFFFF)


TimeSync = ClockSync             # the link's clock map (clock_sync.py; offset + drift, pulses or echoes)


@dataclass
class LinkStats:
    frames: int = 0
    errors: int = 0
    states: int = 0
    imus: int = 0
    infos: int = 0
    cmds: int = 0
    times: int = 0
    diags: int = 0
    log_infos: int = 0
    log_datas: int = 0


class HostLink:
    """Bytes <-> messages for the robot computer side. feed() with what arrived (and when, on the host's clock); encode()
    the next CMD with the robot computer's send time."""

    def __init__(self, **sync_kw):
        self.buf = bytearray()
        self.seq = 0
        self.sync = TimeSync(**sync_kw)
        self.state: State | None = None
        self.info: Info | None = None
        self.diag: Diag | None = None
        self.stats = LinkStats()

    def encode(self, cmd: Command, t_host_ns: int) -> bytes:
        self.seq = (self.seq + 1) & 0xFF
        self.stats.cmds += 1
        return frame(MSG_CMD, self.seq, cmd.pack(t_host_ns))

    def encode_log(self, sub: int, index: int = 0, arg: int = 0) -> bytes:
        """A LOG_CMD frame (the SD logger: log_cmd)."""
        self.seq = (self.seq + 1) & 0xFF
        return frame(MSG_LOG_CMD, self.seq, log_cmd(sub, index, arg))

    def add_sync_edge(self, t_host_ns: int):
        """The robot computer's GPIO stamped the MCU's SYNC_OUT edge (this clock)."""
        self.sync.add_host_edge(t_host_ns)

    def feed(self, data: bytes, t_host_ns: int) -> list:
        out = []
        self.buf += data
        while True:
            k = self.buf.find(0)
            if k < 0:
                break
            enc = bytes(self.buf[:k])
            del self.buf[:k + 1]
            if not enc:
                continue
            raw = cobs_decode(enc)
            if raw is None or len(raw) < 4 or crc16(raw[:-2]) != (raw[-2] | raw[-1] << 8):
                self.stats.errors += 1
                continue
            t, body = raw[0], raw[2:-2]
            self.stats.frames += 1
            if t == MSG_STATE and len(body) == STATE_FMT.size:
                s = State.unpack(body)
                self.sync.add(s.echo_t_host_ns, s.echo_rx_us, s.t_mcu_us, t_host_ns)
                s.t_host = self.sync.to_host_s(s.t_mcu_us)
                self.state = s
                self.stats.states += 1
                out.append(s)
            elif t == MSG_IMU and len(body) == IMU_FMT.size:
                m = Imu.unpack(body)
                m.t_host = self.sync.to_host_s(m.t_mcu_us)
                self.stats.imus += 1
                out.append(m)
            elif t == MSG_INFO and len(body) in (INFO_FMT.size, INFO_FMT_12.size):
                m = Info.unpack(body)
                m.t_host = self.sync.to_host_s(m.t_mcu_us)
                self.info = m
                self.stats.infos += 1
                out.append(m)
            elif t == MSG_DIAG and len(body) == DIAG_FMT.size:
                m = Diag.unpack(body)
                m.t_host = self.sync.to_host_s(m.t_mcu_us)
                self.diag = m
                self.stats.diags += 1
                out.append(m)
            elif t == MSG_TIME and len(body) == TIME_FMT.size:
                m = TimeEvent.unpack(body)
                if m.kind == TE_SYNC:
                    self.sync.add_mcu_pulse(m.seq, m.t_mcu_us)
                m.t_host = self.sync.to_host_s(m.t_mcu_us)
                self.stats.times += 1
                out.append(m)
            elif t == MSG_LOG_INFO and len(body) == LOG_INFO_FMT.size:
                m = LogInfo.unpack(body)
                m.t_host = self.sync.to_host_s(m.t_mcu_us)
                self.stats.log_infos += 1
                out.append(m)
            elif t == MSG_LOG_DATA and (m := LogData.unpack(body)) is not None:
                self.stats.log_datas += 1
                out.append(m)
            else:
                self.stats.errors += 1
        if len(self.buf) > 4096:                  # garbage with no delimiter
            self.buf.clear()
            self.stats.errors += 1
        return out


@dataclass
class Request:
    """A Command with its times on the host's clock (omni_interfaces/McuCommand in Python): what the mode manager
    asks for; to_command() converts it with the link's time sync."""
    req_mode: int = REQ_DISARM
    kid: bool = False
    drive_mode: int = DRIVE_IDLE
    hold_yaw: bool = False
    a: float = 0.0
    b: float = 0.0
    c: float = 0.0
    v_end: float = 0.0
    a_cap: float = 0.0
    speed_cap: float = 0.0
    t_brake: float = 0.0          # s, host clock; 0 = none
    coast_s: float = 0.0
    a_brake: float = 0.0
    tilt: float = 0.0
    t_tilt: float = 0.0           # s, host clock; 0 = none
    tilt_after: float = 0.0
    fly_rpm: float = 0.0
    fire_seq: int = 0


def to_command(r: Request, sync: TimeSync) -> Command:
    return Command(req_mode=r.req_mode, profile=PROFILE_KID if r.kid else PROFILE_ADULT, drive_mode=r.drive_mode,
                   flags=CMD_HOLD_YAW if r.hold_yaw else 0, a=r.a, b=r.b, c=r.c, v_end=r.v_end, a_cap=r.a_cap,
                   speed_cap=r.speed_cap, t_brake_us=sync.to_mcu_us(r.t_brake) if r.t_brake else 0,
                   coast_s=r.coast_s, a_brake=r.a_brake, tilt=r.tilt,
                   t_tilt_us=sync.to_mcu_us(r.t_tilt) if r.t_tilt else 0, tilt_after=r.tilt_after, fly_rpm=r.fly_rpm,
                   fire_seq=r.fire_seq & 0xFFFF)


def command_fields() -> list:
    return [f.name for f in fields(Command)]
