"""Minimal Feetech STS3215 / ST3215 serial bus protocol for characterization/arm."""

from __future__ import annotations

from dataclasses import dataclass
import time
from typing import Iterable, Protocol

import serial
import serial.tools.list_ports

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_REG_WRITE = 0x04
INST_ACTION = 0x05
INST_RESET = 0x06
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83

BROADCAST_ID = 0xFE
TICKS = 4096
DEFAULT_BAUD = 921_600  # CP2102 USB link rate; ESP8266 talks 1,000,000 bps to the ST3215 bus
WAVESHARE_BAUD = 1_000_000  # the Waveshare Bus Servo Adapter (CH343) is the bus itself: the servos' own rate

REG_ID = (5, 1)
REG_MIN_LIMIT = (9, 2)
REG_MAX_LIMIT = (11, 2)
REG_HOMING_OFFSET = (31, 2)
REG_TORQUE_ENABLE = (40, 1)
REG_ACCELERATION = (41, 1)
REG_GOAL_POSITION = (42, 2)
REG_GOAL_TIME = (44, 2)
REG_GOAL_SPEED = (46, 2)
REG_TORQUE_LIMIT = (48, 2)
REG_LOCK = (55, 1)
REG_PRESENT_POSITION = (56, 2)
STATUS_ADDR = 56
STATUS_LEN_V1 = 8  # position(2), speed(2), load(2), voltage(1), temp(1)
CALIBRATION_CMD = 128  # STS3215 torque_enable=128 sets current shaft angle as 2048 midpoint

SO101_JOINTS: tuple[tuple[int, str], ...] = (
    (1, "shoulder_pan"),
    (2, "shoulder_lift"),
    (3, "elbow_flex"),
    (4, "wrist_flex"),
    (5, "wrist_roll"),
    (6, "gripper"),
)


class SerialLike(Protocol):
    def write(self, data: bytes) -> int | None: ...
    def read(self, size: int = 1) -> bytes: ...
    @property
    def in_waiting(self) -> int: ...


@dataclass(frozen=True)
class Packet:
    sid: int
    code: int
    params: bytes


@dataclass
class ServoStatus:
    sid: int
    position: int
    speed: int
    load: float
    volts: float
    temp_c: int
    ok: bool


def checksum(body: bytes | bytearray) -> int:
    return (~sum(body)) & 0xFF


def make_packet(sid: int, inst: int, params: bytes | Iterable[int] = b"") -> bytes:
    p = bytes(params)
    length = len(p) + 2
    body = bytes((sid & 0xFF, length & 0xFF, inst & 0xFF)) + p
    return b"\xFF\xFF" + body + bytes((checksum(body),))


def to_sm(value: int, sign_bit: int) -> int:
    mag = abs(int(value)) & ((1 << sign_bit) - 1)
    return mag | ((1 << sign_bit) if value < 0 else 0)


def from_sm(raw: int, sign_bit: int) -> int:
    mag = raw & ((1 << sign_bit) - 1)
    return -mag if (raw & (1 << sign_bit)) else mag


def ticks_to_deg(ticks: int) -> float:
    return (ticks - 2048) * (360.0 / TICKS)


def deg_to_ticks(deg: float) -> int:
    return max(0, min(TICKS - 1, round(2048 + deg * (TICKS / 360.0))))


class Parser:
    """Incremental Feetech status packet parser."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.errors = 0

    def clear(self) -> None:
        self._buf.clear()

    def feed(self, data: bytes) -> list[Packet]:
        if data:
            self._buf.extend(data)
        out: list[Packet] = []
        buf = self._buf
        while True:
            idx = buf.find(b"\xFF\xFF")
            if idx < 0:
                if len(buf) > 1:
                    del buf[:-1]
                return out
            if idx > 0:
                del buf[:idx]
            if len(buf) < 6:
                return out
            sid = buf[2]
            if sid == 0xFF:
                del buf[0]
                continue
            length = buf[3]
            if length < 2:
                del buf[:2]
                self.errors += 1
                continue
            total = 4 + length
            if len(buf) < total:
                return out
            chk = buf[total - 1]
            expected = checksum(buf[2 : total - 1])
            code = buf[4]
            params = bytes(buf[5 : total - 1])
            del buf[:total]
            if chk != expected:
                self.errors += 1
                continue
            out.append(Packet(sid=sid, code=code, params=params))


def port_kind(desc: str, hwid: str) -> str | None:
    """'waveshare': a direct bus adapter (Waveshare Bus Servo Adapter, CH343, 1 Mbps, no handshake);
    'esp8266': the NodeMCU bridge (CP210x or CH340, 921,600 bps, '?BRIDGE' handshake); None: neither."""
    desc, hwid = desc.lower(), hwid.lower()
    if "ch343" in desc or "1a86:55d3" in hwid:
        return "waveshare"
    if "cp210" in desc or "10c4:ea60" in hwid or "ch340" in desc:
        return "esp8266"
    return None


def find_servo_port(device: str | None = None) -> tuple[str, str] | None:
    """(device, kind) of the arm's servo link: the Waveshare adapter first (Dec 11), else the ESP8266 bridge.
    With `device` given, only its kind (an unknown chip counts as the bridge, the old behaviour)."""
    ports = list(serial.tools.list_ports.comports())
    if device is not None:
        p = next((p for p in ports if p.device.lower() == device.lower()), None)
        return device, (port_kind(p.description or "", p.hwid or "") if p else None) or "esp8266"
    kinds = [(p.device, port_kind(p.description or "", p.hwid or "")) for p in ports]
    for want in ("waveshare", "esp8266"):
        for dev, kind in kinds:
            if kind == want:
                return dev, kind
    return None


def link_baud(kind: str) -> int:
    return WAVESHARE_BAUD if kind == "waveshare" else DEFAULT_BAUD


def find_esp_port() -> str | None:
    """The servo link's COM port (the Waveshare adapter or the ESP8266 bridge), else the first COM port."""
    found = find_servo_port()
    if found:
        return found[0]
    ports = list(serial.tools.list_ports.comports())
    return ports[0].device if ports else None


class FeetechBus:
    """Half-duplex Feetech STS3215 bus over USB-serial (or ESP8266 bridge)."""

    def __init__(self, port: SerialLike, timeout_s: float = 0.015) -> None:
        self.port = port
        self.timeout_s = timeout_s
        self.parser = Parser()
        self.n_tx = 0
        self.n_rx = 0

    @classmethod
    def open(cls, device: str, baud: int = DEFAULT_BAUD, timeout_s: float = 0.015) -> "FeetechBus":
        ser = serial.Serial(device, baudrate=baud, timeout=0.002, write_timeout=0.1)
        # Keep DTR/RTS from resetting ESP8266 continuously after open; wait briefly if toggled
        ser.reset_input_buffer()
        return cls(ser, timeout_s=timeout_s)

    def close(self) -> None:
        close_fn = getattr(self.port, "close", None)
        if callable(close_fn):
            close_fn()

    def _drain(self) -> None:
        waiting = getattr(self.port, "in_waiting", 0)
        if waiting:
            self.port.read(waiting)
        self.parser.clear()

    def _send(self, pkt: bytes) -> None:
        self.port.write(pkt)
        self.n_tx += 1

    def _read_replies(self, want_ids: set[int], timeout_s: float | None = None) -> dict[int, Packet]:
        deadline = time.monotonic() + (self.timeout_s if timeout_s is None else timeout_s)
        got: dict[int, Packet] = {}
        while len(got) < len(want_ids):
            waiting = getattr(self.port, "in_waiting", 0)
            chunk = self.port.read(waiting if waiting > 0 else 64)
            if chunk:
                for pkt in self.parser.feed(chunk):
                    if pkt.sid in want_ids:
                        got[pkt.sid] = pkt
                        self.n_rx += 1
            if len(got) >= len(want_ids) or time.monotonic() >= deadline:
                break
        return got

    def ping(self, sid: int, timeout_s: float = 0.012) -> bool:
        self._drain()
        self._send(make_packet(sid, INST_PING))
        return sid in self._read_replies({sid}, timeout_s=timeout_s)

    def probe_bridge(self, timeout_s: float = 0.15) -> bool:
        """Verify the ESP8266 USB bridge responds at this baud rate."""
        self._drain()
        self.port.write(b"?BRIDGE\n")
        deadline = time.monotonic() + timeout_s
        buf = bytearray()
        while time.monotonic() < deadline:
            waiting = getattr(self.port, "in_waiting", 0)
            chunk = self.port.read(waiting if waiting > 0 else 32)
            if chunk:
                buf.extend(chunk)
                if b"OMNI_ESP8266_BRIDGE_OK" in buf:
                    return True
        return False

    def scan(self, ids: Iterable[int] = range(1, 7), timeout_s: float = 0.012) -> list[int]:
        return [sid for sid in ids if self.ping(sid, timeout_s=timeout_s)]

    def set_id(self, old_id: int, new_id: int) -> bool:
        """Assign a new servo ID (0..252) in EEPROM. Connect only one servo when reassigning."""
        if not (0 <= new_id <= 252):
            raise ValueError(f"Servo ID must be 0..252, got {new_id}")
        self.write_reg(old_id, *REG_TORQUE_ENABLE, 0, reply=False)
        self.write_reg(old_id, *REG_LOCK, 0, reply=False)
        time.sleep(0.01)
        self.write_reg(old_id, *REG_ID, new_id, reply=False)
        time.sleep(0.05)
        self.write_reg(new_id, *REG_LOCK, 1, reply=False)
        return self.ping(new_id, timeout_s=0.02)

    def read_homing_offset(self, sid: int) -> int | None:
        raw = self.read_reg(sid, *REG_HOMING_OFFSET)
        return None if raw is None else from_sm(raw, 11)

    def write_homing_offset(self, sid: int, offset: int) -> bool:
        if not (-2047 <= offset <= 2047):
            raise ValueError(f"Homing offset must be -2047..2047, got {offset}")
        self.write_reg(sid, *REG_TORQUE_ENABLE, 0, reply=False)
        self.write_reg(sid, *REG_LOCK, 0, reply=False)
        time.sleep(0.01)
        self.write_reg(sid, *REG_HOMING_OFFSET, to_sm(offset, 11), reply=False)
        time.sleep(0.03)
        self.write_reg(sid, *REG_LOCK, 1, reply=False)
        return self.read_homing_offset(sid) == offset

    def set_zero_here(self, sid: int) -> tuple[bool, int | None, int | None]:
        """Set current physical angle as midpoint (2048) via STS3215 CalibrationOfs (torque_enable=128)."""
        self.write_reg(sid, *REG_TORQUE_ENABLE, 0, reply=False)
        self.write_reg(sid, *REG_LOCK, 0, reply=False)
        time.sleep(0.01)
        self.write_reg(sid, *REG_TORQUE_ENABLE, CALIBRATION_CMD, reply=False)
        time.sleep(0.06)
        self.write_reg(sid, *REG_LOCK, 1, reply=False)
        pos = self.read_reg(sid, *REG_PRESENT_POSITION)
        ofs = self.read_homing_offset(sid)
        return (pos is not None, pos, ofs)

    def set_angle_limits(self, sid: int, min_ticks: int, max_ticks: int) -> bool:
        lo = max(0, min(TICKS - 1, int(min_ticks)))
        hi = max(lo, min(TICKS - 1, int(max_ticks)))
        self.write_reg(sid, *REG_TORQUE_ENABLE, 0, reply=False)
        self.write_reg(sid, *REG_LOCK, 0, reply=False)
        time.sleep(0.01)
        self.write_reg(sid, *REG_MIN_LIMIT, lo, reply=False)
        self.write_reg(sid, *REG_MAX_LIMIT, hi, reply=False)
        time.sleep(0.03)
        self.write_reg(sid, *REG_LOCK, 1, reply=False)
        r_lo = self.read_reg(sid, *REG_MIN_LIMIT)
        r_hi = self.read_reg(sid, *REG_MAX_LIMIT)
        return r_lo == lo and r_hi == hi

    def write_reg(self, sid: int, addr: int, size: int, value: int, reply: bool = False) -> bool:
        if size == 1:
            params = bytes((addr & 0xFF, value & 0xFF))
        elif size == 2:
            params = bytes((addr & 0xFF, value & 0xFF, (value >> 8) & 0xFF))
        else:
            raise ValueError(f"Unsupported register size: {size}")
        if reply and sid != BROADCAST_ID:
            self._drain()
        self._send(make_packet(sid, INST_WRITE, params))
        if reply and sid != BROADCAST_ID:
            return sid in self._read_replies({sid})
        return True

    def read_reg(self, sid: int, addr: int, size: int) -> int | None:
        self._drain()
        self._send(make_packet(sid, INST_READ, bytes((addr & 0xFF, size & 0xFF))))
        pkt = self._read_replies({sid}).get(sid)
        if pkt is None or len(pkt.params) != size:
            return None
        if size == 1:
            return pkt.params[0]
        if size == 2:
            return pkt.params[0] | (pkt.params[1] << 8)
        return None

    def set_torque(self, ids: Iterable[int], enable: bool) -> None:
        val = 1 if enable else 0
        id_list = list(ids)
        params = bytearray((REG_TORQUE_ENABLE[0], 1))
        for sid in id_list:
            params.append(sid & 0xFF)
            params.append(val)
        self._send(make_packet(BROADCAST_ID, INST_SYNC_WRITE, params))

    def sync_write_goals(
        self,
        goals: Iterable[tuple[int, int]],
        speed: int = 0,
        accel: int = 0,
    ) -> None:
        """Write acceleration (reg 41), goal_position (42), goal_time=0 (44), goal_speed (46) in one SYNC_WRITE."""
        spd = max(0, min(4095, int(speed)))
        acc = max(0, min(254, int(accel)))
        params = bytearray((REG_ACCELERATION[0], 7))
        for sid, ticks in goals:
            pos = max(0, min(TICKS - 1, int(ticks)))
            params.extend((
                sid & 0xFF,
                acc & 0xFF,
                pos & 0xFF,
                (pos >> 8) & 0xFF,
                0,
                0,
                spd & 0xFF,
                (spd >> 8) & 0xFF,
            ))
        self._send(make_packet(BROADCAST_ID, INST_SYNC_WRITE, params))

    def _decode_status(self, sid: int, pkt: Packet) -> ServoStatus | None:
        q = pkt.params
        if len(q) < STATUS_LEN_V1:
            return None
        pos = q[0] | (q[1] << 8)
        spd = from_sm(q[2] | (q[3] << 8), 15)
        load = from_sm(q[4] | (q[5] << 8), 10) * 0.001
        volts = q[6] * 0.1
        temp_c = q[7]
        return ServoStatus(
            sid=sid,
            position=pos,
            speed=spd,
            load=load,
            volts=volts,
            temp_c=temp_c,
            ok=(pkt.code == 0),
        )

    def read_status(self, sid: int) -> ServoStatus | None:
        self._drain()
        self._send(make_packet(sid, INST_READ, bytes((STATUS_ADDR, STATUS_LEN_V1))))
        pkt = self._read_replies({sid}).get(sid)
        return self._decode_status(sid, pkt) if pkt else None

    def sync_read_status(self, ids: Iterable[int]) -> dict[int, ServoStatus]:
        id_list = [int(i) for i in ids]
        if not id_list:
            return {}
        self._drain()
        params = bytes((STATUS_ADDR, STATUS_LEN_V1, *id_list))
        self._send(make_packet(BROADCAST_ID, INST_SYNC_READ, params))
        replies = self._read_replies(set(id_list), timeout_s=max(self.timeout_s, 0.006 * len(id_list)))
        out: dict[int, ServoStatus] = {}
        for sid, pkt in replies.items():
            st = self._decode_status(sid, pkt)
            if st is not None:
                out[sid] = st
        return out
