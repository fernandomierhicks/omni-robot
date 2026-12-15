"""ctypes mirror of the firmware core's SIL library (design.md 30). The sim imports this; the structs must match
lib/omni_fw/hw_io.h (checked against the library's sizeof at load).

    fw = Firmware()                  # builds the library first if a source changed
    fw.inputs.t_us = ...             # fill the hardware inputs
    out = fw.tick()                  # one 1 ms tick -> FwHwOutputs
    fw.rx(b"...")                    # bytes from the robot computer
    data = fw.tx()                   # bytes to the robot computer
"""

from __future__ import annotations

import ctypes as C
import sys
from pathlib import Path

SIL = Path(__file__).resolve().parent
sys.path.insert(0, str(SIL))
import build_sil  # noqa: E402

CAN_MAX = 16
IMU_MAX = 4
IMU_RAW_MAX = 24
IMU_ACCEL, IMU_GYRO, IMU_RV = 1, 2, 3          # ImuRaw.kind (hw_io.h)


class ImuRaw(C.Structure):
    """One BNO085 report as it came (the SD log), at its own time: accel m/s^2 / gyro rad/s in v[0:3], RV w x y z."""
    _fields_ = [("t_us", C.c_uint64), ("kind", C.c_uint8), ("_pad", C.c_uint8 * 3), ("v", C.c_float * 4),
                ("_pad2", C.c_uint32)]


class CanFrame(C.Structure):
    _fields_ = [("id", C.c_uint32), ("len", C.c_uint8), ("data", C.c_uint8 * 8), ("ext", C.c_uint8),
                ("_pad", C.c_uint8 * 2), ("t_rx_us", C.c_uint64)]


class ImuSample(C.Structure):
    _fields_ = [("t_us", C.c_uint64), ("quat", C.c_float * 4), ("gyro", C.c_float * 3), ("accel", C.c_float * 3)]


class HwInputs(C.Structure):
    _fields_ = [
        ("t_us", C.c_uint64),
        ("n_can_rx", C.c_uint32), ("can_rx", CanFrame * CAN_MAX),
        ("imu_n", C.c_uint32), ("imu", ImuSample * IMU_MAX),
        ("fly_new", C.c_uint32 * 2), ("fly_erpm", C.c_float * 2),
        ("feed_new", C.c_uint32), ("feed_speed", C.c_float * 2),
        ("tilt_new", C.c_uint32), ("tilt_pos", C.c_float),
        ("beam_catch", C.c_uint32), ("beam_feed_exit", C.c_uint32), ("estop", C.c_uint32), ("bumper", C.c_uint32),
        ("v_bus", C.c_float),
        ("rc_ok", C.c_uint32), ("rc", C.c_float * 8),
        ("sync_fired_us", C.c_uint64), ("cam_fired_us", C.c_uint64), ("strobe_rise_us", C.c_uint64),
        ("strobe_width_us", C.c_uint32),
        # CAN1's health (Dec 1, protocol 11's DIAG): the sim's bus is clean, so these stay 0
        ("can_err_flags", C.c_uint32), ("can_fltconf", C.c_uint32), ("can_tec", C.c_uint32), ("can_rec", C.c_uint32),
        ("can_rx_overrun", C.c_uint32), ("can_tx_full", C.c_uint32), ("reset_cause", C.c_uint32),
        # Dec 2, the SD log: the BNO085's reports as they came; the board's last loop (us, 0 = not measured)
        ("imu_raw_n", C.c_uint32), ("imu_raw", ImuRaw * IMU_RAW_MAX), ("loop_us", C.c_uint32), ("i_bus", C.c_float),
        # Dec 14: the 12 V and 19 V rails (the INA3221's CH2 / CH3 on the robot; the sim leaves them 0, not measured)
        ("v_12", C.c_float), ("i_12", C.c_float), ("v_19", C.c_float), ("i_19", C.c_float),
    ]


class HwOutputs(C.Structure):
    _fields_ = [
        ("n_can_tx", C.c_uint32), ("can_tx", CanFrame * CAN_MAX),
        ("fly_throttle", C.c_float * 2), ("fly_brake", C.c_uint32),
        ("feed_speed_cmd", C.c_float * 2),
        ("tilt_cmd", C.c_float), ("tilt_enable", C.c_uint32),
        ("buzzer", C.c_uint32), ("led", C.c_uint32),
        ("dbg_v_cmd", C.c_float * 2), ("dbg_w_cmd", C.c_float), ("dbg_wheel_cmd", C.c_float * 4),
        ("sync_next_us", C.c_uint64), ("cam_next_us", C.c_uint64),
    ]


_libs: dict = {}


def lib(variant: str = ""):
    """The SIL library, built first if a source changed; variant "arm" has the arm robot's constants (build_sil)."""
    if variant not in _libs:
        path = build_sil.build(variant=variant)
        L = C.CDLL(str(path))
        L.fw_create.restype = C.c_void_p
        L.fw_destroy.argtypes = [C.c_void_p]
        L.fw_tick.argtypes = [C.c_void_p, C.POINTER(HwInputs), C.POINTER(HwOutputs)]
        L.fw_rx.argtypes = [C.c_void_p, C.c_char_p, C.c_uint32, C.c_uint64]
        L.fw_sh2_samples.argtypes = [C.c_char_p, C.c_uint32, C.c_uint64, C.POINTER(C.c_double), C.c_uint32]
        L.fw_sh2_samples.restype = C.c_uint32
        L.fw_crsf_new.restype = C.c_void_p
        L.fw_crsf_free.argtypes = [C.c_void_p]
        L.fw_crsf_feed.argtypes = [C.c_void_p, C.c_char_p, C.c_uint32, C.c_uint64]
        L.fw_crsf_feed.restype = C.c_uint32
        L.fw_crsf_state.argtypes = [C.c_void_p, C.c_uint64, C.POINTER(C.c_float), C.POINTER(C.c_int32)]
        L.fw_tx.argtypes = [C.c_void_p, C.c_char_p, C.c_uint32]
        L.fw_tx.restype = C.c_uint32
        L.fw_mode.argtypes = [C.c_void_p]
        L.fw_faults.argtypes = [C.c_void_p]
        L.fw_odom.argtypes = [C.c_void_p, C.POINTER(C.c_float)]
        L.fw_sizeof.restype = C.c_uint32
        L.fw_frame_encode.argtypes = [C.c_uint8, C.c_uint8, C.c_char_p, C.c_uint32, C.c_char_p, C.c_uint32]
        L.fw_frame_encode.restype = C.c_uint32
        L.fw_crc16.argtypes = [C.c_char_p, C.c_uint32]
        L.fw_crc16.restype = C.c_uint32
        L.fw_dm_decode.argtypes = [C.POINTER(CanFrame), C.POINTER(C.c_float)]
        L.fw_ak_decode_status.argtypes = [C.POINTER(CanFrame), C.POINTER(C.c_float)]
        L.fw_ak_decode_command.argtypes = [C.POINTER(CanFrame), C.POINTER(C.c_int32)]
        L.fw_board_report.argtypes = [C.c_char_p, C.c_uint32]
        L.fw_board_report.restype = C.c_uint32
        L.fw_param.argtypes = [C.c_char_p]
        L.fw_param.restype = C.c_double
        # the SD card and logger (Dec 2)
        L.fw_card_new.restype = C.c_void_p
        L.fw_card_free.argtypes = [C.c_void_p]
        L.fw_card_set.argtypes = [C.c_void_p, C.c_int, C.c_int, C.c_int, C.c_int]
        L.fw_card_busy_until.argtypes = [C.c_void_p, C.c_uint64]
        L.fw_card_counts.argtypes = [C.c_void_p, C.POINTER(C.c_uint32)]
        L.fw_card_files.argtypes = [C.c_void_p, C.POINTER(C.c_uint32), C.POINTER(C.c_uint32), C.c_uint32]
        L.fw_card_files.restype = C.c_uint32
        L.fw_card_read.argtypes = [C.c_void_p, C.c_uint32, C.c_uint32, C.c_char_p, C.c_uint32]
        L.fw_card_read.restype = C.c_int
        L.fw_log_attach.argtypes = [C.c_void_p, C.c_void_p, C.c_uint32, C.c_int, C.c_uint64]
        L.fw_log_status.argtypes = [C.c_void_p, C.POINTER(C.c_uint32)]
        L.fw_crc32.argtypes = [C.c_char_p, C.c_uint32]
        L.fw_crc32.restype = C.c_uint32
        for k, st in ((0, HwInputs), (1, HwOutputs), (5, CanFrame), (7, ImuSample), (9, ImuRaw)):
            if L.fw_sizeof(k) != C.sizeof(st):
                raise RuntimeError(f"{st.__name__}: {C.sizeof(st)} bytes here, {L.fw_sizeof(k)} in hw_io.h")
        _libs[variant] = L
    return _libs[variant]


def sizeof(which: int) -> int:
    return lib().fw_sizeof(which)


def param(name: str, variant: str = "") -> float:
    v = lib(variant).fw_param(name.encode())
    if v < -1e299:
        raise KeyError(name)
    return v


def board_report() -> str:
    buf = C.create_string_buffer(16384)
    n = lib().fw_board_report(buf, len(buf))
    return buf.raw[:n].decode()


def frame_encode(msg_type: int, seq: int, body: bytes) -> bytes:
    out = C.create_string_buffer(512)
    n = lib().fw_frame_encode(msg_type, seq, body, len(body), out, len(out))
    return out.raw[:n]


def crc16(data: bytes) -> int:
    return lib().fw_crc16(data, len(data))


def sh2_samples(payload: bytes, t_int_us: int) -> list:
    """The firmware's BNO085 parser (sh2.h) on one channel-3 payload: [(t_us, quat wxyz, gyro, accel), ...]."""
    out = (C.c_double * (11 * 16))()
    n = lib().fw_sh2_samples(payload, len(payload), t_int_us, out, 16)
    return [(int(out[11 * i]), tuple(out[11 * i + 1:11 * i + 5]), tuple(out[11 * i + 5:11 * i + 8]),
             tuple(out[11 * i + 8:11 * i + 11])) for i in range(n)]


class CrsfRx:
    """The firmware's RC receiver parser (crsf.h): feed(bytes, t_us) -> channel frames completed; state(now_us) ->
    (link up, 16 channels -1..1, frames, bad_crc, lq)."""

    def __init__(self):
        self._L = lib()
        self._h = self._L.fw_crsf_new()

    def __del__(self):
        if getattr(self, "_h", None):
            self._L.fw_crsf_free(self._h)
            self._h = None

    def feed(self, data: bytes, t_us: int) -> int:
        return self._L.fw_crsf_feed(self._h, data, len(data), t_us)

    def state(self, now_us: int):
        ch = (C.c_float * 16)()
        info = (C.c_int32 * 3)()
        ok = self._L.fw_crsf_state(self._h, now_us, ch, info)
        return bool(ok), list(ch), info[0], info[1], info[2]


def dm_decode(frame: CanFrame):
    o = (C.c_float * 5)()
    if not lib().fw_dm_decode(C.byref(frame), o):
        return None
    return int(o[0]), int(o[1]), o[2], o[3], o[4]


def ak_decode_status(frame: CanFrame, variant: str = "arm"):
    """The firmware's CubeMars status decoder: (id, pos_deg, erpm, current, temp_c, err) or None."""
    o = (C.c_float * 6)()
    if not lib(variant).fw_ak_decode_status(C.byref(frame), o):
        return None
    return int(o[0]), o[1], o[2], o[3], int(o[4]), int(o[5])


def ak_decode_command(frame: CanFrame, variant: str = "arm"):
    """The firmware's CubeMars command decoder: (id, mode, value) or None."""
    o = (C.c_int32 * 3)()
    if not lib(variant).fw_ak_decode_command(C.byref(frame), o):
        return None
    return int(o[0]), int(o[1]), int(o[2])


class Card:
    """The SIL's SD card (sil_api.cpp RamCard): files in RAM that outlive a firmware (an MCU reset keeps them). A
    preallocated file reads as old contents until erased or written; busy_until() holds the card busy (a write stall);
    set(fail_writes=True) makes writes fail (a card pulled)."""

    def __init__(self, variant: str = ""):
        self._L = lib(variant)
        self.h = self._L.fw_card_new()

    def set(self, present=True, fail_writes=False, erase_works=True, erased_byte=0xFF):
        self._L.fw_card_set(self.h, int(present), int(fail_writes), int(erase_works), int(erased_byte))

    def busy_until(self, t_us: int):
        self._L.fw_card_busy_until(self.h, int(t_us))

    def counts(self) -> dict:
        o = (C.c_uint32 * 5)()
        self._L.fw_card_counts(self.h, o)
        return dict(zip(("create", "erase", "write", "close", "busy"), list(o)))

    def files(self) -> dict:
        """{index: size} of the LOG files on the card."""
        idx, size = (C.c_uint32 * 256)(), (C.c_uint32 * 256)()
        n = self._L.fw_card_files(self.h, idx, size, 256)
        return {int(idx[i]): int(size[i]) for i in range(n)}

    def read(self, index: int, offset: int = 0, n: int | None = None) -> bytes:
        """A file's bytes as the card holds them (its whole size by default)."""
        if n is None:
            n = self.files()[index] - offset
        buf = C.create_string_buffer(max(n, 1))
        got = self._L.fw_card_read(self.h, index, offset, buf, n)
        return buf.raw[:max(got, 0)]

    def close(self):
        if self.h:
            self._L.fw_card_free(self.h)
            self.h = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass


def crc32(data: bytes) -> int:
    """The firmware's CRC32 (sd_log.cpp: zlib's)."""
    return lib().fw_crc32(data, len(data))


class Firmware:
    """One MCU running the firmware core."""

    def __init__(self, variant: str = ""):
        self.variant = variant
        self.L = lib(variant)
        self.h = self.L.fw_create()
        self.inputs = HwInputs()
        self.outputs = HwOutputs()
        self._txbuf = C.create_string_buffer(16384)
        self._odom = (C.c_float * 9)()

    def tick(self) -> HwOutputs:
        self.L.fw_tick(self.h, C.byref(self.inputs), C.byref(self.outputs))
        return self.outputs

    def rx(self, data: bytes, t_rx_us: int = 0):
        """Bytes from the robot computer, read at MCU time t_rx_us (0 = unknown: the next tick's)."""
        if data:
            self.L.fw_rx(self.h, data, len(data), int(t_rx_us))

    def tx(self) -> bytes:
        n = self.L.fw_tx(self.h, self._txbuf, len(self._txbuf))
        return self._txbuf.raw[:n]

    def attach_log(self, card: "Card | None", ring_bytes: int = 128 * 1024, boot: bool = True, t_us: int = 0):
        """The SD logger: a card (None: no card) and its RAM ring; boot: the board's setup step (trims a file a reset
        cut, creates the next one). Keep the Card object alive as long as the firmware."""
        self._card = card
        self.L.fw_log_attach(self.h, card.h if card is not None else None, int(ring_bytes), int(boot), int(t_us))

    def log_status(self) -> dict:
        o = (C.c_uint32 * 8)()
        self.L.fw_log_status(self.h, o)
        return dict(zip(("card", "state", "index", "records", "dropped", "prepared", "transferring", "stall_max_us"),
                        list(o)))

    @property
    def mode(self) -> int:
        return self.L.fw_mode(self.h)

    @property
    def faults(self) -> int:
        return self.L.fw_faults(self.h)

    def odom(self):
        """(x, y, yaw, vx, vy, wz, slip, roll, pitch) of the firmware's odometry."""
        self.L.fw_odom(self.h, self._odom)
        return tuple(self._odom)

    def close(self):
        if self.h:
            self.L.fw_destroy(self.h)
            self.h = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass
