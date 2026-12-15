"""Unit tests for characterization/arm Feetech protocol & bridge helper."""

from __future__ import annotations

import pytest

from feetech import (
    BROADCAST_ID,
    CALIBRATION_CMD,
    INST_PING,
    INST_READ,
    INST_SYNC_READ,
    INST_SYNC_WRITE,
    INST_WRITE,
    REG_HOMING_OFFSET,
    REG_ID,
    REG_LOCK,
    REG_MAX_LIMIT,
    REG_MIN_LIMIT,
    REG_TORQUE_ENABLE,
    FeetechBus,
    Parser,
    checksum,
    deg_to_ticks,
    from_sm,
    make_packet,
    ticks_to_deg,
    to_sm,
)


class MockSerial:
    def __init__(self, rx_stream: bytes = b"") -> None:
        self.tx = bytearray()
        self._pending_rx = bytearray(rx_stream)
        self.rx = bytearray()

    def write(self, data: bytes) -> int:
        self.tx.extend(data)
        if self._pending_rx:
            self.rx.extend(self._pending_rx)
            self._pending_rx.clear()
        return len(data)

    def read(self, size: int = 1) -> bytes:
        chunk = bytes(self.rx[:size])
        del self.rx[:size]
        return chunk

    @property
    def in_waiting(self) -> int:
        return len(self.rx)


def test_checksum_and_packet_roundtrip():
    pkt = make_packet(1, INST_PING)
    assert pkt == b"\xFF\xFF\x01\x02\x01\xFB"
    assert checksum(pkt[2:-1]) == pkt[-1]

    p = Parser()
    # Feed noisy prefix + split bytes
    assert p.feed(b"\x00\xFF") == []
    out = p.feed(pkt[1:])
    assert len(out) == 1
    assert out[0].sid == 1
    assert out[0].code == INST_PING
    assert out[0].params == b""


def test_sign_magnitude_and_angles():
    assert from_sm(to_sm(-123, 15), 15) == -123
    assert from_sm(to_sm(456, 15), 15) == 456
    assert ticks_to_deg(2048) == pytest.approx(0.0)
    assert deg_to_ticks(0.0) == 2048
    assert deg_to_ticks(90.0) == 3072


def test_bus_sync_write_and_read_status():
    # Status packet from ID 2: pos=2048 (0x0800), speed=-100, load=-250 (-25%), 12.0V (120), 35C
    pos_l, pos_h = 2048 & 0xFF, 2048 >> 8
    spd = to_sm(-100, 15)
    load = to_sm(-250, 10)
    params = bytes((
        pos_l, pos_h,
        spd & 0xFF, spd >> 8,
        load & 0xFF, load >> 8,
        120,
        35,
    ))
    reply = make_packet(2, 0, params)
    port = MockSerial(rx_stream=reply)
    bus = FeetechBus(port, timeout_s=0.05)

    st = bus.read_status(2)
    assert st is not None
    assert st.sid == 2
    assert st.position == 2048
    assert st.speed == -100
    assert st.load == pytest.approx(-0.25)
    assert st.volts == pytest.approx(12.0)
    assert st.temp_c == 35
    assert st.ok

    # Verify READ packet sent
    assert port.tx == make_packet(2, INST_READ, b"\x38\x08")

    port.tx.clear()
    bus.set_torque([1, 2, 3, 4, 5, 6], True)
    parsed = Parser().feed(bytes(port.tx))
    assert len(parsed) == 1
    assert parsed[0].sid == BROADCAST_ID
    assert parsed[0].code == INST_SYNC_WRITE
    assert parsed[0].params[0:2] == b"\x28\x01"  # torque_enable, 1 byte
    assert len(parsed[0].params) == 2 + 6 * 2

    port.tx.clear()
    bus.sync_write_goals([(1, 2048), (6, 3000)], speed=800, accel=50)
    parsed = Parser().feed(bytes(port.tx))
    assert len(parsed) == 1
    assert parsed[0].sid == BROADCAST_ID
    assert parsed[0].code == INST_SYNC_WRITE
    assert parsed[0].params[0:2] == b"\x29\x07"  # accel(41)..goal_speed(46), 7 bytes
    assert len(parsed[0].params) == 2 + 2 * 8


def test_bus_sync_read_multiple():
    r1 = make_packet(1, 0, bytes((0, 8, 0, 0, 0, 0, 120, 30)))
    r2 = make_packet(3, 0, bytes((0, 4, 0, 0, 0, 0, 119, 32)))
    port = MockSerial(rx_stream=r1 + r2)
    bus = FeetechBus(port, timeout_s=0.05)
    out = bus.sync_read_status([1, 3])
    assert set(out.keys()) == {1, 3}
    assert out[1].position == 2048
    assert out[3].position == 1024
    assert Parser().feed(bytes(port.tx))[0].code == INST_SYNC_READ


class ScriptedSerial:
    """Mock serial that answers packets with scripted per-request replies."""

    def __init__(self, responder) -> None:
        self.tx = bytearray()
        self.rx = bytearray()
        self.sent: list[tuple[int, int, bytes]] = []
        self._responder = responder
        self._parser = Parser()

    def write(self, data: bytes) -> int:
        self.tx.extend(data)
        for pkt in self._parser.feed(data):
            self.sent.append((pkt.sid, pkt.code, pkt.params))
            reply = self._responder(pkt.sid, pkt.code, pkt.params)
            if reply:
                self.rx.extend(reply)
        return len(data)

    def read(self, size: int = 1) -> bytes:
        chunk = bytes(self.rx[:size])
        del self.rx[:size]
        return chunk

    @property
    def in_waiting(self) -> int:
        return len(self.rx)


def test_set_id_and_zero_here():
    regs = {REG_ID[0]: 1, REG_LOCK[0]: 1, REG_HOMING_OFFSET[0]: 0, 56: 2200}

    def respond(sid, code, params):
        if code == INST_WRITE:
            addr = params[0]
            val = params[1] if len(params) == 2 else (params[1] | (params[2] << 8))
            if addr == REG_TORQUE_ENABLE[0] and val == CALIBRATION_CMD:
                regs[REG_HOMING_OFFSET[0]] = to_sm(152, 11)
                regs[56] = 2048
            else:
                regs[addr] = val
            return b""
        if code == INST_PING and sid == regs[REG_ID[0]]:
            return make_packet(sid, 0)
        if code == INST_READ and sid == regs[REG_ID[0]]:
            addr, sz = params[0], params[1]
            v = regs[addr]
            return make_packet(sid, 0, bytes((v,)) if sz == 1 else bytes((v & 0xFF, v >> 8)))
        return b""

    port = ScriptedSerial(respond)
    bus = FeetechBus(port, timeout_s=0.05)

    assert bus.set_id(1, 4)
    assert regs[REG_ID[0]] == 4
    assert regs[REG_LOCK[0]] == 1

    ok, pos, ofs = bus.set_zero_here(4)
    assert ok
    assert pos == 2048
    assert ofs == 152

    assert bus.set_angle_limits(4, 900, 3100)
    assert regs[REG_MIN_LIMIT[0]] == 900
    assert regs[REG_MAX_LIMIT[0]] == 3100



def test_port_kind_tells_the_waveshare_adapter_from_the_esp8266_bridge():
    from feetech import DEFAULT_BAUD, WAVESHARE_BAUD, link_baud, port_kind
    assert port_kind("USB-Enhanced-SERIAL CH343 (COM10)", r"USB VID:PID=1A86:55D3 SER=5C93152972") == "waveshare"
    assert port_kind("Silicon Labs CP210x USB to UART Bridge (COM14)", "USB VID:PID=10C4:EA60") == "esp8266"
    assert port_kind("Standard Serial over Bluetooth link (COM3)", "BTHENUM") is None
    assert link_baud("waveshare") == WAVESHARE_BAUD == 1_000_000
    assert link_baud("esp8266") == DEFAULT_BAUD
