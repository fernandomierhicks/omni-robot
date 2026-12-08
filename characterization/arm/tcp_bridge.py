"""The ESP8266 servo bridge (COM14) as a TCP servo bus, so the robot's own arm driver can drive the bench SO-101.

omni_cpp's arm_driver (in WSL) opens its servo bus as `tcp:host:port`, the way it reaches the sim's bus, and speaks
raw Feetech packets. This relays those bytes, unchanged, between one TCP client and the ESP8266 bridge's USB serial
(921,600 bps; the bridge talks 1 Mbps half-duplex to the servos and sends their replies back). WSL runs mirrored
networking, so `tcp:127.0.0.1:5770` in WSL reaches this listener. It listens on 127.0.0.1 only: the arm is not offered
on the LAN.

Run (Windows, sim venv):
    C:\\Users\\ferna\\.venvs\\omni-robot-sim\\Scripts\\python.exe tcp_bridge.py [--port COM14] [--listen 5770]
    ... tcp_bridge.py --probe        # check the bridge and ping servos 1-6, then exit

One client at a time: a new connection replaces the old (the driver reconnects every 2 s when it loses the bus).
The servos hold their last goal when the link drops; the console's Arm page or Ctrl+C here doesn't relax them.
"""

from __future__ import annotations

import argparse
import socket
import threading
import time

import serial

from feetech import DEFAULT_BAUD, SO101_JOINTS, FeetechBus, find_esp_port

PROBE = b"?BRIDGE\n"
PROBE_OK = b"OMNI_ESP8266_BRIDGE_OK"


def open_serial(device: str, baud: int) -> serial.Serial:
    ser = serial.Serial(device, baudrate=baud, timeout=0.002, write_timeout=0.2)
    time.sleep(0.3)                       # opening may toggle DTR/RTS and reset the ESP8266: let it boot
    ser.reset_input_buffer()
    return ser


def probe_bridge(ser: serial.Serial) -> bool:
    """The firmware's link check: '?BRIDGE\\n' -> 'OMNI_ESP8266_BRIDGE_OK\\n'."""
    for _ in range(3):
        ser.reset_input_buffer()
        ser.write(PROBE)
        t_end, got = time.monotonic() + 0.3, b""
        while time.monotonic() < t_end:
            got += ser.read(64)
            if PROBE_OK in got:
                ser.reset_input_buffer()
                return True
        time.sleep(0.5)                   # maybe still booting after the open's reset
    return False


MIN_VOLT = 9.5        # V: arm_driver writes min_volt 95 (0.1 V) into each servo at connect (ServoSettings, robot 12 V)


def ping_all(ser: serial.Serial) -> list[int]:
    bus = FeetechBus(ser, timeout_s=0.02)
    found = [sid for sid, _ in SO101_JOINTS if bus.ping(sid, timeout_s=0.02)]
    volts = {sid: st.volts for sid in found if (st := bus.read_status(sid)) is not None}
    if volts:
        lo = min(volts.values())
        print(f"servo supply: {lo:.1f}-{max(volts.values()):.1f} V", flush=True)
        if lo < MIN_VOLT:
            print(f"  WARNING: under {MIN_VOLT} V. arm_driver writes min_volt {MIN_VOLT} V into the servos at connect "
                  "(the robot's 12 V arm): on a 7.4 V supply they would report a voltage error. Use the 12 V servos "
                  "and supply, or lower ServoSettings.min_volt first.", flush=True)
    ser.reset_input_buffer()
    return found


class Relay:
    def __init__(self, ser: serial.Serial):
        self.ser = ser
        self.client: socket.socket | None = None
        self.lock = threading.Lock()
        self.up = self.down = 0           # bytes PC -> servos, servos -> PC
        self.stop = False
        self.short, self.t_short = 0, 0.0    # brief connections: the driver retrying while no servo answers

    def serial_to_client(self) -> None:
        while not self.stop:
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except serial.SerialException as e:
                print(f"serial lost: {e}", flush=True)
                self.stop = True
                break
            if not data:
                continue
            self.down += len(data)
            with self.lock:
                c = self.client
            if c is not None:
                try:
                    c.sendall(data)
                except OSError:
                    pass                  # the client's own thread notices and drops it

    def serve(self, conn: socket.socket, addr) -> None:
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        with self.lock:
            old, self.client = self.client, conn
        if old is not None:
            print("a new client replaces the old one", flush=True)
            try:
                old.close()
            except OSError:
                pass
        self.ser.reset_input_buffer()
        t0, quiet = time.monotonic(), self.short > 0
        if not quiet:
            print(f"client {addr[0]}:{addr[1]} connected", flush=True)
        try:
            while not self.stop:
                data = conn.recv(4096)
                if not data:
                    break
                self.ser.write(data)
                self.up += len(data)
        except OSError:
            pass
        finally:
            with self.lock:
                if self.client is conn:
                    self.client = None
            try:
                conn.close()
            except OSError:
                pass
            if time.monotonic() - t0 < 1.5:          # pinged, no answer, hung up: say so every 10 s, not each time
                self.short += 1
                if time.monotonic() - self.t_short > 10:
                    print(f"arm_driver keeps reconnecting ({self.short} tries): no servo answers its ping "
                          "(the arm's 12 V? its bus lead?)", flush=True)
                    self.t_short = time.monotonic()
            else:
                self.short = 0
                print(f"client {addr[0]}:{addr[1]} gone", flush=True)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="the ESP8266's COM port (default: the CP210x found, else COM14)")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    ap.add_argument("--listen", type=int, default=5770, help="TCP port on 127.0.0.1 (arm_port:=tcp:127.0.0.1:<this>)")
    ap.add_argument("--probe", action="store_true", help="check the bridge, ping servos 1-6 and exit")
    a = ap.parse_args()
    device = a.port or find_esp_port() or "COM14"
    ser = open_serial(device, a.baud)
    ok = probe_bridge(ser)
    print(f"{device}: ESP8266 bridge {'OK' if ok else 'NOT answering (flash esp8266_bridge?)'}", flush=True)
    found = ping_all(ser) if ok else []
    names = dict(SO101_JOINTS)
    print("servos answering: " + (", ".join(f"{s} {names[s]}" for s in found) or "none (12 V on? DATA on D4?)")
          + (f"; missing {[s for s in names if s not in found]}" if found and len(found) < 6 else ""), flush=True)
    if a.probe:
        ser.close()
        return
    relay = Relay(ser)
    threading.Thread(target=relay.serial_to_client, daemon=True).start()
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", a.listen))
    srv.listen(2)
    srv.settimeout(1.0)
    print(f"servo bus on tcp:127.0.0.1:{a.listen} (arm_driver: port:=tcp:127.0.0.1:{a.listen}); Ctrl+C ends", flush=True)
    t_stat, last = time.monotonic(), (0, 0)
    try:
        while not relay.stop:
            try:
                conn, addr = srv.accept()
                threading.Thread(target=relay.serve, args=(conn, addr), daemon=True).start()
            except socket.timeout:
                pass
            if time.monotonic() - t_stat >= 10 and relay.client is not None:
                dt = time.monotonic() - t_stat
                print(f"  {(relay.up - last[0]) / dt:.0f} B/s to the servos, {(relay.down - last[1]) / dt:.0f} B/s back",
                      flush=True)
                t_stat, last = time.monotonic(), (relay.up, relay.down)
    except KeyboardInterrupt:
        pass
    relay.stop = True
    srv.close()
    ser.close()
    print("relay stopped", flush=True)


if __name__ == "__main__":
    main()
