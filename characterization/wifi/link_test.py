"""The raw PC <-> robot computer link, no ROS: round trip, UDP and TCP throughput both ways, and a soak shaped like the
offload traffic (README.md, Phase A). Standard library only, so it runs in the Pi's system python3 and the PC's.

  on the Pi:   python3 link_test.py serve [--port 9890] [--seconds 3600]
  on the PC:   python link_test.py rtt  HOST [--count 1000 --rate 100 --size 64]
               python link_test.py udp  HOST --dir to_pc|to_pi [--mbps 5,10,25,50 --seconds 5]
               python link_test.py tcp  HOST --dir to_pc|to_pi [--seconds 5]
               python link_test.py all  HOST                  (rtt + udp + tcp both ways: the parked baseline)
               python link_test.py soak HOST [--seconds 600 --frame-kb 50 --fps 6 --result-kb 2 --result-fps 10]

The Pi listens (it has no firewall); the PC starts every exchange, so replies come back on the PC's own flow (Windows'
firewall lets them in; WSL's Hyper-V firewall would not: run the PC side in Windows' Python). Every reply to a ping
carries the Pi's Wi-Fi signal (dBm, /proc/net/wireless) and tx bit rate (`iw`, if installed), so the soak's log says
where the link was weak. One-way numbers never use the two clocks: jitter is RFC 3550's (offsets cancel), frame delivery
is timed on the PC alone: a frame to the PC = ask -> its last datagram in; a result to the Pi = first datagram out ->
the Pi's "complete" ack back (the offload's shape: the robot's data to the PC, small results back). Results: results/link_*.json (+ link_soak_*.jsonl, one row a second).
"""
from __future__ import annotations

import argparse
import json
import os
import re
import socket
import statistics as st
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
MAGIC = b"OFLT"
HDR = struct.Struct("<4sBIdI")          # magic, kind, seq, t (sender's monotonic s), id (frame / stream)
SUB = struct.Struct("<HH")              # datagram index in its frame, datagrams in the frame
SIG = struct.Struct("<hf")              # the Pi's Wi-Fi level dBm, tx bit rate Mb/s (-1: unknown)
PING, UP, QUERY, DOWNREQ, DOWN, ACK, STOP, FRAMEREQ = b"P", b"U", b"Q", b"D", b"W", b"A", b"S", b"F"
# UP = PC -> Pi datagrams ("to_pi"), DOWN = Pi -> PC ("to_pc"). FRAMEREQ: the PC asks for one frame of `seq` bytes,
# the Pi sends it at once as DOWN datagrams tagged with the frame's id (the offload's big leg: the robot's data to the PC)
DGRAM = 1200                            # payload bytes a datagram (under the 1500 MTU, no IP fragmentation)


def now() -> float:
    return time.perf_counter()          # not monotonic(): on Windows that ticks every 15.6 ms


def pack(kind: bytes, seq: int, t: float, ident: int, extra: bytes = b"") -> bytes:
    return HDR.pack(MAGIC, kind[0], seq & 0xFFFFFFFF, t, ident & 0xFFFFFFFF) + extra


def unpack(data: bytes):
    if len(data) < HDR.size or data[:4] != MAGIC:
        return None
    _, k, seq, t, ident = HDR.unpack_from(data)
    return bytes([k]), seq, t, ident, data[HDR.size:]


def q(v: list, p: float):
    if not v:
        return None
    v = sorted(v)
    return round(v[min(len(v) - 1, int(p / 100 * len(v)))], 3)


def dist(v: list) -> dict:
    return {"n": len(v), "p50": q(v, 50), "p95": q(v, 95), "p99": q(v, 99),
            "max": round(max(v), 3) if v else None, "mean": round(st.fmean(v), 3) if v else None}


# -- the Pi's side -------------------------------------------------------------------------------------------------

class Radio:
    """The Wi-Fi's signal and bit rate, refreshed in the background (a ping reply must not wait on `iw`)."""

    def __init__(self, ifname: str = "wlan0"):
        self.ifname, self.level, self.rate = ifname, -1, -1.0
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while True:
            try:
                for line in open("/proc/net/wireless"):
                    if line.strip().startswith(self.ifname + ":"):
                        self.level = int(float(line.split()[3]))
            except (OSError, ValueError, IndexError):
                pass
            try:
                out = subprocess.run(["iw", "dev", self.ifname, "link"], capture_output=True, text=True,
                                     timeout=2).stdout
                m = re.search(r"tx bitrate:\s*([\d.]+)", out)
                self.rate = float(m.group(1)) if m else -1.0
            except (OSError, subprocess.SubprocessError):
                self.rate = -1.0
            time.sleep(1.0)

    def sig(self) -> bytes:
        return SIG.pack(max(-32768, min(32767, self.level)), self.rate)


def serve(port: int, seconds: float):
    radio = Radio()
    us = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    us.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
    us.bind(("0.0.0.0", port))
    us.settimeout(0.5)
    lock = threading.Lock()
    up = {}                              # client addr -> stats of its up stream
    senders = {}                         # client addr -> Event that stops its down stream

    def up_stats(addr):
        return up.setdefault(addr, {"rx": 0, "bytes": 0, "seq_min": None, "seq_max": None, "jitter_ms": 0.0,
                                    "last": None, "frames": {}, "frames_done": 0, "t_first": None, "t_last": None})

    def down_stream(addr, req, stop: threading.Event):
        """The Pi -> PC stream: `mbps` of datagrams, or frames of `frame_bytes` at `fps`."""
        size = int(req.get("size", DGRAM))
        pad = bytes(max(0, size - HDR.size - SUB.size))
        t_end = now() + float(req.get("seconds", 5))
        seq, frame = 0, 0
        if req.get("fps"):
            n = max(1, -(-int(req["frame_bytes"]) // DGRAM))
            period, t_next = 1.0 / float(req["fps"]), now()
            while not stop.is_set() and now() < t_end:
                t0 = now()
                for i in range(n):
                    us.sendto(pack(DOWN, seq, t0, frame, SUB.pack(i, n) + pad), addr)
                    seq += 1
                frame += 1
                t_next += period
                time.sleep(max(0.0, t_next - now()))
        else:
            pps = float(req["mbps"]) * 1e6 / 8 / size
            t0 = now()
            while not stop.is_set() and now() < t_end:
                due = int((now() - t0) * pps)
                while seq < due:
                    us.sendto(pack(DOWN, seq, now(), 0, SUB.pack(0, 1) + pad), addr)
                    seq += 1
                time.sleep(0.0005)
        us.sendto(pack(STOP, seq, now(), frame), addr)

    def tcp_server():
        ts = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        ts.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        ts.bind(("0.0.0.0", port))
        ts.listen(4)

        def handle(c):
            with c:
                f = c.makefile("rb")
                req = json.loads(f.readline())
                if req["dir"] == "up":
                    n, t_first, t_last = 0, None, None
                    while True:
                        b = c.recv(1 << 16)
                        if not b:
                            break
                        t_last = now()
                        t_first = t_first or t_last
                        n += len(b)
                    c.sendall(json.dumps({"bytes": n, "seconds": (t_last - t_first) if t_first else 0}).encode())
                else:
                    buf, t_end = bytes(1 << 16), now() + float(req["seconds"])
                    while now() < t_end:
                        c.sendall(buf)

        while True:
            c, _ = ts.accept()
            threading.Thread(target=handle, args=(c,), daemon=True).start()

    threading.Thread(target=tcp_server, daemon=True).start()
    print(f"link_test serving UDP+TCP :{port} on {socket.gethostname()} for {seconds:.0f} s", flush=True)
    t_end = now() + seconds
    while now() < t_end:
        try:
            data, addr = us.recvfrom(65535)
        except socket.timeout:
            continue
        m = unpack(data)
        if not m:
            continue
        k, seq, t, ident, rest = m
        if k == PING:
            us.sendto(pack(PING, seq, t, ident, radio.sig() + rest[SIG.size:]), addr)
        elif k == UP:
            r = now()
            with lock:
                s = up_stats(addr)
                s["rx"] += 1
                s["bytes"] += len(data)
                s["seq_min"] = seq if s["seq_min"] is None else min(s["seq_min"], seq)
                s["seq_max"] = seq if s["seq_max"] is None else max(s["seq_max"], seq)
                s["t_first"] = s["t_first"] or r
                s["t_last"] = r
                if s["last"] is not None:                                  # RFC 3550 interarrival jitter
                    d = (r - s["last"][0]) - (t - s["last"][1])
                    s["jitter_ms"] += (abs(d) * 1e3 - s["jitter_ms"]) / 16
                s["last"] = (r, t)
                if ident:                                                  # a frame: ack when every datagram is in
                    idx, cnt = SUB.unpack_from(rest)
                    got = s["frames"].setdefault(ident, set())
                    got.add(idx)
                    if len(got) == cnt:
                        del s["frames"][ident]
                        s["frames_done"] += 1
                        us.sendto(pack(ACK, cnt, t, ident), addr)
                    if len(s["frames"]) > 64:                              # forget frames that will never complete
                        for old in sorted(s["frames"])[:-32]:
                            del s["frames"][old]
        elif k == QUERY:
            with lock:
                s = up.pop(addr, None) or up_stats(addr)
                rep = {kk: s[kk] for kk in ("rx", "bytes", "seq_min", "seq_max", "jitter_ms", "frames_done")}
                rep["seconds"] = (s["t_last"] - s["t_first"]) if s["t_first"] else 0
                up.pop(addr, None)
            us.sendto(pack(QUERY, seq, t, 0, json.dumps(rep).encode()), addr)
        elif k == DOWNREQ:
            req = json.loads(rest)
            if addr in senders:
                senders[addr].set()
            senders[addr] = threading.Event()
            threading.Thread(target=down_stream, args=(addr, req, senders[addr]), daemon=True).start()
        elif k == FRAMEREQ:
            n = max(1, -(-seq // DGRAM))
            t0 = now()
            for i in range(n):
                us.sendto(pack(DOWN, i, t0, ident, SUB.pack(i, n) + bytes(min(DGRAM, seq - i * DGRAM))), addr)
        elif k == STOP and addr in senders:
            senders.pop(addr).set()


# -- the PC's side -------------------------------------------------------------------------------------------------

class Client:
    """One UDP socket to the Pi, a receiver thread that sorts the replies by kind."""

    def __init__(self, host: str, port: int):
        self.addr = (socket.gethostbyname(host), port)
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
        self.s.bind(("0.0.0.0", 0))
        self.s.settimeout(0.2)
        self.lock = threading.Lock()
        self.pongs = {}                   # seq -> (rtt ms, t received, level, rate)
        self.acks = {}                    # frame id -> t received
        self.down = {"rx": 0, "bytes": 0, "seq_max": -1, "jitter_ms": 0.0, "last": None, "frames": {},
                     "frames_done": 0, "frame_ids": set(), "stopped": False, "t_first": None, "t_last": None}
        self.replies = {}                 # QUERY replies by seq
        self.frame_done = {}              # Pi -> PC frame id -> t its last datagram arrived
        self.level, self.rate = None, None
        self.alive = True
        threading.Thread(target=self._rx, daemon=True).start()

    def send(self, b: bytes):
        self.s.sendto(b, self.addr)

    def _rx(self):
        while self.alive:
            try:
                data, _ = self.s.recvfrom(65535)
            except (socket.timeout, OSError):
                continue
            r = now()
            m = unpack(data)
            if not m:
                continue
            k, seq, t, ident, rest = m
            with self.lock:
                if k == PING:
                    lv, rt = SIG.unpack_from(rest)
                    rt = round(rt, 1)
                    self.level, self.rate = lv, rt
                    self.pongs[seq] = ((r - t) * 1e3, r, lv, rt)
                elif k == ACK:
                    self.acks[ident] = r
                elif k == QUERY:
                    self.replies[seq] = json.loads(rest)
                elif k == DOWN:
                    d = self.down
                    d["rx"] += 1
                    d["bytes"] += len(data)
                    d["seq_max"] = max(d["seq_max"], seq)
                    d["t_first"] = d["t_first"] or r
                    d["t_last"] = r
                    if d["last"] is not None:
                        dd = (r - d["last"][0]) - (t - d["last"][1])
                        d["jitter_ms"] += (abs(dd) * 1e3 - d["jitter_ms"]) / 16
                    d["last"] = (r, t)
                    idx, cnt = SUB.unpack_from(rest)
                    if cnt > 1 or ident:
                        d["frame_ids"].add(ident)
                        got = d["frames"].setdefault(ident, set())
                        got.add(idx)
                        if len(got) == cnt:
                            del d["frames"][ident]
                            d["frames_done"] += 1
                            self.frame_done[ident] = r
                elif k == STOP:
                    self.down["stopped"] = True
                    self.down["sent"] = seq
                    self.down["frames_sent"] = ident

    def query(self, timeout=3.0) -> dict:
        seq = int(now() * 1000) & 0xFFFFFFFF
        for _ in range(int(timeout / 0.25)):
            self.send(pack(QUERY, seq, now(), 0))
            t_end = now() + 0.25
            while now() < t_end:
                with self.lock:
                    if seq in self.replies:
                        return self.replies.pop(seq)
                time.sleep(0.01)
        raise SystemExit("the Pi didn't answer a query: is `link_test.py serve` running?")

    def reset_down(self):
        with self.lock:
            self.down.update(rx=0, bytes=0, seq_max=-1, jitter_ms=0.0, last=None, frames={}, frames_done=0,
                             frame_ids=set(), stopped=False, t_first=None, t_last=None)
            self.down.pop("sent", None)
            self.down.pop("frames_sent", None)


def outages(times: list, expected_period: float) -> dict:
    """Silences between replies received: the longest, and how many over 100 / 250 / 500 ms."""
    gaps = [b - a for a, b in zip(times, times[1:])]
    return {"longest_ms": round(max(gaps) * 1e3, 1) if gaps else None,
            "over_100ms": sum(g > 0.1 for g in gaps), "over_250ms": sum(g > 0.25 for g in gaps),
            "over_500ms": sum(g > 0.5 for g in gaps), "expected_ms": round(expected_period * 1e3, 1)}


def run_rtt(c: Client, count: int, rate: float, size: int) -> dict:
    with c.lock:
        c.pongs.clear()
    pad = bytes(max(SIG.size, size - HDR.size))
    t0, sent = now(), {}
    for i in range(count):
        t_due = t0 + i / rate
        time.sleep(max(0.0, t_due - now()))
        sent[i] = now()
        c.send(pack(PING, i, sent[i], 0, pad))
    time.sleep(1.0)
    with c.lock:
        got = dict(c.pongs)
    rtt = [v[0] for v in got.values()]
    lv = [v[2] for v in got.values() if v[2] != -1]
    rt = [v[3] for v in got.values() if v[3] > 0]
    return {"test": "rtt", "size": size, "rate_hz": rate, "sent": count, "answered": len(got),
            "loss_pct": round(100 * (1 - len(got) / count), 2), "rtt_ms": dist(rtt),
            "late_over_20ms": sum(r > 20 for r in rtt), "late_over_50ms": sum(r > 50 for r in rtt),
            "outages": outages(sorted(v[1] for v in got.values()), 1 / rate),
            "pi_level_dbm": dist(lv) if lv else None, "pi_tx_mbps": dist(rt) if rt else None}


def run_udp(c: Client, direction: str, mbps: float, seconds: float, size: int = DGRAM + HDR.size + SUB.size) -> dict:
    if direction == "to_pi":
        c.query()                                                    # clears the Pi's stats for this flow
        pad = bytes(size - HDR.size - SUB.size)
        pps, seq, t0 = mbps * 1e6 / 8 / size, 0, now()
        while now() - t0 < seconds:
            due = int((now() - t0) * pps)
            while seq < due:
                c.send(pack(UP, seq, now(), 0, SUB.pack(0, 1) + pad))
                seq += 1
            time.sleep(0.0005)
        time.sleep(0.5)
        r = c.query()
        got = r["rx"]
        return {"test": "udp", "dir": "to_pi", "offered_mbps": mbps, "sent": seq, "received": got,
                "loss_pct": round(100 * (1 - got / max(1, seq)), 2),
                "goodput_mbps": round(r["bytes"] * 8 / 1e6 / max(1e-3, r["seconds"]), 2),
                "jitter_ms": round(r["jitter_ms"], 3)}
    c.reset_down()
    c.send(pack(DOWNREQ, 0, now(), 0, json.dumps({"mbps": mbps, "seconds": seconds, "size": size}).encode()))
    t_end = now() + seconds + 3
    while now() < t_end and not c.down["stopped"]:
        time.sleep(0.05)
    time.sleep(0.3)
    d = c.down
    sent = d.get("sent", d["seq_max"] + 1)
    secs = (d["t_last"] - d["t_first"]) if d["t_first"] else 0
    return {"test": "udp", "dir": "to_pc", "offered_mbps": mbps, "sent": sent, "received": d["rx"],
            "loss_pct": round(100 * (1 - d["rx"] / max(1, sent)), 2),
            "goodput_mbps": round(d["bytes"] * 8 / 1e6 / max(1e-3, secs), 2), "jitter_ms": round(d["jitter_ms"], 3),
            "stop_seen": d["stopped"]}


def run_tcp(host: str, port: int, direction: str, seconds: float) -> dict:
    s = socket.create_connection((host, port), timeout=10)
    # the server's words: "up" = it receives (to_pi), "down" = it sends (to_pc)
    s.sendall((json.dumps({"dir": "up" if direction == "to_pi" else "down", "seconds": seconds}) + "\n").encode())
    if direction == "to_pi":
        buf, n, t0 = bytes(1 << 16), 0, now()
        while now() - t0 < seconds:
            s.sendall(buf)
            n += len(buf)
        s.shutdown(socket.SHUT_WR)
        rep = json.loads(s.recv(4096))
        s.close()
        return {"test": "tcp", "dir": "to_pi", "mbps": round(rep["bytes"] * 8 / 1e6 / max(1e-3, rep["seconds"]), 2),
                "bytes": rep["bytes"]}
    n, t0, t_first = 0, now(), None
    while True:
        b = s.recv(1 << 16)
        if not b:
            break
        t_first = t_first or now()
        n += len(b)
    secs = now() - (t_first or t0)
    s.close()
    return {"test": "tcp", "dir": "to_pc", "mbps": round(n * 8 / 1e6 / max(1e-3, secs), 2), "bytes": n}


def run_soak(c: Client, seconds: float, frame_kb: float, fps: float, result_kb: float, result_fps: float,
             ping_hz: float, rows_path: Path, label: str) -> dict:
    """The offload's traffic at once. Pings; the robot's data to the PC (`frame_kb` at `fps`: the PC asks, the Pi sends
    the frame at once, delivery = ask -> last datagram in, ~ half a small round trip + the frame's transfer); the PC's
    results to the robot (`result_kb` at `result_fps`, acked by the Pi when complete: delivery = a round trip with the
    result's transfer). A row a second: what got through, how late, and the Pi's signal and bit rate."""
    fb, rb = int(frame_kb * 1024), int(result_kb * 1024)
    rn = max(1, -(-rb // DGRAM))
    with c.lock:
        c.pongs.clear()
        c.acks.clear()
        c.frame_done.clear()
    t0 = now()
    ping_sent, frame_req, result_sent = {}, {}, {}

    def pinger():
        i = 0
        while now() - t0 < seconds:
            ping_sent[i] = now()
            c.send(pack(PING, i, ping_sent[i], 0, bytes(SIG.size)))
            i += 1
            time.sleep(max(0.0, t0 + i / ping_hz - now()))

    th = threading.Thread(target=pinger, daemon=True)
    th.start()
    fid, rid, seq = 1, 1, 0
    t_frame = t_result = t0
    sec, rows = 1, []
    f_rows = rows_path.open("w")
    while now() - t0 < seconds:
        if now() >= t_frame:
            frame_req[fid] = now()
            c.send(pack(FRAMEREQ, fb, frame_req[fid], fid))
            fid += 1
            t_frame += 1.0 / fps
        if now() >= t_result:
            tr = now()
            result_sent[rid] = tr
            for i in range(rn):
                c.send(pack(UP, seq, tr, rid, SUB.pack(i, rn) + bytes(min(DGRAM, rb - i * DGRAM))))
                seq += 1
            rid += 1
            t_result += 1.0 / result_fps
        if now() - t0 >= sec + 2:                                     # judge the second that ended 2 s ago
            lo, hi = t0 + sec - 1, t0 + sec
            with c.lock:
                pongs = {k: v for k, v in c.pongs.items()}
                done = dict(c.frame_done)
                acks = dict(c.acks)
            pk = [k for k, t in ping_sent.items() if lo <= t < hi]
            rtt = [pongs[k][0] for k in pk if k in pongs]
            fk = [k for k, t in frame_req.items() if lo <= t < hi]
            fd = [(done[k] - frame_req[k]) * 1e3 for k in fk if k in done]
            rk = [k for k, t in result_sent.items() if lo <= t < hi]
            rd = [(acks[k] - result_sent[k]) * 1e3 for k in rk if k in acks]
            lv = [pongs[k][2] for k in pk if k in pongs]
            rt = [pongs[k][3] for k in pk if k in pongs]
            row = {"t": sec, "ping": f"{len(rtt)}/{len(pk)}", "rtt_p50": q(rtt, 50),
                   "rtt_max": round(max(rtt), 1) if rtt else None,
                   "frames": f"{len(fd)}/{len(fk)}", "frame_p50": q(fd, 50),
                   "frame_max": round(max(fd), 1) if fd else None,
                   "results": f"{len(rd)}/{len(rk)}", "result_max": round(max(rd), 1) if rd else None,
                   "level_dbm": lv[-1] if lv else None, "tx_mbps": rt[-1] if rt else None}
            rows.append(row)
            f_rows.write(json.dumps(row) + "\n")
            f_rows.flush()
            print(f"{label} t={sec:4d}s ping {row['ping']} rtt p50 {row['rtt_p50']} max {row['rtt_max']} | "
                  f"to_pc frames {row['frames']} p50 {row['frame_p50']} max {row['frame_max']} | to_pi results "
                  f"{row['results']} max {row['result_max']} | {row['level_dbm']} dBm {row['tx_mbps']} Mb/s",
                  flush=True)
            sec += 1
        time.sleep(0.001)
    th.join()
    time.sleep(2.5)
    with c.lock:
        pongs, done, acks = dict(c.pongs), dict(c.frame_done), dict(c.acks)
    f_rows.close()
    rtt = [v[0] for v in pongs.values()]
    fd = [(done[k] - t) * 1e3 for k, t in frame_req.items() if k in done]
    rd = [(acks[k] - t) * 1e3 for k, t in result_sent.items() if k in acks]
    return {"test": "soak", "seconds": seconds, "ping_hz": ping_hz,
            "ping": {"sent": len(ping_sent), "answered": len(pongs),
                     "loss_pct": round(100 * (1 - len(pongs) / max(1, len(ping_sent))), 2), "rtt_ms": dist(rtt),
                     "outages": outages(sorted(v[1] for v in pongs.values()), 1 / ping_hz)},
            "to_pc_frames": {"kb": frame_kb, "fps": fps, "asked": len(frame_req), "complete": len(fd),
                             "loss_pct": round(100 * (1 - len(fd) / max(1, len(frame_req))), 2),
                             "delivery_ms": dist(fd), "outages": outages(sorted(done.values()), 1 / fps)},
            "to_pi_results": {"kb": result_kb, "fps": result_fps, "sent": len(result_sent), "acked": len(rd),
                              "loss_pct": round(100 * (1 - len(rd) / max(1, len(result_sent))), 2),
                              "delivery_ms": dist(rd)},
            "level_dbm": dist([v[2] for v in pongs.values() if v[2] != -1]),
            "tx_mbps": dist([v[3] for v in pongs.values() if v[3] > 0])}


def save(res: dict, out: Path, name: str) -> Path:
    out.mkdir(parents=True, exist_ok=True)
    f = out / f"link_{name}_{time.strftime('%Y%m%d_%H%M%S')}.json"
    f.write_text(json.dumps(res, indent=1))
    return f


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("mode", choices=("serve", "rtt", "udp", "tcp", "all", "soak"))
    ap.add_argument("host", nargs="?", default=os.environ.get("OMNI_PI_ADDR", "omni-cam.local"))
    ap.add_argument("--port", type=int, default=9890)
    ap.add_argument("--seconds", type=float, default=None)
    ap.add_argument("--count", type=int, default=1000)
    ap.add_argument("--rate", type=float, default=100.0)
    ap.add_argument("--size", type=int, default=64)
    ap.add_argument("--dir", choices=("to_pi", "to_pc"), default="to_pc")
    ap.add_argument("--mbps", default="5,10,25,50")
    ap.add_argument("--frame-kb", type=float, default=50.0,
                    help="soak: the robot's frames to the PC (compressed 424x240 depth ~50, raw 199)")
    ap.add_argument("--fps", type=float, default=6.0, help="soak: frames a second (the D435's 6 Hz)")
    ap.add_argument("--result-kb", type=float, default=2.0, help="soak: the PC's results to the robot (grid patches)")
    ap.add_argument("--result-fps", type=float, default=10.0)
    ap.add_argument("--ping-hz", type=float, default=50.0)
    ap.add_argument("--label", default="", help="a word for the file name and the notes (where the robot is)")
    ap.add_argument("--out", default=str(HERE / "results"))
    a = ap.parse_args()
    if a.mode == "serve":
        serve(a.port, a.seconds or 3600)
        return
    out, label = Path(a.out), (a.label or "parked")
    meta = {"time": time.strftime("%Y-%m-%dT%H:%M:%S"), "host": a.host, "client": socket.gethostname(),
            "label": label, "python": sys.version.split()[0]}
    c = Client(a.host, a.port)
    if a.mode == "rtt":
        res = run_rtt(c, a.count, a.rate, a.size)
    elif a.mode == "udp":
        res = {"test": "udp", "runs": [run_udp(c, a.dir, float(m), a.seconds or 5) for m in a.mbps.split(",")]}
    elif a.mode == "tcp":
        res = run_tcp(a.host, a.port, a.dir, a.seconds or 5)
    elif a.mode == "all":
        res = {"test": "all", "rtt_small": run_rtt(c, a.count, a.rate, 64), "rtt_1400": run_rtt(c, 500, 50, 1400)}
        print(json.dumps(res["rtt_small"]["rtt_ms"]), flush=True)
        res["udp"] = []
        for d in ("to_pi", "to_pc"):
            for m in a.mbps.split(","):
                r = run_udp(c, d, float(m), a.seconds or 5)
                print(json.dumps(r), flush=True)
                res["udp"].append(r)
        res["tcp"] = [run_tcp(a.host, a.port, d, a.seconds or 5) for d in ("to_pi", "to_pc")]
    else:
        out.mkdir(parents=True, exist_ok=True)
        rows = out / f"link_soak_{label}_{time.strftime('%Y%m%d_%H%M%S')}.jsonl"
        res = run_soak(c, a.seconds or 600, a.frame_kb, a.fps, a.result_kb, a.result_fps, a.ping_hz, rows, label)
        res["rows_file"] = rows.name
    c.alive = False
    res = {**meta, **res}
    print(json.dumps(res, indent=1))
    print(f"-> {save(res, out, a.mode + '_' + label)}")


if __name__ == "__main__":
    main()
