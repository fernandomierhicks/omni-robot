"""ROS 2 between the robot computer and the PC, by message size and QoS: what each offload stream would cost and how
late it would be (README.md, Phase A2). Its own ROS domain (47), so the robot's graph never sees it.

  on the Pi:   python3 dds_sweep.py pi  [--domain 47]                     (obeys the PC; pi_bg.sh start dds ...)
  in WSL:      python3 dds_sweep.py pc  [--domain 47 --seconds 10 --cases all|NAME,NAME --label parked]

Each case: one side publishes sensor_msgs/CompressedImage of `size` bytes at `rate` (best effort or reliable), the
other answers every message it gets with a small reliable ack (std_msgs/Header, the sequence in frame_id). The source
times message out -> ack back on its own clock (no clock sync): for a Pi -> PC case that is the offload's loop with
the PC's compute left out (robot data to the PC, a small result back). The Pi reports its own process's CPU (% of a
core: Python's rclpy, so a C++ node would cost less) and the system's busy % over the case; the PC reports what it
received and the longest silence between arrivals. Results: results/dds_sweep_<label>_*.json.

Discovery: unicast both ways (multicast doesn't cross WSL <-> LAN, rpi.md): the PC sets ROS_STATIC_PEERS to the Pi,
the Pi to the PC (offload.sh does both). Fast DDS, the default RMW, unless RMW_IMPLEMENTATION says otherwise.
"""
from __future__ import annotations

import argparse
import json
import os
import socket
import statistics as st
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent

# name: (direction, bytes, Hz, reliable). to_pc = the Pi publishes (the robot's data), to_pi = the PC publishes.
CASES = {
    "ping":         ("to_pc", 100, 50.0, True),
    "scan_be":      ("to_pc", 2700, 12.5, False),     # /scan_filtered: 320 bins of range + intensity, sensor QoS
    "scan_rel":     ("to_pc", 2700, 12.5, True),
    "tf_rel":       ("to_pc", 400, 50.0, True),       # /tf's busiest publisher (the EKF), reliable as tf2 is
    "depth50k_be":  ("to_pc", 51200, 6.0, False),     # compressed 424x240 depth (est ~4x)
    "depth50k_rel": ("to_pc", 51200, 6.0, True),
    "depth_be":     ("to_pc", 203520, 6.0, False),    # raw 424x240 16UC1, the robot's 6 Hz
    "depth_rel":    ("to_pc", 203520, 6.0, True),
    "depth15_be":   ("to_pc", 203520, 15.0, False),   # raw at 15 Hz: what the PC could use
    "depth15_rel":  ("to_pc", 203520, 15.0, True),
    "mb_rel":       ("to_pc", 1048576, 2.0, True),
    "result_rel":   ("to_pi", 2048, 10.0, True),      # grid patches / a pose back to the robot
    "map_rel":      ("to_pi", 102400, 0.5, True),     # a full grid now and then
}


def q(v, p):
    v = sorted(v)
    return round(v[min(len(v) - 1, int(p / 100 * len(v)))], 3) if v else None


def dist(v):
    return {"n": len(v), "p50": q(v, 50), "p95": q(v, 95), "p99": q(v, 99), "max": round(max(v), 3) if v else None,
            "mean": round(st.fmean(v), 3) if v else None}


def busy_now():
    f = list(map(int, open("/proc/stat").readline().split()[1:9]))
    return sum(f), f[3] + f[4]


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("role", choices=("pi", "pc"))
    ap.add_argument("--domain", type=int, default=47)
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--cases", default="all")
    ap.add_argument("--label", default="parked")
    ap.add_argument("--lifetime", type=float, default=3600, help="pi: exit after this long")
    ap.add_argument("--out", default=str(HERE / "results"))
    a = ap.parse_args()
    os.environ["ROS_DOMAIN_ID"] = str(a.domain)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import Header, String

    def qos(reliable: bool, depth: int = 5, latched: bool = False):
        return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth,
                          reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)

    rclpy.init()
    node = Node(f"offload_dds_{a.role}")
    try:
        from rclpy.experimental import EventsExecutor   # the robot's own executor (omni_params.spin)
        ex = EventsExecutor()
    except ImportError:
        from rclpy.executors import SingleThreadedExecutor
        ex = SingleThreadedExecutor()
    ex.add_node(node)
    clk = time.perf_counter

    class Case:
        """One case's endpoints on this side: the source publishes data and times acks, the sink acks."""

        def __init__(self, cid: int, spec: dict, source: bool):
            self.cid, self.spec, self.source = cid, spec, source
            base = f"/offload_test/c{cid}"
            self.sent, self.rtt, self.arrivals = {}, {}, []
            self.seq, self.done = 0, False
            if source:
                self.pub = node.create_publisher(CompressedImage, base + "/data", qos(spec["reliable"]))
                self.sub = node.create_subscription(Header, base + "/ack", self.on_ack, qos(True, 50))
                self.payload = bytes(spec["size"])
            else:
                self.sub = node.create_subscription(CompressedImage, base + "/data", self.on_data,
                                                    qos(spec["reliable"]))
                self.pub = node.create_publisher(Header, base + "/ack", qos(True, 50))
            self.timer = None

        def matched(self) -> bool:
            if self.source:
                return self.pub.get_subscription_count() > 0 and self.sub.get_publisher_count() > 0
            return self.sub.get_publisher_count() > 0 and self.pub.get_subscription_count() > 0

        def start(self):
            self.t0 = clk()
            self.cpu0, self.sys0 = os.times(), busy_now()
            self.timer = node.create_timer(1.0 / self.spec["rate"], self.tick)

        def tick(self):
            if clk() - self.t0 > self.spec["seconds"]:
                node.destroy_timer(self.timer)
                self.timer = None
                self.t_stop = clk()
                return
            m = CompressedImage()
            m.header.frame_id = str(self.seq)
            m.format = "offload_test"
            m.data = self.payload
            self.sent[self.seq] = clk()
            self.pub.publish(m)
            self.seq += 1

        def on_ack(self, m):
            k = int(m.frame_id)
            if k in self.sent and k not in self.rtt:
                self.rtt[k] = (clk() - self.sent[k]) * 1e3

        def on_data(self, m):
            if not self.arrivals:
                self.cpu0, self.sys0 = os.times(), busy_now()
            self.arrivals.append(clk())
            h = Header()
            h.frame_id = m.header.frame_id
            self.pub.publish(h)

        def cpu(self) -> dict:
            c1, s1 = os.times(), busy_now()
            span = max(1e-3, (s1[0] - self.sys0[0]))
            wall = max(1e-3, c1.elapsed - self.cpu0.elapsed)
            return {"proc_pct_core": round(100 * ((c1.user + c1.system) - (self.cpu0.user + self.cpu0.system))
                                           / wall, 1),
                    "sys_busy_pct": round(100 * (1 - (s1[1] - self.sys0[1]) / span), 1)}

        def close(self):
            if self.timer:
                node.destroy_timer(self.timer)
            node.destroy_publisher(self.pub)
            node.destroy_subscription(self.sub)

    def gaps(t):
        g = [b - x for x, b in zip(t, t[1:])]
        return {"longest_ms": round(max(g) * 1e3, 1) if g else None, "over_250ms": sum(x > 0.25 for x in g)}

    if a.role == "pi":
        res_pub = node.create_publisher(String, "/offload_test/result", qos(True, 50, latched=True))
        cases = {}

        def on_cmd(m):
            spec = json.loads(m.data)
            if spec.get("stop"):
                raise SystemExit
            cid = spec["id"]
            if cid in cases:
                return
            cases[cid] = Case(cid, spec, source=(spec["dir"] == "to_pc"))
            cases[cid].t_cmd = clk()

        node.create_subscription(String, "/offload_test/cmd", on_cmd, qos(True, 10))
        print(f"dds_sweep pi ready on domain {a.domain} ({socket.gethostname()})", flush=True)
        t_end = clk() + a.lifetime
        try:
            while rclpy.ok() and clk() < t_end:
                ex.spin_once(timeout_sec=0.05)
                for cid, c in list(cases.items()):
                    if c.source and c.timer is None and not hasattr(c, "t0"):
                        if c.matched():
                            c.start()
                        elif clk() - c.t_cmd > 20:
                            res_pub.publish(String(data=json.dumps({"id": cid, "error": "no match in 20 s"})))
                            c.close()
                            del cases[cid]
                    elif c.source and hasattr(c, "t_stop") and clk() - c.t_stop > 2.0:
                        r = {"id": cid, "side": "pi_source", "sent": c.seq, "acked": len(c.rtt),
                             "rtt_ms": dist(list(c.rtt.values())), **c.cpu()}
                        res_pub.publish(String(data=json.dumps(r)))
                        c.close()
                        del cases[cid]
                    elif not c.source and c.arrivals and clk() - c.arrivals[-1] > max(2.0, 3.0 / c.spec["rate"]):
                        r = {"id": cid, "side": "pi_sink", "received": len(c.arrivals), "gaps": gaps(c.arrivals),
                             **c.cpu()}
                        res_pub.publish(String(data=json.dumps(r)))
                        c.close()
                        del cases[cid]
        except SystemExit:
            pass
        return

    # -- the PC drives
    names = list(CASES) if a.cases == "all" else a.cases.split(",")
    results, got = [], {}
    cmd = node.create_publisher(String, "/offload_test/cmd", qos(True, 10))
    node.create_subscription(String, "/offload_test/result", lambda m: got.__setitem__(json.loads(m.data)["id"],
                                                                                        json.loads(m.data)),
                             qos(True, 50, latched=True))
    t0 = clk()
    while cmd.get_subscription_count() == 0:
        ex.spin_once(timeout_sec=0.1)
        if clk() - t0 > 30:
            raise SystemExit("the Pi's dds_sweep isn't found in 30 s (running? same domain? ROS_STATIC_PEERS?)")
    print(f"found the Pi in {clk() - t0:.1f} s", flush=True)
    base_id = int(time.time()) % 100000 * 100
    for i, name in enumerate(names):
        d, size, rate, rel = CASES[name]
        spec = {"id": base_id + i, "name": name, "dir": d, "size": size, "rate": rate, "reliable": rel,
                "seconds": a.seconds}
        c = Case(spec["id"], spec, source=(d == "to_pi"))
        cmd.publish(String(data=json.dumps(spec)))
        t_cmd, started = clk(), False
        deadline = t_cmd + a.seconds + 40
        while clk() < deadline:
            ex.spin_once(timeout_sec=0.02)
            if c.source and not started and c.matched():
                c.start()
                started = True
            if c.source and started and hasattr(c, "t_stop") and clk() - c.t_stop > 2.0 and spec["id"] in got:
                break
            if not c.source and spec["id"] in got:
                break
        pi = got.get(spec["id"], {"error": "no result from the Pi"})
        row = {"name": name, "dir": d, "size": size, "rate_hz": rate, "reliable": rel, "pi": pi}
        if c.source:
            row["rtt_ms"] = dist(list(c.rtt.values()))
            row["sent"], row["acked"] = c.seq, len(c.rtt)
            row["mbps_offered"] = round(size * rate * 8 / 1e6, 2)
        else:
            row["pc_received"] = len(c.arrivals)
            row["pc_gaps"] = gaps(c.arrivals)
            row["rtt_ms"] = pi.get("rtt_ms")
            row["sent"], row["acked"] = pi.get("sent"), pi.get("acked")
            row["mbps_offered"] = round(size * rate * 8 / 1e6, 2)
        sent = row["sent"] or 0
        row["loss_pct"] = round(100 * (1 - (row["acked"] or 0) / sent), 2) if sent else None
        rt = row["rtt_ms"] or {}
        print(f"{name:13s} {d:5s} {size:>8d} B {rate:5.1f} Hz {'rel' if rel else 'be ':3s} | "
              f"{row['acked']}/{row['sent']} acked, rtt p50 {rt.get('p50')} p95 {rt.get('p95')} max {rt.get('max')} ms"
              f" | Pi proc {pi.get('proc_pct_core')}% core, sys {pi.get('sys_busy_pct')}%", flush=True)
        results.append(row)
        c.close()
        time.sleep(0.5)
    cmd.publish(String(data=json.dumps({"stop": True})))
    for _ in range(10):
        ex.spin_once(timeout_sec=0.05)
    res = {"test": "dds_sweep", "time": time.strftime("%Y-%m-%dT%H:%M:%S"), "label": a.label, "domain": a.domain,
           "rmw": os.environ.get("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp (default)"),
           "peers": os.environ.get("ROS_STATIC_PEERS"), "seconds_each": a.seconds, "cases": results}
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    f = out / f"dds_sweep_{a.label}_{time.strftime('%Y%m%d_%H%M%S')}.json"
    f.write_text(json.dumps(res, indent=1))
    print(f"-> {f}")


if __name__ == "__main__":
    main()
