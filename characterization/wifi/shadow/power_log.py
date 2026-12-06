"""On the robot computer: the pack's current while driving (README.md "Speed ramp", Dec 5).

  python3 power_log.py --seconds 40 --out results/power_LABEL.json

Records /mcu/info's i_bus (the INA3221's battery current, 10 Hz) and /mcu/state_10hz's v_bus, wheel currents and
planar speed. Saves the raw series and a summary: current and power parked (< 0.05 m/s) and moving (> 0.2 m/s), the
peak, the energy over the window.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics as st
import time
from pathlib import Path

import rclpy
from omni_interfaces.msg import McuInfo, McuState
from rclpy.node import Node
from rclpy.qos import QoSProfile


def summary(v):
    v = sorted(v)
    if not v:
        return None
    return {"n": len(v), "mean": round(st.fmean(v), 2), "p50": round(v[len(v) // 2], 2),
            "p95": round(v[min(len(v) - 1, int(0.95 * len(v)))], 2), "max": round(v[-1], 2)}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seconds", type=float, default=40)
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    rclpy.init(args=["--ros-args", "--disable-rosout-logs"])
    n = Node("power_log")
    info, state = [], []                              # (t, i_bus); (t, v_bus, speed, sum |wheel_cur|)
    n.create_subscription(McuInfo, "/mcu/info", lambda m: info.append((time.time(), m.i_bus)), QoSProfile(depth=10))
    n.create_subscription(McuState, "/mcu/state_10hz", lambda m: state.append(
        (time.time(), m.v_bus, math.hypot(m.vx, m.vy), sum(abs(c) for c in m.wheel_cur))), QoSProfile(depth=10))
    t_end = time.time() + a.seconds
    while time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)

    def at(t):                                        # the state sample nearest t
        return min(state, key=lambda s: abs(s[0] - t)) if state else None
    rows = []
    for t, i in info:
        s = at(t)
        if s and abs(s[0] - t) < 0.2:
            rows.append(dict(t=round(t, 2), i=round(i, 3), v=round(s[1], 2), speed=round(s[2], 3),
                             wheel_a=round(s[3], 2), p=round(i * s[1], 1)))
    parked = [r for r in rows if r["speed"] < 0.05]
    moving = [r for r in rows if r["speed"] > 0.2]
    e = sum(r["p"] for r in rows) * 0.1               # 10 Hz samples
    res = {"test": "power_log", "time": time.strftime("%Y-%m-%dT%H:%M:%S"), "seconds": a.seconds,
           "speed_max": round(max((r["speed"] for r in rows), default=0.0), 3),
           "i_parked": summary([r["i"] for r in parked]), "i_moving": summary([r["i"] for r in moving]),
           "p_parked_w": summary([r["p"] for r in parked]), "p_moving_w": summary([r["p"] for r in moving]),
           "i_peak": max((r["i"] for r in rows), default=None),
           "v_min": min((r["v"] for r in rows), default=None), "v_max": max((r["v"] for r in rows), default=None),
           "wheel_a_moving": summary([r["wheel_a"] for r in moving]),
           "energy_wh": round(e / 3600, 3), "rows": rows}
    print(json.dumps({k: v for k, v in res.items() if k != "rows"}, indent=1))
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(json.dumps(res))


if __name__ == "__main__":
    main()
