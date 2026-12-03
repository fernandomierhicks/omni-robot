"""Traction control on the simulated arm robot (Dec 1 2026, Fernando: "if the robot is not picking up speed as it
should, limit acceleration so wheels don't slip"). Sim only.

The robot is the arm robot (robot_export.arm_d435_params: 9.63 kg, the SO-101 stowed) with explicit rollers and its
C++ firmware in the loop (SilRobot, the "arm" variant, adult profile: 2.8-4.3 m/s^2 by direction, jerk 40 m/s^3) on
the emulated USB link. The host side is mcu_link's: the C++ traction core (omni_cpp traction.hpp, through
test/core_check.cpp's "traction" core, line by line) fed every STATE (200 Hz) and IMU sample (100 Hz) as the robot
computer gets them, and every 10 ms a DRIVE_VEL_BODY CMD whose a_cap it sets (only while speeding up).

Each run: 0.6 s at rest, a step to 2 m/s in body direction theta (yaw held) for 1.6 s, a step to 0 for 1.0 s. Floors:
the catalog's rollers on a hard floor (mu 0.9), dusty (0.5), polished (0.35), and a polished strip (0.25) the robot
starts on. Logged per run: the cuts; how far the wheels ran ahead of the ground (the commanded velocity less the
true one, peak, m/s); the time to a true 1.5 m/s; the odometry's error at the end (the firmware's wheel + gyro pose
against the truth: what slip costs SLAM and the lidar guard).

  python traction_control.py [--quick] [--workers N]      -> results/traction_control.json + .md
  python traction_control.py one FLOOR THETA on|off       one run, printed
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from common import RESULTS, pool  # noqa: E402  (puts the sim on the path)
import robot_export as E  # noqa: E402
from robot_model import build_xml  # noqa: E402
from sil_link import SimLink  # noqa: E402  (puts ros/src on the path)
from sil_robot import SilRobot  # noqa: E402
from omni_mcu import protocol as PR  # noqa: E402

ROS_SRC = Path(__file__).resolve().parents[3] / "ros" / "src"
sys.path.insert(0, str(ROS_SRC / "omni_cpp" / "test"))
from test_cores import build as build_core_check  # noqa: E402

OUT_JSON = RESULTS / "traction_control.json"
OUT_MD = RESULTS / "traction_control_2026-12-01.md"

REST, GO, STOP = 0.6, 1.6, 1.0
SPEED = 2.0
# floor: (wheel_mu, floor_patches)
FLOORS = {
    "hard 0.9": (0.9, ()),
    "dusty 0.5": (0.5, ()),
    "polished 0.35": (0.35, ()),
    "strip 0.25": (0.9, ((-1.0, -1.0, 1.2, 1.0, 0.25),)),     # starts on it, leaves it at x 1.2
}
THETAS = (0.0, 45.0, 90.0)


@dataclass(frozen=True)
class Case:
    floor: str
    theta: float
    on: bool
    shortfall: float = 0.2         # the core's traction_shortfall (m/s) and traction_persist (s): robot.yaml's
    persist: float = 0.02

    @property
    def name(self) -> str:
        return f"{self.floor} th{self.theta:g} {'on' if self.on else 'off'}"


class Core:
    """The C++ traction core through core_check, line by line (each answer flushed)."""

    def __init__(self, on: bool, shortfall: float = 0.2, persist: float = 0.02):
        exe = build_core_check()
        self.p = subprocess.Popen([str(exe), "traction"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                  bufsize=1)
        # traction.hpp's defaults (= robot.yaml), on or off
        self.send(f"cfg {1 if on else 0} 0.08 {shortfall} 0.6 {persist} 0.7 0.8 0.3 2.0 4.5 0.02 0.02 0.9 0.5 0.1")
        self.send("mount 0 0 0 0 0 1")                     # the sim's IMU: the base's centre, the body's axes

    def send(self, line: str):
        self.p.stdin.write(line + "\n")

    def ask(self, line: str) -> list:
        self.send(line)
        self.p.stdin.flush()
        return [float(x) for x in self.p.stdout.readline().split()]

    def close(self):
        try:
            self.p.stdin.close()
            self.p.wait(timeout=5)
        except Exception:                                  # noqa: BLE001
            self.p.kill()


def build(c: Case):
    mu, patches = FLOORS[c.floor]
    p = E.arm_d435_params(wheel_model="rollers", area_size=(12.0, 12.0), home_xy=(0.0, 0.0), wall_height=0.3,
                          wheel_mu=mu, floor_patches=patches)
    m = mujoco.MjModel.from_xml_string(build_xml(p))
    d = mujoco.MjData(m)
    adr = m.joint("base").qposadr[0]
    yaw = -math.radians(c.theta)                           # body direction theta = world +x
    d.qpos[adr:adr + 2] = (0.0, 0.0)
    d.qpos[adr + 3:adr + 7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    mujoco.mj_forward(m, d)
    return p, m, d, yaw


def run_case(c: Case, keep_log: bool = False) -> dict:
    p, m, d, yaw0 = build(c)
    r = SilRobot(m, d, p, seed=0)
    r.arm.set_pose(E.ARM_POSES["stow"], snap=True)
    mujoco.mj_forward(m, d)
    link = SimLink(r, seed=0)
    core = Core(c.on, c.shortfall, c.persist)
    th = math.radians(c.theta)
    t_end = REST + GO + STOP
    t_cmd = 0.0
    last = None                                            # the last STATE
    log = []                                               # t, v_cmd body x, y, v_true body x, y, cap, short, slip
    t_wall = time.time()
    base = m.body("base").id
    try:
        while d.time < t_end:
            t = d.time
            for msg in link.poll(t):
                if isinstance(msg, PR.State):
                    last = msg
                    driving = msg.mode == 2 and msg.drive_mode == PR.DRIVE_VEL_BODY
                    core.send(f"state {msg.t_mcu_us * 1e-6} {msg.v_cmd_x} {msg.v_cmd_y} {msg.yaw} {msg.slip} "
                              f"{1 if driving else 0}")
                elif isinstance(msg, PR.Imu):
                    core.send("imu {} {} {} {} {} {} {} {} {} {} {}".format(msg.t_mcu_us * 1e-6, *msg.quat, *msg.gyro,
                                                                         *msg.accel))
            if t >= t_cmd - 1e-9:
                t_cmd = t + 0.01
                v = SPEED if REST <= t < REST + GO else 0.0
                vx, vy = v * math.cos(th), v * math.sin(th)
                cap = core.ask(f"for {vx} {vy} 0")[0]
                link.send(PR.Command(drive_mode=PR.DRIVE_VEL_BODY, a=vx, b=vy, c=0.0, flags=PR.CMD_HOLD_YAW,
                                     a_cap=cap), t)
                st = core.ask("st")
                if last is not None:
                    yw = float(r.pose()[2])
                    cy, sy = math.cos(yw), math.sin(yw)
                    vw = d.sensor("base_linvel").data
                    ys = last.yaw
                    cb, sb = math.cos(ys), math.sin(ys)
                    log.append((t, cb * last.v_cmd_x + sb * last.v_cmd_y, -sb * last.v_cmd_x + cb * last.v_cmd_y,
                                cy * vw[0] + sy * vw[1], -sy * vw[0] + cy * vw[1], st[0], st[5], st[7], st[2]))
            r.step()
        # the odometry's error: the firmware's pose (odom frame = the start's heading) against the truth
        pose = r.pose()
        dx, dy = pose[0], pose[1]
        c0, s0 = math.cos(yaw0), math.sin(yaw0)
        true_odom = np.array([c0 * dx + s0 * dy, -s0 * dx + c0 * dy])
        odom = np.array([last.x, last.y])
        odom_err = float(np.linalg.norm(odom - true_odom))
        travelled = float(np.linalg.norm(true_odom))
    finally:
        core.close()
        r.close()
    L = np.array(log)
    go = (L[:, 0] >= REST) & (L[:, 0] < REST + GO)
    ahead = np.hypot(L[:, 1] - L[:, 3], L[:, 2] - L[:, 4])
    speed = np.hypot(L[:, 3], L[:, 4])
    reach = L[go & (speed >= 1.5), 0]
    return dict(case=c.name, floor=c.floor, theta=c.theta, on=c.on, cuts=int(L[-1, 8]),
                min_cap=float(L[L[:, 5] > 0, 5].min()) if (L[:, 5] > 0).any() else None,
                ahead_peak=round(float(ahead[go].max()), 3), ahead_mean=round(float(ahead[go].mean()), 3),
                t_to_1p5=round(float(reach[0] - REST), 3) if len(reach) else None,
                slip_peak=round(float(L[go, 7].max()), 3), short_peak=round(float(L[go, 6].max()), 2),
                odom_err=round(odom_err, 3), travelled=round(travelled, 2), wall_s=round(time.time() - t_wall, 1),
                **(dict(log=L.round(4).tolist()) if keep_log else {}))


def cases(quick: bool, shortfall: float = 0.2, persist: float = 0.02) -> list:
    floors = ("hard 0.9", "polished 0.35") if quick else tuple(FLOORS)
    thetas = (0.0,) if quick else THETAS
    return [Case(f, th, on, shortfall, persist) for f in floors for th in thetas for on in (False, True)]


def report(rows: list) -> str:
    by = {(r["floor"], r["theta"], r["on"]): r for r in rows}
    out = ["# Traction control on the simulated arm robot (Dec 1 2026)", "",
           "Generated by `studies/traction_control.py` (its docstring has the method). **Simulation only**: MuJoCo "
           "rollers on uniform floors (the friction values are estimates), the arm robot's C++ firmware in the loop "
           "(adult profile), the C++ traction core with `robot.yaml`'s values as `mcu_link` runs it. A step to 2 m/s "
           "and back to 0, yaw held.", "",
           "Ahead = how far the commanded velocity ran ahead of the true one (the wheels spinning), peak over the "
           "start; odometry error = the firmware's pose against the truth after the run.", "",
           "| Floor | Dir | Cuts (on) | Lowest cap | Ahead peak off → on (m/s) | To 1.5 m/s off → on (s) | "
           "Odometry error off → on (m) | Slip / shortfall peak (off) |",
           "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    for (f, th, on), r in sorted(by.items()):
        if on:
            continue
        n = by.get((f, th, True))
        if n is None:
            continue
        tt = lambda x: "–" if x is None else f"{x:.2f}"   # noqa: E731
        out.append(f"| {f} | {th:g}° | {n['cuts']} | {tt(n['min_cap'])} | {r['ahead_peak']:.2f} → "
                   f"{n['ahead_peak']:.2f} | {tt(r['t_to_1p5'])} → {tt(n['t_to_1p5'])} | {r['odom_err']:.3f} → "
                   f"{n['odom_err']:.3f} | {r['slip_peak']:.2f} / {r['short_peak']:.2f} m/s |")
    out += ["", "Reading it (Dec 1, the defaults 0.2 m/s wheel lead / 0.08 m/s wheel slip, 20 ms):", "",
            "- **No cut on the good floor** in any direction (0.15 m/s cut once sideways and slowed that start from "
            "0.49 to 0.75 s: `traction_control_sweep_0.15_0.02.md`).",
            "- **Slippery floors:** the wheels run about half as far ahead and the odometry's error falls by roughly "
            "half (most on the polished floor), the time to speed unchanged: grip, not pace, is what it buys. Ahead "
            "never goes to 0: the cut comes after the lead has built to the trigger, and the wheels only come back by "
            "the gap between the floor's grip and the cap.",
            "- **All four wheels slip alike** on a uniform floor (STATE.slip stays at 0.03-0.13 m/s): the IMU's lead does "
            "the work; the wheels' disagreement matters where one or two wheels lose grip.",
            "- Not covered: a floor that changes under some wheels only, rugs and thresholds while speeding up, the "
            "real BNO085's filtering and the real floors' friction (VERIFY on the robot); braking is never capped."]
    return "\n".join(out) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", nargs="?", default="all")
    ap.add_argument("args", nargs="*")
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--shortfall", type=float, default=0.2, help="m/s (a sweep: results to *_sweep_*.json only)")
    ap.add_argument("--persist", type=float, default=0.02, help="s")
    a = ap.parse_args()
    if a.cmd == "one":                     # one run, printed; its log (every 10 ms: t, v_cmd body x y, v_true body x
        f, th, on = a.args[:3]             # y, cap, shortfall, slip, cuts) to the 4th argument's path if given
        res = run_case(Case(f, float(th), on == "on"), keep_log=len(a.args) > 3)
        if len(a.args) > 3:
            Path(a.args[3]).write_text(json.dumps(res.pop("log")))
        print(json.dumps(res, indent=1))
        return
    cs = cases(a.quick, a.shortfall, a.persist)
    sweep = (a.shortfall, a.persist) != (0.2, 0.02)
    rows = []
    from concurrent.futures import as_completed
    with pool(a.workers) as ex:
        for fut in as_completed([ex.submit(run_case, c) for c in cs]):
            res = fut.result()
            rows.append(res)
            print(f"{len(rows)}/{len(cs)} {res['case']}: cuts {res['cuts']}, ahead {res['ahead_peak']}, "
                  f"to 1.5 {res['t_to_1p5']}, odom {res['odom_err']} ({res['wall_s']} s)", flush=True)
    if sweep:
        out = RESULTS / f"traction_control_sweep_{a.shortfall:g}_{a.persist:g}.md"
    else:
        OUT_JSON.write_text(json.dumps(rows, indent=1), encoding="utf-8")
        out = OUT_MD
    out.write_text(report(rows), encoding="utf-8")
    print(f"-> {out}")


if __name__ == "__main__":
    main()
