"""Replay a flight recording's MCU black box on the v12 as-built robot and score the sim against the real one.

The plant replay: each wheel's motor model (v11 DriveActuator, the AK40-10's speed loop, its 5.5 ms command lag) is fed
the wheel speed the real firmware commanded (the black box's STATE wheel_cmd, ~190 Hz, linear across its gaps), whatever
mode made it (AUTO through the firmware's ramp, or RAW: the sticks straight to the wheels). The floor, rollers, pods and
mass are the sim's; the real robot's IMU and the sim's BNO085 (moved to the robot's mount, asbuilt.model_xml) go through
the same code into base_link. Scored the same way for both (metrics()):

  track    each wheel's speed against its command (rad/s rms): the motor model
  current  the motors' current against the wheels' acceleration (A per rad/s^2): mass x torque constant
  grip     how much of the wheels' acceleration the body got (the IMU), by how hard the wheels accelerated; the most the
           body held for 0.1 s
  turn     the gyro's yaw rate over the wheels' (J+): the rollers' sideways creep in a turn
  vib      the vertical acceleration above ~11 Hz (rms) by speed, and its spectral peak
  slip     the wheels' disagreement (STATE slip: the residual of the 4-to-3 fit, m/s) p95

  python replay.py DIR [--t0 S --t1 S] [--set k=v ...] [--out JSON]      DIR = the black box's tables (mcu_log.py)
  python replay.py DIR --real-only                                       the real robot's numbers alone

DIR may also be the MCU's SD log's tables (ros/tools/sd_log.py, Dec 2: <name>_sd/, the same state.csv / imu.csv
columns): no link gaps, the wheels' commands at 1 kHz, and the BNO085's accelerometer at 500 Hz. The scores compare like
with like: the real fast IMU averaged into the sim's 100 Hz reports (the sim's BNO085 averages over each report, as the
robot's firmware now builds its 100 Hz samples), and the real robot's vibration at the full rate printed beside them
("vib fast": what the 100 Hz reports understate).
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import asbuilt as A  # noqa: E402   (puts v11 on the path)

J_PINV = np.array([[-0.0247487373, -0.0247487373, 0.0247487373, 0.0247487373],
                   [0.0247487373, -0.0247487373, -0.0247487373, 0.0247487373],
                   [0.119863014, 0.119863014, 0.119863014, 0.119863014]])
G = 9.7059                        # the BNO085's g at rest (imu_link_mount, measured)
AK_LAT = 0.0055


def load(path: Path) -> dict:
    with open(path, newline="") as f:
        r = csv.reader(f)
        head = next(r)
        rows = list(r)
    out = {}
    for j, h in enumerate(head):
        try:
            out[h] = np.array([float(row[j]) if row[j] != "" else np.nan for row in rows])
        except ValueError:
            pass
    return out


def qmat(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def real_data(d: Path, t0: float | None, t1: float | None) -> dict:
    s, im = load(d / "state.csv"), load(d / "imu.csv")
    T0 = s["t_mcu"][0]
    ts, ti = s["t_mcu"] - T0, im["t_mcu"] - T0
    W = np.vstack([s[f"wheel_vel_{k}"] for k in range(4)]).T
    Wc = np.vstack([s[f"wheel_cmd_{k}"] for k in range(4)]).T
    I = np.vstack([s[f"wheel_cur_{k}"] for k in range(4)]).T
    moving = np.where(np.abs(Wc).max(1) > 0.05)[0]
    a = ts[moving[0]] - 1.0 if t0 is None else t0
    b = ts[moving[-1]] + 1.5 if t1 is None else t1
    ks, ki = (ts >= a) & (ts <= b), (ti >= a) & (ti <= b)
    gaps = [(ts[i], ts[i + 1]) for i in np.where(np.diff(ts) > 0.03)[0] if a <= ts[i] <= b]
    rec = dict(t0=a, t1=b, ts=ts[ks] - a, W=W[ks], Wc=Wc[ks], I=I[ks], slip=s["slip"][ks],
               ti=ti[ki] - a, q=np.vstack([im[f"quat_{k}"] for k in range(4)]).T[ki],
               g=np.vstack([im[f"gyro_{k}"] for k in range(3)]).T[ki],
               a=np.vstack([im[f"accel_{k}"] for k in range(3)]).T[ki],
               gaps=[(x - a, y - a) for x, y in gaps], mode=s["mode"][ks], rcdir=s["rc_direct"][ks])
    rec["sd"] = (d / "motor.csv").exists()                  # the MCU's SD log (sd_log.py)
    if rec["sd"]:
        # the commands at the tick's 1 kHz (the SD log's tick.csv), not just STATE's 200 Hz
        tk = load(d / "tick.csv")
        tt = tk["t"] - T0
        kt = (tt >= a) & (tt <= b)
        rec["ts_cmd"], rec["Wc_cmd"] = tt[kt] - a, np.vstack([tk[f"c{k}"] for k in range(4)]).T[kt]
        rec["P"] = np.vstack([s[f"wheel_pos_{k}"] for k in range(4)]).T[ks]   # each wheel's measured angle, rad
    return rec


def imu_rate(x: dict) -> float:
    return 1.0 / float(np.median(np.diff(x["ti"])))


def decimate_imu(x: dict, hz: float = 100.0) -> dict:
    """The IMU averaged over blocks into hz reports (as the sim's BNO085 and the robot's firmware build them)."""
    k = int(round(imu_rate(x) / hz))
    if k <= 1:
        return x
    n = (len(x["ti"]) // k) * k
    y = dict(x)
    y["ti"] = x["ti"][:n].reshape(-1, k).mean(1)
    for key in ("g", "a"):
        y[key] = x[key][:n].reshape(-1, k, 3).mean(1)
    y["q"] = x["q"][k - 1:n:k]
    return y


# ---------------------------------------------------------------------------------------------------------- the sim
def simulate(rec: dict, overrides: dict, frames_set: str = "in_use", mass_kg=None, cg_z=None, verbose=False) -> dict:
    import mujoco
    from sil_robot import SilRobot
    ov, tread = A.split(overrides)
    p = A.params(frames_set, area_size=(60.0, 60.0), home_xy=(0.0, 0.0), wall_height=0.3, **ov)
    m, d = A.compile_model(p, frames_set, mass_kg, cg_z, tread)

    class Plant(SilRobot):
        """SilRobot's physics and sensors; each motor fed the recorded command (no firmware)."""

        def pre_step(self):
            dt, dd, mm = self.m.opt.timestep, self.d, self.m
            if self.cpp is not None:
                self.cpp.pre(dt)
            else:
                if self.contacts is not None:
                    self.contacts.pre_step()
                self._tick += 1
                if self._tick % self.floor_div == 0:
                    for hook in self.floor:
                        hook.pre_step()
            tc = dd.time - AK_LAT
            v_bus = self.battery.v
            tsc, Wcc = (rec["ts_cmd"], rec["Wc_cmd"]) if rec.get("sd") else (rec["ts"], rec["Wc"])
            for k, drv in enumerate(self.drives):
                cmd = float(np.interp(tc, tsc, Wcc[:, k])) if tc > 0 else 0.0
                a = self.a_wheel[k]
                ctrl, (lo, hi) = drv.command(cmd, dd.qvel[self.j_drive_v[k]], v_bus, dt)
                dd.ctrl[a] = ctrl
                mm.actuator_forcerange[a] = (lo, hi)
            if self.arm is not None and (self.cpp is None or self.cpp.arm is None):
                self.arm.step(dt)

    r = Plant(m, d, p, seed=0)
    r.arm.set_pose(A.E.ARM_POSES["stow"], snap=True)
    mujoco.mj_forward(m, d)
    T = rec["ts"][-1]
    out_s, out_i = [], []
    t_next = 0.0
    wall = time.time()
    # each wheel's normal force on the floor (the sum over its rollers' contacts), sampled with the wheels
    wheel_of = {}
    for k in range(4):
        for j in range(p.omni.n_rollers):
            try:
                wheel_of[m.geom(f"roller{k + 1}_{j}").id] = k
            except KeyError:
                pass
    floor_id = m.geom("floor").id
    f6 = np.zeros(6)

    def normals():
        n = [0.0, 0.0, 0.0, 0.0]
        for c in range(d.ncon):
            con = d.contact[c]
            g1, g2 = con.geom1, con.geom2
            k = wheel_of.get(g2 if g1 == floor_id else g1 if g2 == floor_id else -1)
            if k is None:
                continue
            mujoco.mj_contactForce(m, d, c, f6)
            n[k] += abs(f6[0])
        return n
    while d.time < T:
        r.step()
        t = d.time
        rd = r.readings
        if rd is not None and rd.imu3 is not None and (not out_i or rd.imu3[0] > out_i[-1][0] + 1e-9):
            ts_, q, g, a = rd.imu3
            out_i.append((ts_, *q, *g, *a))
        if t >= t_next - 1e-9:
            t_next = t + 0.005
            W = [float(d.qvel[r.j_drive_v[k]]) for k in range(4)]
            Ic = [float(r.drives[k].i_phase) for k in range(4)]
            Wc = [float(np.interp(t, rec["ts"], rec["Wc"][:, k])) for k in range(4)]
            out_s.append((t, *Wc, *W, *Ic, *normals()))
        if verbose and int(t) != int(t - m.opt.timestep):
            print(f"  sim {t:.0f}/{T:.0f} s ({time.time() - wall:.0f} s wall)", flush=True)
    r.close()
    S, Im = np.array(out_s), np.array(out_i)
    W = S[:, 5:9]
    tw = (J_PINV @ W.T).T
    resid = W - (np.linalg.pinv(J_PINV) @ tw.T).T          # what the 3 dof can't explain: the firmware's slip
    slip = np.sqrt(np.mean(resid ** 2, 1)) * 0.07
    return dict(ts=S[:, 0], Wc=S[:, 1:5], W=W, I=S[:, 9:13], N=S[:, 13:17], slip=slip, ti=Im[:, 0],
                q=Im[:, 1:5], g=Im[:, 5:8], a=Im[:, 8:11], gaps=rec["gaps"], wall_s=time.time() - wall)


# ------------------------------------------------------------------------------------------------------- scoring
def smooth(x, t, tau):
    k = max(1, int(round(tau / max(np.median(np.diff(t)), 1e-4))))
    return np.convolve(x, np.ones(k) / k, "same")


def metrics(x: dict, mount=None) -> dict:
    xyz, qm = mount or A.imu_mount()
    Rm = qmat(*qm)
    ts, W, Wc, I, ti = x["ts"], x["W"], x["Wc"], x["I"], x["ti"]
    ok_s = np.ones(len(ts), bool)
    ok_i = np.ones(len(ti), bool)
    for g0, g1 in x["gaps"]:                                # the real link's drops, out of both
        ok_s &= ~((ts > g0 - 0.3) & (ts < g1 + 0.3))
        ok_i &= ~((ti > g0 - 0.3) & (ti < g1 + 0.3))
    tw = (J_PINV @ W.T).T
    vx, vy, wzw = tw[:, 0], tw[:, 1], tw[:, 2]
    sp = np.hypot(vx, vy)
    out = {}
    mv = (np.abs(Wc).max(1) > 1) & ok_s
    out["track_rms"] = round(float(np.sqrt(np.mean((W - Wc)[mv] ** 2))), 3)
    # current per wheel acceleration: |i| against |dw/dt| (60 ms smoothing), slope through the origin above 20 rad/s^2
    dw = np.vstack([np.gradient(smooth(W[:, k], ts, 0.06), ts) for k in range(4)]).T
    sel = (np.abs(dw) > 20) & ok_s[:, None]
    out["amps_per_rads2"] = round(float(np.sum(np.abs(I[sel]) * np.abs(dw[sel])) / np.sum(dw[sel] ** 2)), 4)
    out["i_p99"] = round(float(np.percentile(np.abs(I[mv]), 99)), 2)
    # IMU into base_link, gravity out with its own orientation
    q, a, g = x["q"], x["a"], x["g"]
    lin = np.array([a[k] - qmat(q[k, 1], q[k, 2], q[k, 3], q[k, 0]).T @ np.array([0, 0, G]) for k in range(len(a))])
    ab, gb, rawb = lin @ Rm.T, g @ Rm.T, a @ Rm.T
    rest = np.interp(ti, ts, sp) < 0.005
    if rest.sum() > 20:
        ab[:, :2] -= ab[rest, :2].mean(0)
    rx, ry = xyz[0], xyz[1]
    vxs, vys, wzs = smooth(vx, ts, 0.03), smooth(vy, ts, 0.03), np.interp(ts, ti, smooth(gb[:, 2], ti, 0.03))
    axw = np.gradient(vxs, ts) - wzs * vys
    ayw = np.gradient(vys, ts) + wzs * vxs
    al = np.gradient(wzs, ts)
    AXW = smooth(np.interp(ti, ts, axw - al * ry - wzs ** 2 * rx), ti, 0.04)
    AYW = smooth(np.interp(ti, ts, ayw + al * rx - wzs ** 2 * ry), ti, 0.04)
    AXI, AYI = smooth(ab[:, 0], ti, 0.04), smooth(ab[:, 1], ti, 0.04)
    aw, ai = np.hypot(AXW, AYW), np.hypot(AXI, AYI)
    grip = {}
    for lo, hi in [(1, 2), (2, 3), (3, 4), (4, 6), (6, 10), (10, 30)]:
        b = ok_i & (aw >= lo) & (aw < hi)
        if b.sum() > 8:
            grip[f"{lo}-{hi}"] = dict(n=int(b.sum()), got=round(float(np.median((AXW * AXI + AYW * AYI)[b] / aw[b] ** 2)), 3),
                                      body=round(float(np.median(ai[b])), 2))
    out["grip"] = grip
    out["held_0p1s"] = round(float(smooth(ai, ti, 0.1)[ok_i].max()), 2)
    out["body_a_p99"] = round(float(np.percentile(ai[ok_i], 99)), 2)
    gz = np.interp(ts, ti, smooth(gb[:, 2], ti, 0.03))
    turn = {}
    for lab, m_ in [("slow", sp < 0.5), ("mid", (sp >= 0.5) & (sp < 1.5))]:
        s_ = m_ & ok_s & (np.abs(wzw) > 0.3)
        if s_.sum() > 30:
            turn[lab] = round(float(np.sum(gz[s_] * wzw[s_]) / np.sum(wzw[s_] ** 2)), 3)
    out["turn"] = turn
    # vibration: 1 s windows of contiguous IMU, the vertical specific force above ~11 Hz (a 0.09 s box removed: 9
    # samples at 100 Hz; the windows and the box scale with the IMU's rate, so the SD log's 500 Hz reads the same way)
    spi = np.interp(ti, ts, sp)
    rows = []
    fs = 1.0 / float(np.median(np.diff(ti)))
    nw, nb = int(round(fs)), int(round(0.09 * fs)) | 1
    for k0 in range(0, len(ti) - nw, nw // 2):
        sl = slice(k0, k0 + nw)
        if np.max(np.diff(ti[sl])) > 0.03 or not ok_i[sl].all():
            continue
        z = rawb[sl, 2]
        hz = (z - np.convolve(z, np.ones(nb) / nb, "same"))[nb // 2 + 1:-(nb // 2 + 1)]
        f = np.fft.rfftfreq(len(hz), np.median(np.diff(ti[sl])))
        P = np.abs(np.fft.rfft(hz * np.hanning(len(hz)))) ** 2
        rows.append((spi[sl].mean(), hz.std(), f[np.argmax(P[3:]) + 3]))
    R = np.array(rows) if rows else np.zeros((0, 3))
    vib = {}
    for lo, hi in [(0.0, 0.02), (0.3, 0.7), (0.7, 1.1), (1.1, 1.6), (1.6, 2.3)]:
        b = (R[:, 0] >= lo) & (R[:, 0] < hi)
        if b.sum():
            vib[f"{lo}-{hi}"] = dict(n=int(b.sum()), z_rms=round(float(np.median(R[b, 1])), 2),
                                     peak_hz=round(float(np.median(R[b, 2])), 1))
    out["vib"] = vib
    out["slip_p95"] = round(float(np.percentile(x["slip"][mv], 95)), 3)
    return out


def compare(real: dict, sim: dict) -> str:
    L = []
    def row(name, a, b):
        L.append(f"  {name:34s} real {a!s:>10}   sim {b!s:>10}")
    for k in ("track_rms", "amps_per_rads2", "i_p99", "held_0p1s", "body_a_p99", "slip_p95"):
        row(k, real.get(k), sim.get(k))
    for k in sorted(set(real["grip"]) | set(sim["grip"]), key=lambda s: float(s.split("-")[0])):
        row(f"grip {k} m/s^2: body got / body a", f"{real['grip'].get(k, {}).get('got', '-')}/{real['grip'].get(k, {}).get('body', '-')}",
            f"{sim['grip'].get(k, {}).get('got', '-')}/{sim['grip'].get(k, {}).get('body', '-')}")
    for k in ("slow", "mid"):
        row(f"turn gyro/wheels {k}", real["turn"].get(k), sim["turn"].get(k))
    for k in sorted(set(real["vib"]) | set(sim["vib"])):
        row(f"vib {k} m/s: z rms / peak Hz", f"{real['vib'].get(k, {}).get('z_rms', '-')}/{real['vib'].get(k, {}).get('peak_hz', '-')}",
            f"{sim['vib'].get(k, {}).get('z_rms', '-')}/{sim['vib'].get(k, {}).get('peak_hz', '-')}")
    return "\n".join(L)


def score(real: dict, sim: dict) -> float:
    """One number for fit.py: grip curve, held, turn and vibration errors, each scaled to its size."""
    e = []
    for k, v in real["grip"].items():
        if k in sim["grip"]:
            e.append((sim["grip"][k]["body"] - v["body"]) / 1.0)
    e.append((sim["held_0p1s"] - real["held_0p1s"]) / 1.0)
    for k, v in real["turn"].items():
        if k in sim["turn"]:
            e.append((sim["turn"][k] - v) / 0.1)
    for k, v in real["vib"].items():
        if k in sim["vib"] and k != "0.0-0.02":
            e.append((sim["vib"][k]["z_rms"] - v["z_rms"]) / max(1.0, 0.3 * v["z_rms"]))
    return float(np.sqrt(np.mean(np.square(e)))) if e else float("inf")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("--t0", type=float)
    ap.add_argument("--t1", type=float)
    ap.add_argument("--set", nargs="*", default=[], help="SimParams overrides k=v")
    ap.add_argument("--mass", type=float)
    ap.add_argument("--real-only", action="store_true")
    ap.add_argument("--out")
    a = ap.parse_args()
    rec = real_data(Path(a.dir), a.t0, a.t1)
    fast = imu_rate(rec) > 150.0                            # the SD log's 500 Hz accelerometer
    real = metrics(decimate_imu(rec) if fast else rec)      # like with like: the sim's IMU reports at 100 Hz
    real_fast = metrics(rec) if fast else None
    if a.real_only:
        print(json.dumps(dict(real, vib_fast=real_fast["vib"]) if fast else real, indent=1))
        return
    ov = {}
    for kv in a.set:
        k, v = kv.split("=")
        ov[k] = float(v)
    sim = simulate(rec, ov, mass_kg=a.mass, verbose=True)
    sm = metrics(sim)
    print(f"window {rec['t0']:.1f}-{rec['t1']:.1f} s of the recording, {len(rec['gaps'])} link gaps excluded; "
          f"overrides {ov} mass {a.mass or A.MASS_KG}; sim {sim['wall_s']:.0f} s wall")
    print(compare(real, sm))
    if fast:
        for k, v in sorted(real_fast["vib"].items()):
            print(f"  {'vib fast ' + k + ' m/s (real, ' + str(round(imu_rate(rec))) + ' Hz)':34s} z rms {v['z_rms']} / "
                  f"peak {v['peak_hz']} Hz")
    print(f"  score {score(real, sm):.3f}")
    if a.out:
        Path(a.out).write_text(json.dumps(dict(overrides=ov, mass=a.mass or A.MASS_KG, real=real, sim=sm,
                                               real_vib_fast=real_fast["vib"] if fast else None,
                                               score=score(real, sm)), indent=1))


if __name__ == "__main__":
    main()
