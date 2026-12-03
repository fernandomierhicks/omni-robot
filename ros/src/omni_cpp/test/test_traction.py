"""omni_cpp's traction control (traction.hpp: mcu_link lowers the CMD's a_cap when the wheels slip while the base speeds
up) through test/core_check.cpp's "traction" core. No Python twin: the inputs here are synthetic starts with known
physics (the firmware's jerk-limited command, a body that follows it or doesn't, an IMU off the spin centre, tilted,
biased) and the checks are the cap's law worked by hand. The closed loop on the simulated robot is
simulation/v11 sil/studies/traction_control.py.
    & $py -m pytest -q ros/src/omni_cpp/test/test_traction.py
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from test_cores import run

G = 9.80665
# the defaults (traction.hpp TractionConfig): enable slip shortfall min_accel persist cut a_min hold recover a_free tau lag
DEF = dict(enable=1, slip=0.08, short=0.2, min_accel=0.6, persist=0.02, cut=0.7, a_min=0.8, hold=0.3, recover=2.0,
           a_free=4.5, tau=0.02, lag=0.02, margin=0.9, leak=0.5, grip_tau=0.1)
MOUNT = (0.091, 0.014, 0.0, 0.0, 0.0, 1.0)              # sensor_mounts.json's as-built estimate, axes as the body's


def cfg_line(**kw) -> str:
    c = dict(DEF, **kw)
    return "cfg " + " ".join(str(c[k]) for k in DEF)


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def quat_wxyz(R) -> tuple:
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return (0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    return ((R[k, j] - R[j, k]) / s, *q)


def ramp(t, t0, t1, a, jerk=40.0):
    """The firmware's jerk-limited acceleration: up at `jerk` from t0 to a, held, down at `jerk` from t1."""
    if t < t0:
        return 0.0
    up = min(jerk * (t - t0), a)
    return max(0.0, min(up, a - jerk * (t - t1))) if t > t1 else up


def drive(dur, a_cmd, *, a_true=None, slip=None, yaw=lambda t: 0.3, wz=lambda t: 0.0, pitch=lambda t: 0.0,
          driving=True, mount=MOUNT, mount_yaw=0.0, bias=(0.0, 0.0), noise=0.0, lag=0.02, queries=(), cfg=None,
          seed=0):
    """Run the core over `dur` s: STATE at 200 Hz (v_cmd integrated from a_cmd(t), odom frame (ax, ay)), IMU at 100 Hz
    reading the body's true acceleration a_true(t) (odom frame; default: the command `lag` s late), and `st` after
    every STATE. queries: (t, vx_body, vy_body, req) -> `for` after the first STATE at or past t.
    Returns (rows: t, cap, active, events, a_cmd, a_meas, shortfall, imu, slip; the queries' answers)."""
    rng = np.random.default_rng(seed)
    a_true = a_true or (lambda t: a_cmd(t - lag))
    slip = slip or (lambda t: 0.0)
    Rm = rot_z(mount_yaw)                                  # imu_link in base_link
    lines = [cfg or cfg_line()]
    if mount is not None:
        q = quat_wxyz(Rm)
        lines.append("mount {} {} {} {} {} {}".format(mount[0], mount[1], q[1], q[2], q[3], q[0]))
    r = np.array(mount[:2] if mount is not None else (0.0, 0.0))
    v = np.zeros(2)
    dt = 0.001
    ts = []
    qs = list(queries)
    n = int(round(dur / dt))
    wz_prev = wz(0.0)
    for i in range(n + 1):
        t = i * dt
        if i % 10 == 0:                                    # the IMU, 100 Hz
            psi, w = yaw(t), wz(t)
            alpha = (w - wz_prev) / 0.01 if i else 0.0
            wz_prev = w
            Rwb = rot_z(psi) @ rot_y(pitch(t))
            ac_b = rot_z(psi).T @ np.array([*a_true(t), 0.0])          # the spin centre's, body frame (level)
            lever = np.array([-alpha * r[1] - w * w * r[0], alpha * r[0] - w * w * r[1], 0.0])
            f_w = Rwb @ (ac_b + lever) + np.array([0.0, 0.0, G])       # specific force, world
            Rwi = Rwb @ Rm
            f_i = Rwi.T @ f_w + np.array([*bias, 0.0]) + rng.normal(0, noise, 3)
            g_i = Rm.T @ np.array([0.0, 0.0, w])
            q = quat_wxyz(Rwi)
            lines.append("imu {} {} {} {} {} {} {} {} {} {} {}".format(t, *q, *g_i, *f_i))
        if i % 5 == 0:                                     # STATE, 200 Hz
            lines.append(f"state {t} {v[0]} {v[1]} {yaw(t)} {slip(t)} {1 if driving else 0}")
            lines.append("st")
            ts.append(t)
            while qs and qs[0][0] <= t + 1e-12:
                _, vx, vy, req = qs.pop(0)
                lines.append(f"for {vx} {vy} {req}")
                ts.append(None)
        v += np.array(a_cmd(t)) * dt
    out = run("traction", lines)
    rows, answers = [], []
    for t, ln in zip(ts, out):
        x = [float(s) for s in ln.split()]
        if t is None:
            answers.append(x[0])
        else:
            rows.append([t, *x])
    return np.array(rows), answers


def along_x(f):
    return lambda t: (f(t), 0.0)


START = 0.5                                                # s of rest first (the IMU's offset is learnt at rest)


def test_a_clean_start_is_never_capped_even_with_a_noisy_imu_off_the_centre():
    """Rest, then the adult profile's hard start (3 m/s^2) to 1.8 m/s and a stop; the body follows 20 ms late."""
    a = along_x(lambda t: ramp(t, START, START + 0.6, 3.0) - ramp(t, START + 1.0, START + 1.6, 3.0))
    rows, _ = drive(2.4, a, noise=0.3)
    assert rows[-1, 3] == 0, "no cut on a floor that holds"
    assert rows[:, 6].max() < 0.1                           # the wheels' lead stays well under its trigger
    acc = rows[(rows[:, 0] > START + 0.45) & (rows[:, 0] < START + 0.6)]
    assert acc[:, 4] == pytest.approx(3.0, abs=0.05)        # the command it saw
    assert acc[:, 5] == pytest.approx(3.0, abs=0.4)         # and the IMU's, along it


def test_all_four_wheels_slipping_alike_cuts_the_cap_from_the_imu():
    """The command asks 3 m/s^2, the floor gives 1.0 (all four wheels spin alike: STATE.slip stays 0)."""
    a = along_x(lambda t: ramp(t, START, 9.0, 3.0))
    a_true = lambda t: (min(ramp(t - 0.02, START, 9.0, 3.0), 1.0), 0.0)      # noqa: E731
    q = [(START + 0.5, 1.5, 0.0, 0.0), (START + 0.5, 0.0, 0.0, 0.0), (START + 0.5, 1.5, 0.0, 1.0)]
    rows, ans = drive(START + 0.6, a, a_true=a_true, queries=q, noise=0.2)
    cut = rows[rows[:, 3] >= 1]
    assert len(cut), "no cut"
    t_cut = cut[0, 0]
    # the lead: the command's excess over 1 m/s^2 integrated (~0.05 m/s by its full 3 at START + 0.075, then 2 m/s^2
    # more) passes 0.3 m/s near START + 0.2 (+ lag), then persists 40 ms
    assert START + 0.15 < t_cut < START + 0.35
    # cut x what was asked, but no more than 0.9 x the ~1.0 m/s^2 the body reaches (the grip): one cut lands under it
    assert cut[0, 1] == pytest.approx(max(DEF["a_min"], min(0.7 * cut[0, 4], 0.9 * cut[0, 5])), abs=1e-6)
    assert cut[0, 1] < 1.0
    assert cut[0, 7] == 1 and cut[0, 6] > DEF["short"]
    cap = rows[rows[:, 0] <= START + 0.5 + 1e-9][-1, 1]    # the cap when asked (it keeps slipping: it cuts again)
    assert ans[0] == pytest.approx(cap)                     # speeding up: the cap
    assert ans[1] == 0.0                                    # stopping: never limited
    assert ans[2] == pytest.approx(min(1.0, cap))           # a tighter request (the arm out) stays


def test_one_wheel_slipping_shows_in_the_wheels_alone_without_an_imu():
    a = along_x(lambda t: ramp(t, START, 9.0, 3.0))
    slip = lambda t: 0.15 if t > START + 0.1 else 0.0       # noqa: E731
    rows, _ = drive(START + 0.4, a, slip=slip, mount=None)
    cut = rows[rows[:, 3] >= 1]
    assert len(cut) and cut[0, 7] == 0                      # no IMU: STATE.slip did it
    assert cut[0, 0] == pytest.approx(START + 0.1 + DEF["persist"], abs=0.006)


def test_slip_or_a_bump_at_steady_speed_is_no_start_and_a_short_bump_while_starting_is_ignored():
    """A rug edge cruising (slip 0.25 m/s for 0.15 s, the IMU jolted), and a 20 ms jolt during a start."""
    cruise = along_x(lambda t: ramp(t, START, START + 0.2, 2.0))            # 0.4 m/s, then constant
    slip = lambda t: 0.25 if 1.2 < t < 1.35 else 0.0       # noqa: E731
    jolt = lambda t: (-6.0 if 1.2 < t < 1.25 else 0.0, 0.0)                 # noqa: E731
    rows, _ = drive(1.6, cruise, slip=slip, a_true=lambda t: tuple(np.add(cruise(t - 0.02), jolt(t))))
    assert rows[-1, 3] == 0
    start = along_x(lambda t: ramp(t, START, 9.0, 3.0))
    bump = lambda t: (start(t - 0.02)[0] - (4.0 if START + 0.3 < t < START + 0.32 else 0.0), 0.0)   # noqa: E731
    rows, _ = drive(START + 0.5, start, a_true=bump)
    assert rows[-1, 3] == 0


def test_the_cap_holds_then_recovers_and_clears():
    a = along_x(lambda t: ramp(t, START, START + 0.3, 3.0))                  # ask, then cruise
    slip = lambda t: 0.2 if START + 0.1 < t < START + 0.2 else 0.0          # noqa: E731
    rows, ans = drive(START + 2.5, a, slip=slip, mount=None, queries=[(START + 2.4, 2.0, 0.0, 0.0)])
    i = int(np.argmax(rows[:, 3] >= 1))
    t0, cap0 = rows[i, 0], rows[i, 1]
    assert rows[-1, 3] == 1                                 # one cut: no second within hold, none after the slip ends
    held = rows[(rows[:, 0] >= t0) & (rows[:, 0] < t0 + DEF["hold"] - 0.006)]
    assert np.all(held[:, 1] == cap0)
    mid = rows[np.argmin(np.abs(rows[:, 0] - (t0 + DEF["hold"] + 0.5)))]
    assert mid[1] == pytest.approx(cap0 + DEF["recover"] * (mid[0] - t0 - DEF["hold"]), abs=0.02)
    t_clear = t0 + DEF["hold"] + (DEF["a_free"] - cap0) / DEF["recover"]
    after = rows[rows[:, 0] > t_clear + 0.01]
    assert len(after) and np.all(after[:, 2] == 0) and np.all(after[:, 1] == 0)
    assert ans[0] == 0.0                                    # no cap left: nothing sent


def test_repeated_slip_cuts_again_after_hold_down_to_a_min():
    a = along_x(lambda t: ramp(t, START, 9.0, 3.0))
    slip = lambda t: 0.3 if t > START + 0.1 else 0.0        # noqa: E731
    rows, _ = drive(START + 2.0, a, slip=slip, mount=None)
    caps = [rows[rows[:, 3] == k][0, 1] for k in range(1, int(rows[-1, 3]) + 1)]
    assert len(caps) >= 3
    assert caps[1] == pytest.approx(max(DEF["a_min"], 0.7 * caps[0]), abs=0.05)   # the command rides the cap
    assert min(caps) == pytest.approx(DEF["a_min"])


def test_off_never_caps_but_still_reports_what_it_sees():
    a = along_x(lambda t: ramp(t, START, 9.0, 3.0))
    a_true = lambda t: (min(ramp(t - 0.02, START, 9.0, 3.0), 1.0), 0.0)      # noqa: E731
    rows, ans = drive(START + 0.5, a, a_true=a_true, cfg=cfg_line(enable=0), queries=[(START + 0.4, 1.5, 0.0, 0.0)])
    assert rows[-1, 3] == 0 and ans[0] == 0.0
    assert rows[-1, 6] > DEF["short"]                             # the wheels' lead still shown (the page's chart)


def test_a_spinning_robot_reads_its_spin_centre_through_a_turned_mount():
    """Speeding up along odom x at 2 m/s^2 while spinning at 2 rad/s (the body acceleration turns), the IMU 9 cm
    ahead and turned 90 deg on its standoff: the turn's centripetal 0.36 m/s^2 and the axes are taken out."""
    a = along_x(lambda t: ramp(t, START, 9.0, 2.0))
    w = lambda t: 2.0 if t > 0.2 else 0.0                   # noqa: E731
    psi = lambda t: 0.3 + 2.0 * max(0.0, t - 0.2)           # noqa: E731
    rows, _ = drive(START + 0.8, a, yaw=psi, wz=w, mount_yaw=math.pi / 2, noise=0.1)
    assert rows[-1, 3] == 0 and rows[:, 6].max() < 0.1
    late = rows[rows[:, 0] > START + 0.5]
    assert np.all(np.abs(late[:, 5] - late[:, 4]) < 0.35)   # measured along the command = the command


def test_a_tilted_robot_and_a_biased_accelerometer_read_zero_at_rest():
    """Pitched 8 deg on a ramp with the accelerometer 0.25 / -0.2 m/s^2 off: gravity comes out by the rotation
    vector, the offset is learnt at rest, and a clean start after it isn't cut."""
    a = along_x(lambda t: ramp(t, 3.0, 9.0, 2.5))
    rows, _ = drive(3.7, a, pitch=lambda t: math.radians(8.0), bias=(0.25, -0.2), noise=0.1)
    assert rows[-1, 3] == 0
    acc = rows[(rows[:, 0] > 3.45) & (rows[:, 0] < 3.7)]
    assert np.all(np.abs(acc[:, 5] - acc[:, 4]) < 0.4)


def test_not_driving_never_cuts():
    """The motor test (WHEELS) or a coast after a catch: the base controller isn't driving, nothing counts."""
    a = along_x(lambda t: ramp(t, START, 9.0, 3.0))
    rows, _ = drive(START + 0.5, a, slip=lambda t: 0.3, a_true=lambda t: (0.0, 0.0), driving=False)
    assert rows[-1, 3] == 0 and rows[-1, 6] == 0.0
