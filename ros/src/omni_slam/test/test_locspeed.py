"""omni_slam.locspeed: the self-driving speed cap from SLAM's lateness and corrections (Dec 7).
    python -m pytest -q ros/src/omni_slam/test/test_locspeed.py
"""
from __future__ import annotations

import math
import pytest  # noqa: E402
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from omni_slam.locspeed import LocSpeed, LocSpeedConfig  # noqa: E402


def drive(ls: LocSpeed, t0: float, t1: float, v: float, late: float, src="robot", every=0.1, dt=0.05, drift=0.0,
          slam=True):
    """The robot driving along x at v from t0 to t1; SLAM poses of the scans `every` s apart arriving `late` s after
    their stamps (perfect poses, or odometry `drift` m per m short of the truth). Returns the last cap."""
    t = t0
    pend = []
    next_scan = t0
    cap = math.inf
    while t <= t1 + 1e-9:
        x_true = v * (t - 0.0)
        ls.odometry(t, x_true * (1.0 - drift), 0.0)
        if slam and t >= next_scan - 1e-9:
            pend.append((t + late, t, x_true))
            next_scan += every
        while pend and pend[0][0] <= t + 1e-9:
            _, ts, xt = pend.pop(0)
            ls.pose(src, t, ts, (xt, 0.0, 0.0), (xt * (1.0 - drift), 0.0, 0.0))
        cap = ls.cap(t)
        t += dt
    return cap


def test_a_prompt_slam_leaves_the_speed_alone():
    ls = LocSpeed()
    assert math.isinf(drive(ls, 0.0, 5.0, 1.5, late=0.15))
    assert ls.state()["cap"] is None


def test_the_cap_is_the_way_odometry_may_go_alone_over_the_lateness():
    ls = LocSpeed()
    cap = drive(ls, 0.0, 5.0, 1.0, late=0.5)
    assert abs(cap - 0.6 / 0.5) < 0.05 and "late" in ls.state()["why"]
    ls = LocSpeed()
    assert abs(drive(ls, 0.0, 5.0, 1.0, late=0.94) - 0.6 / 0.94) < 0.05     # the Pi at 1.9 m/s, Dec 5


def test_a_stalled_slam_slows_the_robot_once_it_has_driven_on():
    ls = LocSpeed()
    drive(ls, 0.0, 3.0, 1.0, late=0.15)
    assert math.isinf(ls.cap(3.0))
    cap = drive(ls, 3.05, 5.0, 1.0, late=0.15, slam=False)       # 2 m with no correction
    assert cap <= 0.6 / 1.2 + 1e-6 and "no SLAM correction" in ls.state()["why"]


def test_parked_with_no_corrections_is_not_limited():
    ls = LocSpeed()
    drive(ls, 0.0, 2.0, 1.0, late=0.3)
    for k in range(200):                                           # 20 s parked: slam_toolbox sends nothing
        t = 2.0 + 0.1 * k
        ls.odometry(t, 2.0, 0.0)
        cap = ls.cap(t)
    assert math.isinf(cap)


def test_starting_off_after_a_long_stop_is_not_a_stall():
    ls = LocSpeed()
    drive(ls, 0.0, 1.0, 1.0, late=0.15)
    for k in range(100):
        ls.odometry(1.0 + 0.1 * k, 1.0, 0.0)
        ls.cap(1.0 + 0.1 * k)
    # off again: the first correction comes after 0.1 m, 0.3 s late (the Pi): well before stale_m
    t0, x0 = 11.0, 1.0
    caps = []
    for k in range(40):
        t = t0 + 0.025 * k
        x = x0 + 0.5 * 2.0 * (t - t0) ** 2                       # 2 m/s^2 from rest
        ls.odometry(t, x, 0.0)
        if k == 20:
            ls.pose("robot", t, t - 0.3, (x - 0.05, 0.0, 0.0), (x - 0.05, 0.0, 0.0))
        caps.append(ls.cap(t))
    assert min(caps) >= 0.6 / 0.3 - 1e-6


def test_large_corrections_cap_by_size():
    ls = LocSpeed()
    cap = drive(ls, 0.0, 4.0, 1.0, late=0.15, drift=0.15)       # odometry 15% short: 1.5 cm per 0.1 m scan
    assert math.isinf(cap)                                        # each correction small
    ls = LocSpeed()
    drive(ls, 0.0, 2.0, 1.0, late=0.15)
    ls.pose("robot", 2.05, 1.95, (2.0 + 0.2, 0.0, 0.0), (1.95, 0.0, 0.0))   # a 25 cm correction
    cap = ls.cap(2.05)
    assert cap == 0.6 and "corrected 2" in ls.state()["why"]


def test_falls_at_once_rises_slowly():
    c = LocSpeedConfig()
    ls = LocSpeed(c)
    drive(ls, 0.0, 3.0, 1.0, late=1.0)
    low = ls.cap(3.0)
    assert abs(low - 0.6) < 0.02
    caps = [drive(ls, 3.05 + 0.5 * k, 3.5 + 0.5 * k, 1.0, late=0.15) for k in range(20)]
    # no rise within hold_s plus the old samples' window, then at most rise m/s per s
    assert caps[0] <= low + 1e-6
    assert all(b - a <= c.rise * 0.5 + 1e-6 for a, b in zip(caps, caps[1:]) if math.isfinite(b))
    assert math.isinf(caps[-1])


def test_each_source_alone_and_a_switch_is_not_a_correction():
    ls = LocSpeed()
    ls.set_source("pc")
    t = 0.0
    for k in range(60):                    # the two SLAMs' maps 25 cm apart; both prompt
        t = 0.1 * k
        ls.odometry(t, 0.5 * t, 0.0)
        ls.pose("pc", t, t - 0.15, (0.5 * t, 0.0, 0.0), (0.5 * t, 0.0, 0.0))
        ls.pose("robot", t, t - 0.4, (0.5 * t + 0.25, 0.0, 0.0), (0.5 * t, 0.0, 0.0))
        ls.cap(t)
    assert math.isinf(ls.cap(t))                                  # the PC's, prompt
    ls.set_source("robot")
    assert abs(ls.cap(t) - 0.6 / 0.4) < 0.02 and (ls.jump or 0.0) < 0.01    # the robot's lateness, no jump


def test_a_relocalization_is_not_a_correction():
    ls = LocSpeed()
    drive(ls, 0.0, 2.0, 1.0, late=0.15)
    ls.quiet(3.0)
    ls.pose("robot", 2.05, 1.95, (5.0, 3.0, 0.0), (1.95, 0.0, 0.0))     # moved 4 m on purpose
    ls.pose("robot", 3.05, 2.95, (6.0, 3.0, 0.0), (2.95, 0.0, 0.0))
    assert math.isinf(ls.cap(3.05)) and (ls.jump or 0.0) < 1e-6


def test_vio_fused_into_the_ekf_raises_odometrys_budget():
    """Dec 10 (design.md 4.15): while omni_vio says it is fused (and recently), the cap is vio_odom_m over the
    lateness instead of odom_only_m; stale or unfused, the wheels' budget again."""
    ls = LocSpeed()
    ls.vio(0.0, True)
    assert not ls.vio_fused(5.0)                               # one old status: stale
    ls.c.vio_fresh_s = 100.0
    cap = drive(ls, 0.0, 5.0, 1.0, late=1.0)
    assert abs(cap - ls.c.vio_odom_m / 1.0) < 0.05 and "VIO" in ls.state()["why"] and ls.state()["vio"]
    ls.vio(5.0, False)
    assert not ls.vio_fused(5.0) and ls.odom_m(5.0) == ls.c.odom_only_m
    ls = LocSpeed()                                            # the same drive without VIO: the wheels' budget
    cap = drive(ls, 0.0, 5.0, 1.0, late=1.0)
    assert abs(cap - ls.c.odom_only_m / 1.0) < 0.05 and "VIO" not in ls.state()["why"]
