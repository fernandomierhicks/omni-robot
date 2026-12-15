"""omni_vio's ROS-free cores (design.md 4.15, proposal): the frame maths, OpenVINS's config from the robot's frames, and
the monitor (health, the EKF's gate, drift, slip, odometry factors).
    python -m pytest -q ros/src/omni_vio/test
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from omni_vio import config as ovc  # noqa: E402
from omni_vio.frames import (base_pose, base_twist, inv, quat_to_R, se2_between, se2_compose, se2_of,  # noqa: E402
                             transform)
from omni_vio.monitor import Monitor, MonitorConfig  # noqa: E402

# the sim's VIO pair (robot_export.frames with vio_stereo "ov9782"): base_link -> the cameras' optical frames, the IMU
OPT = (-0.5, 0.5, -0.5, 0.5)            # body (x forward) -> optical (z forward, x right, y down), xyzw


def pitch_q(deg):
    a = math.radians(deg) / 2
    return (0.0, math.sin(a), 0.0, math.cos(a))


def cam_T(y):
    T_body = transform((0.205, y, 0.13), pitch_q(5.0))
    return T_body @ transform((0, 0, 0), OPT)


T_IMU = transform((0.193, 0.0, 0.131), (0, 0, 0, 1))


def test_base_twist_carries_the_imus_velocity_to_base_links_origin():
    # turning in place at 1 rad/s: the IMU 0.193 m ahead moves sideways at 0.193 m/s, base_link's origin not at all
    vx, vy, wz = base_twist(T_IMU, (0.0, 0.193, 0.0), (0.0, 0.0, 1.0))
    assert abs(vx) < 1e-9 and abs(vy) < 1e-9 and wz == pytest.approx(1.0)
    # a rotated IMU: its x along base_link's y
    T = transform((0, 0, 0), (0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4)))
    vx, vy, _ = base_twist(T, (1.0, 0.0, 0.0), (0, 0, 0))
    assert vx == pytest.approx(0.0, abs=1e-9) and vy == pytest.approx(1.0)


def test_se2_round_trips_and_base_pose():
    a, b = (1.0, 2.0, 0.3), (-0.5, 0.7, -1.2)
    r = se2_between(a, b)
    c = se2_compose(a, r)
    assert all(math.isclose(x, y, abs_tol=1e-12) for x, y in zip(c, b))
    T_g_imu = transform((2.0, 1.0, 0.131), (0, 0, math.sin(0.25), math.cos(0.25)))
    x, y, yaw = se2_of(base_pose(T_g_imu, T_IMU))
    assert yaw == pytest.approx(0.5)
    assert (x + 0.193 * math.cos(0.5), y + 0.193 * math.sin(0.5)) == pytest.approx((2.0, 1.0))


def setup(**kw):
    imu = ovc.Imu("/vio_cam/imu", T_IMU, 400.0, 1.4e-4, 1.6e-3, 3.5e-5, 2e-4)
    cams = [ovc.Camera(f"/vio_cam/{s}/image_raw", cam_T(y), (320.0, 320.0, 319.5, 199.5), (640, 400))
            for s, y in (("left", 0.065), ("right", -0.065))]
    return ovc.VioSetup(imu=imu, cams=cams, **kw)


def test_t_cam_imu_puts_the_imu_behind_and_between_the_cameras():
    s = setup()
    T = ovc.T_cam_imu(s.cams[0], s.imu)
    p = T[:3, 3]                                     # the IMU in the left camera's optical frame
    assert p[0] == pytest.approx(0.065, abs=1e-3)    # x right: the IMU is right of the left camera by half the baseline
    assert p[2] < 0                                  # z forward: it is behind the lens
    # the two cameras' relative pose is the baseline along x
    T_lr = inv(s.cams[0].T_base_cam) @ s.cams[1].T_base_cam
    assert T_lr[:3, 3] == pytest.approx((0.13, 0.0, 0.0), abs=1e-9)


def _parse(text: str) -> dict:
    import yaml
    return yaml.safe_load(text.split("\n", 1)[1])     # OpenCV's %YAML:1.0 header line aside


def test_config_files_say_what_openvins_needs(tmp_path):
    s = setup(timing_file=str(tmp_path / "timing.csv"))
    path = ovc.write(s, str(tmp_path))
    assert Path(path).name == "estimator_config.yaml"
    est = _parse(Path(path).read_text())
    assert est["use_stereo"] is True and est["max_cameras"] == 2 and est["try_zupt"] is True
    assert est["record_timing_information"] is True and est["record_timing_filepath"].endswith("timing.csv")
    imu = _parse((tmp_path / "kalibr_imu_chain.yaml").read_text())["imu0"]
    assert imu["rostopic"] == "/vio_cam/imu" and imu["update_rate"] == 400
    assert imu["gyroscope_noise_density"] == pytest.approx(2 * 1.4e-4)        # inflated (OpenVINS's advice)
    cams = _parse((tmp_path / "kalibr_imucam_chain.yaml").read_text())
    assert cams["cam0"]["rostopic"] == "/vio_cam/left/image_raw" and cams["cam1"]["cam_overlaps"] == [0]
    assert np.allclose(np.array(cams["cam1"]["T_cam_imu"]), ovc.T_cam_imu(s.cams[1], s.imu), atol=1e-8)
    assert cams["cam0"]["intrinsics"] == pytest.approx([320.0, 320.0, 319.5, 199.5])


def fed(mon, t0, t1, v=(0.0, 0.0), feats=(60, 20), wheels=None, sigma=0.01, dt=0.05):
    t = t0
    wv = v if wheels is None else wheels
    while t < t1 + 1e-9:
        mon.wheel(t, wv[0], wv[1], 0.0)
        mon.update(t, t - 0.03)
        mon.features(t, *feats)
        # the IMU's own velocity: base_link's carried there (no turn: the same)
        mon.odom(t, (v[0], v[1], 0.0), (0.0, 0.0, 0.0), np.diag([sigma ** 2] * 3))
        mon.verdict(t)
        t += dt
    return mon


def test_health_needs_a_running_process_an_estimate_and_holds_ok():
    m = Monitor(MonitorConfig(), T_IMU)
    assert m.verdict(0.0)[0] == "OFF"
    m.process(True)
    assert m.verdict(0.1)[0] == "INIT"
    fed(m, 0.2, 0.7)
    assert m.state == "INIT"                         # good, but not yet ok_hold_s of it
    fed(m, 0.75, 2.0)
    assert m.state == "OK"
    st = m.status(2.0)
    assert st["latency_ms"] == pytest.approx(30.0, abs=1) and st["update_hz"] > 15


def test_a_gap_few_features_a_wild_speed_or_a_parked_disagreement_degrade_it():
    m = Monitor(MonitorConfig(), T_IMU)
    m.process(True)
    fed(m, 0.0, 2.0)
    assert m.state == "OK"
    fed(m, 2.05, 4.5, feats=(2, 1))                    # parked: OpenVINS holds still, the count means nothing
    assert m.state == "OK"
    fed(m, 4.55, 5.0, feats=(2, 1), v=(0.5, 0.0), wheels=(0.5, 0.0))
    assert m.state == "DEGRADED" and "few features (3)" in m.why      # the most over the last 2 s
    fed(m, 5.05, 6.5)
    assert m.state == "OK"
    assert m.verdict(6.5 + 1.5)[0] == "LOST"         # no update for 1.5 s
    m2 = Monitor(MonitorConfig(), T_IMU)
    m2.process(True)
    fed(m2, 0.0, 2.0)
    fed(m2, 2.05, 2.3, v=(6.0, 0.0), wheels=(2.0, 0.0))
    assert m2.state == "LOST" and "diverged" in m2.why
    m3 = Monitor(MonitorConfig(), T_IMU)
    m3.process(True)
    fed(m3, 0.0, 2.0)
    fed(m3, 2.05, 5.0, v=(0.6, 0.0), wheels=(0.0, 0.0))     # VIO drifting off while the wheels are parked
    assert m3.state == "DEGRADED" and "parked" in m3.why


def test_the_gate_opens_only_when_ok_enabled_and_settled():
    c = MonitorConfig(settle_s=2.0, twist_hz=50.0)
    m = Monitor(c, T_IMU)
    m.process(True)
    fed(m, 0.0, 1.9, v=(0.5, 0.0))
    assert m.state == "OK" and m.twist(1.95) is None   # not yet settled
    fed(m, 1.95, 2.5, v=(0.5, 0.0))
    out = m.twist(2.6)
    assert out is not None and out[0] == pytest.approx(0.5) and out[3] == pytest.approx((0.01 + 0.02) ** 2)
    assert m.twist(2.605) is None                     # 50 Hz at most
    m.enabled = False
    assert m.twist(3.0) is None and not m.status(3.0)["fused"]


def test_drift_slip_and_odometry_factors():
    c = MonitorConfig(window_m=1.0)
    m = Monitor(c, T_IMU)
    m.process(True)
    # the robot drives along x at 0.5 m/s; VIO reads it exactly, the wheels 5% long, SLAM is the truth
    t, x = 0.0, 0.0
    while t < 12.0:
        fed(m, t, t, v=(0.5, 0.0), wheels=(0.525, 0.0))
        m.pose(t, (x, 0.0, 0.0), {"slam": (x + 1.0, 2.0, 0.0), "wheels": (1.05 * x, 0.0, 0.0)})
        t += 0.05
        x += 0.5 * 0.05
    st = m.status(t)
    assert st["drift"]["vio:slam"]["pct"] == pytest.approx(0.0, abs=1e-6)
    assert st["drift"]["wheels:slam"]["pct"] == pytest.approx(5.0, abs=0.1)
    assert st["divergence_m"] == pytest.approx(0.0, abs=1e-9)
    assert st["slip_pct"] == pytest.approx(5.0, abs=0.1)
    kx, ky = m.factors()
    assert kx == pytest.approx(0.5 / 0.525, abs=1e-6) and ky is None
    assert m.trail and m.trail[0] == pytest.approx((1.0, 2.0))     # anchored on SLAM's pose
