"""apply_calibration: a result within bounds of the sim's drawing is applied; one far from it is refused, unless it
carries the drawing a person entered for the robot as built (the console's Sensor mounts tab), which it is then
measured against."""

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_bringup.frames import Frame, _rpy_quat, apply_calibration, quat_to_R  # noqa: E402


def frames():
    return [Frame("base_link", "imu_link", np.array([0.0, 0.0, 0.083]), np.eye(3)),
            Frame("base_link", "laser", np.array([0.14, 0.0, 0.163]), np.eye(3))]


def test_far_from_the_sim_drawing_is_refused_without_a_drawing():
    cal = {"imu_link": dict(xyz=[0.088, 0.022, 0.11], quat=_rpy_quat(0, 0, math.radians(90)))}
    out, rep = apply_calibration(frames(), cal)
    assert not rep[0]["applied"] and out[0].source == "drawing"


def test_a_given_drawing_sets_the_bounds():
    cal = {"imu_link": dict(xyz=[0.088, 0.022, 0.11], quat=_rpy_quat(0.01, 0, math.radians(91)),
                            drawing=dict(xyz=[0.09, 0.02, 0.11], rpy_deg=[0, 0, 90]))}
    out, rep = apply_calibration(frames(), cal)
    assert rep[0]["applied"] and rep[0]["drawing"] == "given" and rep[0]["drawing_from_sim_mm"] > 80
    assert out[0].source == "calibration" and np.allclose(out[0].xyz, [0.088, 0.022, 0.11])
    cal["imu_link"]["drawing"]["rpy_deg"] = [0, 0, 0]                  # the board turned from what was drawn
    _, rep = apply_calibration(frames(), cal)
    assert not rep[0]["applied"]


def test_rpy_quat_matches_ros():
    R = quat_to_R(_rpy_quat(0.1, -0.2, 0.3))
    cr, sr, cp, sp, cy, sy = math.cos(0.1), math.sin(0.1), math.cos(-0.2), math.sin(-0.2), math.cos(0.3), math.sin(0.3)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    assert np.allclose(R, Rz @ Ry @ Rx)


def test_the_as_built_sensor_mounts_apply_to_the_arm_robots_frames():
    import json
    from pathlib import Path
    from omni_bringup.frames import load_frames
    root = Path(__file__).resolve().parents[1]
    cal = {k: v for k, v in json.loads((root / "config" / "sensor_mounts.json").read_text()).items()
           if not k.startswith("_")}
    fr = load_frames(root.parent / "omni_arm" / "omni_arm" / "config" / "robot_arm_d435.json")
    out, rep = apply_calibration(fr, cal)
    assert {r["frame"] for r in rep} == {"laser", "imu_link", "d435_link"} and all(r["applied"] for r in rep)
    got = {f.child: f for f in out}
    assert np.allclose(got["laser"].xyz, [0.12, 0.0, 0.163]) and got["imu_link"].source == "calibration"
    # Dec 14: the D435 in cad/v18's arm tower (30 deg down), not the temporary mount; its optical frames follow it
    assert np.allclose(got["d435_link"].xyz, [0.198, 0.0175, 0.18885]) and got["d435_link"].source == "calibration"
    assert got["d435_depth_optical_frame"].parent == "d435_link"


def _mounts():
    import json
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    return json.loads((root / "config" / "sensor_mounts.json").read_text())


def test_each_mounts_quat_is_its_drawn_pose():
    for child, m in _mounts().items():
        if child.startswith("_"):
            continue
        d = m["drawing"]
        assert np.allclose(m["xyz"], d["xyz"]), child
        assert np.allclose(quat_to_R(m["quat"]), quat_to_R(_rpy_quat(*(math.radians(v) for v in d["rpy_deg"]))),
                           atol=1e-5), child


def test_the_as_built_imu_mount_reproduces_the_rest_reading():
    # Dec 14: the board on cad/v18's floor-2 holder, turned 90 from the temporary mount: imu x = robot left; its tilt
    # from that day's rest reading on the floor, (1.457, 0.426, 9.557) m/s^2 in imu_link
    imu = _mounts()["imu_link"]
    R = quat_to_R(imu["quat"])                         # imu -> base_link
    g = R @ np.array([1.457, 0.426, 9.557])
    assert np.allclose(imu["xyz"], [0.070, -0.04005, 0.1965]) and np.hypot(g[0], g[1]) < 0.05   # gravity straight down
    assert R[1, 0] > 0.95 and R[0, 1] < -0.95                    # board x = robot left, board y = robot backward


def test_the_consoles_drawn_poses_are_the_packages():
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "omni_console"))
    from omni_console.mount_cal import DEFAULT_PRIORS
    for child, p in DEFAULT_PRIORS.items():
        d = _mounts()[child]["drawing"]
        assert np.allclose(p["xyz"], d["xyz"]) and np.allclose(p["rpy_deg"], d["rpy_deg"]), child
