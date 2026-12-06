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
    # Dec 2: the D435 under the lidar (cad/v16/lidar_d435_mount), not the sim's riser; its optical frames follow it
    assert np.allclose(got["d435_link"].xyz, [0.212, 0.0175, 0.131]) and got["d435_link"].source == "calibration"
    assert got["d435_depth_optical_frame"].parent == "d435_link"


def test_the_as_built_imu_mount_reproduces_the_rest_reading_and_flips_the_axes():
    import json
    from pathlib import Path
    # the Dec 1 mount (one standoff behind the old pedestal): yaw 180, pitch -9.5 reproduced that evening's rest reading
    R_dec1 = quat_to_R([0.082808, 0.0, 0.996566, 0.0])
    a_imu = R_dec1.T @ np.array([0.0, 0.0, 9.7])      # the rest accelerometer in the board's frame
    assert np.allclose(a_imu, [1.6, 0.0, 9.57], atol=0.05)      # Dec 1 recordings: (+1.5..1.63, ~0, +9.59)
    # Dec 3: the board on the temporary mount (cad/v16/lidar_d435_mount), its yaw kept (VERIFY by a run); its tilt
    # from that evening's rest reading on the floor, (+2.79, -0.02, +9.64) m/s^2 in imu_link
    root = Path(__file__).resolve().parents[1]
    imu = json.loads((root / "config" / "sensor_mounts.json").read_text())["imu_link"]
    R = quat_to_R(imu["quat"])                         # imu -> base_link
    g = R @ np.array([2.79, -0.02, 9.64])
    assert np.allclose(imu["xyz"], [0.069, 0.028, 0.12]) and np.hypot(g[0], g[1]) < 0.05   # gravity straight down
    assert R[0, 0] < -0.95 and R[1, 1] < -0.95                  # board x = backward, y = right: ax, ay opposite the body's
