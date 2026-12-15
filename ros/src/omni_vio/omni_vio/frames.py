"""Rigid-body maths for omni_vio (ROS-free): 4 x 4 transforms from TF's (xyz, quat xyzw), planar poses (x, y, yaw), and
the IMU's velocity carried to base_link's origin.

Naming: T_a_b maps points in frame b into frame a (TF's lookup_transform(a, b)); OpenVINS's T_cam_imu is T_cam_imu here.
"""
from __future__ import annotations

import math

import numpy as np


def quat_to_R(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def transform(xyz, quat_xyzw) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = quat_to_R(*quat_xyzw)
    T[:3, 3] = xyz
    return T


def inv(T: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    R = T[:3, :3]
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ T[:3, 3]
    return out


def yaw_of(R: np.ndarray) -> float:
    return math.atan2(R[1, 0], R[0, 0])


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


# -- planar poses (x, y, yaw) --------------------------------------------------------------------------------------
def se2_compose(a, b):
    """a then b (b expressed in a's frame)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def se2_inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), wrap(-a[2]))


def se2_between(a, b):
    """b in a's frame: inv(a) * b."""
    return se2_compose(se2_inv(a), b)


def se2_of(T: np.ndarray):
    """A 3D transform's planar part (x, y, yaw)."""
    return float(T[0, 3]), float(T[1, 3]), yaw_of(T[:3, :3])


# -- the IMU's motion at base_link --------------------------------------------------------------------------------
def base_twist(T_base_imu: np.ndarray, v_imu, w_imu) -> tuple:
    """(vx, vy, wz) of base_link's origin in base_link, from the IMU's velocity and rate in the IMU's frame: the origin
    moves as v_o = v_i + w x (p_o - p_i), all in base_link."""
    R, p = T_base_imu[:3, :3], T_base_imu[:3, 3]
    v = R @ np.asarray(v_imu, float)
    w = R @ np.asarray(w_imu, float)
    vo = v + np.cross(w, -p)
    return float(vo[0]), float(vo[1]), float(w[2])


def base_pose(T_g_imu: np.ndarray, T_base_imu: np.ndarray) -> np.ndarray:
    """base_link in VIO's global frame from the IMU's pose there."""
    return T_g_imu @ inv(T_base_imu)
