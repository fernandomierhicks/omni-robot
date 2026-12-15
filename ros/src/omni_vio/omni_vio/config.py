"""OpenVINS's three config files from the robot's own description (ROS-free): the extrinsics from TF (robot_frames on the
robot, the bridge's /tf_static in the sim; omni_calib's frames.json overrides them there), the intrinsics from each
camera's camera_info, the rest from robot.yaml's vio section. So the robot has one source of truth for where its
cameras and IMU are; OpenVINS refines the camera-IMU extrinsics, intrinsics and time offset online from these priors.

    files = write(VioSetup(...), "/tmp/omni_vio")   # estimator_config.yaml, kalibr_imu_chain.yaml, kalibr_imucam_chain.yaml

OpenVINS reads them with OpenCV's FileStorage: "%YAML:1.0" first, flow lists, no anchors.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field

import numpy as np

from omni_vio.frames import inv


@dataclass
class Camera:
    topic: str
    T_base_cam: np.ndarray                  # base_link <- the camera's optical frame
    K: tuple                                # fx, fy, cx, cy (px)
    size: tuple                             # width, height (px)
    distortion: tuple = (0.0, 0.0, 0.0, 0.0)   # radtan k1 k2 p1 p2 (the rectified pair: zeros)


@dataclass
class Imu:
    topic: str
    T_base_imu: np.ndarray
    rate: float                             # Hz
    gyro_nd: float                          # rad/s/sqrt(Hz)
    accel_nd: float                         # m/s^2/sqrt(Hz)
    gyro_rw: float                          # rad/s^2/sqrt(Hz)
    accel_rw: float                         # m/s^3/sqrt(Hz)


@dataclass
class VioSetup:
    imu: Imu
    cams: list                              # [left, right]: Camera
    num_pts: int = 200                      # features tracked per camera
    fast_threshold: int = 20
    grid: tuple = (5, 4)
    min_px_dist: int = 12
    max_clones: int = 11
    max_slam: int = 50
    track_hz: float = 20.0
    histogram: str = "HISTOGRAM"            # NONE | HISTOGRAM | CLAHE
    threads: int = 2                        # OpenCV's
    calib_extrinsics: bool = True
    calib_intrinsics: bool = False
    calib_timeoffset: bool = True
    time_offset: float = 0.0                # s: camera time + this = IMU time (OpenVINS's timeshift_cam_imu)
    try_zupt: bool = True                   # the ground robot parks often: zero-velocity updates and the static init
    zupt_max_velocity: float = 0.1
    noise_white_x: float = 2.0              # OpenVINS's advice: inflate the white noise ...
    noise_walk_x: float = 10.0              # ... and the bias walks for what the model leaves out (vibration)
    timing_file: str = ""                   # per-update timing CSV (the monitor reads it); "" = none
    gravity: float = 9.81
    extra: dict = field(default_factory=dict)   # any other estimator_config key


def _b(v: bool) -> str:
    return "true" if v else "false"


def _mat(T: np.ndarray, indent: str = "    ") -> str:
    return "\n".join(f"{indent}- [{', '.join(f'{x:.9f}' for x in row)}]" for row in T)


def estimator_config(s: VioSetup) -> str:
    kv = dict(
        verbosity='"INFO"', use_fej="true", integration='"rk4"', use_stereo=_b(len(s.cams) > 1),
        max_cameras=len(s.cams), calib_cam_extrinsics=_b(s.calib_extrinsics),
        calib_cam_intrinsics=_b(s.calib_intrinsics), calib_cam_timeoffset=_b(s.calib_timeoffset),
        calib_imu_intrinsics="false", calib_imu_g_sensitivity="false",
        max_clones=s.max_clones, max_slam=s.max_slam, max_slam_in_update=25, max_msckf_in_update=40,
        dt_slam_delay=1, gravity_mag=s.gravity,
        feat_rep_msckf='"GLOBAL_3D"', feat_rep_slam='"ANCHORED_MSCKF_INVERSE_DEPTH"',
        feat_rep_aruco='"ANCHORED_MSCKF_INVERSE_DEPTH"',
        try_zupt=_b(s.try_zupt), zupt_chi2_multipler=0, zupt_max_velocity=s.zupt_max_velocity,
        zupt_noise_multiplier=10, zupt_max_disparity=0.5, zupt_only_at_beginning="false",
        init_window_time=2.0, init_imu_thresh=1.0, init_max_disparity=2.0, init_max_features=50,
        init_dyn_use="false", init_dyn_mle_opt_calib="false", init_dyn_mle_max_iter=50, init_dyn_mle_max_time=0.05,
        init_dyn_mle_max_threads=2, init_dyn_num_pose=6, init_dyn_min_deg=10.0, init_dyn_inflation_ori=10,
        init_dyn_inflation_vel=100, init_dyn_inflation_bg=10, init_dyn_inflation_ba=100,
        init_dyn_min_rec_cond="1e-12", init_dyn_bias_g="[ 0.0, 0.0, 0.0 ]", init_dyn_bias_a="[ 0.0, 0.0, 0.0 ]",
        record_timing_information=_b(bool(s.timing_file)),
        record_timing_filepath=f'"{(s.timing_file or "/tmp/ov_timing.txt").replace(chr(92), "/")}"',
        save_total_state="false", filepath_est='"/tmp/ov_estimate.txt"', filepath_std='"/tmp/ov_estimate_std.txt"',
        filepath_gt='"/tmp/ov_groundtruth.txt"',
        use_klt="true", num_pts=s.num_pts, fast_threshold=s.fast_threshold, grid_x=s.grid[0], grid_y=s.grid[1],
        min_px_dist=s.min_px_dist, knn_ratio=0.70, track_frequency=s.track_hz, downsample_cameras="false",
        num_opencv_threads=s.threads, histogram_method=f'"{s.histogram}"',
        use_aruco="false", num_aruco=1024, downsize_aruco="true",
        up_msckf_sigma_px=1, up_msckf_chi2_multipler=1, up_slam_sigma_px=1, up_slam_chi2_multipler=1,
        up_aruco_sigma_px=1, up_aruco_chi2_multipler=1, use_mask="false",
        relative_config_imu='"kalibr_imu_chain.yaml"', relative_config_imucam='"kalibr_imucam_chain.yaml"',
    )
    kv.update(s.extra)
    return "%YAML:1.0\n" + "".join(f"{k}: {v}\n" for k, v in kv.items())


def imu_chain(s: VioSetup) -> str:
    i = s.imu
    eye3 = np.eye(3)
    return (f"%YAML:1.0\n\nimu0:\n  T_i_b:\n{_mat(np.eye(4))}\n"
            f"  accelerometer_noise_density: {i.accel_nd * s.noise_white_x:.9g}\n"
            f"  accelerometer_random_walk: {i.accel_rw * s.noise_walk_x:.9g}\n"
            f"  gyroscope_noise_density: {i.gyro_nd * s.noise_white_x:.9g}\n"
            f"  gyroscope_random_walk: {i.gyro_rw * s.noise_walk_x:.9g}\n"
            f"  rostopic: {i.topic}\n  time_offset: 0.0\n  update_rate: {i.rate:g}\n  model: \"kalibr\"\n"
            f"  Tw:\n{_mat(eye3)}\n  R_IMUtoGYRO:\n{_mat(eye3)}\n  Ta:\n{_mat(eye3)}\n  R_IMUtoACC:\n{_mat(eye3)}\n"
            f"  Tg:\n{_mat(np.zeros((3, 3)))}\n")


def T_cam_imu(cam: Camera, imu: Imu) -> np.ndarray:
    """OpenVINS's (Kalibr's) T_cam_imu: IMU points into the camera's optical frame."""
    return inv(cam.T_base_cam) @ imu.T_base_imu


def imucam_chain(s: VioSetup) -> str:
    out = ["%YAML:1.0\n"]
    for k, c in enumerate(s.cams):
        overlaps = "[1]" if (len(s.cams) > 1 and k == 0) else ("[0]" if len(s.cams) > 1 else "[]")
        out.append(f"cam{k}:\n  T_cam_imu:\n{_mat(T_cam_imu(c, s.imu))}\n  cam_overlaps: {overlaps}\n"
                   f"  camera_model: pinhole\n  distortion_coeffs: [{', '.join(f'{x:.9g}' for x in c.distortion)}]\n"
                   f"  distortion_model: radtan\n  intrinsics: [{', '.join(f'{x:.9g}' for x in c.K)}]\n"
                   f"  resolution: [{int(c.size[0])}, {int(c.size[1])}]\n  rostopic: {c.topic}\n"
                   f"  timeshift_cam_imu: {s.time_offset:.9g}\n")
    return "\n".join(out)


def write(s: VioSetup, folder: str) -> str:
    """The three files in folder; returns estimator_config.yaml's path (OpenVINS's config_path)."""
    os.makedirs(folder, exist_ok=True)
    files = {"estimator_config.yaml": estimator_config(s), "kalibr_imu_chain.yaml": imu_chain(s),
             "kalibr_imucam_chain.yaml": imucam_chain(s)}
    for name, text in files.items():
        with open(os.path.join(folder, name), "w") as f:
            f.write(text)
    return os.path.join(folder, "estimator_config.yaml")
