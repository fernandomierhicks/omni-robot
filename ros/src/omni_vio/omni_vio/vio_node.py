"""vio_monitor (design.md 4.15, proposal; off unless vio:=true): runs OpenVINS on the VIO stereo pair and its IMU, watches
it, and hands the system EKF its velocity only while it is healthy.

Starting: waits for TF (base_link -> the IMU's frame and both cameras' optical frames: robot_frames on the robot, the
bridge in the sim) and both camera_infos, writes OpenVINS's config from them (omni_vio.config) into run_dir, then starts
OpenVINS's run_subscribe_msckf (~/ov_ws, ros/tools/vio_build.sh) as its child, named ov_msckf under /ov_msckf. A crash
restarts it (backoff); /vio/reset restarts it on purpose; LOST for auto_reset_s while the wheels say parked restarts it
too (OpenVINS's static initializer needs the robot still).

Subscribes  /ov_msckf/odomimu, /ov_msckf/poseimu, /ov_msckf/points_msckf, /ov_msckf/points_slam (OpenVINS)
            odom_topic (/odom, the MCU's wheel odometry: slip, factors, the wheels' drift), TF map -> base_link
            (SLAM: the drift's reference and the trail's anchor), ekf_topic (/odometry/filtered: scored too), truth_topic (/ground_truth/odom: the sim's truth)
            /vio/enable (std_msgs/Bool, latched: the console's "VIO odometry" switch), /vio/reset (std_msgs/Empty)
Publishes   /vio/status   std_msgs/String JSON, 2 Hz (omni_vio.monitor.Monitor.status + the setup)
            /vio/twist    geometry_msgs/TwistWithCovarianceStamped in base_link, twist_hz while the gate is open:
                          the EKF's twist0 (ekf.yaml)
            /vio/path     std_msgs/String JSON {frame: map, xy: [[x, y], ...]}, 1 Hz: VIO's path on the map
"""
from __future__ import annotations

import json
import math
import os
import signal
import subprocess
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from omni_params import Params
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, PointCloud2
from std_msgs.msg import Bool, Empty, String
from tf2_ros import Buffer, TransformListener

from omni_vio import config as ovc
from omni_vio.frames import base_pose, se2_of, transform
from omni_vio.monitor import Monitor, MonitorConfig

DEG = math.pi / 180
# the IMUs it can run on: (topic, frame, rate Hz, gyro nd rad/s/sqrt(Hz), accel nd m/s^2/sqrt(Hz), gyro rw, accel rw)
IMUS = {
    # the VIO module's own (simulation/v11 sil/vio_cam.py: BMI270 class, est)
    "camera": ("/vio_cam/imu", "vio_imu", 400.0, 0.008 * DEG, 160e-6 * 9.81, 0.002 * DEG, 2e-4),
    # the robot's BNO085 at the firmware's 100 Hz (sensors.py's BNO085, est; its on-chip calibration moves the bias)
    "bno085": ("/imu", "imu_link", 100.0, 0.01 * DEG, 150e-6 * 9.81, 0.005 * DEG, 1e-3),
}


def stamp_s(st) -> float:
    return st.sec + st.nanosec * 1e-9


class VioNode(Node):
    def __init__(self):
        super().__init__("vio_monitor")
        p = Params(self)
        self.imu_name = p.text("imu", "camera", "the IMU OpenVINS runs on: camera (the VIO module's own, 400 Hz) | "
                               "bno085 (the robot's, 100 Hz)")
        if self.imu_name not in IMUS:
            raise ValueError(f"imu: one of {', '.join(IMUS)}, not {self.imu_name!r}")
        self.cam_topics = (p.text("left_topic", "/vio_cam/left/image_raw", "the left camera's images"),
                           p.text("right_topic", "/vio_cam/right/image_raw", "the right camera's images"))
        self.info_topics = tuple(t.rsplit("/", 1)[0] + "/camera_info" for t in self.cam_topics)
        self.odom_topic = p.text("odom_topic", "/odom", "the wheels' odometry (the MCU's)")
        self.ekf_topic = p.text("ekf_topic", "/odometry/filtered", "the EKF's odometry, scored beside VIO and the "
                                "wheels (empty: none)")
        self.truth_topic = p.text("truth_topic", "/ground_truth/odom", "the sim's truth (none on the robot)")
        self.run_dir = os.path.expanduser(p.text("run_dir", "~/.omni/vio", "OpenVINS's config, timing and log"))
        self.ov_exe = p.text("openvins", "", "OpenVINS's run_subscribe_msckf ('' : from ~/ov_ws's install)")
        self.enabled_default = p.flag("fuse", True, "the gate's state at start, before the console's switch says")
        self.auto_reset_s = p.number("auto_reset_s", 5.0, "s LOST with the wheels parked before OpenVINS restarts "
                                     "(0: never)", (0.0, 120.0), live=self, attr="auto_reset_s")
        self.restart_s = p.number("restart_s", 2.0, "s before a crashed OpenVINS restarts", (0.5, 60.0))
        s = ovc.VioSetup(imu=None, cams=[])
        s.num_pts = p.number("num_pts", 200, "features tracked per camera", (20, 1000))
        s.fast_threshold = p.number("fast_threshold", 20, "FAST's corner threshold", (1, 100))
        s.max_clones = p.number("max_clones", 11, "poses in the sliding window", (4, 30))
        s.max_slam = p.number("max_slam", 50, "SLAM features in the state", (0, 200))
        s.track_hz = p.number("track_hz", 20.0, "Hz: frames tracked at most", (1.0, 120.0))
        s.threads = p.number("threads", 2, "OpenCV's threads", (1, 16))
        s.histogram = p.text("histogram", "HISTOGRAM", "NONE | HISTOGRAM | CLAHE")
        s.calib_extrinsics = p.flag("calib_extrinsics", True, "refine camera-IMU extrinsics online")
        s.calib_intrinsics = p.flag("calib_intrinsics", False, "refine the intrinsics online")
        s.calib_timeoffset = p.flag("calib_timeoffset", True, "refine the camera-IMU time offset online")
        s.time_offset = p.number("time_offset", 0.0, "s: camera time + this = IMU time (the prior)", (-0.2, 0.2))
        s.try_zupt = p.flag("zupt", True, "zero-velocity updates (and the static initialization they allow)")
        self.setup = s
        mc = MonitorConfig()
        mc.min_features = p.number("min_features", 5, "the most features in an update over 2 s below which it is DEGRADED",
                                   (0, 500), live=mc, attr="min_features")
        mc.lost_features = p.number("lost_features", 1, "the most features over 2 s below which it is LOST", (0, 500),
                                    live=mc, attr="lost_features")
        mc.gap_degraded_s = p.number("gap_degraded_s", mc.gap_degraded_s, "s with no update: DEGRADED", (0.05, 10.0),
                                     live=mc, attr="gap_degraded_s")
        mc.gap_lost_s = p.number("gap_lost_s", mc.gap_lost_s, "s with no update: LOST", (0.1, 30.0), live=mc,
                                 attr="gap_lost_s")
        mc.max_vel_sigma = p.number("max_vel_sigma", mc.max_vel_sigma, "m/s: VIO's velocity sigma above which it is "
                                    "DEGRADED", (0.01, 2.0), live=mc, attr="max_vel_sigma")
        mc.max_speed = p.number("max_speed", mc.max_speed, "m/s: faster is divergence (LOST)", (0.5, 20.0), live=mc,
                                attr="max_speed")
        mc.ok_hold_s = p.number("ok_hold_s", mc.ok_hold_s, "s of good signals before OK", (0.0, 30.0), live=mc,
                                attr="ok_hold_s")
        mc.settle_s = p.number("settle_s", mc.settle_s, "s after an initialization before the gate opens", (0.0, 60.0),
                               live=mc, attr="settle_s")
        mc.twist_hz = p.number("twist_hz", mc.twist_hz, "Hz: the EKF's twist", (1.0, 400.0), live=mc, attr="twist_hz")
        mc.twist_sigma_floor = p.number("twist_sigma_floor", mc.twist_sigma_floor, "m/s added to VIO's own velocity "
                                        "sigma", (0.0, 1.0), live=mc, attr="twist_sigma_floor")
        mc.window_m = p.number("window_m", mc.window_m, "m of path per drift sample", (0.2, 50.0), live=mc,
                               attr="window_m")
        self.mon = Monitor(mc)
        self.mon.enabled = self.enabled_default
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.infos = {}
        self.proc = None
        self.t_dead = None
        self.n_crash = 0                           # OpenVINS's exits in a row (reset by a deliberate restart, an update)
        self.n_start = 0
        self.T_base_imu = None
        self.why_off = "waiting for TF and camera_info"
        self.t_lost = None
        self.timing_pos = 0
        self.pose_q = deque(maxlen=50)             # (stamp, T_g_imu) from poseimu
        self.odom_q = deque(maxlen=400)            # (stamp, x, y, yaw) wheels
        self.truth_q = deque(maxlen=400)
        self.ekf_q = deque(maxlen=400)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        for k, topic in enumerate(self.info_topics):
            self.create_subscription(CameraInfo, topic, lambda m, k=k: self.infos.__setitem__(k, m), 2)
        self.create_subscription(Odometry, "/ov_msckf/odomimu", self.on_odomimu, 50)
        self.create_subscription(PoseWithCovarianceStamped, "/ov_msckf/poseimu", self.on_poseimu, 10)
        self.create_subscription(PointCloud2, "/ov_msckf/points_msckf", lambda m: self.on_points(0, m), 5)
        self.create_subscription(PointCloud2, "/ov_msckf/points_slam", lambda m: self.on_points(1, m), 5)
        self.n_pts = [0, 0]
        self.create_subscription(Odometry, self.odom_topic, self.on_wheels, 20)
        if self.truth_topic:
            self.create_subscription(Odometry, self.truth_topic, self.on_truth, 20)
        if self.ekf_topic:
            self.create_subscription(Odometry, self.ekf_topic, lambda m: self.ekf_q.append(self.planar(m)), 20)
        self.create_subscription(Bool, "/vio/enable", lambda m: setattr(self.mon, "enabled", bool(m.data)), latched)
        self.create_subscription(Empty, "/vio/reset", lambda m: self.restart("reset asked"), 2)
        self.p_status = self.create_publisher(String, "/vio/status", 5)
        self.p_twist = self.create_publisher(TwistWithCovarianceStamped, "/vio/twist", 20)
        self.p_path = self.create_publisher(String, "/vio/path", 2)
        self.create_timer(0.5, self.on_status_tick)
        self.create_timer(0.2, self.on_pose_tick)
        self.create_timer(1.0, self.on_path_tick)
        self.create_timer(0.5, self.on_proc_tick)
        self.get_logger().info(f"vio_monitor: OpenVINS on {self.cam_topics} + {IMUS[self.imu_name][0]} "
                               f"({self.imu_name}), run dir {self.run_dir}")

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # -- OpenVINS's process ---------------------------------------------------------------------------------------
    def exe(self) -> str | None:
        if self.ov_exe:
            return self.ov_exe if os.path.exists(self.ov_exe) else None
        try:
            from ament_index_python.packages import get_package_prefix
            e = os.path.join(get_package_prefix("ov_msckf"), "lib", "ov_msckf", "run_subscribe_msckf")
            return e if os.path.exists(e) else None
        except Exception:                                   # noqa: BLE001 (PackageNotFoundError: not built)
            return None

    def lookup(self, frame: str):
        try:
            tr = self.tf.lookup_transform("base_link", frame, Time())
        except Exception:                                   # noqa: BLE001 (not yet)
            return None
        t, q = tr.transform.translation, tr.transform.rotation
        return transform((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))

    def make_setup(self):
        """The VioSetup from TF and the camera_infos, or None (still waiting: why_off says what for)."""
        topic, frame, rate, gnd, and_, grw, arw = IMUS[self.imu_name]
        T_imu = self.lookup(frame)
        if T_imu is None:
            self.why_off = f"waiting for TF base_link -> {frame}"
            return None
        cams = []
        for k in (0, 1):
            info = self.infos.get(k)
            if info is None:
                self.why_off = f"waiting for {self.info_topics[k]}"
                return None
            T = self.lookup(info.header.frame_id)
            if T is None:
                self.why_off = f"waiting for TF base_link -> {info.header.frame_id}"
                return None
            K = (info.k[0], info.k[4], info.k[2], info.k[5])
            dist = tuple(info.d[:4]) if info.distortion_model in ("plumb_bob", "rational_polynomial") and len(info.d) >= 4 \
                else (0.0, 0.0, 0.0, 0.0)
            cams.append(ovc.Camera(self.cam_topics[k], T, K, (info.width, info.height), dist))
        s = self.setup
        s.imu = ovc.Imu(topic, T_imu, rate, gnd, and_, grw, arw)
        s.cams = cams
        s.timing_file = os.path.join(self.run_dir, "timing.csv")
        self.T_base_imu = T_imu
        self.mon.T_base_imu = T_imu
        return s

    def start(self):
        exe = self.exe()
        if exe is None:
            self.why_off = "OpenVINS isn't built (ros/tools/vio_build.sh)"
            return
        s = self.make_setup()
        if s is None:
            return
        os.makedirs(self.run_dir, exist_ok=True)
        if os.path.exists(s.timing_file):
            os.remove(s.timing_file)
        self.timing_pos = 0
        cfg = ovc.write(s, self.run_dir)
        sim = bool(self.get_parameter("use_sim_time").value)
        cmd = [exe, "--ros-args", "-r", "__node:=ov_msckf", "-r", "__ns:=/ov_msckf",
               "-p", f"config_path:={cfg}", "-p", f"use_sim_time:={str(sim).lower()}",
               "-p", "publish_global_to_imu_tf:=false", "-p", "publish_calibration_tf:=false",
               # the topics come from the config's rostopic fields: OpenVINS declares topic_imu / topic_cameraN
               # itself and aborts on an override of them (Jazzy, Dec 10)
               "-p", "use_stereo:=true", "-p", "max_cameras:=2", "-p", "verbosity:=WARNING"]
        log = open(os.path.join(self.run_dir, "openvins.log"), "w")

        def die_with_parent():                               # Linux: OpenVINS goes when this node does
            try:
                import ctypes
                ctypes.CDLL("libc.so.6").prctl(1, signal.SIGTERM)    # PR_SET_PDEATHSIG
            except OSError:
                pass
        self.proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                     preexec_fn=die_with_parent)
        self.n_start += 1
        self.mon.restarts = self.n_start - 1
        self.mon.process(True)
        self.pose_q.clear()
        self.get_logger().info(f"OpenVINS started (pid {self.proc.pid}, config {cfg})")

    def stop(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(3.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait(2.0)
        self.proc = None
        self.mon.process(False)

    def restart(self, why: str):
        self.get_logger().warn(f"OpenVINS restarting: {why}")
        self.stop()
        self.t_lost = None
        self.n_crash = 0
        self.start()

    def on_proc_tick(self):
        if self.proc is None:
            # crashes in a row wait longer: restart_s, doubling to 30x (a broken config doesn't spin)
            wait = self.restart_s * min(30.0, 2.0 ** max(0, self.n_crash - 1))
            if self.t_dead is None or time.monotonic() - self.t_dead > wait:
                self.start()
                if self.proc is None:
                    self.t_dead = time.monotonic()
            return
        if self.proc.poll() is not None:
            rc = self.proc.returncode
            self.get_logger().error(f"OpenVINS exited ({rc}); see {self.run_dir}/openvins.log")
            self.proc = None
            self.mon.process(False)
            self.why_off = f"OpenVINS exited ({rc}); restarting"
            self.n_crash += 1
            self.t_dead = time.monotonic()
            return
        t = self.now_s()
        if self.mon.state == "LOST" and self.auto_reset_s > 0:
            w = self.mon.wheels
            parked = w is not None and math.hypot(w[1], w[2]) < 0.02 and abs(w[3]) < 0.02
            self.t_lost = self.t_lost or t
            if parked and t - self.t_lost > self.auto_reset_s:
                self.restart(f"LOST for {t - self.t_lost:.0f} s, parked")
        else:
            self.t_lost = None

    # -- inputs ---------------------------------------------------------------------------------------------------
    def on_odomimu(self, m: Odometry):
        t = self.now_s()
        tw = m.twist.twist
        cov = np.asarray(m.twist.covariance, float).reshape(6, 6)[:3, :3]
        self.mon.odom(t, (tw.linear.x, tw.linear.y, tw.linear.z), (tw.angular.x, tw.angular.y, tw.angular.z), cov)
        out = self.mon.twist(t)
        if out is not None:
            vx, vy, wz, vv, vw = out
            msg = TwistWithCovarianceStamped()
            msg.header.stamp, msg.header.frame_id = m.header.stamp, "base_link"
            msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z = vx, vy, wz
            c = [0.0] * 36
            c[0] = c[7] = vv
            c[14] = c[21] = c[28] = 1e3
            c[35] = vw
            msg.twist.covariance = c
            self.p_twist.publish(msg)

    def on_poseimu(self, m: PoseWithCovarianceStamped):
        t = self.now_s()
        st = stamp_s(m.header.stamp)
        self.mon.update(t, st)
        self.n_crash = 0
        q, p = m.pose.pose.orientation, m.pose.pose.position
        self.pose_q.append((st, transform((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))))

    def on_points(self, k: int, m: PointCloud2):
        self.n_pts[k] = int(m.width * m.height)
        self.mon.features(self.now_s(), self.n_pts[0], self.n_pts[1])

    def on_wheels(self, m: Odometry):
        tw = m.twist.twist
        self.mon.wheel(self.now_s(), tw.linear.x, tw.linear.y, tw.angular.z)
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom_q.append((stamp_s(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y, yaw))

    @staticmethod
    def planar(m: Odometry):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return stamp_s(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y, yaw

    def on_truth(self, m: Odometry):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.truth_q.append((stamp_s(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y, yaw))

    @staticmethod
    def nearest(q, st, tol=0.06):
        best = None
        for item in reversed(q):
            if best is None or abs(item[0] - st) < abs(best[0] - st):
                best = item
            if item[0] < st - tol:
                break
        return None if best is None or abs(best[0] - st) > tol else (best[1], best[2], best[3])

    def on_pose_tick(self):
        """The newest VIO update's pose with the references at its stamp: drift, the map trail."""
        if not self.pose_q or self.T_base_imu is None:
            return
        st, T = self.pose_q[-1]
        vio = se2_of(base_pose(T, self.T_base_imu))
        refs = {"wheels": self.nearest(self.odom_q, st), "ekf": self.nearest(self.ekf_q, st),
                "truth": self.nearest(self.truth_q, st)}
        try:
            tr = self.tf.lookup_transform("map", "base_link", Time(seconds=st, clock_type=self.get_clock().clock_type))
            tt, q = tr.transform.translation, tr.transform.rotation
            refs["slam"] = se2_of(transform((tt.x, tt.y, tt.z), (q.x, q.y, q.z, q.w)))
        except Exception:                                   # noqa: BLE001 (no map, or not that far back)
            refs["slam"] = None
        self.mon.pose(st, vio, refs)

    def read_timing(self):
        path = os.path.join(self.run_dir, "timing.csv")
        try:
            with open(path) as f:
                f.seek(self.timing_pos)
                for line in f:
                    if not line.endswith("\n"):
                        break
                    self.timing_pos += len(line)
                    if line.startswith("#"):
                        continue
                    v = line.strip().split(",")
                    if len(v) >= 3:
                        self.mon.timings(float(v[-1]), float(v[1]))
        except (OSError, ValueError):
            pass

    def on_status_tick(self):
        t = self.now_s()
        self.read_timing()
        self.mon.verdict(t)
        st = self.mon.status(t)
        if self.proc is None:
            st["why"] = self.why_off
        st.update(imu=self.imu_name, imu_topic=IMUS[self.imu_name][0], cameras=list(self.cam_topics),
                  pid=None if self.proc is None else self.proc.pid, track_image="/ov_msckf/trackhist")
        self.p_status.publish(String(data=json.dumps(st)))

    def on_path_tick(self):
        xy = list(self.mon.trail)
        if len(xy) > 600:
            k = math.ceil(len(xy) / 600)
            xy = xy[::k] + [xy[-1]]
        self.p_path.publish(String(data=json.dumps(dict(frame="map", xy=xy))))


def main():
    rclpy.init()
    node = VioNode()
    try:
        from omni_params.spin import spin
        spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
